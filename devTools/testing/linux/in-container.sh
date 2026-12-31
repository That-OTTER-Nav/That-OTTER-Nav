#!/usr/bin/env bash
# photonvision-vio: runs inside the Linux test container (see run.sh).
#   /src   the repository, read-only (a Windows or Linux checkout)
#   /work  persistent volume: synced copy of the repo, Python venv
#   /out   results written back to the host
# Usage: in-container.sh [java] [cpp] [python] [smoketest]   (default: java cpp python)
set -uo pipefail

SUITES=("$@")
[ ${#SUITES[@]} -eq 0 ] && SUITES=(java cpp python)
ARCH=$(uname -m)
REPO=/work/repo
mkdir -p /out
SUMMARY=/out/summary.txt
: > "$SUMMARY"
log() { echo "$*" | tee -a "$SUMMARY"; }
status=0

log "== photonvision-vio Linux tests: $ARCH, suites: ${SUITES[*]}"
log "   $(java -version 2>&1 | head -1); $(gcc --version | head -1); $(python3 --version)"

# 1. Sync the working tree (uncommitted changes included). Build outputs stay in the volume, and
#    the downloaded and generated data, which no test needs, stays on the host.
mkdir -p "$REPO"
rsync -a --delete \
    --exclude '/build/' --exclude '*/build/' --exclude '.gradle/' --exclude 'node_modules/' \
    --exclude '.venv/' --exclude 'photonvision_config/' \
    --exclude '/devTools/datasets/data/' --exclude '/devTools/bench/results/' \
    /src/ "$REPO/"
cd "$REPO"

# 2. A Windows checkout has CRLF working files. Restore LF for text files that git stores as LF
#    (shell scripts such as gradlew don't run with CRLF), and for new untracked text files.
git ls-files --eol 2>/dev/null \
    | awk '$1=="i/lf" && ($2=="w/crlf" || $2=="w/mixed") {sub(/^[^\t]*\t/, ""); print}' \
    | tr '\n' '\0' | xargs -0 -r sed -i 's/\r$//'
git ls-files --others --exclude-standard -z 2>/dev/null \
    | while IFS= read -r -d '' f; do grep -Iq . "$f" && grep -q $'\r' "$f" && sed -i 's/\r$//' "$f"; done
chmod +x gradlew

run() {  # run <suite> <command...>
    local name=$1; shift
    log "-- $name: $*"
    local t0=$SECONDS
    if "$@" > "/out/$name.log" 2>&1; then
        log "   PASS ($((SECONDS - t0)) s)"
    else
        log "   FAIL ($((SECONDS - t0)) s), see $name.log"; tail -30 "/out/$name.log"; status=1
    fi
}

run_gtest() {  # run_gtest <dir> <test program> <shards>: fails if any shard fails
    local dir=$1 exe=$2 n=$3 tmp rc=0 i pids=()
    tmp=$(mktemp -d)
    for ((i = 0; i < n; i++)); do
        (cd "$dir" && GTEST_TOTAL_SHARDS=$n GTEST_SHARD_INDEX=$i LD_LIBRARY_PATH=. "./$exe") \
            > "$tmp/$i.log" 2>&1 &
        pids+=($!)
    done
    for ((i = 0; i < n; i++)); do wait "${pids[$i]}" || { rc=1; echo "shard $i failed" >> "$tmp/$i.log"; }; done
    for ((i = 0; i < n; i++)); do cat "$tmp/$i.log"; done
    rm -rf "$tmp"
    return $rc
}

has() { [[ " ${SUITES[*]} " == *" $1 "* ]]; }

if has java; then
    # JAVA_TASKS overrides the Gradle tasks, e.g. "photon-targeting:test --tests jni.*".
    # shellcheck disable=SC2086
    run java ./gradlew ${JAVA_TASKS:-test jacocoTestReport} --console=plain --continue
    # Golden updates happen in this container's copy of the repo; hand the files back to the host.
    if [[ "${JAVA_TASKS:-}" == *updateGolden* ]]; then
        mkdir -p /out/golden && rsync -a test-resources/golden/ /out/golden/
        log "   golden files copied to build/linux-tests/$(uname -m | sed 's/aarch64/arm64/;s/x86_64/amd64/')/golden/"
    fi
    rm -rf /out/test-results && mkdir -p /out/test-results
    for d in */build/test-results/test; do
        [ -d "$d" ] && cp -r "$d" "/out/test-results/${d%%/*}"
    done
    if [ -z "${JAVA_TASKS:-}" ]; then
        if python3 devTools/testing/coverage_gate.py --json-out /out/coverage.json > /out/coverage-gate.log 2>&1; then
            log "   coverage gate: passed"
        else
            log "   coverage gate: FAILED, see coverage-gate.log"; status=1
        fi
        python3 devTools/testing/coverage_summary.py > /out/coverage.md 2>/dev/null || true
    fi
fi

if has cpp; then
    plat=$([ "$ARCH" = "aarch64" ] && echo linuxarm64 || echo linuxx86-64)
    run cpp-build ./gradlew \
        "photon-targeting:installPhotontargetingTest${plat^}DebugGoogleTestExe" \
        "photon-lib:installPhotonlibTest${plat^}DebugGoogleTestExe" \
        "vio-core:installViocoreTest${plat^}ReleaseGoogleTestExe" --console=plain
    # vio-core runs Release: its tests render images and run filters for minutes in Debug
    for mod in photon-targeting:photontargetingTest:debug photon-lib:photonlibTest:debug \
        vio-core:viocoreTest:release; do
        build=${mod##*:}; mod=${mod%:*}
        dir="${mod%%:*}/build/install/${mod##*:}/$plat/$build/lib"
        # vio-core's tests are slow, more so under QEMU: run them as parallel shards
        shards=$([ "${mod##*:}" = viocoreTest ] && echo 5 || echo 1)
        run "cpp-${mod##*:}" run_gtest "$dir" "${mod##*:}" "$shards"
        grep -E '^\[  (PASSED|FAILED) ' "/out/cpp-${mod##*:}.log" | sed 's/^/   /' | tee -a "$SUMMARY"
    done
fi

if has python; then
    VENV=/work/venv
    [ -x "$VENV/bin/python" ] || python3 -m venv "$VENV"
    # photonlibpy's setup.py takes its version from the newest 20* tag, which a clone may not have.
    # This tags the volume's copy of the repo, not the host's.
    git describe --tags --match='20*' > /dev/null 2>&1 || git tag 2026.0.0
    run python-setup "$VENV/bin/pip" install -q -e photon-lib/py pytest scipy pyyaml
    run python env PYTHONPATH=devTools/datasets "$VENV/bin/python" -m pytest --import-mode=importlib -q -p no:cacheprovider \
        photon-lib/py/test/ devTools/testing/test_coverage_gate.py devTools/datasets/
    tail -1 /out/python.log | sed 's/^/   /' | tee -a "$SUMMARY"
fi

if has smoketest; then
    # The web UI is the same on every platform and the container has no Node: the jar includes the
    # UI the host last built (photon-client/dist, from ./gradlew photon-server:buildAndCopyUI).
    [ -f photon-client/dist/index.html ] || log "   note: no UI built on the host; the jar has no web UI"
    run smoketest-build ./gradlew photon-targeting:jar vio-jni:jar photon-server:shadowJar -x buildAndCopyUI --console=plain
    # Newest jar: the build volume keeps jars from earlier versions.
    jar=$(ls -t photon-server/build/libs/that-otter-nav-*-linux*.jar | head -1)
    # On arm64, claim to be an RK3588 as upstream's Orange Pi image smoketest does (SMOKE_PLATFORM
    # overrides; empty means auto-detect).
    plat_default=$([ "$ARCH" = "aarch64" ] && echo LINUX_RK3588_64 || echo "")
    smoke_plat=${SMOKE_PLATFORM-$plat_default}
    run smoketest bash -c "cd \$(mktemp -d) && java -jar '$REPO/$jar' --smoketest ${smoke_plat:+--platform=$smoke_plat}"
    grep -E "smoketest complete|Overrode platform|ERROR" /out/smoketest.log | head -5 | sed 's/^/   /' | tee -a "$SUMMARY"
    # Keep the jar: devTools/image/ puts the arm64 one into the Orange Pi image.
    cp "$REPO/$jar" /out/ && log "   jar: build/linux-tests/$(uname -m | sed 's/aarch64/arm64/;s/x86_64/amd64/')/$(basename "$jar")"
fi

if [ $status -eq 0 ]; then log "== ALL PASSED"; else log "== FAILURES (see logs in this folder)"; fi
exit $status
