# photonvision-vio: Linux test environment (Ubuntu 24.04, as upstream CI uses).
# Built for linux/amd64 (native) and linux/arm64 (QEMU emulation of the Orange Pi's CPU
# architecture). The source tree is not baked in: run.sh mounts it and syncs it into a volume.
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    JAVA_HOME=/usr/lib/jvm/java-17-openjdk

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        openjdk-17-jdk-headless build-essential git rsync curl ca-certificates unzip file \
        python3 python3-venv python3-dev \
        libxcb1 libgl1 libglib2.0-0t64 libsm6 libxext6 libxrender1 \
    && rm -rf /var/lib/apt/lists/* \
    && ln -s "/usr/lib/jvm/java-17-openjdk-$(dpkg --print-architecture)" /usr/lib/jvm/java-17-openjdk \
    && git config --system --add safe.directory '*'

WORKDIR /work
