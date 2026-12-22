"""Cross-language packet fixtures (see photon-targeting PacketFixtureTest.java).

Decode the Java-encoded bytes, compare every field exactly with the readable
copy, then re-encode and require byte-identical output.
"""

import json
from pathlib import Path

import pytest
from photonlibpy.generated.PhotonPipelineResultSerde import PhotonPipelineResultSerde
from photonlibpy.packet import Packet
from photonlibpy.targeting import PhotonPipelineResult

FIXTURE_DIR = (
    Path(__file__).resolve().parents[3] / "test-resources" / "golden" / "packets"
)


def _manifest():
    return json.loads((FIXTURE_DIR / "manifest.json").read_text())


def _names():
    return _manifest()["fixtures"]


def test_manifest_matches_python_schema():
    assert _manifest()["messageVersion"] == PhotonPipelineResultSerde.MESSAGE_VERSION


def _check_transform(expected, t, where):
    q = t.rotation().getQuaternion()
    actual = {
        "x": t.X(),
        "y": t.Y(),
        "z": t.Z(),
        "qw": q.W(),
        "qx": q.X(),
        "qy": q.Y(),
        "qz": q.Z(),
    }
    assert actual == expected, where


def _check_corners(expected, corners, where):
    assert [[c.x, c.y] for c in corners] == expected, where


@pytest.mark.parametrize("name", _names())
def test_fixture_decodes_and_reencodes(name):
    fixture = json.loads((FIXTURE_DIR / f"{name}.json").read_text())
    data = bytes.fromhex(fixture["bytes"])
    expected = fixture["result"]

    result = PhotonPipelineResult.photonStruct.unpack(Packet(data))

    meta = expected["metadata"]
    assert result.metadata.sequenceID == meta["sequenceID"]
    assert result.metadata.captureTimestampMicros == meta["captureTimestampMicros"]
    assert result.metadata.publishTimestampMicros == meta["publishTimestampMicros"]
    assert result.metadata.timeSinceLastPong == meta["timeSinceLastPong"]

    assert len(result.targets) == len(expected["targets"])
    for i, (e, a) in enumerate(zip(expected["targets"], result.targets)):
        w = f"targets[{i}]"
        assert a.yaw == e["yaw"], w
        assert a.pitch == e["pitch"], w
        assert a.area == e["area"], w
        assert a.skew == e["skew"], w
        assert a.fiducialId == e["fiducialId"], w
        assert a.objDetectId == e["objDetectId"], w
        assert a.objDetectConf == e["objDetectConf"], w  # float32 widened exactly
        assert a.poseAmbiguity == e["poseAmbiguity"], w
        _check_transform(e["bestCameraToTarget"], a.bestCameraToTarget, w + ".best")
        _check_transform(e["altCameraToTarget"], a.altCameraToTarget, w + ".alt")
        _check_corners(e["minAreaRectCorners"], a.minAreaRectCorners, w + ".minArea")
        _check_corners(e["detectedCorners"], a.detectedCorners, w + ".detected")

    mt = expected["multitagResult"]
    assert (mt is None) == (result.multitagResult is None)
    if mt is not None:
        pose = result.multitagResult.estimatedPose
        _check_transform(mt["estimatedPose"]["best"], pose.best, "multitag.best")
        _check_transform(mt["estimatedPose"]["alt"], pose.alt, "multitag.alt")
        assert pose.bestReprojErr == mt["estimatedPose"]["bestReprojErr"]
        assert pose.altReprojErr == mt["estimatedPose"]["altReprojErr"]
        assert pose.ambiguity == mt["estimatedPose"]["ambiguity"]
        assert list(result.multitagResult.fiducialIDsUsed) == mt["fiducialIDsUsed"]

    reencoded = PhotonPipelineResult.photonStruct.pack(result).getData()
    assert reencoded == data, "Python re-encodes different bytes"
