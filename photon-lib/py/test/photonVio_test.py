import ntcore
import pytest
from photonlibpy import ImuReading, PhotonVio, VioStatus
from wpimath.estimator import DifferentialDrivePoseEstimator
from wpimath.geometry import (
    Pose2d,
    Pose3d,
    Quaternion,
    Rotation2d,
    Rotation3d,
    Translation3d,
)
from wpimath.kinematics import DifferentialDriveKinematics

# Two readings. The same bytes are in the Java and C++ tests, and in photon-core's ImuTopicTest,
# which decodes them
TWO_READINGS = (
    "01030000c0cf6a0000000000cdcccc3dcdcc4cbe9a99993e0000803f000000c000001c410000000000000000"
    "0103010048e36a0000000000cdcccc3dcdcc4cbe9a99993e0000803f000000c000001c410000000000000000"
)


class Server:
    """PhotonVision's side"""

    def __init__(self, nt: ntcore.NetworkTableInstance) -> None:
        table = nt.getTable("/photonvision/vio/thatotternav")
        every = ntcore.PubSubOptions(sendAll=True, keepDuplicates=True)
        self.pose = table.getStructTopic("pose", Pose3d).publish(every)
        self.stdDevs = table.getDoubleArrayTopic("stdDevs").publish(every)
        self.stdDevs3d = table.getDoubleArrayTopic("stdDevs3d").publish(every)
        self.velocity = table.getStructTopic("velocity", Translation3d).publish(every)
        self.onField = table.getBooleanTopic("onField").publish(every)
        self.status = table.getStringTopic("status").publish()

    def sendRest(self, micros: int, x: float, onField: bool) -> None:
        self.stdDevs.set([0.1 * x, 0.2, 0.03], micros)
        self.stdDevs3d.set([0.1 * x, 0.2, 0.3, 0.01, 0.05, 0.03], micros)
        self.velocity.set(Translation3d(x, 0, -1), micros)
        self.onField.set(onField, micros)

    def sendPose(self, micros: int, x: float) -> None:
        self.pose.set(Pose3d(x, 2, 0.5, Rotation3d(0, 0, 1)), micros)


@pytest.fixture
def nt():
    inst = ntcore.NetworkTableInstance.create()
    yield inst
    ntcore.NetworkTableInstance.destroy(inst)


@pytest.fixture
def vio(nt) -> PhotonVio:
    return PhotonVio(instance=nt)


@pytest.fixture
def server(nt, vio) -> Server:
    return Server(nt)


def test_sendsReadingsInTheWireFormat(nt, vio) -> None:
    received = nt.getRawTopic("/photonvision/vio/imu").subscribe("raw", b"")
    vio.sendImu()
    assert received.get() == b""
    vio.sendImu(
        ImuReading(7.0, (0.1, -0.2, 0.3), (1, -2, 9.75)),
        ImuReading(7.005, (0.1, -0.2, 0.3), (1, -2, 9.75)),
    )
    assert received.get().hex() == TWO_READINGS
    # The sequence number goes on in the next call
    vio.sendImu(ImuReading(7.01, (0, 0, 0), (0, 0, 0)))
    assert len(received.get()) == 44
    assert received.get()[2] == 2


def test_putsEachEstimateTogether(vio, server) -> None:
    for i in (1, 2, 3):
        server.sendRest(i * 1_000_000, i, i != 2)
        server.sendPose(i * 1_000_000, i)
    got = vio.getAllUnreadEstimates()
    assert len(got) == 3
    for i, e in enumerate(got, 1):
        assert e.timestampSeconds == pytest.approx(i)
        assert e.estimatedPose.translation() == Translation3d(i, 2, 0.5)
        assert e.estimatedPose.rotation().Z() == pytest.approx(1)
        assert e.stdDevs == pytest.approx((0.1 * i, 0.2, 0.03))
        assert e.stdDevs3d == pytest.approx((0.1 * i, 0.2, 0.3, 0.01, 0.05, 0.03))
        assert e.poseEstimator3dStdDevs() == pytest.approx((0.1 * i, 0.2, 0.3, 0.05))
        assert e.velocity == Translation3d(i, 0, -1)
        assert e.onField == (i != 2)
    assert vio.getAllUnreadEstimates() == []


def test_waitsForThePoseOfValuesAlreadyReceived(vio, server) -> None:
    server.sendRest(1_000_000, 1, True)
    assert vio.getAllUnreadEstimates() == []
    server.sendPose(1_000_000, 1)
    got = vio.getAllUnreadEstimates()
    assert len(got) == 1
    assert got[0].onField


def test_neverUsesValuesOfAnotherPose(vio, server) -> None:
    server.sendRest(1_000_000, 1, True)
    server.sendPose(1_000_000, 1)
    # Its own values got lost
    server.sendPose(1_030_000, 2)
    assert len(vio.getAllUnreadEstimates()) == 1
    # Not on the field unless said for this very pose
    server.stdDevs.set([1, 1, 1], 1_060_000)
    server.stdDevs3d.set([1, 1, 1, 1, 1, 1], 1_060_000)
    server.velocity.set(Translation3d(), 1_060_000)
    server.sendPose(1_060_000, 3)
    got = vio.getAllUnreadEstimates()
    assert len(got) == 1
    assert not got[0].onField


def test_keepsOnlyTheNewestEstimates(vio, server) -> None:
    for i in range(1, 101):
        server.sendRest(i * 20_000, i, True)
        server.sendPose(i * 20_000, i)
    got = vio.getAllUnreadEstimates()
    assert len(got) == 20
    assert got[19].estimatedPose.X() == 100
    assert got[19].velocity.X() == 100


def test_movesAWpilibPoseEstimator(vio, server) -> None:
    estimator = DifferentialDrivePoseEstimator(
        DifferentialDriveKinematics(0.6), Rotation2d(), 0, 0, Pose2d()
    )
    for i in range(11):
        estimator.updateWithTime(1 + 0.02 * i, Rotation2d(), 0, 0)
    server.sendRest(1_100_000, 1, True)
    server.sendPose(1_100_000, 1)
    for e in vio.getAllUnreadEstimates():
        if e.onField:
            estimator.addVisionMeasurement(
                e.estimatedPose.toPose2d(), e.timestampSeconds, e.stdDevs
            )
    assert 0.01 < estimator.getEstimatedPosition().X() < 1


def test_coprocessorsAreToldApartByHostname(nt, vio, server) -> None:
    rear = PhotonVio("rear", nt)
    server.status.set("running")
    assert vio.getStatus() == VioStatus.kRunning
    assert rear.getStatus() == VioStatus.kUnavailable
    server.sendRest(1_000_000, 1, True)
    server.sendPose(1_000_000, 1)
    assert rear.getAllUnreadEstimates() == []
    assert len(vio.getAllUnreadEstimates()) == 1


def test_tellsVioWhereTheRobotIs(nt, vio) -> None:
    table = nt.getTable("/photonvision/vio/thatotternav")
    received = table.getDoubleArrayTopic("fieldPose").subscribe([])
    robot = Pose3d(1.5, -2.25, 0.125, Rotation3d(Quaternion(0.5, 0.5, -0.5, 0.5)))
    assert not vio.isFieldPoseApplied()
    vio.setFieldPose(robot, 0.05, 0.02, 7)
    first = received.get()[0]
    assert first > 0
    # As photon-core's FieldPoseTopicTest reads it
    assert received.get()[1:] == pytest.approx(
        [7_000_000, 1.5, -2.25, 0.125, 0.5, 0.5, -0.5, 0.5, 0.05, 0.02]
    )
    assert not vio.isFieldPoseApplied()

    # Repeated until it was applied
    vio.setFieldPose(robot, 0.05, 0.02, 7.02)
    assert received.get()[:2] == [first, 7_020_000]
    applied = table.getIntegerTopic("fieldPoseId").publish()
    applied.set(int(first))
    assert vio.isFieldPoseApplied()

    # Then it is another one, as a different pose is
    vio.setFieldPose(robot, 0.05, 0.02, 9)
    second = received.get()[0]
    assert second > first
    assert not vio.isFieldPoseApplied()
    vio.setFieldPose(Pose3d(), 0.05, 0.02)
    assert received.get()[0] > second

    # PhotonVision is gone
    applied.set(int(received.get()[0]))
    assert vio.isFieldPoseApplied()
    applied.close()
    assert not vio.isFieldPoseApplied()
    with pytest.raises(ValueError):
        vio.setFieldPose(robot, 0, 0.02)


def test_tellsWhatVioIsDoing(vio, server) -> None:
    assert vio.getStatus() == VioStatus.kUnavailable
    for name, expected in (
        ("off", VioStatus.kOff),
        ("starting", VioStatus.kStarting),
        ("waitingForImu", VioStatus.kWaitingForImu),
        ("waitingForTag", VioStatus.kWaitingForTag),
        ("running", VioStatus.kRunning),
        ("error", VioStatus.kError),
        ("something new", VioStatus.kUnavailable),
        ("running", VioStatus.kRunning),
    ):
        server.status.set(name)
        assert vio.getStatus() == expected
    # PhotonVision is gone
    server.status.close()
    assert vio.getStatus() == VioStatus.kUnavailable
