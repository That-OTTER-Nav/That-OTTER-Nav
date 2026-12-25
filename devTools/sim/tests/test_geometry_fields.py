import numpy as np
import pytest

from frcsim import camera as cam
from frcsim import fields
from frcsim import geometry as geo
from frcsim.validate import DETECTOR_PIXEL_OFFSET, make_detector


def test_quaternion_round_trip():
    rng = np.random.default_rng(0)
    for _ in range(50):
        r, p, y = rng.uniform(-np.pi, np.pi, 3) * [1, 0.45, 1]
        R = geo.euler_zyx_to_matrix(r, p, y)
        assert np.allclose(geo.quat_to_matrix(geo.matrix_to_quat(R)), R, atol=1e-12)


def test_body_rates_match_numerical_derivative():
    rng = np.random.default_rng(1)
    h = 1e-6
    for _ in range(20):
        e = rng.uniform(-1, 1, 3)
        d1 = rng.uniform(-2, 2, 3)
        d2 = rng.uniform(-5, 5, 3)

        def R_at(dt):
            ee = e + d1 * dt + 0.5 * d2 * dt**2
            return geo.euler_zyx_to_matrix(*ee)

        Rdot = (R_at(h) - R_at(-h)) / (2 * h)
        W = R_at(0).T @ Rdot
        w, a = geo.euler_rates_to_body(e[None], d1[None], d2[None])
        assert np.allclose([W[2, 1], W[0, 2], W[1, 0]], w[0], atol=1e-6)

        def w_at(dt):
            return geo.euler_rates_to_body((e + d1 * dt + 0.5 * d2 * dt**2)[None], (d1 + d2 * dt)[None], d2[None])[0][0]

        assert np.allclose((w_at(h) - w_at(-h)) / (2 * h), a[0], atol=1e-5)


def test_camera_frame_looks_forward():
    rig = cam.StereoRig(cam.CameraModel.from_hfov(1280, 800, 70), 0.1, cam.rig_mount([0, 0, 0.5]))
    T0, T1 = rig.T_chassis_cam(0), rig.T_chassis_cam(1)
    assert np.allclose(T0[:3, 2], [1, 0, 0])  # optical axis = robot forward
    assert np.allclose(T0[:3, 0], [0, -1, 0])  # image right = robot right
    assert T0[1, 3] - T1[1, 3] == pytest.approx(0.1)  # cam0 is the left camera
    up = cam.StereoRig(rig.cam, 0.1, cam.rig_mount([0, 0, 0.5], tilt_up_deg=20)).T_chassis_cam(0)
    assert up[2, 2] > 0  # tilted up: optical axis gains +z


def test_principal_point_is_image_center():
    m = cam.CameraModel.from_hfov(1280, 800, 70)
    assert (m.cx, m.cy) == (639.5, 399.5)
    assert m.fx == pytest.approx(640 / np.tan(np.radians(35)))


@pytest.mark.parametrize("family", ["tag36h11", "tag16h5"])
def test_tag_texture_is_upright_for_the_detector(family):
    """Corner 0 must come back bottom-left, then counter-clockwise (as PhotonVision's TargetModel
    assumes), and corners land on the black-border edges in the detector's pixel convention."""
    import cv2

    img = fields.tag_image(family, 3, px_per_cell=20)
    img = cv2.copyMakeBorder(img, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
    dets = make_detector(family).detect(img)
    assert len(dets) == 1 and dets[0].getId() == 3
    c = np.array([[dets[0].getCorner(i).x, dets[0].getCorner(i).y] for i in range(4)])
    black, total = fields._FAMILY_CELLS[family]
    lo = 40 + 20 * (total - black) // 2 - 0.5  # OpenCV-convention edge of the black border
    hi = lo + 20 * black
    expected = np.array([[lo, hi], [hi, hi], [hi, lo], [lo, lo]]) + DETECTOR_PIXEL_OFFSET
    # Edge refinement alone is off by up to ~0.2 px on perfectly sharp synthetic edges.
    assert np.allclose(c, expected, atol=0.3)


@pytest.mark.parametrize("year,variant", fields.available_fields())
def test_every_field_loads(year, variant):
    f = fields.load_field(year, variant)
    assert f.tags and 15 < f.length < 18 and 7.5 < f.width < 9
    for t in f.tags:
        assert np.allclose(t.pose[:3, :3] @ t.pose[:3, :3].T, np.eye(3), atol=1e-9)


def test_tag_corner_order_matches_target_model():
    f = fields.load_field(2024)
    t = f.tag(7)  # blue speaker: faces +x (into the field)
    c = t.corners_world(f.tag_size)
    assert np.allclose(t.pose[:3, 0], [1, 0, 0], atol=1e-6)
    # Viewed from the field (facing -x, z up), the viewer's right is +y. Corner 0 is bottom-left
    # from the viewer: lower z than corner 3, smaller y than corner 1.
    assert c[0, 2] < c[3, 2] and c[0, 1] < c[1, 1]


def test_pre_tag_field():
    f = fields.load_field(None)
    assert f.tags == [] and f.year is None


def test_2022_tags_are_the_layout_file_and_point_symmetric():
    """FIRST's 2022 field had no AprilTags; ours come from layouts/2022-rapidreact.json, which
    matches WPILib's unofficial k2022RapidReact and is point-symmetric about the field center."""
    import robotpy_apriltag as ra

    f = fields.load_field(2022)
    assert f.year == 2022 and f.family == "tag36h11" and f.length == pytest.approx(16.4592, abs=0.01)
    wpilib = {int(t.ID): t.pose for t in ra.AprilTagFieldLayout.loadField(ra.AprilTagField.k2022RapidReact).getTags()}
    assert sorted(t.id for t in f.tags) == sorted(wpilib)
    for t in f.tags:
        w = wpilib[t.id]
        assert np.allclose(t.pose[:3, 3], [w.X(), w.Y(), w.Z()], atol=1e-5)
    pts = np.array([t.pose[:3, 3] for t in f.tags])
    mirrored = pts * [-1, -1, 1] + [f.length, f.width, 0]
    gaps = np.linalg.norm(mirrored[:, None] - pts[None], axis=2).min(1)
    assert gaps.max() < 0.01
    assert fields.load_field(2022, tags=False).tags == []


@pytest.mark.parametrize("year,variant", fields.available_fields())
def test_every_field_tag_id_exists_in_its_family(year, variant):
    f = fields.load_field(year, variant)
    for t in f.tags:
        fields.tag_image(f.family, t.id, px_per_cell=2)
