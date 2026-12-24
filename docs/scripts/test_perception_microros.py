"""Tests of perception_microros.py (chapter 06).

    python3 -m pytest -q docs/scripts/test_perception_microros.py
Comparisons with OpenCV are skipped when cv2 is missing.
"""
import math

import numpy as np
import pytest

import perception_microros as pm
from handeye_axxb import inv, make, rot_exp, rot_log


# ---------------------------------------------------------------- camera, calibration, PnP
def test_undistort_inverts_distort():
    uv = np.stack(np.meshgrid(np.linspace(0, 640, 9), np.linspace(0, 480, 7)), -1).reshape(-1, 2)
    xy = pm.undistort(pm.K_CAM, pm.DIST, uv, iters=30)
    back = pm.project(pm.K_CAM, pm.DIST, np.eye(4), np.column_stack([xy, np.ones(len(xy))]))
    assert np.abs(back - uv).max() < 1e-6


def test_homography_maps_the_plane():
    rng = np.random.default_rng(0)
    H = np.array([[1.1, 0.1, 30], [-0.2, 0.9, 10], [1e-3, -2e-3, 1]])
    a = rng.uniform(0, 100, (20, 2))
    b = np.column_stack([a, np.ones(20)]) @ H.T
    assert np.allclose(pm.homography(a, b[:, :2] / b[:, 2:]), H, atol=1e-8)


def test_zhang_closed_form_is_exact_without_distortion_and_noise():
    b, X = pm.board_points(), None
    X = np.column_stack([b, np.zeros(len(b))])
    rng = np.random.default_rng(1)
    poses = [make(rot_exp(np.append(rng.uniform(-0.6, 0.6, 2), 0.1 * k)), [0.01, -0.02, 0.4 + 0.05 * k]) for k in range(4)]
    Hs = [pm.homography(b, pm.project(pm.K_CAM, 0 * pm.DIST, T, X)) for T in poses]
    K = pm.zhang_intrinsics(Hs)
    assert np.allclose(K, pm.K_CAM, atol=1e-4)
    T = pm.pose_from_homography(np.linalg.inv(K) @ Hs[2])
    assert np.allclose(T, poses[2], atol=1e-6)


def test_calibration_with_distortion_and_noise():
    b, views = pm.board_views(np.random.default_rng(1), 8)
    start, p, d, rms, sigma = pm.calibrate(b, views)
    assert np.abs(p[:2] - 764).max() < 4 * sigma[:2].max() and sigma[0] < 4
    assert np.abs(p[:2] - 764).max() < abs(start[0, 0] - 764)
    assert abs(d[0] + 0.30) < 0.05
    assert 0.2 < rms < 0.32                                     # noise 0.2 px per axis: 0.28 px per point


def test_calibration_against_opencv():
    cv2 = pytest.importorskip("cv2")
    b, views = pm.board_views(np.random.default_rng(2), 8)
    X = np.column_stack([b, np.zeros(len(b))]).astype(np.float32)
    rms, K, D, _, _ = cv2.calibrateCamera([X] * 8, [v.astype(np.float32).reshape(-1, 1, 2) for v in views], pm.SIZE,
                                          None, None, flags=cv2.CALIB_FIX_K3)
    _, p, d, ours, _ = pm.calibrate(b, views)
    assert np.allclose(p, [K[0, 0], K[1, 1], K[0, 2], K[1, 2]], atol=0.05)
    assert np.allclose(d[:4], np.ravel(D)[:4], atol=2e-3)
    assert ours == pytest.approx(rms, abs=1e-3)


def test_projection_and_undistortion_against_opencv():
    cv2 = pytest.importorskip("cv2")
    X = pm.scene_points(np.random.default_rng(3), 30)
    uv = pm.project(pm.K_CAM, pm.DIST, pm.T_OBJ, X)
    ref, _ = cv2.projectPoints(X, rot_log(pm.T_OBJ[:3, :3]), pm.T_OBJ[:3, 3], pm.K_CAM, pm.DIST)
    assert np.abs(ref.reshape(-1, 2) - uv).max() < 1e-9
    und = cv2.undistortPoints(uv.reshape(-1, 1, 2), pm.K_CAM, pm.DIST).reshape(-1, 2)
    assert np.abs(und - pm.undistort(pm.K_CAM, pm.DIST, uv)).max() < 1e-4


def test_epnp_exact_and_refinement():
    rng = np.random.default_rng(4)
    for n in (6, 8, 40):
        for _ in range(10):
            X = pm.scene_points(rng, n)
            T = make(rot_exp(rng.uniform(-1, 1, 3)), [*rng.uniform(-0.05, 0.05, 2), rng.uniform(0.25, 0.6)])
            xy = pm.undistort(pm.K_CAM, 0 * pm.DIST, pm.project(pm.K_CAM, 0 * pm.DIST, T, X))
            assert np.allclose(pm.refine_pose(pm.epnp(X, xy), X, xy), T, atol=1e-6)
            assert max(pm.pose_error(pm.epnp(X, xy), T)) < 0.01


def test_epnp_against_opencv_with_noise():
    cv2 = pytest.importorskip("cv2")
    ours, theirs = [], []
    for seed in range(30):
        rng = np.random.default_rng(seed)
        X = pm.scene_points(rng, 20)
        uv = pm.project(pm.K_CAM, 0 * pm.DIST, pm.T_OBJ, X) + rng.normal(0, 0.5, (20, 2))
        _, r, t = cv2.solvePnP(X, uv, pm.K_CAM, None, flags=cv2.SOLVEPNP_EPNP)
        theirs.append(pm.pose_error(make(rot_exp(r.ravel()), t.ravel())))
        ours.append(pm.pose_error(pm.epnp(X, pm.undistort(pm.K_CAM, 0 * pm.DIST, uv))))
    assert (np.median(ours, axis=0) < 1.3 * np.median(theirs, axis=0) + [0.02, 0.02]).all()


def test_ransac_finds_the_inliers():
    rng = np.random.default_rng(5)
    X = pm.scene_points(rng, 50)
    uv = pm.project(pm.K_CAM, pm.DIST, pm.T_OBJ, X) + rng.normal(0, 0.5, (50, 2))
    uv[:15] = rng.uniform((0, 0), pm.SIZE, (15, 2))
    T, ok, _ = pm.pnp_ransac(X, pm.undistort(pm.K_CAM, pm.DIST, uv), 2.5 / 764, rng)
    assert ok[:15].sum() <= 1 and ok[15:].sum() >= 33
    deg, mm = pm.pose_error(T)
    assert deg < 0.5 and mm < 1.0


# ---------------------------------------------------------------- visual servoing
def test_interaction_matrix_is_the_derivative_of_the_image_point():
    rng = np.random.default_rng(6)
    for _ in range(20):
        P, twist, h = np.append(rng.uniform(-0.1, 0.1, 2), rng.uniform(0.2, 0.6)), rng.normal(size=6), 1e-6
        def seen(s):
            q = inv(make(rot_exp(twist[3:] * s), twist[:3] * s)) @ np.append(P, 1)       # the camera moves, the point stays
            return q[:2] / q[2]
        assert np.allclose((seen(h) - seen(-h)) / (2 * h), pm.interaction(*(P[:2] / P[2]), P[2]) @ twist, atol=1e-5)


def test_both_servo_laws_reach_the_goal():
    start = make(rot_exp(np.array([0.0, 0.5, 0.2])), [-0.20, 0.05, -0.42])
    for kind in ("ibvs", "pbvs"):
        T, log = pm.servo(kind, start, pm.GOAL, pm.SQUARE)
        assert max(pm.pose_error(T, pm.GOAL)) < 0.05
        assert log[-1, 1] < 0.1


def test_pbvs_loses_the_target_and_ibvs_retreats():
    corner = make(rot_exp(np.radians([13.0, 50.3, 97.8])), [-0.243, -0.248, -0.363])
    assert pm.servo("pbvs", corner, pm.GOAL, pm.SQUARE)[1][:, 0].max() > 1.0             # a corner leaves the image
    assert pm.servo("ibvs", corner, pm.GOAL, pm.SQUARE)[1][:, 0].max() < 1.0
    turned = make(rot_exp(np.array([0, 0, math.pi - 1e-6])), [0, 0, -0.30])
    assert pm.servo("ibvs", turned, pm.GOAL, pm.SQUARE)[1][:, 2].max() > 1.0             # runs away by metres
    assert pm.servo("pbvs", turned, pm.GOAL, pm.SQUARE)[1][:, 2].max() < 1e-3


def test_retreat_speed_for_a_turn_about_the_optical_axis():
    for angle in (0.3, 2.0, 3.1):
        c, s, Z = math.cos(angle), math.sin(angle), 0.3
        goal = pm.SQUARE[:, :2] / Z
        seen = goal @ np.array([[c, -s], [s, c]])               # the camera is turned by +angle
        assert np.allclose(pm.ibvs(seen, goal, np.full(4, Z), 0.8), [0, 0, -0.8 * Z * (1 - c), 0, 0, -0.8 * s], atol=1e-12)


def test_three_points_are_singular_on_their_cylinder():
    ring = 0.05 * np.array([[math.cos(a), math.sin(a), 0] for a in (0.3, 2.0, 4.0)])
    def cond(f, pts):
        P = pts - np.array([f * 0.05 * math.cos(5.2), f * 0.05 * math.sin(5.2), -0.3])
        return np.linalg.cond(np.vstack([pm.interaction(p[0] / p[2], p[1] / p[2], p[2]) for p in P]))
    assert cond(1.0, ring) > 1e12 and cond(0.6, ring) < 1e4
    assert cond(1.0, np.vstack([ring, [0, 0, 0]])) < 1e3        # a fourth point removes the singularity


def test_flat_target_has_a_second_solution():
    T = make(rot_exp(np.array([math.pi, 0, 0])) @ rot_exp(np.array([0, 0.2, 0])), [0.02, 0.0, 0.5])
    F = pm.flipped(T)
    v = T[:3, 3] / np.linalg.norm(T[:3, 3])
    assert F[:3, 2] @ v == pytest.approx(T[:3, 2] @ v) and pm.pose_error(F, T)[0] > 10
    xy = pm.project(np.eye(3), 0 * pm.DIST, T, pm.SQUARE / 2)
    E = pm.refine_pose(F, pm.SQUARE / 2, xy)                    # stays near the wrong tilt: a local minimum
    assert pm.pose_error(E, T)[0] > 10


def test_wrong_focal_length_moves_the_pbvs_goal_only():
    start = make(rot_exp(np.array([0.0, 0.5, 0.2])), [-0.20, 0.05, -0.42])
    assert pm.servo("ibvs", start, pm.GOAL, pm.SQUARE, f_scale=1.05)[1][-1, 2] < 1e-4
    assert pm.servo("pbvs", start, pm.GOAL, pm.SQUARE, f_scale=1.05)[1][-1, 2] == pytest.approx(0.0143, abs=1e-3)


# ---------------------------------------------------------------- depth to pose, filter
def test_depth_pose_of_a_box():
    T = make(rot_exp(np.array([2.7, 0.2, 0.3])), [0.02, -0.01, 0.35])
    for seed in range(5):
        mask, depth, K = pm.synthetic_box(np.random.default_rng(seed), T)
        est = pm.depth_pose(mask, depth, K, previous=T)
        deg, mm = pm.pose_error(est, T)
        assert deg < 5 and mm < 3
        assert np.linalg.det(est[:3, :3]) == pytest.approx(1)


def test_filter_rejects_flips_and_follows_a_real_move():
    f = pm.PoseFilter(math.radians(2.0), 0.004)
    errors, accepted = [], []
    for t, T, truth in pm.pose_stream(np.random.default_rng(7), flip=0.1, wild=0.05):
        est, ok = f.update(T, t)
        if t > 1:
            errors.append(pm.pose_error(est, truth))
            accepted.append((ok, pm.pose_error(T, truth)[0] > 60))
    assert max(e[0] for e in errors) < 5 and max(e[1] for e in errors) < 12
    assert not any(ok for ok, wrong in accepted if wrong)
    f = pm.PoseFilter(math.radians(2.0), 0.004)
    for t, T, truth in pm.pose_stream(np.random.default_rng(8), flip=0, wild=0, move_at=150):
        est, _ = f.update(T, t)
    assert pm.pose_error(est, truth)[1] < 8


# ---------------------------------------------------------------- micro-ROS link
def test_crc_check_value_and_frame_layout():
    assert pm.crc16(b"123456789") == 0xBB3D                     # published check value of CRC-16/ARC
    assert pm.frame(bytes([0x80, 0, 0x7E, 0x7D])).hex() == "7e810004008000" + "7d5e7d5d" + "c841"


def test_deframer_round_trip_in_any_chunks():
    rng = np.random.default_rng(9)
    payloads = [bytes(rng.choice([0x7E, 0x7D, 0x5E, 0, 255], rng.integers(1, 80)).astype(np.uint8)) for _ in range(50)]
    wire = b"".join(pm.frame(p) for p in payloads)
    rx, out, k = pm.Deframer(), [], 0
    while k < len(wire):
        n = int(rng.integers(1, 20))
        out += rx.feed(wire[k:k + n])
        k += n
    assert out == payloads and rx.dropped == 0


def test_one_damaged_or_lost_byte_costs_one_frame():
    payloads = [bytes([k] * 20) for k in range(1, 6)]
    frames = [bytearray(pm.frame(p)) for p in payloads]
    damaged = [bytes(f) for f in frames]
    damaged[2] = bytes(frames[2][:9]) + bytes([frames[2][9] ^ 4]) + bytes(frames[2][10:])
    assert pm.Deframer().feed(b"".join(damaged)) == payloads[:2] + payloads[3:]
    damaged[2] = bytes(frames[2][:9] + frames[2][10:])
    assert pm.Deframer().feed(b"".join(damaged)) == payloads[:2] + payloads[3:]


def test_packets_match_the_client_limits():
    assert pm.packets(504)[0] == 1 and pm.packets(505)[0] == 2                          # 4 + 8 + 500 = 512 bytes
    assert [pm.packets(pm.CDR[k])[0] for k in ("Odometry", "JointState", "LaserScan 360")] == [2, 1, 6]


def test_edges_are_lost_only_when_interrupts_stay_masked_longer_than_an_edge():
    rng = np.random.default_rng(10)
    assert pm.count_edges(20000, 500e-6, 0.01, 400e-6, rng) == 0
    assert pm.count_edges(20000, 500e-6, 0.01, 3e-3, rng) > 0.005
    assert pm.count_edges(20000, 5e-6, 0.001, 100e-6, rng, latched=1e9) == 0            # a hardware counter
