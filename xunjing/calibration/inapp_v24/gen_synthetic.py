#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""v24-A host synthetic ChArUco + IMU dataset generator (WSL OpenCV 4.2 / Python3).
Generates:
  out/charuco_demo/{meta.json, imu.csv, frames/frame_XXX.jpg}  -> pushed to app files/charuco_demo
  out/truth.json                                                -> host-only GT for verification
  out/poses_tum.csv                                             -> host-only for Java hand-eye test
The estimator (core/JNI + OnDeviceHandEye) never reads truth.json.
"""
import os, sys, json, math, csv
from pathlib import Path
import numpy as np
import cv2

OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent / "out"
DEMO = OUT / "charuco_demo"
FR = DEMO / "frames"
FR.mkdir(parents=True, exist_ok=True)

# 4:3 (1280x960) so the profile matches StreamActivity's live 640x480 (4:3)
# aspect-ratio check `p.imageSize[0]*h == p.imageSize[1]*w`; K is scaled by
# MonoCalibration.streamProfile to the live stream size.
W, H = 1280, 960
K = np.array([[1200.0, 0.0, 640.0], [0.0, 1200.0, 480.0], [0.0, 0.0, 1.0]], np.float64)
D = np.array([-0.12, 0.04, 0.0008, -0.0006, 0.0], np.float64)
SX, SY, SQ, MK = 14, 8, 25.0, 18.75   # mm for old aruco board; physical values in truth below
T0 = 1000.0
DUR = 4.2
FPS = 20.0
N = int(round(DUR * FPS)) + 1

# ---------- ChArUco board texture (old 4.2 API -> legacy pattern for 4.10) ----------
aruco = cv2.aruco
dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_100)
CELL, MARGIN = 96, 40
board = aruco.CharucoBoard_create(SX, SY, SQ, MK, dictionary)
bw, bh = SX * CELL + 2 * MARGIN, SY * CELL + 2 * MARGIN
board_img = board.draw((bw, bh), marginSize=MARGIN)
if board_img.ndim == 3:
    board_img = cv2.cvtColor(board_img, cv2.COLOR_BGR2GRAY)
cv2.imwrite(str(OUT / "board_legacy_4.2.png"), board_img)

CX, CY = (SX - 1) * 0.025 / 2.0, (SY - 1) * 0.025 / 2.0
D0 = 0.56


def build_ray_grid():
    """For every (distorted) pixel, normalized undistorted ray direction in camera frame."""
    us, vs = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
    pts = np.stack([us, vs], axis=-1).reshape(-1, 1, 2)
    und = cv2.undistortPoints(pts, K, D)
    und = und.reshape(H, W, 2).astype(np.float32)
    return np.stack([und[..., 0], und[..., 1], np.ones((H, W), np.float32)], axis=-1)


RAY_GRID = None


def Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)


def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)


def angles(t):
    yaw = 0.16 * math.sin(2 * math.pi * 0.35 * t) + 0.035 * math.sin(2 * math.pi * 0.21 * t + 0.7)
    pitch = 0.115 * math.sin(2 * math.pi * 0.29 * t + 1.2)
    roll = 0.21 * math.sin(2 * math.pi * 0.31 * t + 2.0)
    return yaw, pitch, roll


def cam_pose(t):
    """camera in board/world frame: p_world = R_wc p_cam + t_wc."""
    # Orbit + distance changes + in-plane roll, but always look at board centre.
    # This gives real perspective/focal-length observability (a nearly constant
    # fronto-parallel distance makes fx and tz almost degenerate) while keeping
    # the whole board in view.
    dx = 0.190 * math.sin(2 * math.pi * 0.55 * t) + 0.040 * math.sin(2 * math.pi * 0.90 * t + 0.7)
    dy = 0.115 * math.sin(2 * math.pi * 0.63 * t + 0.6)
    dist = 0.610 + 0.115 * math.sin(2 * math.pi * 0.47 * t + 0.3)
    tw = np.array([CX + dx, CY + dy, -dist], float)
    center = np.array([CX, CY, 0.0], float)
    f = center - tw
    f = f / np.linalg.norm(f)
    up = np.array([0.0, -1.0, 0.0], float)
    right = np.cross(f, up)
    right = right / np.linalg.norm(right)
    down = np.cross(f, right)
    R = np.column_stack([right, down, f])  # camera axes (x right,y down,z forward) in board/world
    roll = 0.145 * math.sin(2 * math.pi * 0.83 * t + 2.0)
    R = R @ Rz(roll)
    return R, tw


def render_frame(t, idx):
    R_wc, t_wc = cam_pose(t)
    R_cb = R_wc.T
    t_cb = -R_cb @ t_wc
    rvec, _ = cv2.Rodrigues(R_cb)
    # reject pose if any board-region corner near/outside image
    board_corners = np.array([[0, 0, 0], [SX * 0.025, 0, 0], [SX * 0.025, SY * 0.025, 0], [0, SY * 0.025, 0]], np.float64)
    bp, _ = cv2.projectPoints(board_corners, rvec, t_cb, K, D)
    bp = bp.reshape(-1, 2)
    if (bp[:, 0] < 8).any() or (bp[:, 0] > W - 8).any() or (bp[:, 1] < 8).any() or (bp[:, 1] > H - 8).any():
        return None, bp
    # Correct per-pixel rendering: distorted ray -> intersect board plane z=0 ->
    # sample board texture.  A 4-corner homography would NOT model radial distortion.
    dirs = RAY_GRID @ R_wc.T  # world ray directions (H,W,3)
    dz = dirs[..., 2]
    s = -t_wc[2] / np.where(np.abs(dz) < 1e-8, 1e-8, dz)
    px = t_wc[0] + s * dirs[..., 0]
    py = t_wc[1] + s * dirs[..., 1]
    u = (px / 0.025) * CELL + MARGIN
    v = (py / 0.025) * CELL + MARGIN
    valid = (s > 0) & (u >= 0) & (u < bw - 1) & (v >= 0) & (v < bh - 1)
    warped = cv2.remap(board_img, np.clip(u, 0, bw - 1).astype(np.float32),
                       np.clip(v, 0, bh - 1).astype(np.float32), cv2.INTER_LINEAR, borderValue=255)
    # subtle gray wall gradient background
    bg = np.tile(np.linspace(150, 195, H, dtype=np.float32)[:, None], (1, W)).astype(np.uint8)
    img = bg.copy()
    img[valid] = warped[valid]
    img = cv2.GaussianBlur(img, (3, 3), 0.55)
    rng = np.random.RandomState(1000 + idx)
    img = np.clip(img.astype(np.float32) + rng.normal(0, 1.3, img.shape), 0, 255).astype(np.uint8)
    ok, enc = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 94])
    if not ok:
        return None, bp
    (FR / ("frame_%03d.jpg" % idx)).write_bytes(enc.tobytes())
    return (R_wc, t_wc), bp


def main():
    global RAY_GRID
    RAY_GRID = build_ray_grid()
    frames_meta = []
    poses = []
    all_inside = True
    for i in range(N):
        t = i / FPS
        pose, bp = render_frame(t, i)
        if pose is None:
            all_inside = False
            print("WARN pose %d board out of frame: %s" % (i, np.round(bp, 1).tolist()))
            continue
        R_wc, t_wc = pose
        ts_ns = int(round((T0 + t) * 1e9))
        frames_meta.append({"file": "frames/frame_%03d.jpg" % i, "timestamp_ns": ts_ns})
        poses.append((T0 + t, R_wc, t_wc))
    print("rendered", len(frames_meta), "frames; all_inside", all_inside)
    if len(frames_meta) < 30:
        raise SystemExit("too few rendered frames: %d" % len(frames_meta))

    # ---------- synthetic IMU: R_CI (cam<-imu), td, bias ----------
    R_CI = cv2.Rodrigues(np.array([0.055, -0.04, 1.52], float))[0]
    R_IC = R_CI.T
    td = float(os.environ.get("TD", "0.014"))  # s ; t_imu = t_cam_stamp + td
    bias_g = np.array([0.0030, -0.0020, 0.0015], float)
    bias_a = np.array([0.05, -0.08, 0.03], float)
    g_world = np.array([0.0, 9.81, 0.0], float)  # board frame y is down

    def omega_cam(t):
        eps = 1e-4
        R0, _ = cam_pose(t)
        R1, _ = cam_pose(t + eps)
        dR = R0.T @ R1
        rv, _ = cv2.Rodrigues(dR)
        return rv.reshape(3) / eps

    imu_rows = []
    rng = np.random.RandomState(4242)
    t_start, t_end = T0 - 0.4, T0 + DUR + 0.4
    k = 0
    while True:
        tg = t_start + k * 0.005
        k += 1
        if tg > t_end:
            break
        tc = tg - td
        if tc < T0 - 0.4 or tc > T0 + DUR + 0.4:
            continue
        w_c = omega_cam(tc)
        g = R_IC @ w_c + bias_g + rng.normal(0, 0.0015, 3)
        R_wc, _ = cam_pose(tc)
        a_imu = R_IC @ (R_wc.T @ (-g_world)) + bias_a + rng.normal(0, 0.02, 3)
        ts_ns = int(round(tg * 1e9))
        imu_rows.append((ts_ns, "gyro", g))
        imu_rows.append((ts_ns, "accel", a_imu))
    imu_rows.sort(key=lambda x: (x[0], 0 if x[1] == "gyro" else 1))
    with open(DEMO / "imu.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["timestamp_ns", "elapsed_ns", "sensor", "x", "y", "z", "accuracy"])
        for ts, sensor, v in imu_rows:
            w.writerow([ts, ts, sensor, "%.9f" % v[0], "%.9f" % v[1], "%.9f" % v[2], 3])
    print("imu rows", len(imu_rows), "gyro", sum(1 for r in imu_rows if r[1] == "gyro"), "range", imu_rows[0][0], imu_rows[-1][0])

    # ---------- app demo meta (NO GT) ----------
    meta = {
        "schema": "xunjing.charuco_session.v1",
        "demo": True,
        "note": "host-synthetic ChArUco + IMU demo for AVD UI/native/hand-eye pipeline verification. camera.id=1 is the AVD back-camera id so StreamActivity can verify automatic profile loading; profile.source=in_app_charuco_v24_demo + demo=true marks this fixture. On a real phone record live frames to get your own camera_id; truth.json is host-only.",
        "board": {"squares_x": SX, "squares_y": SY, "square_length_m": 0.025, "marker_length_m": 0.01875,
                  "dictionary": "DICT_4X4_100", "legacy_pattern": True},
        "camera": {"id": "1", "width": W, "height": H, "timestamp_source": 1,
                   "demo_camera_id_note": "AVD xj_api35_x back camera id=1; for real-phone calibration use live capture with the real camera id"},
        "imu_csv": "imu.csv",
        "frames": frames_meta,
    }
    (DEMO / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")

    truth = {
        "schema": "xunjing.charuco_host_truth.v1",
        "note": "host-only GT; never read by Android or estimator",
        "camera": {"width": W, "height": H, "K": K.tolist(), "D": D.tolist()},
        "board": {"squares_x": SX, "squares_y": SY, "square_m": 0.025, "marker_m": 0.01875, "dictionary": "DICT_4X4_100", "legacy": True},
        "handeye": {"R_CI_cam_imu": R_CI.tolist(), "R_imu_cam": R_IC.tolist(), "td_s": td, "td_ms": td * 1000.0,
                    "bias_gyro_rad_s": bias_g.tolist(), "bias_accel": bias_a.tolist(),
                    "convention": "OnDeviceHandEye: p_cam = R_CI * p_imu; t_imu = t_cam_stamp + td; profile R = R_CI^T"},
        "n_frames": len(frames_meta), "n_imu_rows": len(imu_rows), "imu_gyro_rows": sum(1 for r in imu_rows if r[1] == "gyro"),
        "timestamps": {"t0_s": T0, "fps": FPS},
    }
    (OUT / "truth.json").write_text(json.dumps(truth, ensure_ascii=False, indent=2), encoding="utf-8")
    # camera poses for Java hand-eye host harness
    with open(OUT / "poses_tum.csv", "w", encoding="utf-8") as f:
        f.write("# timestamp_s t_wc_x t_wc_y t_wc_z qx qy qz qw (q = R_wc, camera->world)\n")
        for t, R, tw in poses:
            rv, _ = cv2.Rodrigues(R)
            # use quaternion via scipy if available
            try:
                from scipy.spatial.transform import Rotation
                q = Rotation.from_matrix(R).as_quat()
            except Exception:
                q = np.array([0, 0, 0, 1], float)
            f.write("%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n" % (t, tw[0], tw[1], tw[2], q[0], q[1], q[2], q[3]))
    print("wrote", OUT)


if __name__ == "__main__":
    main()
