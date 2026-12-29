"""Generate VINS-Fusion mono+IMU EuRoC configs for the three MH_01 experiments.
Base:   EuRoC-provided extrinsic + td=0 fixed (VINS config default)
Online: online extrinsic (R,t) + td estimation enabled, initial guess = EuRoC calibration, td=0
Pert:   same online calibration but initial guess is perturbed (8 deg rotation, 5 cm translation, td=15 ms)
"""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
CFG = ROOT / "configs"
base_txt = (CFG / "euroc_mono_imu_mh01_base.yaml").read_text(encoding="utf-8")

def patch(txt, run, extrinsic, td):
    txt = re.sub(r'output_path: "[^"]*"', f'output_path: "/root/vio_calib_runs/{run}/output/"', txt)
    txt = re.sub(r'show_track: \d+', 'show_track: 0', txt)
    txt = re.sub(r'estimate_extrinsic: \d+', f'estimate_extrinsic: {extrinsic}', txt)
    txt = re.sub(r'estimate_td: \d+', f'estimate_td: {td}', txt)
    txt = re.sub(r'save_image: \d+', 'save_image: 0', txt)
    return txt

# base
(CFG / "euroc_mono_imu_mh01_base.yaml").write_text(patch(base_txt, "mh01_base", 0, 0), encoding="utf-8")

# online, accurate initial guess, td initial 0.0
(CFG / "euroc_mono_imu_mh01_online.yaml").write_text(
    patch(base_txt, "mh01_online", 1, 1), encoding="utf-8")

# perturbed: rotation +8 deg about body y, +8 deg about body z; translation +5 cm each axis; td=0.015
import numpy as np
T = np.array([
    [0.0148655429818, -0.999880929698, 0.00414029679422, -0.0216401454975],
    [0.999557249008, 0.0149672133247, 0.025715529948, -0.064676986768],
    [-0.0257744366974, 0.00375618835797, 0.999660727178, 0.00981073058949],
    [0, 0, 0, 1.0]])
def Ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
Rpert = Ry(np.deg2rad(8.0)) @ Rz(np.deg2rad(8.0)) @ T[:3, :3]
Tp = np.eye(4)
Tp[:3, :3] = Rpert
Tp[:3, 3] = T[:3, 3] + np.array([0.05, 0.05, 0.05])
# rotation angle between guess and EuRoC truth
ang = np.rad2deg(np.arccos(np.clip((np.trace(Tp[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1)))
print(f"perturbed initial guess: rotation error {ang:.3f} deg, translation error {np.linalg.norm(Tp[:3,3]-T[:3,3])*100:.2f} cm, td init 15 ms")
data = ", ".join(f"{v:.12g}" for v in Tp.reshape(-1))
body = "   data: [" + data + "]"
ptxt = re.sub(r'body_T_cam0: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: d\n   data: \[[^\]]*\]',
              'body_T_cam0: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: d\n' + body,
              patch(base_txt, "mh01_perturbed", 1, 1), flags=re.S)
ptxt = re.sub(r'(?m)^td: [0-9.]+', 'td: 0.015', ptxt)
(CFG / "euroc_mono_imu_mh01_perturbed.yaml").write_text(ptxt, encoding="utf-8")
print("written configs to", CFG)
