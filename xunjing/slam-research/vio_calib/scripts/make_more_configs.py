"""Generate td-only / extrinsic-only VINS configs from the base config."""
from pathlib import Path
import re

cfg = Path(__file__).resolve().parents[1] / "configs"
base = (cfg / "euroc_mono_imu_mh01_base.yaml").read_text(encoding="utf-8")


def mk(name, run, ex, td):
    t = re.sub(r'output_path: "[^"]*"', f'output_path: "/root/vio_calib_runs/{run}/output/"', base)
    t = re.sub(r'estimate_extrinsic: \d+', f'estimate_extrinsic: {ex}', t)
    t = re.sub(r'estimate_td: \d+', f'estimate_td: {td}', t)
    t = re.sub(r'(?m)^td: [0-9.]+', 'td: 0.0', t)
    (cfg / name).write_text(t, encoding="utf-8")
    print(name, run, "estimate_extrinsic", ex, "estimate_td", td)


mk("euroc_mono_imu_mh01_tdonly.yaml", "mh01_tdonly", 0, 1)
mk("euroc_mono_imu_mh01_extonly.yaml", "mh01_extonly", 1, 0)
