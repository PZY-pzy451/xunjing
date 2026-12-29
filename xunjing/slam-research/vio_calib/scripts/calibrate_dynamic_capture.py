#!/usr/bin/env python3
"""Consume an Android v10 dynamic camera-IMU capture package (ZIP or directory):
  frames/*.jpg + frames.csv + imu.csv + meta.json   (see docs/DYNAMIC_CAPTURE_FORMAT.md)

Pipeline:
  1) parse package; QC frames/IMU/timebase/excitation/static/overlap;
  2) camera trajectory: ORB-SLAM3 monocular (host WSL, staged into EuRoC layout with meta intrinsics)
     or --camera-tum precomputed T_wc; (pure vision, no IMU)
  3) hand-eye R_cam_imu + time offset td + gyro bias from camera relative rotations vs gyro integration
     (reuses calibrate_cam_imu.py core: GyroIntegrator/make_pairs/fit_for_td);
  4) optional t_cam_imu exploratory lever-arm alignment if --body-tum (metric body T_wb, e.g. VIO or GT);
  5) optional comparison against EuRoC reference T_BS (--reference-tbs; simulated fixtures only);
  6) writes result.json, qc.json, td_curve.csv, report.md, camera TUM copy.

IMPORTANT: Android capture alone (monocular, arbitrary scale) does NOT give a metric t_cam_imu.
"t" is exploratory and needs a metric body trajectory. Real phone capture has no GT: only estimates
+ residual/split-half stability, no error claims. Simulated fixture: GT comparison is clearly labelled.
"""
import argparse, csv, json, math, re, shlex, shutil, subprocess, sys, zipfile
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
WS = ROOT.parent
sys.path.insert(0, str(HERE))
import calibrate_cam_imu as cci  # noqa: E402
import calib_translation_align as cta  # noqa: E402

ORB_TEMPLATE = WS / "euroc_eval" / "results" / "orbslam3_mono" / "EuRoC_mono_upstream.yaml"
ORB_BIN = "/root/slam_ws/src/ORB_SLAM3/Examples/Monocular/mono_euroc"
ORB_VOC = "/root/slam_ws/src/ORB_SLAM3/Vocabulary/ORBvoc.txt"
DEFAULT_DISTRO = "Codex-Calib-Noetic-20261109"


# ------------------------------------------------------------------ package IO
def win_to_wsl(p):
    p = Path(p).resolve()
    s = str(p)
    m = re.match(r"^([A-Za-z]):[\\/](.*)$", s)
    if not m:
        return s.replace("\\", "/")
    return "/mnt/" + m.group(1).lower() + "/" + m.group(2).replace("\\", "/")


def extract_package(path, work):
    path = Path(path)
    if path.is_dir():
        root = path
    elif path.is_file() and path.suffix.lower() == ".zip":
        ex = work / "_pkg_extract"
        if ex.exists():
            shutil.rmtree(ex)
        ex.mkdir(parents=True)
        with zipfile.ZipFile(path) as z:
            z.extractall(ex)
        cands = []
        for d in [ex] + [p for p in ex.rglob("*") if p.is_dir()]:
            if (d / "meta.json").exists() or (d / "frames.csv").exists():
                cands.append(d)
        cands.sort(key=lambda d: len(d.parts))
        root = cands[0] if cands else ex
    else:
        raise FileNotFoundError(f"package not found or not zip/dir: {path}")
    return root


def first_existing(root, names):
    for n in names:
        for pat in (root / n, root / "frames" / n):
            if pat.exists() and pat.is_file():
                return pat
        hits = list(root.glob(n))
        if hits:
            return hits[0]
    return None


def parse_frames(root):
    fp = first_existing(root, ["frames.csv", "frames_*.csv"])
    if fp is None:
        raise FileNotFoundError("frames.csv not found in package (required; see docs/DYNAMIC_CAPTURE_FORMAT.md)")
    rows = list(csv.DictReader(open(fp, encoding="utf-8-sig", newline="")))
    if not rows:
        raise ValueError("frames.csv is empty")
    cols = list(rows[0].keys())

    def pick(*names):
        for n in names:
            for c in cols:
                if c.lower() == n.lower():
                    return c
        return None

    c_idx = pick("frame_index", "index", "seq", "frame_seq", "frame_id")
    c_file = pick("filename", "file", "file_name", "path", "image_file")
    c_ts = pick("sensor_timestamp_ns", "image_timestamp_ns", "timestamp_ns", "frame_timestamp_ns", "ts_ns", "timestamp")
    ts_cols = []
    for cc in (c_ts, pick("sensor_timestamp_ns"), pick("image_timestamp_ns"),
               pick("timestamp_ns", "frame_timestamp_ns", "ts_ns", "timestamp")):
        if cc and cc not in ts_cols:
            ts_cols.append(cc)
    c_img = pick("image_timestamp_ns")
    c_cap = pick("capture_elapsed_ns", "capture_elapsed_realtime_ns", "callback_elapsed_ns", "elapsed_ns", "system_time_ns")
    c_exp = pick("exposure_ns", "exposure_time_ns")
    c_iso = pick("iso", "sensitivity")
    if c_file is None or c_ts is None:
        raise ValueError(f"frames.csv must have filename & timestamp columns; got {cols}")
    out = []
    missing = []
    for r in rows:
        fn = (r.get(c_file) or "").strip()
        if not fn:
            continue
        if Path(fn).is_absolute():
            fpath = Path(fn)
        else:
            cand = [root / fn, root / "frames" / Path(fn).name]
            fpath = next((c for c in cand if c.exists()), cand[0])
        if not fpath.exists():
            missing.append(fn)
            continue
        ts = None
        for cc in ts_cols:  # per-row fallback: sensor_timestamp_ns -> image_timestamp_ns -> generic timestamp
            val = (r.get(cc) or "").strip()
            if val:
                try:
                    ts = int(float(val))
                    break
                except Exception:
                    pass
        if ts is None:
            continue
        d = {"index": int(float(r[c_idx])) if c_idx and r.get(c_idx) not in (None, "") else len(out) + 1,
             "filename": fn, "path": fpath, "ts_ns": ts}
        if c_img and r.get(c_img) not in (None, ""):
            try:
                d["image_ts_ns"] = int(float(r[c_img]))
            except Exception:
                pass
        if c_cap and r.get(c_cap) not in (None, ""):
            try:
                d["capture_ns"] = int(float(r[c_cap]))
            except Exception:
                pass
        if c_exp and r.get(c_exp) not in (None, ""):
            try:
                d["exposure_ns"] = float(r[c_exp])
            except Exception:
                pass
        if c_iso and r.get(c_iso) not in (None, ""):
            try:
                d["iso"] = float(r[c_iso])
            except Exception:
                pass
        out.append(d)
    if not out:
        raise ValueError("no readable frames matched frames.csv")
    out.sort(key=lambda d: d["ts_ns"])
    return out, {"file": str(fp), "n_rows": len(rows), "missing_files": missing, "columns": cols,
                 "filename_col": c_file, "ts_col": c_ts}


def parse_imu(root, csv_override=None):
    p = Path(csv_override) if csv_override else first_existing(root, ["imu.csv", "imu_*.csv"])
    if p is None:
        raise FileNotFoundError("imu.csv not found in package (required)")
    rows = list(csv.reader(open(p, encoding="utf-8-sig", newline="")))
    if not rows:
        raise ValueError("imu.csv empty")
    header = [h.strip() for h in rows[0]]
    hl = [h.lower() for h in header]

    def idx(*names):
        for n in names:
            if n in hl:
                return hl.index(n)
        return None

    i_ts = idx("timestamp_ns", "ts_ns", "t_ns", "timestamp", "time_ns")
    i_sensor = idx("sensor", "type", "source")
    if i_sensor is not None:
        # long format
        ix, iy, iz = idx("x"), idx("y"), idx("z")
        if None in (i_ts, ix, iy, iz):
            raise ValueError(f"imu.csv long format needs timestamp_ns,sensor,x,y,z; header={header}")
        acc, gyr = [], []
        for r in rows[1:]:
            if len(r) <= max(i_ts, i_sensor, ix, iy, iz):
                continue
            kind = r[i_sensor].strip().lower()
            try:
                ts = int(float(r[i_ts])); xyz = [float(r[ix]), float(r[iy]), float(r[iz])]
            except Exception:
                continue
            if kind in ("accel", "accelerometer", "a", "acc"):
                acc.append([ts] + xyz)
            elif kind in ("gyro", "gyroscope", "g", "gyr"):
                gyr.append([ts] + xyz)
        fmt = "long"
    else:
        # wide format: timestamp_ns,ax,ay,az,gx,gy,gz[,accuracy]
        ia = [idx("ax", "acc_x"), idx("ay", "acc_y"), idx("az", "acc_z")]
        ig = [idx("gx", "gyr_x", "gyro_x"), idx("gy", "gyr_y", "gyro_y"), idx("gz", "gyr_z", "gyro_z")]
        if None in (i_ts,) or None in ia or None in ig:
            raise ValueError(f"imu.csv unrecognised header (expected long timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy or wide "
                             f"timestamp_ns,ax,ay,az,gx,gy,gz); header={header}")
        acc, gyr = [], []
        for r in rows[1:]:
            try:
                ts = int(float(r[i_ts]))
                acc.append([ts] + [float(r[j]) for j in ia])
                gyr.append([ts] + [float(r[j]) for j in ig])
            except Exception:
                continue
        fmt = "wide"
    if len(acc) < 10 or len(gyr) < 10:
        raise ValueError(f"too few IMU samples (accel={len(acc)}, gyro={len(gyr)}); format={fmt}")
    acc = np.array(acc, dtype=np.float64); gyr = np.array(gyr, dtype=np.float64)
    for a in (acc, gyr):
        a[:] = a[np.argsort(a[:, 0], kind="stable")]
    # drop duplicate timestamps
    acc = acc[np.r_[np.diff(acc[:, 0]) > 0, True]]
    gyr = gyr[np.r_[np.diff(gyr[:, 0]) > 0, True]]
    return {"path": str(p), "format": fmt, "t_acc_ns": acc[:, 0], "acc": acc[:, 1:4],
            "t_gyr_ns": gyr[:, 0], "gyr": gyr[:, 1:4], "header": header, "n_acc": int(len(acc)), "n_gyr": int(len(gyr))}


# ------------------------------------------------------------------ QC
def qc_package(frames, imu, meta, cam_ref=None):
    ts = np.array([f["ts_ns"] for f in frames], dtype=np.float64) * 1e-9
    dts = np.diff(ts)
    dur = float(ts[-1] - ts[0])
    fps = float((len(ts) - 1) / dur) if dur > 0 else 0.0
    tg = imu["t_gyr_ns"].astype(np.float64) * 1e-9
    ta = imu["t_acc_ns"].astype(np.float64) * 1e-9
    gdt = np.diff(tg); adt = np.diff(ta)
    gdur = float(tg[-1] - tg[0]); adur = float(ta[-1] - ta[0])
    gr_hz = float((len(tg) - 1) / gdur) if gdur > 0 else 0.0
    ar_hz = float((len(ta) - 1) / adur) if adur > 0 else 0.0
    gyro = imu["gyr"]; acc = imu["acc"]
    gn = np.linalg.norm(gyro, axis=1); an = np.linalg.norm(acc, axis=1)
    # motion / excitation
    gstd = gyro.std(axis=0); gmean = gyro.mean(axis=0)
    astd = acc.std(axis=0)
    # static window ~1 s (min variance window on gyro norm & accel deviation)
    dt_med = float(np.median(gdt)) if len(gdt) else 0.02
    nwin = max(5, int(round(1.0 / dt_med)))
    best = None
    for i in range(0, max(1, len(tg) - nwin), max(1, nwin // 4)):
        g = gyro[i:i + nwin]; a = acc[i:i + nwin]
        score = float(np.var(np.linalg.norm(g, axis=1)) + np.sum(np.var(g, axis=0)))
        if best is None or score < best[0]:
            best = (score, i, float(np.median(np.linalg.norm(a, axis=1))), float(np.linalg.norm(g, axis=1).std()),
                    g.mean(axis=0).copy())
    static_ok = False; static_info = {}
    if best:
        _, i0, amag, gmagstd, gbias = best
        static_ok = bool(gmagstd < 0.08 and abs(amag - 9.81) < 1.0)
        static_info = {"window_start_s_rel": float(tg[i0] - ts[0]), "accel_norm_median": amag,
                       "gyro_norm_std_rad_s": gmagstd, "gyro_mean_rad_s": [float(x) for x in gbias],
                       "accepted": static_ok}
    # overlap & margins
    overlap = max(0.0, min(ts[-1], tg[-1]) - max(ts[0], tg[0]))
    margin_before = float(ts[0] - tg[0]); margin_after = float(tg[-1] - ts[-1])
    # timestamp / timebase checks
    ts_src = None; ts_src_name = None
    cam_meta = (meta or {}).get("camera") or {}
    ts_src = cam_meta.get("timestamp_source")
    ts_src_name = cam_meta.get("timestamp_source_name")
    if isinstance(ts_src, str):
        try:
            ts_src = int(ts_src)
        except Exception:
            pass
    src_ok = (ts_src == 1) or (isinstance(ts_src_name, str) and ts_src_name.upper() == "REALTIME")
    # capture_elapsed - sensor_ts (same-clock sanity)
    deltas = [(f["capture_ns"] - f["ts_ns"]) * 1e-6 for f in frames if "capture_ns" in f]
    delta_stats = None; clock_ok = None
    if deltas:
        d = np.array(deltas)
        delta_stats = {"median_ms": float(np.median(d)), "p95_ms": float(np.percentile(np.abs(d), 95)),
                       "abs_max_ms": float(np.max(np.abs(d))), "n": int(len(d))}
        clock_ok = bool(abs(delta_stats["median_ms"]) < 500 and delta_stats["p95_ms"] < 500)
    # frame files
    n_frames = len(frames)
    dropped_est = None
    if cam_meta.get("target_fps"):
        try:
            dropped_est = max(0, int(round(dur * float(cam_meta["target_fps"]))) - n_frames)
        except Exception:
            pass
    # ---- checks & verdicts ----
    checks = []

    def add(name, value, ok, warn_only=False, msg=""):
        level = "pass" if ok else ("warn" if warn_only else "fail")
        checks.append({"check": name, "value": value, "level": level, "msg": msg})

    add("frames.count", n_frames, n_frames >= 300, warn_only=(n_frames >= 80), msg=">=300 理想; <80 基本不可用")
    add("frames.fps", round(fps, 2), fps >= 15.0, warn_only=(fps >= 8.0), msg=">=15 fps 理想; 8-15 警告; <8 不可用")
    add("frames.gap_p95_ms", round(float(np.percentile(dts, 95) * 1000), 1) if len(dts) else None,
        float(np.percentile(dts, 95) * 1000) <= 150 if len(dts) else False, warn_only=True, msg="<=150ms 理想; 抖动/丢帧影响轨迹")
    add("frames.duration_s", round(dur, 2), dur >= 20.0, warn_only=(dur >= 10.0), msg=">=20s; 推荐 60-90s")
    add("imu.gyro_rate_hz", round(gr_hz, 1), gr_hz >= 99.0, warn_only=(gr_hz >= 40.0), msg=">=100Hz 良好(容差 99); 40-99Hz 警告(td 精度下降); <40 不可用")
    add("imu.accel_rate_hz", round(ar_hz, 1), ar_hz >= 99.0, warn_only=(ar_hz >= 40.0), msg="同 gyro")
    add("imu.gyro_gap_max_ms", round(float(gdt.max() * 1000), 1) if len(gdt) else None,
        (len(gdt) > 0 and float(gdt.max()) <= 0.12), warn_only=(len(gdt) > 0 and float(gdt.max()) <= 0.25), msg="<=120ms 理想")
    add("imu.coverage_margin_before_s", round(margin_before, 2), margin_before >= 0.3, warn_only=(margin_before >= 0.0), msg="IMU 应比相机早开始 >=0.3s")
    add("imu.coverage_margin_after_s", round(margin_after, 2), margin_after >= 0.3, warn_only=(margin_after >= 0.0), msg="IMU 应比相机晚结束 >=0.3s")
    if ts_src is not None or ts_src_name is not None:
        add("timebase.camera_timestamp_source", f"{ts_src}/{ts_src_name}", src_ok, warn_only=False,
            msg="需 REALTIME(1) 与 SensorEvent.timestamp 同基")
    if delta_stats is not None:
        add("timebase.capture_minus_sensor_p95_ms", round(delta_stats["p95_ms"], 1), clock_ok,
            warn_only=(delta_stats["p95_ms"] < 1500), msg="|capture_elapsed - sensor_ts| p95 <500ms 说明同一时钟；>1.5s 很可能不同基")
    add("excitation.gyro_p95_rad_s", round(float(np.percentile(gn, 95)), 3), float(np.percentile(gn, 95)) >= 0.5,
        warn_only=(float(np.percentile(gn, 95)) >= 0.2), msg=">=0.5 rad/s 充分; 0.2-0.5 弱; <0.2 R/td 不可观")
    n_axis = int(np.sum(gstd > 0.05))
    add("excitation.gyro_axes_std_gt_0.05", n_axis, n_axis >= 2, warn_only=(n_axis >= 1), msg=">=2 轴有旋转激励")
    add("excitation.accel_std_norm", round(float(astd.sum()), 3), float(astd.sum()) >= 0.8, warn_only=(float(astd.sum()) >= 0.25),
        msg="线加速度激励; t 还需米制平移/6轴运动")
    add("static.window_ge_1s", static_info.get("window_start_s_rel"), static_ok, warn_only=True, msg=">=1s 低运动窗有助零偏初始化")
    overall = "pass" if all(c["level"] == "pass" for c in checks) else ("warn" if all(c["level"] != "fail" for c in checks) else "fail")
    fails = [c["check"] for c in checks if c["level"] == "fail"]
    warns = [c["check"] for c in checks if c["level"] == "warn"]
    out = {
        "n_frames": n_frames, "frames_duration_s": dur, "fps_effective": fps,
        "frame_gap_ms": {"median": float(np.median(dts) * 1000), "p95": float(np.percentile(dts, 95) * 1000),
                         "max": float(dts.max() * 1000)},
        "dropped_frames_est": dropped_est,
        "imu": {"n_accel": imu["n_acc"], "n_gyro": imu["n_gyr"], "gyro_rate_hz": gr_hz, "accel_rate_hz": ar_hz,
                "gyro_duration_s": gdur, "gyro_gap_ms": {"median": float(np.median(gdt) * 1000), "p95": float(np.percentile(gdt, 95) * 1000),
                                                          "max": float(gdt.max() * 1000)},
                "gyro_norm_rad_s": {"mean": float(gn.mean()), "p50": float(np.median(gn)), "p95": float(np.percentile(gn, 95)),
                                    "max": float(gn.max())},
                "gyro_gt_0.05_frac": float((gn > 0.05).mean()), "gyro_gt_0.2_frac": float((gn > 0.2).mean()),
                "gyro_axis_std": [float(x) for x in gstd], "gyro_axis_mean": [float(x) for x in gmean],
                "accel_norm_mean": float(an.mean()), "accel_axis_std": [float(x) for x in astd]},
        "overlap_s": overlap, "margin_before_s": margin_before, "margin_after_s": margin_after,
        "timebase": {"camera_timestamp_source": ts_src, "camera_timestamp_source_name": ts_src_name,
                     "capture_minus_sensor_ms": delta_stats, "same_clock_plausible": clock_ok},
        "static_window": static_info, "checks": checks,
        "overall": overall, "fails": fails, "warns": warns,
        "ready_for_R_td": overall != "fail",
    }
    return out


# ------------------------------------------------------------------ camera trajectory (ORB mono staging)
def stage_euroc(root, frames, meta, work, fx, fy, cx, cy, dist, fps=20.0):
    """Stage frames into EuRoC layout for ORB-SLAM3 mono_euroc: mav0/cam0/data/<ts_ns>.png + timestamps.txt + config."""
    staged = work / "staged"
    datadir = staged / "mav0" / "cam0" / "data"
    if datadir.exists():
        shutil.rmtree(datadir)
    datadir.mkdir(parents=True)
    ts_lines = []
    dcsv = ["#timestamp [ns],filename"]
    for f in frames:
        ts = f["ts_ns"]
        name = f"{ts}.png"
        shutil.copyfile(f["path"], datadir / name)  # jpeg bytes with .png name: OpenCV imread detects by content
        ts_lines.append(str(ts))
        dcsv.append(f"{ts},{name}")
    with open(staged / "mav0" / "cam0" / "data.csv", "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(dcsv) + "\n")
    tsfile = staged / "timestamps.txt"
    # MUST be LF-only: ORB mono_euroc getline() would keep a trailing '\r' in the timestamp -> "<ts>\r.png" load failure
    with open(tsfile, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(ts_lines) + "\n")
    # ORB config
    tpl = ORB_TEMPLATE.read_text(encoding="utf-8")
    d = list(dist) + [0.0] * 5
    reps = {
        r"(?m)^Camera1\.fx:\s*.*$": f"Camera1.fx: {fx:.6f}",
        r"(?m)^Camera1\.fy:\s*.*$": f"Camera1.fy: {fy:.6f}",
        r"(?m)^Camera1\.cx:\s*.*$": f"Camera1.cx: {cx:.6f}",
        r"(?m)^Camera1\.cy:\s*.*$": f"Camera1.cy: {cy:.6f}",
        r"(?m)^Camera1\.k1:\s*.*$": f"Camera1.k1: {float(d[0]):.10f}",
        r"(?m)^Camera1\.k2:\s*.*$": f"Camera1.k2: {float(d[1]):.10f}",
        r"(?m)^Camera1\.p1:\s*.*$": f"Camera1.p1: {float(d[2]):.10f}",
        r"(?m)^Camera1\.p2:\s*.*$": f"Camera1.p2: {float(d[3]):.10f}",
        r"(?m)^Camera\.width:\s*.*$": f"Camera.width: {meta['camera']['width']}",
        r"(?m)^Camera\.height:\s*.*$": f"Camera.height: {meta['camera']['height']}",
        r"(?m)^Camera\.newWidth:\s*.*$": f"Camera.newWidth: {meta['camera']['width']}",
        r"(?m)^Camera\.newHeight:\s*.*$": f"Camera.newHeight: {meta['camera']['height']}",
        r"(?m)^Camera\.fps:\s*.*$": f"Camera.fps: {int(round(fps))}",
    }
    for pat, rep in reps.items():
        tpl = re.sub(pat, rep, tpl)
    cfg = work / "ORB_mono_dynamic.yaml"
    cfg.write_text(tpl, encoding="utf-8")
    return staged, tsfile, cfg


def run_orb_mono(root, frames, meta, work, out_dir, distro, timeout_s=900, fx=None, fy=None, cx=None, cy=None, dist=None):
    cam = meta["camera"]; intr = cam.get("intrinsics") or {}
    fx = fx if fx is not None else intr.get("fx"); fy = fy if fy is not None else intr.get("fy")
    cx = cx if cx is not None else intr.get("cx"); cy = cy if cy is not None else intr.get("cy")
    if None in (fx, fy, cx, cy):
        raise ValueError("camera.intrinsics fx/fy/cx/cy missing in meta.json; pass --fx/--fy/--cx/--cy or fill meta")
    if dist is None:
        dist = intr.get("distortion_coeffs") or [0, 0, 0, 0, 0]
    orb_work = work / "orb_run"
    if orb_work.exists():
        shutil.rmtree(orb_work)
    orb_work.mkdir(parents=True)
    staged, tsfile, cfg = stage_euroc(root, frames, meta, work, fx, fy, cx, cy, dist,
                                      fps=float(cam.get("actual_fps") or cam.get("target_fps") or 20.0))
    # Pass the command as a UTF-8 bash script via stdin (argv with CJK paths gets mangled through wsl.exe on Windows Python).
    # mono_euroc takes sequence folder that contains mav0/cam0/data -> pass staged (contains mav0).
    script = ("#!/usr/bin/env bash\nset +u\n"
              f"cd {shlex.quote(win_to_wsl(orb_work))} || exit 11\n"
              "rm -f f_dyn.txt kf_dyn.txt\n"
              f"timeout {int(timeout_s)} {ORB_BIN} {ORB_VOC} {shlex.quote(win_to_wsl(cfg))} "
              f"{shlex.quote(win_to_wsl(staged))} {shlex.quote(win_to_wsl(tsfile))} dyn > orb_stdout.log 2>&1\n"
              "echo ORB_EXIT:$?\n"
              "wc -l f_dyn.txt 2>/dev/null\n")
    (orb_work / "run_orb_wsl.sh").write_text(script, encoding="utf-8")
    try:
        pr = subprocess.run(["wsl", "-d", distro, "--", "bash", "-s"], input=script.encode("utf-8"),
                            capture_output=True, timeout=timeout_s + 90)
        _raw = (pr.stdout or b"").decode("utf-8", "replace") + "\n" + (pr.stderr or b"").decode("utf-8", "replace")
        run_out = "\n".join(l for l in _raw.splitlines() if "\x00" not in l and "localhost" not in l and "WSL" not in l)
    except Exception as e:
        run_out = f"WSL/ORB invocation failed: {e}"
    log_src = orb_work / "orb_stdout.log"
    if log_src.exists():
        shutil.copyfile(log_src, out_dir / "orb_stdout.log")
    tum_src = orb_work / "f_dyn.txt"
    if tum_src.exists() and tum_src.stat().st_size > 0:
        shutil.copyfile(tum_src, out_dir / "camera_trajectory_tum.txt")
        return {"ok": True, "tum": out_dir / "camera_trajectory_tum.txt", "run_out": run_out.strip(),
                "staged": str(staged), "config": str(cfg), "intrinsics_used": {"fx": fx, "fy": fy, "cx": cx, "cy": cy, "dist": dist}}
    return {"ok": False, "tum": None, "run_out": run_out.strip(), "staged": str(staged), "config": str(cfg),
            "intrinsics_used": {"fx": fx, "fy": fy, "cx": cx, "cy": cy, "dist": dist}}


# ------------------------------------------------------------------ hand-eye core
def handeye(t_cam_rel, R_cam, t_imu_rel, gyro, lag=0.2, td_max_ms=30.0, td_step_ms=1.0, label=""):
    ks, js, A, ang = cci.make_pairs(t_cam_rel, R_cam, lag)
    if len(ks) < 30:
        raise ValueError(f"too few camera rotation pairs ({len(ks)}) for lag={lag}s; check camera trajectory/fps")
    t1, t2 = t_cam_rel[ks], t_cam_rel[js]
    logA = Rot.from_matrix(A).as_rotvec()
    gi = cci.GyroIntegrator(t_imu_rel, gyro)
    sc, i0, mag, bg0 = cci.static_bias(t_imu_rel, gyro)
    dt = t2 - t1
    grid = np.arange(-td_max_ms, td_max_ms + 1e-9, td_step_ms) * 1e-3
    grid_out = []
    best = None
    for td in grid:
        r = cci.fit_for_td(td, A, logA, t1, t2, gi, bg0, f_scale=0.02, max_nfev=60)
        grid_out.append({"td_ms": float(td * 1000), "cost": r["cost"], "median_resid_deg": r["median_resid_deg"]})
        if best is None or r["cost"] < best["cost"]:
            best = r

    def theta_joint(x, td):
        return gi.integral(t1 + td, t2 + td) - x[3:6][None, :] * dt[:, None]

    def resid_joint(x):
        td = x[6]
        Rci = Rot.from_rotvec(x[:3]).as_matrix()
        B = Rot.from_rotvec(theta_joint(x, td)).as_matrix()
        Pred = np.einsum("ij,njk,lk->nil", Rci, B, Rci)
        Rerr = np.einsum("nij,njk->nik", np.swapaxes(Pred, -1, -2), A)
        return Rot.from_matrix(Rerr).as_rotvec().reshape(-1)

    x0 = np.r_[best["x"], best["td"]]
    lo = np.r_[np.full(3, -np.pi), np.full(3, -0.2), -td_max_ms * 1e-3]
    hi = np.r_[np.full(3, np.pi), np.full(3, 0.2), td_max_ms * 1e-3]
    sol = least_squares(resid_joint, x0, bounds=(lo, hi), loss="soft_l1", f_scale=0.02, max_nfev=200,
                        xtol=1e-12, ftol=1e-12, gtol=1e-12)
    r = resid_joint(sol.x).reshape(-1, 3)
    rn = np.linalg.norm(r, axis=1)
    c2 = 0.02 ** 2
    rho = 2 * c2 * (np.sqrt(1 + rn ** 2 / c2) - 1)
    R_ci = Rot.from_rotvec(sol.x[:3]).as_matrix(); bg = sol.x[3:6]; td = float(sol.x[6])
    # td from angular-speed magnitude only (R independent)
    speed_cam = np.linalg.norm(logA, axis=1) / dt
    speed_grid = []
    for tdg in grid:
        th = gi.integral(t1 + tdg, t2 + tdg) - bg[None, :] * dt[:, None]
        sp = np.linalg.norm(th, axis=1) / dt
        err = np.abs(sp - speed_cam)
        speed_grid.append(float(np.median(err)))
    td_norm = float(grid[int(np.argmin(speed_grid))] * 1000)
    # td heuristic CI from grid cost
    costs = np.array([g["cost"] for g in grid_out]); imin = int(np.argmin(costs))
    thr = costs[imin] * 1.05 + 1e-9
    ok = np.where(costs <= thr)[0]
    ci = [float(grid[ok[0]] * 1000), float(grid[ok[-1]] * 1000)] if len(ok) else None
    # split-half stability (fit R,bg at td_full on first/second half of pairs)
    mid = len(ks) // 2
    halves = []
    for sl in (slice(0, mid), slice(mid, len(ks))):
        rh = cci.fit_for_td(td, A[sl], logA[sl], t1[sl], t2[sl], gi, bg0, f_scale=0.02, max_nfev=80)
        halves.append(rh)
    Rh0, Rh1 = halves[0]["R"], halves[1]["R"]
    Rdiff = float(np.degrees(np.linalg.norm(Rot.from_matrix(Rh0.T @ Rh1).as_rotvec())))
    td_span = ci[1] - ci[0] if ci else None
    return {
        "label": label, "lag_s": lag, "n_pairs": int(len(ks)), "n_cam_poses_used": int(len(np.unique(np.r_[ks, js]))),
        "pair_time_range_s": [float(t1.min()), float(t2.max())],
        "R_cam_imu_est": R_ci.tolist(), "R_cam_imu_euler_xyz_deg": [float(x) for x in Rot.from_matrix(R_ci).as_euler("xyz", degrees=True)],
        "td_est_ms": float(td * 1000), "td_norm_est_ms": td_norm, "td_grid_heuristic_ci_ms": ci,
        "gyro_bias_est_rad_s": [float(x) for x in bg],
        "static_bias_init_rad_s": [float(x) for x in bg0], "static_window_start_s_rel": float(t_imu_rel[i0]),
        "residuals_deg": {"median": float(np.median(np.rad2deg(rn))), "mean": float(np.mean(np.rad2deg(rn))),
                          "p90": float(np.percentile(np.rad2deg(rn), 90)), "max": float(np.max(np.rad2deg(rn))),
                          "frac_lt_2deg": float(np.mean(np.rad2deg(rn) < 2.0))},
        "split_half": {"R_diff_deg": Rdiff, "half_medians_deg": [float(halves[0]["median_resid_deg"]), float(halves[1]["median_resid_deg"])],
                       "td_grid_span_ms": td_span},
        "joint_opt_success": bool(sol.success), "joint_nfev": int(sol.nfev),
        "td_grid": grid_out, "td_curve_path": None,
        "td_convention": "t_imu = t_cam_stamp + td (VINS-Fusion convention)",
    }


def compare_ref_tbs(R_ci, td_ms, tbs_yaml, td_ref_ms=0.0):
    txt = Path(tbs_yaml).read_text(encoding="utf-8", errors="replace")
    T = cci.parse_yaml_matrix(txt, "T_BS")
    R_gt = T[:3, :3].T
    t_gt = -R_gt @ T[:3, 3]
    err_vec = np.rad2deg(Rot.from_matrix(R_ci.T @ R_gt).as_rotvec())
    return {"reference": str(tbs_yaml), "T_BS_body_cam": T.tolist(), "R_cam_imu_gt": R_gt.tolist(),
            "R_cam_imu_gt_euler_xyz_deg": [float(x) for x in Rot.from_matrix(R_gt).as_euler("xyz", degrees=True)],
            "t_cam_imu_gt_m": t_gt.tolist(),
            "R_err_deg": float(np.linalg.norm(err_vec)), "R_err_axis_deg": [float(x) for x in err_vec],
            "td_ref_ms": float(td_ref_ms), "td_err_ms": float(td_ms - td_ref_ms)}


# ------------------------------------------------------------------ report
def write_report(out_dir, pkg_name, meta, frames_info, imu, qc, cam_info, he, ref, trans, args, status):
    real = bool(meta.get("is_real_mobile_capture"))
    origin = meta.get("data_origin", "unknown")
    is_emu = (not real) and ("emulator" in str(origin).lower() or bool(meta.get("is_emulator")))
    if real:
        banner = "## ✅ REAL CAPTURE (真机数据)"
    elif is_emu:
        banner = "## ⚠️ EMULATOR CAPTURE（API35 AVD；非真机/虚拟传感器；仅采集/格式/时间戳/解析验证，不能作真实 R/td 标定）"
    else:
        banner = "## ⚠️ SIMULATED / NON-REAL DATA — 仅格式与管线验证，不是手机实测"
    L = []
    L.append("# 动态相机-IMU采集包离线消费报告\n")
    L.append(f"**包：** `{pkg_name}`　**data_origin：** `{origin}`　**is_real_mobile_capture：** `{real}`\n")
    L.append(banner + "\n")
    if not real and is_emu:
        L.append(f"> 本报告来自 **API35 AVD 模拟器采集**（`{origin}`，is_real_mobile_capture=false）。AVD 虚拟 IMU/虚拟场景没有真实一致的 6 轴运动 → 只验证采集/格式/时间戳/解析；**不得当作手机或真实标定结果**。\n")
    elif not real:
        L.append(f"> 本报告由模拟夹具验证生成（`{origin}`）。GT 对照仅对 EuRoC 派生模拟数据有效；不得当作 Mi8SE/真机结果。\n")
    L.append("## 1. 包与元数据\n")
    dev = meta.get("device", {}) or {}; app = meta.get("app", {}) or {}; cam = meta.get("camera", {}) or {}
    L.append(f"- device: `{dev.get('manufacturer')} {dev.get('model')}` / Android `{dev.get('android_release')}` / sdk `{dev.get('sdk_int')}` / is_emulator `{dev.get('is_emulator')}`")
    L.append(f"- app: `{app.get('version')}` (code {app.get('version_code')}), package `{app.get('package')}`")
    L.append(f"- camera: id `{cam.get('camera_id')}`, facing `{cam.get('lens_facing')}`, {cam.get('width')}×{cam.get('height')}, target_fps `{cam.get('target_fps')}`, jpeg_q `{cam.get('jpeg_quality')}`, timestamp_source `{cam.get('timestamp_source')}/{cam.get('timestamp_source_name')}`, rolling `{cam.get('rolling_shutter')}`, sensor_orientation `{cam.get('sensor_orientation_deg')}`, rotation_applied `{cam.get('rotation_applied_deg')}`")
    intr = cam.get("intrinsics") or {}
    L.append(f"- intrinsics: fx={intr.get('fx')} fy={intr.get('fy')} cx={intr.get('cx')} cy={intr.get('cy')} model={intr.get('distortion_model')} D={intr.get('distortion_coeffs')} source={intr.get('source')}")
    im = meta.get("imu", {}) or {}
    am = im.get("accel") or im.get("accelerometer") or {}
    gm = im.get("gyro") or im.get("gyroscope") or {}
    L.append(f"- IMU: accel `{am.get('name')}` / gyro `{gm.get('name')}`; requested `{im.get('requested_delay')}`")
    L.append(f"- frames.csv: `{Path(frames_info['file']).name}`, rows {frames_info['n_rows']}, missing_files {len(frames_info['missing_files'])}, ts_col `{frames_info['ts_col']}`; imu.csv: format `{imu['format']}`, accel {imu['n_acc']}, gyro {imu['n_gyr']}")
    L.append(f"- notes: {meta.get('notes','')}\n")
    L.append("## 2. QC（门槛与判定）\n")
    L.append(f"**总体：`{qc['overall']}`；ready_for_R_td=`{qc['ready_for_R_td']}`；fails={qc['fails']}；warns={qc['warns']}**\n")
    L.append("| check | value | level | 说明 |\n|---|---:|---|---|")
    for c in qc["checks"]:
        L.append(f"| {c['check']} | {c['value']} | {c['level']} | {c['msg']} |")
    L.append("")
    L.append(f"- 帧：{qc['n_frames']}，时长 {qc['frames_duration_s']:.2f} s，有效 fps **{qc['fps_effective']:.2f}**；帧间隔 median/p95/max = {qc['frame_gap_ms']['median']:.1f}/{qc['frame_gap_ms']['p95']:.1f}/{qc['frame_gap_ms']['max']:.1f} ms；估丢帧 {qc['dropped_frames_est']}")
    ii = qc["imu"]
    L.append(f"- IMU：accel {ii['n_accel']} @ {ii['accel_rate_hz']:.1f} Hz；gyro {ii['n_gyro']} @ {ii['gyro_rate_hz']:.1f} Hz；时长 {ii['gyro_duration_s']:.2f} s；gyro 间隔 p95/max = {ii['gyro_gap_ms']['p95']:.1f}/{ii['gyro_gap_ms']['max']:.1f} ms")
    L.append(f"- 激励：|ω| mean/p95/max = {ii['gyro_norm_rad_s']['mean']:.3f}/{ii['gyro_norm_rad_s']['p95']:.3f}/{ii['gyro_norm_rad_s']['max']:.3f} rad/s；>0.05 占 {ii['gyro_gt_0.05_frac']*100:.1f}%，>0.2 占 {ii['gyro_gt_0.2_frac']*100:.1f}%；gyro 各轴 std = {[round(x,3) for x in ii['gyro_axis_std']]}；accel 轴 std = {[round(x,3) for x in ii['accel_axis_std']]}")
    L.append(f"- 覆盖：相机/IMU overlap {qc['overlap_s']:.2f} s；IMU 前余量 {qc['margin_before_s']:.2f} s / 后余量 {qc['margin_after_s']:.2f} s")
    L.append(f"- 时基：camera source={qc['timebase']['camera_timestamp_source']}/{qc['timebase']['camera_timestamp_source_name']}；capture_elapsed−sensor_ts = {qc['timebase']['capture_minus_sensor_ms']}；同钟可信 `{qc['timebase']['same_clock_plausible']}`")
    if qc.get("static_window"):
        L.append(f"- 静止窗：{qc['static_window']}")
    L.append("\n## 3. 相机轨迹（纯视觉，ORB-SLAM3 mono；不使用 IMU）\n")
    if cam_info and cam_info.get("status") and cam_info.get("n_poses"):
        L.append(f"- 来源：`{cam_info['source']}`；轨迹 poses **{cam_info.get('n_poses')}**；与帧时间匹配 **{cam_info.get('n_matched')}/{qc['n_frames']}**（覆盖 {cam_info.get('matched_frac',0)*100:.1f}%）；轨迹时长 {cam_info.get('span_s')} s；最大间隙 {cam_info.get('max_gap_s')} s；QC `{cam_info['status']}`")
        if cam_info.get("orb_returncode") is not None:
            L.append(f"- ORB 运行：`{cam_info.get('orb_run_tail','')}`")
        for n in cam_info.get("notes", []):
            L.append(f"- {n}")
    elif cam_info and cam_info.get("status") == "fail":
        L.append(f"- **相机轨迹失败/未产出**（source `{cam_info.get('source')}`）。ORB 尾：`{cam_info.get('orb_run_tail')}`")
        L.append("- 常见原因：ORB-SLAM3 mono 在低纹理/纯色场景无法初始化（0 KFs），或相机几乎静止无平移视差；请检查 frame_samples 与 orb_stdout.log。无轨迹 → 无法做 R/td。")
    else:
        L.append("- 未运行相机轨迹（无 --camera-tum 且 ORB 未成功）；无法做 R/td。")
    L.append("\n## 4. 相机-IMU 旋转 + 时延（手眼，自估）\n")
    if he:
        L.append(f"- 输入：相机帧轨迹 + IMU gyro（{imu['format']}，{ii['gyro_rate_hz']:.1f} Hz）；lag={he['lag_s']} s；pair 数 **{he['n_pairs']}**；覆盖 {he['pair_time_range_s'][0]:.2f}–{he['pair_time_range_s'][1]:.2f} s")
        L.append(f"- **R_cam_imu 估计**（cam←imu；`T_cam_imu` 旋转）：Euler xyz = **{[round(x,3) for x in he['R_cam_imu_euler_xyz_deg']]}°**；矩阵：\n")
        for row in he["R_cam_imu_est"]:
            L.append(f"  `{[round(x,6) for x in row]}`")
        L.append(f"- **td 估计 = {he['td_est_ms']:.2f} ms**（仅角速度模长交叉检查：{he['td_norm_est_ms']:.2f} ms；网格启发式 CI {he['td_grid_heuristic_ci_ms']} ms）；约定 `t_imu=t_cam+td`")
        L.append(f"- 陀螺零偏估计 = {[round(x,5) for x in he['gyro_bias_est_rad_s']]} rad/s（静止窗初值 {[round(x,5) for x in he['static_bias_init_rad_s']]}）")
        r = he["residuals_deg"]
        L.append(f"- 手眼残差：median **{r['median']:.3f}°** / mean {r['mean']:.3f}° / p90 {r['p90']:.3f}° / max {r['max']:.3f}°；<2° 占比 {r['frac_lt_2deg']*100:.1f}%")
        sh = he["split_half"]
        L.append(f"- 稳定性（按时间分半、固定 td 重拟合 R）：两半 R 差 **{sh['R_diff_deg']:.3f}°**；两半 median 残差 {[round(x,3) for x in sh['half_medians_deg']]}°")
        if ref:
            L.append(f"- **GT 对照（EuRoC T_BS；仅模拟/标定参考）：R_err = {ref['R_err_deg']:.3f}°（轴角 {[round(x,3) for x in ref['R_err_axis_deg']]}°）；td_ref={ref['td_ref_ms']:.1f} ms → td_err = {ref['td_err_ms']:.2f} ms**")
            L.append(f"- GT R_cam_imu Euler xyz = {[round(x,3) for x in ref['R_cam_imu_gt_euler_xyz_deg']]}°；GT t_cam_imu = {[round(x,4) for x in ref['t_cam_imu_gt_m']]} m")
        else:
            L.append("- 无 GT 对照（真实采集/未提供 `--reference-tbs`）：只报告估计 + 残差/分半稳定性，**不可声称误差**。")
        L.append("- 可信度：R 与 td 依赖足够旋转激励与相机/IMU 同钟；t 不在本步。")
        L.append(f"- td 曲线：`td_curve.csv`")
    else:
        L.append("- 未能做 R/td（相机轨迹或 IMU 不足；见 QC/失败信息）。")
        if not qc["ready_for_R_td"]:
            L.append(f"- **QC 未通过（fails={qc['fails']}）→ 不做 R/td 估计（不可观/不可信，不伪造）；本包仅用于采集/格式/解析验证。**")
    L.append("\n## 5. 平移 t_cam_imu（探索性；需米制 body 轨迹）\n")
    if trans:
        L.append(f"- body 轨迹：`{trans.get('body_label')}`；R_ci 用上一步自估；模型 p_wb = s(R_v p_c)+R_wc t_cb+c；smooth robust LS + joint NLS。")
        for kname in ("linear", "joint_refined"):
            k = trans.get(kname) or {}
            if not k:
                continue
            L.append(f"- {kname}: t_cam_imu_est = {[round(x,4) for x in k.get('t_cam_imu_est_m',[])]} m；单目尺度 s={k.get('mono_scale_s')}；位置残差 RMSE={k.get('position_residual_rmse_m')} m")
        if ref and trans.get("gt_compare"):
            L.append(f"- **GT 对照（仅模拟/oracle 数据）：t_err = {trans['gt_compare']['t_err_norm_cm']:.2f} cm**（x/y/z {[round(x*100,2) for x in trans['gt_compare']['t_err_m']]} cm）")
        L.append("- ⚠️ 探索性：x/y 尚可、z 弱可观（见 REPORT §3.3：VINS-body 5.66 cm、z 5.3 cm）；纯采集包单目任意尺度**不可观**；需 --body-tum（VIO/立体/GT）。")
    else:
        L.append("- 未估计：纯单目采集包无米制尺度，t_cam_imu 不客观；需提供 `--body-tum`（米制 body 轨迹，如 VIO/stereo/GT；GT 仅模拟验证）。")
    L.append("\n## 6. 结论与限制\n")
    L.append(f"- 本次状态：`{status}`；QC `{qc['overall']}`。")
    L.append("- **R_cam_imu + td：** 在足够旋转激励 + 同 REALTIME 时基下可用于标定；真实手机无 GT，只能以残差/分半稳定性判断。")
    L.append("- **t_cam_imu：** 仅探索性；需要米制 body 轨迹 + 充分 6 轴平移；不要作为生产外参。")
    L.append("- **Android 采集只是数据准备，不自动完成标定**；不伪造帧/IMU；模拟数据与真机数据必须区分（data_origin / is_real_mobile_capture）。")
    L.append("- 对真实手机：若 IMU <100Hz、相机 <15fps、时基不同源、运动激励不足，QC 会 warn/fail；请按 `docs/DYNAMIC_CAPTURE_FORMAT.md` §7 重采。")
    L.append("- 本管线 v1：相机轨迹用 ORB-SLAM3 mono（纯视觉）；未做 ORB mono-inertial；t 未纳入在线联合优化；未在 Mi8SE 真机动态数据上验证（尚无数据）。")
    L.append("")
    (out_dir / "report.md").write_text("\n".join(L), encoding="utf-8")


# ------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description="Consume Android dynamic camera-IMU capture package (v10 format)")
    ap.add_argument("--package", required=True, help="ZIP or directory (frames/ + frames.csv + imu.csv + meta.json)")
    ap.add_argument("--out", required=True, help="output directory")
    ap.add_argument("--camera-tum", default=None, help="precomputed camera T_wc TUM (skip ORB); timestamps in elapsed seconds")
    ap.add_argument("--imu-csv", default=None, help="override imu.csv (e.g. 200Hz support file)")
    ap.add_argument("--run-orb", action="store_true", help="stage frames into EuRoC layout and run ORB-SLAM3 mono via WSL")
    ap.add_argument("--wsl-distro", default=DEFAULT_DISTRO)
    ap.add_argument("--orb-timeout", type=int, default=900)
    ap.add_argument("--lag", type=float, default=0.2)
    ap.add_argument("--td-max-ms", type=float, default=30.0)
    ap.add_argument("--td-step-ms", type=float, default=1.0)
    ap.add_argument("--reference-tbs", default=None, help="EuRoC-style cam0/sensor.yaml with T_BS; ONLY for simulated GT comparison")
    ap.add_argument("--reference-td-ms", type=float, default=0.0)
    ap.add_argument("--body-tum", default=None, help="metric body T_wb TUM (same elapsed epoch, seconds) for t exploration (VIO/GT)")
    ap.add_argument("--body-label", default="body_traj")
    ap.add_argument("--fx", type=float, default=None); ap.add_argument("--fy", type=float, default=None)
    ap.add_argument("--cx", type=float, default=None); ap.add_argument("--cy", type=float, default=None)
    ap.add_argument("--dist", default=None, help="comma-separated distortion coeffs (override meta)")
    args = ap.parse_args()

    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    work = out / "_work"; work.mkdir(parents=True, exist_ok=True)
    root = extract_package(args.package, work)
    meta = {}
    for cand in (root / "meta.json", root / "session_manifest.json"):
        if cand.exists():
            try:
                m = json.loads(cand.read_text(encoding="utf-8", errors="replace"))
                if cand.name == "meta.json":
                    meta = m
                    break
                elif not meta:
                    meta = m
            except Exception:
                pass
    frames, frames_info = parse_frames(root)
    imu = parse_imu(root, args.imu_csv)
    qc = qc_package(frames, imu, meta)
    (out / "qc.json").write_text(json.dumps(qc, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"[pkg] root={root} frames={len(frames)} meta_origin={meta.get('data_origin')} is_real={meta.get('is_real_mobile_capture')}")
    print(f"[qc] overall={qc['overall']} ready_for_R_td={qc['ready_for_R_td']} fails={qc['fails']} warns={qc['warns']}")

    t0_ns = float(frames[0]["ts_ns"])
    t0_s = t0_ns * 1e-9
    t_imu_rel = (imu["t_gyr_ns"].astype(np.float64) - t0_ns) * 1e-9
    dist = [float(x) for x in args.dist.split(",")] if args.dist else None

    cam_info = None; cam_t = None; cam_R = None; cam_p = None
    status = "qc_only"
    if args.camera_tum:
        t_abs, p, R = cci.load_tum(args.camera_tum)
        cam_t = t_abs - t0_s; cam_p = p; cam_R = R
        # match to frames for coverage
        idx = np.clip(np.searchsorted(np.array([f["ts_ns"] for f in frames]) * 1e-9, t_abs), 1, len(frames) - 1)
        dtmatch = np.minimum(np.abs(np.array([f["ts_ns"] for f in frames])[idx] * 1e-9 - t_abs),
                             np.abs(np.array([f["ts_ns"] for f in frames])[idx - 1] * 1e-9 - t_abs))
        nm = int((dtmatch <= 0.025).sum())
        cam_info = {"source": f"camera-tum:{args.camera_tum}", "n_poses": int(len(t_abs)), "n_matched": nm,
                    "matched_frac": nm / len(frames), "span_s": [float(cam_t.min()), float(cam_t.max())],
                    "max_gap_s": float(np.diff(np.sort(cam_t)).max()) if len(cam_t) > 1 else None,
                    "status": "pass" if nm >= 0.7 * len(frames) and nm >= 100 else ("warn" if nm >= 0.4 * len(frames) else "fail"),
                    "notes": ["precomputed camera TUM supplied by user; assumed T_wc (camera->world), same elapsed epoch in seconds"]}
        shutil.copyfile(args.camera_tum, out / "camera_trajectory_tum.txt")
    elif args.run_orb or args.camera_tum is None:
        try:
            orb = run_orb_mono(root, frames, meta, work, out, args.wsl_distro, args.orb_timeout,
                               args.fx, args.fy, args.cx, args.cy, dist)
        except Exception as e:
            orb = {"ok": False, "run_out": f"exception: {e}", "tum": None}
        if orb.get("ok"):
            t_abs, p, R = cci.load_tum(orb["tum"])
            cam_t = t_abs - t0_s; cam_p = p; cam_R = R
            ft = np.array([f["ts_ns"] for f in frames]) * 1e-9
            idx = np.clip(np.searchsorted(ft, t_abs), 1, len(ft) - 1)
            dtm = np.minimum(np.abs(ft[idx] - t_abs), np.abs(ft[idx - 1] - t_abs))
            nm = int((dtm <= 0.025).sum())
            st = "pass" if nm >= 0.7 * len(frames) and nm >= 100 else ("warn" if nm >= 0.4 * len(frames) else "fail")
            cam_info = {"source": "ORB-SLAM3 monocular (mono_euroc, pure vision, no IMU; host WSL) + meta intrinsics",
                        "n_poses": int(len(t_abs)), "n_matched": nm, "matched_frac": nm / len(frames),
                        "span_s": [float(cam_t.min()), float(cam_t.max())],
                        "max_gap_s": float(np.diff(np.sort(cam_t)).max()) if len(cam_t) > 1 else None,
                        "status": st, "orb_run_tail": orb.get("run_out", "").strip().splitlines()[-3:] if orb.get("run_out") else [],
                        "notes": [f"intrinsics used: {orb.get('intrinsics_used')}", "ORB output = T_wc (camera frame); no IMU used"]}
        else:
            cam_info = {"source": "ORB-SLAM3 mono", "status": "fail", "orb_run_tail": (orb.get("run_out") or "").splitlines()[-8:]}
            print("[orb] failed:", orb.get("run_out"))

    he = None; ref = None; trans = None
    cam_ok = cam_t is not None and len(cam_t) >= 30 and cam_info is not None and cam_info.get("status") != "fail"
    if cam_ok and qc["ready_for_R_td"]:
        try:
            he = handeye(cam_t, cam_R, t_imu_rel, imu["gyr"], lag=args.lag, td_max_ms=args.td_max_ms,
                         td_step_ms=args.td_step_ms, label=Path(args.package).name)
            # td curve csv
            with open(out / "td_curve.csv", "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f); w.writerow(["td_ms", "cost", "median_resid_deg"])
                for g in he["td_grid"]:
                    w.writerow([g["td_ms"], g["cost"], g["median_resid_deg"]])
            he["td_curve_path"] = str(out / "td_curve.csv")
            print(f"[handeye] pairs={he['n_pairs']} R_euler={[round(x,2) for x in he['R_cam_imu_euler_xyz_deg']]} td={he['td_est_ms']:.2f}ms "
                  f"(norm {he['td_norm_est_ms']:.2f}ms) resid_med={he['residuals_deg']['median']:.3f}deg split_R={he['split_half']['R_diff_deg']:.3f}deg")
            if args.reference_tbs:
                ref = compare_ref_tbs(np.array(he["R_cam_imu_est"]), he["td_est_ms"], args.reference_tbs, args.reference_td_ms)
                print(f"[ref] R_err={ref['R_err_deg']:.3f}deg td_err={ref['td_err_ms']:.2f}ms")
            if args.body_tum:
                tb, pb, Rb = cci.load_tum(args.body_tum)
                tbrel = tb - t0_s
                tr = cta.estimate(np.array(he["R_cam_imu_est"]), cam_t, cam_p, cam_R, tbrel, pb, Rb, tmax=1e9, label=args.body_label)
                tr["body_label"] = args.body_label
                if ref:
                    gt = np.array(ref["t_cam_imu_gt_m"])
                    j = tr["joint_refined"]
                    tr["gt_compare"] = {"t_err_m": (np.array(j["t_cam_imu_est_m"]) - gt).tolist(),
                                        "t_err_norm_cm": float(np.linalg.norm(np.array(j["t_cam_imu_est_m"]) - gt) * 100)}
                trans = tr
                print(f"[t] joint t_est={np.round(tr['joint_refined']['t_cam_imu_est_m'],4)} err_cm={tr.get('gt_compare',{}).get('t_err_norm_cm')}")
            status = "ok"
        except Exception as e:
            status = f"handeye_failed: {e}"
            print("[handeye] FAILED:", e)
    elif cam_ok:
        # QC says the motion/timebase is not sufficient (e.g. AVD virtual IMU is static): do NOT fabricate R/td.
        status = "qc_failed_no_calibration"
        print(f"[handeye] SKIPPED: QC not ready_for_R_td (fails={qc['fails']}); R/td not estimated (unobservable/untrustworthy).")
    elif cam_info and cam_info.get("status") == "fail":
        status = "camera_traj_failed"

    result = {"package": str(args.package), "package_root": str(root), "data_origin": meta.get("data_origin"),
              "is_real_mobile_capture": meta.get("is_real_mobile_capture"), "status": status,
              "qc_overall": qc["overall"], "ready_for_R_td": qc["ready_for_R_td"], "qc": qc,
              "camera_trajectory": cam_info, "handeye": {k: v for k, v in he.items() if k != "td_grid"} if he else None,
              "reference": ref, "translation_exploratory": trans,
              "notes": [
                  "R_cam_imu + td are self-estimated by hand-eye from camera-frame rotations + raw gyro; td convention t_imu=t_cam+td.",
                  "t_cam_imu is exploratory and needs a metric body trajectory; pure monocular capture cannot give metric t.",
                  "No ground-truth comparison unless --reference-tbs is given (simulated EuRoC fixture only). Real phone capture: estimates + residual/stability only.",
                  "Android dynamic capture package is data collection, not automatic calibration.",
              ]}
    (out / "result.json").write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    write_report(out, Path(args.package).name, meta, frames_info, imu, qc, cam_info, he, ref, trans, args, status)
    print(f"[done] status={status} out={out} (report.md, result.json, qc.json)")
    if status in ("ok", "qc_failed_no_calibration"):
        return 0
    return 2 if status.startswith("handeye") else 3


if __name__ == "__main__":
    sys.exit(main())
