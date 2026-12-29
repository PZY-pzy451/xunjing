#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""寻径手机相机标定 v0.1 —— 从棋盘格/ChArUco 照片估计针孔相机内参与畸变。

运行环境（本机已实测）：WSL Ubuntu20.04 python3 + OpenCV 4.2.0 + numpy。
本工具只做单目相机内参/畸变标定；不估计双目标定外参，也不估计相机-IMU外参/时间偏移。
"""
import argparse
import datetime
import json
import os
import platform
import sys
from pathlib import Path

import cv2
import numpy as np

EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff"}
BOARDS = {
    "checkerboard_8x5_30mm": {
        "pattern": "chessboard", "inner_cols": 8, "inner_rows": 5,
        "square_mm": 30.0, "description": "A4横向，9×6个30mm方格，内角点8×5",
    },
    "charuco_8x5_30mm": {
        "pattern": "charuco", "squares_x": 8, "squares_y": 5,
        "square_mm": 30.0, "marker_mm": 22.5, "dictionary": "DICT_4X4_50",
        "description": "A4横向ChArUco，8×5方格，方格30mm/标记22.5mm",
    },
    # 电脑屏幕拍摄：以下square_mm是名义值；单相机内参只与图像像素/角点几何有关，均匀缩放不影响K/D。
    "charuco_screen_14x8": {
        "pattern": "charuco", "squares_x": 14, "squares_y": 8,
        "square_mm": 25.0, "marker_mm": 18.75, "dictionary": "DICT_4X4_100",
        "description": "电脑全屏ChArUco，14×8方格；屏幕像素图案2560×1440，DICT_4X4_100",
    },
    "checkerboard_screen_13x7": {
        "pattern": "chessboard", "inner_cols": 13, "inner_rows": 7,
        "square_mm": 25.0,
        "description": "电脑全屏棋盘格，外格14×8，内角点13×7，屏幕像素图案2560×1440",
    },
    "charuco_a3_10x7_40mm": {
        "pattern": "charuco", "squares_x": 10, "squares_y": 7,
        "square_mm": 40.0, "marker_mm": 30.0, "dictionary": "DICT_4X4_100",
        "description": "高精度首选：A3横向哑光刚性板ChArUco，10×7方格，方格40mm/标记30mm，DICT_4X4_100",
    },
}


def load_gray(path):
    """cv2.imread 对路径中文/Windows网络共享可能失败，用 fromfile 兜底。"""
    try:
        img = cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    except Exception:
        img = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    return img


def object_points_checkerboard(inner_cols, inner_rows, square_mm):
    obj = np.zeros((inner_rows * inner_cols, 3), np.float32)
    grid = np.mgrid[0:inner_cols, 0:inner_rows].T.reshape(-1, 2)
    obj[:, :2] = grid.astype(np.float32) * float(square_mm)
    return obj.reshape(-1, 1, 3)


def detect_chessboard(gray, cfg, refine=True):
    cols, rows = int(cfg["inner_cols"]), int(cfg["inner_rows"])
    size = (cols, rows)
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE + cv2.CALIB_CB_FAST_CHECK
    corners, found = None, False
    # OpenCV>=4.0 的SB检测器对光照/模糊更稳；旧版没有该API则回退经典检测器。
    if hasattr(cv2, "findChessboardCornersSB"):
        try:
            sf = cv2.CALIB_CB_NORMALIZE_IMAGE
            if hasattr(cv2, "CALIB_CB_EXHAUSTIVE"):
                sf |= cv2.CALIB_CB_EXHAUSTIVE
            if hasattr(cv2, "CALIB_CB_ACCURACY"):
                sf |= cv2.CALIB_CB_ACCURACY
            found, corners = cv2.findChessboardCornersSB(gray, size, flags=sf)
        except Exception:
            found = False
    if not found:
        found, corners = cv2.findChessboardCorners(gray, size, flags=flags)
        if found and refine:
            criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 60, 1e-4)
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
    if not found or corners is None:
        return None
    return corners.reshape(-1, 1, 2).astype(np.float32)


def detect_charuco(gray, cfg):
    sx, sy = int(cfg["squares_x"]), int(cfg["squares_y"])
    square = float(cfg["square_mm"])
    marker = float(cfg["marker_mm"])
    dname = cfg.get("dictionary", "DICT_4X4_50")
    if not hasattr(cv2, "aruco") or not hasattr(cv2.aruco, dname):
        raise RuntimeError("当前OpenCV缺少aruco或字典%s；需opencv-contrib-python/含aruco模块。" % dname)
    aruco = cv2.aruco
    dictionary = getattr(aruco, dname)
    # OpenCV4.2 Python端需要传预定义Dictionary对象；新版有getPredefinedDictionary。
    if hasattr(aruco, "getPredefinedDictionary"):
        dictionary = aruco.getPredefinedDictionary(dictionary)
    if hasattr(aruco, "CharucoBoard_create"):
        board = aruco.CharucoBoard_create(sx, sy, square, marker, dictionary)
    else:  # OpenCV>=4.7 新命名空间
        board = aruco.CharucoBoard((sx, sy), square, marker, dictionary)
    params = aruco.DetectorParameters_create() if hasattr(aruco, "DetectorParameters_create") else aruco.DetectorParameters()
    if hasattr(params, "cornerRefinementMethod") and hasattr(aruco, "CORNER_REFINE_SUBPIX"):
        params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
    if hasattr(aruco, "ArucoDetector"):
        detector = aruco.ArucoDetector(dictionary, params)
        corners, ids, rejected = detector.detectMarkers(gray)
    else:
        corners, ids, rejected = aruco.detectMarkers(gray, dictionary, parameters=params)
    if ids is None or len(ids) == 0:
        return None, 0
    if hasattr(aruco, "interpolateCornersCharuco"):
        cnt, char_corners, char_ids = aruco.interpolateCornersCharuco(corners, ids, gray, board)
    else:
        cnt, char_corners, char_ids = aruco.CharucoDetector(board).detectBoard(gray)[1:3]
    if char_ids is None or cnt is None or cnt < 6 or char_corners is None:
        return None, len(ids)
    board_pts = board.chessboardCorners
    if not isinstance(board_pts, np.ndarray):
        try:
            board_pts = board_pts()
        except Exception:
            board_pts = np.asarray(board_pts)
    idx = char_ids.reshape(-1)
    obj = np.asarray(board_pts)[idx].astype(np.float32).reshape(-1, 1, 3)
    img = char_corners.reshape(-1, 1, 2).astype(np.float32)
    return (obj, img), len(ids)


def calibrate(dets, image_size, model):
    flags = 0
    if model == "rational":
        flags |= cv2.CALIB_RATIONAL_MODEL
    elif model == "standard_fixk3":
        flags |= cv2.CALIB_FIX_K3
    obj = [d["obj"] for d in dets]
    img = [d["img"] for d in dets]
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(obj, img, image_size, None, None, flags=flags)
    return float(rms), K, np.asarray(dist).reshape(-1), rvecs, tvecs


def per_image_rms(det, K, dist, rvec, tvec):
    proj, _ = cv2.projectPoints(det["obj"].astype(np.float32), rvec, tvec, K, dist)
    err = (proj.reshape(-1, 2) - det["img"].reshape(-1, 2)).astype(np.float64)
    return float(np.sqrt(np.mean(np.sum(err * err, axis=1))))


def calibrate_robust(dets, image_size, model, outlier_enabled, outlier_px):
    active = list(range(len(dets)))
    removed = []
    for _round in range(3):
        subset = [dets[i] for i in active]
        rms, K, dist, rvecs, tvecs = calibrate(subset, image_size, model)
        errs = [per_image_rms(subset[k], K, dist, rvecs[k], tvecs[k]) for k in range(len(subset))]
        med = float(np.median(errs))
        threshold = max(outlier_px, 3.0 * med)
        keep_local = [k for k, e in enumerate(errs) if e <= threshold] if outlier_enabled else list(range(len(subset)))
        if len(keep_local) == len(subset) or len(keep_local) < 6:
            break
        removed += [(active[k], errs[k], threshold) for k in range(len(subset)) if k not in keep_local]
        active = [active[k] for k in keep_local]
    # final fit on active
    subset = [dets[i] for i in active]
    rms, K, dist, rvecs, tvecs = calibrate(subset, image_size, model)
    errs = [per_image_rms(subset[k], K, dist, rvecs[k], tvecs[k]) for k in range(len(subset))]
    # independent deterministic validation split when enough images
    holdout = None
    if len(subset) >= 12:
        rng = np.random.RandomState(42)
        perm = rng.permutation(len(subset))
        nval = max(2, int(round(0.2 * len(subset))))
        val_ids = sorted(perm[:nval].tolist())
        train = [subset[k] for k in range(len(subset)) if k not in val_ids]
        try:
            _rms, Kcv, Dcv, _rv, _tv = cv2.calibrateCamera([d["obj"] for d in train], [d["img"] for d in train], image_size, None, None, flags=(cv2.CALIB_RATIONAL_MODEL if model == "rational" else (cv2.CALIB_FIX_K3 if model == "standard_fixk3" else 0)))
            valerrs = []
            for k in val_ids:
                d = subset[k]
                n, rv, tv = cv2.solvePnP(np.asarray(d["obj"], dtype=np.float32), np.asarray(d["img"], dtype=np.float32), Kcv, Dcv, flags=cv2.SOLVEPNP_ITERATIVE)
                if n:
                    valerrs.append(per_image_rms(d, Kcv, Dcv, rv, tv))
            if valerrs:
                holdout = {"images": len(val_ids), "mean_reprojection_rms_px": float(np.mean(valerrs)), "max_image_rms_px": float(np.max(valerrs))}
        except Exception as ex:
            holdout = {"error": str(ex)}
    return dict(rms=rms, K=K, dist=dist, rvecs=rvecs, tvecs=tvecs, active=active, removed=removed, errors=errs, holdout=holdout)


def main():
    here = Path(__file__).resolve().parent
    ap = argparse.ArgumentParser(description="寻径手机相机标定：棋盘格/ChArUco照片→K+畸变+质量报告")
    ap.add_argument("--input", required=True, help="照片目录（jpg/png；不要HEIC）")
    ap.add_argument("--output", required=True, help="输出目录（报告/json/yml/叠加图）")
    ap.add_argument("--pattern", choices=["chessboard", "charuco"], default="charuco")
    ap.add_argument("--board", default=None, help="内置板型：checkerboard_8x5_30mm / charuco_8x5_30mm")
    ap.add_argument("--inner-cols", type=int, default=None, help="棋盘格内角点列数")
    ap.add_argument("--inner-rows", type=int, default=None, help="棋盘格内角点行数")
    ap.add_argument("--squares-x", type=int, default=None)
    ap.add_argument("--squares-y", type=int, default=None)
    ap.add_argument("--square-mm", type=float, default=None, help="实测每个方格边长(mm)")
    ap.add_argument("--marker-mm", type=float, default=None, help="ChArUco黑色标记边长(mm)，通常=0.75×square")
    ap.add_argument("--model", choices=["standard", "rational", "standard_fixk3"], default="standard")
    ap.add_argument("--no-outlier-rejection", action="store_true")
    ap.add_argument("--outlier-px", type=float, default=1.0)
    ap.add_argument("--min-images", type=int, default=12)
    ap.add_argument("--no-overlays", action="store_true")
    args = ap.parse_args()

    cfg = {}
    if args.board:
        if args.board not in BOARDS:
            print("未知内置板型 %s；可选：%s" % (args.board, ", ".join(BOARDS)), file=sys.stderr)
            return 2
        cfg.update(BOARDS[args.board])
        pattern = cfg["pattern"]
    else:
        pattern = args.pattern
        cfg["pattern"] = pattern
        if pattern == "chessboard":
            if args.inner_cols is None or args.inner_rows is None or args.square_mm is None:
                print("chessboard必须指定 --inner-cols --inner-rows --square-mm，或使用内置 --board", file=sys.stderr); return 2
            cfg.update(inner_cols=args.inner_cols, inner_rows=args.inner_rows, square_mm=args.square_mm)
        else:
            if None in (args.squares_x, args.squares_y, args.square_mm, args.marker_mm):
                print("charuco必须指定 --squares-x --squares-y --square-mm --marker-mm，或使用内置 --board", file=sys.stderr); return 2
            cfg.update(squares_x=args.squares_x, squares_y=args.squares_y, square_mm=args.square_mm, marker_mm=args.marker_mm, dictionary="DICT_4X4_50")
    # CLI显式物理尺寸覆盖内置值（例如打印缩放后实测）
    if args.square_mm is not None: cfg["square_mm"] = args.square_mm
    if pattern == "charuco" and args.marker_mm is not None: cfg["marker_mm"] = args.marker_mm
    inp, outp = Path(args.input), Path(args.output)
    if not inp.is_dir():
        print("输入目录不存在：%s" % inp, file=sys.stderr); return 2
    outp.mkdir(parents=True, exist_ok=True)
    overlay_dir = outp / "overlays"; overlay_dir.mkdir(exist_ok=True)
    files = sorted([p for p in inp.iterdir() if p.suffix.lower() in EXTS])
    if not files:
        print("输入目录无 jpg/png 图片。HEIC请先导出为JPEG/PNG。", file=sys.stderr); return 2
    dets = []; failures = []; image_size = None; overlays = []
    for p in files:
        gray = load_gray(p)
        if gray is None:
            failures.append({"file": p.name, "reason": "无法解码（HEIC/损坏/非图像）"}); continue
        if image_size is None: image_size = (int(gray.shape[1]), int(gray.shape[0]))
        elif (int(gray.shape[1]), int(gray.shape[0])) != image_size:
            failures.append({"file": p.name, "reason": "分辨率与其他图片不一致：%dx%d vs %dx%d" % (gray.shape[1], gray.shape[0], image_size[0], image_size[1])}); continue
        if pattern == "chessboard":
            corners = detect_chessboard(gray, cfg)
            if corners is None:
                failures.append({"file": p.name, "reason": "未检测到完整棋盘格内角点"}); continue
            obj = object_points_checkerboard(cfg["inner_cols"], cfg["inner_rows"], cfg["square_mm"])
            det = {"file": p.name, "obj": obj, "img": corners, "corners": len(corners)}; extra = None
        else:
            res, nmarkers = detect_charuco(gray, cfg)
            if res is None:
                failures.append({"file": p.name, "reason": "未检测到足够ChArUco角点（markers=%d，至少6个插值角点）" % nmarkers}); continue
            obj, corners = res
            det = {"file": p.name, "obj": obj, "img": corners, "corners": len(corners), "markers": nmarkers}; extra = None
        dets.append(det)
    if len(dets) < 6:
        print("可用标定图片不足：检测成功%d/%d（最少6张，建议≥12张）；详见失败原因。" % (len(dets), len(files)), file=sys.stderr)
        (outp / "detection_report.json").write_text(json.dumps({"total": len(files), "detected": len(dets), "failures": failures, "detections": [{"file": d["file"], "corners": d["corners"]} for d in dets]}, ensure_ascii=False, indent=2), encoding="utf-8")
        return 3
    result = calibrate_robust(dets, image_size, args.model, not args.no_outlier_rejection, args.outlier_px)
    K, dist, rms = result["K"], result["dist"], result["rms"]
    active_idx = set(result["active"])
    # overlays: green accepted, red rejected
    if not args.no_overlays:
        for i, d in enumerate(dets):
            gray = load_gray(inp / d["file"])
            if gray is None: continue
            vis = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            col = (40, 200, 40) if i in active_idx else (30, 30, 220)
            for pt in d["img"].reshape(-1, 2):
                cv2.circle(vis, (int(round(pt[0])), int(round(pt[1]))), 4, col, -1)
            cv2.putText(vis, ("ACCEPT " if i in active_idx else "REJECT ") + d["file"], (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2, cv2.LINE_AA)
            cv2.imencode(".jpg", vis, [int(cv2.IMWRITE_JPEG_QUALITY), 90])[1].tofile(str(overlay_dir / (Path(d["file"]).stem + "_corners.jpg")))
    per_image = []
    for local_k, original_i in enumerate(result["active"]):
        det = dets[original_i]
        per_image.append({"file": det["file"], "corners": det["corners"], "rms_px": round(result["errors"][local_k], 4), "status": "accepted"})
    for original_i, err, threshold in result["removed"]:
        per_image.append({"file": dets[original_i]["file"], "corners": dets[original_i]["corners"], "rms_px": round(err, 4), "status": "rejected_outlier", "threshold_px": round(threshold, 4)})
    per_image.sort(key=lambda x: x["file"])
    warnings = []
    if len(result["active"]) < args.min_images: warnings.append("通过图片仅%d张，低于建议/要求%d张；建议补拍更多角度。" % (len(result["active"]), args.min_images))
    if result["holdout"] and "mean_reprojection_rms_px" in result["holdout"] and result["holdout"]["mean_reprojection_rms_px"] > 1.0: warnings.append("留出验证RMS>1.0px，泛化质量需复核。")
    if rms > 1.0: warnings.append("整体重投影RMS>1.0px，可能是模糊/运动/角点不准/畸变模型不合适。")
    quality = "good" if (rms <= 0.5 and len(result["active"]) >= args.min_images) else ("acceptable" if rms <= 1.0 and len(result["active"]) >= 8 else "poor_or_insufficient")
    out = {
        "schema": "xunjing.phone_camera_calibration.v0.1", "created_utc": datetime.datetime.utcnow().isoformat() + "Z",
        "tool": {"python": platform.python_version(), "opencv": cv2.__version__, "numpy": np.__version__},
        "pattern": pattern, "board": cfg, "image_size": {"width": image_size[0], "height": image_size[1]},
        "calibration_model": args.model, "flags_note": "OpenCV calibrateCamera flags: rational仅当--model rational；默认5参数",
        "quality": quality, "warnings": warnings,
        "images_total": len(files), "images_detected": len(dets), "images_used": len(result["active"]), "images_rejected_outlier": len(result["removed"]),
        "failed_detection": failures, "overall_reprojection_rms_px": round(rms, 5),
        "holdout_validation": result["holdout"], "per_image": per_image,
        "camera_matrix_K": K.tolist(), "distortion_coefficients": dist.tolist(),
        "distortion_order": "k1,k2,p1,p2,k3[,k4,k5,k6...] OpenCV标准顺序",
        "fx": float(K[0,0]), "fy": float(K[1,1]), "cx": float(K[0,2]), "cy": float(K[1,2]),
        "note": "单目内参/畸变；不含双目标定外参；不含相机-IMU外参或时间偏移。棋盘格/ChArUco照片不能替代IMU激励/同步标定。",
        "software": "xunjing/calibration/calibrate_phone.py v0.1",
    }
    (outp / "calibration.json").write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
    fs = cv2.FileStorage(str(outp / "camera_matrix.yml"), cv2.FILE_STORAGE_WRITE)
    fs.write("image_width", image_size[0]); fs.write("image_height", image_size[1]); fs.write("camera_matrix", K); fs.write("distortion_coefficients", dist.reshape(-1,1)); fs.write("rms_px", rms)
    fs.write("calibration_model", args.model); fs.release()
    # human-readable report
    lines = ["# 手机相机标定首轮报告", "", "- 生成UTC：%s" % out["created_utc"], "- 工具：OpenCV %s / Python %s" % (cv2.__version__, platform.python_version()),
             "- 板型：`%s`；图像分辨率：%dx%d" % (args.board or pattern, image_size[0], image_size[1]), "- 模式：%s" % args.model,
             "", "## 结论", "", "**质量：%s**（规则：good=RMS≤0.5px且通过数≥min；acceptable=RMS≤1.0px且≥8；否则poor/insufficient）" % quality,
             "- 输入图片 %d；检测成功 %d；参与最终标定 %d；被鲁棒剔除 %d" % (len(files), len(dets), len(result["active"]), len(result["removed"])),
             "- 整体重投影RMS：**%.4f px**" % rms,
             "- 留出验证：%s" % (json.dumps(result["holdout"], ensure_ascii=False) if result["holdout"] else "图片<12张未做"),
             "- 警告：%s" % ("；".join(warnings) if warnings else "无"),
             "", "## 内参与畸变", "", "```", "K =", np.array2string(K, precision=6, suppress_small=False), "dist = " + np.array2string(dist, precision=8), "```", "",
             "## 每张图片质量", "", "| file | corners | RMS(px) | status |", "|---|---:|---:|---|"]
    for x in per_image: lines.append("| %s | %d | %.4f | %s |" % (x["file"], x["corners"], x["rms_px"], x["status"]))
    if failures:
        lines += ["", "## 未检测成功的图片", "", "| file | reason |", "|---|---|"] + ["| %s | %s |" % (f["file"], f["reason"]) for f in failures]
    lines += ["", "## 重要边界", "", "- 本报告只完成**单相机内参与畸变**标定；照片不能确定双目外参，也不能确定相机-IMU外参/时间偏移。", "- 标定质量依赖实际打印尺寸与拍摄多样性；请按100%比例打印并测量方格实际边长后传入 `--square-mm`。", "- 留出验证为固定seed(42)的80/20划分，只作泛化参考；最终应用前应在未参与标定的新照片/真实任务验证。"]
    (outp / "report.md").write_text("\n".join(lines), encoding="utf-8")
    print("CALIBRATION_DONE quality=%s used=%d/%d rms=%.4fpx output=%s" % (quality, len(result["active"]), len(files), rms, outp))
    return 0 if quality in ("good", "acceptable") else 4


if __name__ == "__main__":
    sys.exit(main())
