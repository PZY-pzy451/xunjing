#!/usr/bin/env python3
"""Host validation for task-29 on-device engine: real 37KF output parse +
error paths + repeatability.  Run after the real CLI run (build/*.log).
"""
import hashlib
import json
import os
import shutil
import struct
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CLI = os.environ.get("OD_CLI", "/tmp/dense_ondevice_cli")
BUNDLE = os.environ.get(
    "OD_BUNDLE",
    "/mnt/d/视觉仓储/xunjing/android/artifacts/v4.0.0-dense-recon/device-run/mono_maps/map_20261228_115803")
MODEL = os.environ.get(
    "OD_MODEL", "/mnt/d/视觉仓储/xunjing/slam-research/dense_depth/models/midas_v21_small.onnx")

checks = []


def check(ok, name, detail=""):
    checks.append({"ok": bool(ok), "name": name, "detail": str(detail)})
    print(("[PASS] " if ok else "[FAIL] ") + name + ((" :: " + str(detail)) if detail else ""))


def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def run(args, timeout=240):
    p = subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=timeout)
    out = p.stdout.decode("utf-8", "replace").strip()
    j = None
    for line in reversed(out.splitlines()):
        try:
            j = json.loads(line)
            break
        except Exception:
            pass
    return p.returncode, j, out, p.stderr.decode("utf-8", "replace")


def parse_xmesh(path):
    data = open(path, "rb").read()
    assert data[:4] == b"XMSH", "bad magic"
    version, hb, V, T = struct.unpack_from("<IIII", data, 4)
    bmin = struct.unpack_from("<fff", data, 20)
    bmax = struct.unpack_from("<fff", data, 32)
    pos, nrm, col, idx, flags = struct.unpack_from("<IIIII", data, 44)
    assert version == 1 and hb == 64
    assert pos == 64 and nrm == pos + V * 12
    assert col == (nrm + V * 3 + 3) & ~3
    assert idx == col + V * 4
    assert idx + T * 12 == len(data), "size mismatch %d vs %d" % (idx + T * 12, len(data))
    ids = struct.unpack_from("<%dI" % (T * 3), data, idx)
    assert max(ids) < V and min(ids) >= 0
    # sample bounding box
    xs = struct.unpack_from("<%df" % (V * 3), data, pos)
    mins = [min(xs[0::3]), min(xs[1::3]), min(xs[2::3])]
    maxs = [max(xs[0::3]), max(xs[1::3]), max(xs[2::3])]
    return {"V": V, "T": T, "bounds_min": bmin, "bounds_max": bmax,
            "pos_offset": pos, "normal_offset": nrm, "color_offset": col, "index_offset": idx,
            "flags": flags, "size": len(data), "pos_min": mins, "pos_max": maxs,
            "idx_min": min(ids), "idx_max": max(ids)}


def parse_ply_header(path):
    d = open(path, "rb").read(4096)
    i = d.find(b"end_header\n")
    return d[:i].decode("ascii", "replace") if i >= 0 else ""


def main():
    os.makedirs(os.path.join(ROOT, "build"), exist_ok=True)
    # ---------- output parse (128 & 160) ----------
    for out_name in ["out", "out_max160"]:
        out = os.path.join(ROOT, out_name)
        mp = os.path.join(out, "dense_meta.json")
        if not os.path.isfile(mp):
            check(False, "output %s exists" % out_name)
            continue
        meta = json.load(open(mp, encoding="utf-8"))
        x = parse_xmesh(os.path.join(out, "dense.xmesh"))
        check(x["V"] == meta["counts"]["vertices"] and x["T"] == meta["counts"]["triangles"],
              out_name + " XMSH V/T match meta", "%d/%d" % (x["V"], x["T"]))
        check(x["V"] < 65535, out_name + " V < 65535 (uint16 convertible)", x["V"])
        check(all(abs(a - b) < 1e-4 for a, b in zip(x["pos_min"], x["bounds_min"])) and
              all(abs(a - b) < 1e-4 for a, b in zip(x["pos_max"], x["bounds_max"])),
              out_name + " XMSH bounds match positions", str(x["bounds_min"]))
        h = parse_ply_header(os.path.join(out, "dense_mesh.ply"))
        check("binary_little_endian" in h and ("element vertex %d" % x["V"]) in h and
              ("element face %d" % x["T"]) in h, out_name + " mesh PLY header counts/format")
        hp = parse_ply_header(os.path.join(out, "dense_points.ply"))
        check("element vertex %d" % x["V"] in hp and "property uchar red" in hp,
              out_name + " points PLY header")
        for k in ["id", "name", "vertices", "triangles", "points", "keyframes", "source", "method",
                  "bounds_min", "bounds_max", "generated_utc", "counts", "xmesh"]:
            check(k in meta, out_name + " meta top-level " + k)
        check(meta["vertices"] == x["V"] and meta["triangles"] == x["T"] and meta["points"] == x["V"],
              out_name + " meta top-level counts match XMSH")
        check(meta["keyframes"] == 37 and meta["keyframes_used"] == 37,
              out_name + " keyframes 37/37", "%s/%s" % (meta.get("keyframes"), meta.get("keyframes_used")))
        check(meta.get("ondevice") is True and meta["id"].startswith("ondevice_"),
              out_name + " ondevice=true + id ondevice_*")
        check(os.path.isfile(os.path.join(out, "ondevice_result.json")) and
              os.path.isfile(os.path.join(out, "depth_alignment.json")),
              out_name + " result + alignment JSON present")
        check(open(os.path.join(out, "progress.txt")).read().strip() == "stage=done",
              out_name + " progress.txt stage=done")
        print("  %s: V=%d T=%d bytes=%s" % (out_name, x["V"], x["T"], x["size"]))

    # ---------- error paths (use bundle copies under build/test_tmp) ----------
    tdir = os.path.join(ROOT, "build", "test_tmp")
    shutil.rmtree(tdir, ignore_errors=True)
    os.makedirs(tdir)
    base = os.path.join(tdir, "partial")
    os.makedirs(base)
    shutil.copy(os.path.join(BUNDLE, "dense_keyframes.json"), base)
    shutil.copy(os.path.join(BUNDLE, "map.json"), base)
    # 1 missing model
    rc, j, so, se = run([CLI, "--model", "/no/such/model.onnx", "--dataset", BUNDLE,
                         "--out", os.path.join(tdir, "out_nomodel"), "--max-dim", "128"])
    check(rc != 0 and j is not None and j.get("ok") is False and "model" in j.get("error", "").lower(),
          "missing model -> ok=false + error", (j or {}).get("error"))
    # 2 missing dataset dir
    rc, j, so, se = run([CLI, "--model", MODEL, "--dataset", "/no/such/dataset",
                         "--out", os.path.join(tdir, "out_nods"), "--max-dim", "128"])
    check(rc != 0 and j is not None and j.get("ok") is False and "dataset" in j.get("error", "").lower(),
          "missing dataset dir -> ok=false + error", (j or {}).get("error"))
    # 3 missing keyframe images (dense_keyframes + map present, keyframes/ absent)
    rc, j, so, se = run([CLI, "--model", MODEL, "--dataset", base,
                         "--out", os.path.join(tdir, "out_noimg"), "--max-dim", "128"])
    check(rc != 0 and j is not None and j.get("ok") is False and "image" in j.get("error", "").lower(),
          "missing keyframe image -> ok=false + error", (j or {}).get("error"))
    check(open(os.path.join(tdir, "out_noimg", "progress.txt")).read().startswith("stage=error"),
          "error writes progress.txt stage=error")
    # 4 no map points
    empty = os.path.join(tdir, "empty_map")
    os.makedirs(empty)
    shutil.copy(os.path.join(BUNDLE, "dense_keyframes.json"), empty)
    json.dump({"schema": "xunjing.mono_map.v1", "map_points": [], "trajectory": []},
              open(os.path.join(empty, "map.json"), "w"))
    rc, j, so, se = run([CLI, "--model", MODEL, "--dataset", empty,
                         "--out", os.path.join(tdir, "out_nopts"), "--max-dim", "128"])
    check(rc != 0 and j is not None and j.get("ok") is False and "map_points" in j.get("error", "").lower(),
          "no map_points -> ok=false + error", (j or {}).get("error"))
    # 5 missing dense_keyframes.json
    rc, j, so, se = run([CLI, "--model", MODEL, "--dataset", "/tmp",
                         "--out", os.path.join(tdir, "out_nokf"), "--max-dim", "128"])
    check(rc != 0 and j is not None and j.get("ok") is False,
          "no dense_keyframes.json -> ok=false + error", (j or {}).get("error"))
    # 6 bad --max-dim is clamped internally; not an error path

    # ---------- repeatability: run again to out_repeat and compare geometry hashes ----------
    rep = os.path.join(ROOT, "out_repeat")
    rc, j, so, se = run([CLI, "--model", MODEL, "--dataset", BUNDLE, "--out", rep, "--max-dim", "128"])
    check(rc == 0 and j is not None and j.get("ok") is True, "repeat run ok", (j or {}).get("ms"))
    same = True
    for fn in ["dense.xmesh", "dense_mesh.ply", "dense_points.ply"]:
        a = sha(os.path.join(ROOT, "out", fn))
        b = sha(os.path.join(rep, fn))
        same = same and a == b
        print("  repeat %s sha %s" % (fn, "SAME" if a == b else "DIFF"))
    check(same, "repeat run geometry hashes identical (xmesh/mesh.ply/points.ply)")
    if j:
        check(j.get("vertices") == 26422 and j.get("triangles") == 45503,
              "repeat run counts match first run", "%s/%s" % (j.get("vertices"), j.get("triangles")))

    out = {"checks": checks, "pass": sum(1 for c in checks if c["ok"]),
           "fail": sum(1 for c in checks if not c["ok"])}
    json.dump(out, open(os.path.join(ROOT, "build", "host_test_results.json"), "w"), ensure_ascii=False, indent=2)
    with open(os.path.join(ROOT, "build", "host_tests.log"), "w", encoding="utf-8") as f:
        for c in checks:
            f.write(("[PASS] " if c["ok"] else "[FAIL] ") + c["name"] + (" :: " + c["detail"] if c["detail"] else "") + "\n")
        f.write("\nTOTAL=%d PASS=%d FAIL=%d\n" % (len(checks), out["pass"], out["fail"]))
    print("TOTAL=%d PASS=%d FAIL=%d" % (len(checks), out["pass"], out["fail"]))
    return 0 if out["fail"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
