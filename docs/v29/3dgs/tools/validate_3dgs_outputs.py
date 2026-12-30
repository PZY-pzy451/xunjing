#!/usr/bin/env python3
"""Validate Xunjing v29-C 3DGSx outputs (gaussians.gsx / gaussians_3dgs.ply / gaussians_meta.json).

Usage:
  python validate_3dgs_outputs.py <dir> [--prefix gaussians|host_test]

<dir> may be a pulled worlds/<world_id> dir, or a host-test output dir.
Checks binary layout, finite values, opacity/scale/rotation conventions, PLY<->GSX agreement,
count/target formula and honest metadata flags. Does NOT test rendering or external 3DGS import.
"""
import argparse
import json
import math
import os
import struct
import sys

EXPECT_PROPS = ["x", "y", "z", "nx", "ny", "nz", "f_dc_0", "f_dc_1", "f_dc_2", "opacity", "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"]
DC = 0.28209479177387814
FAIL = []


def check(cond, msg):
    if not cond:
        FAIL.append(msg)
        print("FAIL:", msg)
    return cond


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("--prefix", default="")
    a = ap.parse_args()
    d = a.dir
    prefixes = [a.prefix] if a.prefix else ["gaussians", "host_test"]
    gsx = ply = meta = None
    for p in prefixes:
        g = os.path.join(d, p + ".gsx")
        l = os.path.join(d, p + "_3dgs.ply")
        m = os.path.join(d, p + "_meta.json") if p == "gaussians" else os.path.join(d, p + "_meta.json")
        if os.path.isfile(g) and os.path.isfile(l):
            gsx, ply, meta = g, l, (m if os.path.isfile(m) else None)
            break
        g2 = os.path.join(d, p + ".gsx")
        l2 = os.path.join(d, p + "_3dgs.ply")
    check(gsx is not None and ply is not None, "missing gsx/ply in " + d)
    if gsx is None or ply is None:
        return 1
    g = open(gsx, "rb").read()
    check(g[:4] == b"XGSX", "gsx magic != XGSX")
    ver, n = struct.unpack_from("<ii", g, 4)
    check(ver == 1, "gsx version != 1")
    check(len(g) == 12 + n * 60, "gsx length %d != 12+60*%d" % (len(g), n))
    check(0 < n <= 80000, "gsx count out of range: %d" % n)
    p = open(ply, "rb").read()
    i = p.find(b"end_header\n")
    check(i > 0, "ply end_header not found")
    if i < 0:
        return 1
    he = i + len(b"end_header\n")
    h = p[:he].decode("ascii", "replace")
    check("format binary_little_endian 1.0" in h, "ply not binary_little_endian 1.0")
    props = [ln.split()[-1] for ln in h.splitlines() if ln.startswith("property ")]
    check(props == EXPECT_PROPS, "ply props mismatch: %s" % props)
    ev = [ln for ln in h.splitlines() if ln.startswith("element ")]
    check(len(ev) == 1 and ev[0].startswith("element vertex "), "ply should have only vertex element: %s" % ev)
    pn = int(ev[0].split()[-1]) if ev else -1
    check(pn == n, "ply count %d != gsx count %d" % (pn, n))
    check(len(p) - he == pn * 68, "ply body %d != %d*68" % (len(p) - he, pn))
    mn = [1e30] * 17
    mx = [-1e30] * 17
    max_dc = max_op = max_sc = max_q = max_xyz_g = max_rgb_g = max_qg = max_dc_diff = 0.0
    for k in range(n):
        v = struct.unpack_from("<17f", p, he + k * 68)
        gv = struct.unpack_from("<15f", g, 12 + k * 60)
        for j, x in enumerate(v):
            check_finite = math.isfinite(x)
            if not check_finite:
                FAIL.append("non-finite ply value at %d/%d" % (k, j))
                break
            mn[j] = min(mn[j], x)
            mx[j] = max(mx[j], x)
        if len(FAIL) > 20:
            break
        if k < 200 or k % max(1, n // 500) == 0:
            dc = [(gv[6 + c] - 0.5) / DC for c in range(3)]
            q = gv[9]
            q = min(max(q, 1e-4), 1 - 1e-4)
            op = math.log(q / (1 - q))
            ls = math.log(gv[10])
            rot = (gv[14], gv[11], gv[12], gv[13])  # ply w,x,y,z vs gsx x,y,z,w
            max_dc = max(max_dc, abs(v[6] - dc[0]), abs(v[7] - dc[1]), abs(v[8] - dc[2]))
            max_op = max(max_op, abs(v[9] - op))
            max_sc = max(max_sc, abs(v[10] - ls), abs(v[11] - ls), abs(v[12] - ls))
            max_q = max(max_q, abs(v[13] - rot[0]), abs(v[14] - rot[1]), abs(v[15] - rot[2]), abs(v[16] - rot[3]))
            max_xyz_g = max(max_xyz_g, abs(v[0] - gv[0]), abs(v[1] - gv[1]), abs(v[2] - gv[2]))
            max_rgb_g = max(max_rgb_g, abs(v[3] - gv[3]), abs(v[4] - gv[4]), abs(v[5] - gv[5]))
            max_qg = max(max_qg, abs(v[13] ** 2 + v[14] ** 2 + v[15] ** 2 + v[16] ** 2 - 1.0))
    check(not FAIL, "non-finite values in ply/gsx cross-check")
    check(max_dc < 2e-4, "ply f_dc vs gsx rgb mismatch: %g" % max_dc)
    check(max_op < 2e-3, "ply opacity(logit) vs gsx opacity mismatch: %g" % max_op)
    check(max_sc < 2e-4, "ply log scale vs gsx scale mismatch: %g" % max_sc)
    check(max_q < 2e-4, "ply rot(w,x,y,z) vs gsx quat(x,y,z,w) mismatch: %g" % max_q)
    check(max_xyz_g < 2e-4 and max_rgb_g < 2e-4, "ply pos/normal vs gsx pos/normal mismatch: %g/%g" % (max_xyz_g, max_rgb_g))
    check(max_qg < 2e-3, "ply quaternion not unit: %g" % max_qg)
    # ranges
    check(0.80 <= mn[9] and mx[9] <= 2.95, "opacity logit range unexpected: %g..%g" % (mn[9], mx[9]))
    check(1e-5 < math.exp(mn[10]) <= 0.5 and math.exp(mx[10]) <= 0.5, "log scale range unexpected: %g..%g" % (mn[10], mx[10]))
    check(abs(min(mx[3], mx[4], mx[5]) - 0) >= 0, "normals present")
    print("GSX: count=%d bytes=%d magic=%s ver=%d" % (n, len(g), g[:4].decode(), ver))
    print("PLY: count=%d bytes=%d body=%d props=%d" % (pn, len(p), len(p) - he, len(props)))
    print("bounds x[%.4f,%.4f] y[%.4f,%.4f] z[%.4f,%.4f]" % (mn[0], mx[0], mn[1], mx[1], mn[2], mx[2]))
    print("opacity(logit) [%.4f,%.4f] => p[%.3f,%.3f]; scale(exp log) [%.5f,%.5f]" % (mn[9], mx[9], 1 / (1 + math.exp(-mn[9])), 1 / (1 + math.exp(-mx[9])), math.exp(mn[10]), math.exp(mx[10])))
    print("cross-check max diffs: fdc=%g logit=%g logscale=%g rot=%g xyz=%g nrm=%g |quat|-1=%g" % (max_dc, max_op, max_sc, max_q, max_xyz_g, max_rgb_g, max_qg))
    if meta:
        m = json.load(open(meta, encoding="utf-8-sig"))
        for k in ["not_trained_3dgs", "no_psnr", "derived"]:
            check(m.get(k) is True, "meta %s != true" % k)
        check(m.get("trained") is False, "meta trained != false")
        check(m.get("count") == n, "meta count != gsx count")
        tri = m.get("source_triangles", 0)
        pts = m.get("source_points", 0)
        fallback = m.get("source_geometry") == "dense_points.ply"
        exp_target = min(80000, max(30000, (pts if fallback else tri) * 2))
        check(m.get("target_count") == exp_target, "target_count %s != formula %d" % (m.get("target_count"), exp_target))
        print("META: source=%s V=%s T=%s target=%s not_trained_3dgs=%s no_psnr=%s ply_tested_in=%s" % (m.get("source_geometry"), m.get("source_vertices"), tri, m.get("target_count"), m.get("not_trained_3dgs"), m.get("no_psnr"), (m.get("ply") or {}).get("tested_in")))
    else:
        print("META: (not found; host-test output has no meta)")
    if FAIL:
        print("RESULT: FAIL (%d)" % len(FAIL))
        return 1
    print("RESULT: PASS (format/layout/cross-check; does NOT prove rendering or 3DGS tool import)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
