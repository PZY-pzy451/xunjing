#!/usr/bin/env python3
"""Validate spatial_map artifacts against JSON Schemas + cross-field invariants.

Usage (from spatial_map/):
    python3 scripts/validate_outputs.py

The validator implements the JSON-Schema subset used by schemas/*.schema.json
(type, required, properties, items, enum, const, minimum, maximum, minItems,
maxItems, oneOf) so it has no third-party dependency, then checks consistency
between geometry / anchor / grid / path / benchmark fields.
"""

import glob
import json
import math
import os
import sys


def is_type(v, t):
    if t == "object":
        return isinstance(v, dict)
    if t == "array":
        return isinstance(v, list)
    if t == "string":
        return isinstance(v, str)
    if t == "boolean":
        return isinstance(v, bool)
    if t == "integer":
        return isinstance(v, int) and not isinstance(v, bool)
    if t == "number":
        return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
    if t == "null":
        return v is None
    return True


def validate_schema(v, schema, path="$"):
    errs = []
    if "oneOf" in schema:
        matches = []
        for sub in schema["oneOf"]:
            e = validate_schema(v, sub, path)
            if not e:
                matches.append(sub)
        if len(matches) != 1:
            errs.append(f"{path}: oneOf matched {len(matches)} schemas")
        return errs
    if "const" in schema and v != schema["const"]:
        errs.append(f"{path}: expected const {schema['const']!r}, got {v!r}")
    if "enum" in schema and v not in schema["enum"]:
        errs.append(f"{path}: {v!r} not in enum {schema['enum']!r}")
    if "type" in schema and not is_type(v, schema["type"]):
        errs.append(f"{path}: expected {schema['type']}, got {type(v).__name__}")
        return errs
    if isinstance(v, (int, float)) and not isinstance(v, bool):
        if "minimum" in schema and v < schema["minimum"] - 1e-12:
            errs.append(f"{path}: {v} < minimum {schema['minimum']}")
        if "maximum" in schema and v > schema["maximum"] + 1e-12:
            errs.append(f"{path}: {v} > maximum {schema['maximum']}")
    if isinstance(v, list):
        if "minItems" in schema and len(v) < schema["minItems"]:
            errs.append(f"{path}: {len(v)} items < minItems {schema['minItems']}")
        if "maxItems" in schema and len(v) > schema["maxItems"]:
            errs.append(f"{path}: {len(v)} items > maxItems {schema['maxItems']}")
        if "items" in schema:
            for i, item in enumerate(v):
                errs += validate_schema(item, schema["items"], f"{path}[{i}]")
    if isinstance(v, dict):
        for req in schema.get("required", []):
            if req not in v:
                errs.append(f"{path}: missing required key '{req}'")
        for k, sub in schema.get("properties", {}).items():
            if k in v:
                errs += validate_schema(v[k], sub, f"{path}.{k}")
    return errs


def close(a, b, tol=1e-6):
    return abs(a - b) <= tol


def norm(v):
    return math.sqrt(sum(x * x for x in v))


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


class Report:
    def __init__(self):
        self.passed = 0
        self.failed = 0
        self.failures = []

    def check(self, ok, name, detail=""):
        if ok:
            self.passed += 1
            print(f"[PASS] {name}" + (f" ({detail})" if detail and not ok else ""))
        else:
            self.failed += 1
            self.failures.append(name + (" :: " + detail if detail else ""))
            print(f"[FAIL] {name}" + (f" ({detail})" if detail else ""))


def main():
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    out_dir = os.path.join(root, "out")
    schema_dir = os.path.join(root, "schemas")
    rep = Report()
    with open(os.path.join(schema_dir, "index.json"), "r", encoding="utf-8") as f:
        index = json.load(f)
    schemas = {}
    for key, fname in index["schemas"].items():
        with open(os.path.join(schema_dir, fname), "r", encoding="utf-8") as f:
            schemas[key] = json.load(f)

    def match_schema(path):
        base = os.path.basename(path)
        if base == "benchmark.json":
            return "benchmark"
        for suffix, key in [("geometry.json", "geometry"), ("anchor.json", "anchor"),
                            ("grid.json", "occupancy_grid"), ("path.json", "path"),
                            ("scene.json", "scene"), ("ikd_map.json", "ikd_map_stats")]:
            if base.endswith(suffix):
                return key
        return None

    json_files = sorted(glob.glob(os.path.join(out_dir, "**", "*.json"), recursive=True))
    json_files.append(os.path.join(root, "benchmark.json"))
    json_files = sorted(set(json_files))
    loaded = {}
    for path in json_files:
        rel = os.path.relpath(path, root)
        key = match_schema(path)
        if key is None:
            continue
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
        except Exception as e:  # noqa: BLE001
            rep.check(False, f"{rel}: valid JSON", str(e))
            continue
        loaded[rel] = (key, data)
        errs = validate_schema(data, schemas[key])
        rep.check(len(errs) == 0, f"{rel}: matches {key} schema", "; ".join(errs[:4]))

    # ---- cross-field invariants ---------------------------------------------
    by_rel = loaded
    for rel, (key, d) in by_rel.items():
        base = os.path.basename(rel)
        prefix = base.replace("_geometry.json", "").replace("_anchor.json", "").replace(
            "_grid.json", "").replace("_path.json", "").replace("_scene.json", "").replace(
            "_ikd_map.json", "")
        if key == "geometry":
            total = sum(p["inlier_count"] for p in d["planes"])
            rep.check(total + d["residual_count"] == d["input_point_count"],
                      f"{rel}: plane inliers + residual == input points",
                      f"{total}+{d['residual_count']}!={d['input_point_count']}")
            rep.check(len(d["residual_points"]) == d["residual_count"] and
                      len(d["residual_indices"]) == d["residual_count"],
                      f"{rel}: residual arrays consistent")
            ok_norm = all(abs(norm(p["normal"]) - 1.0) < 1e-7 for p in d["planes"])
            rep.check(ok_norm, f"{rel}: plane normals unit length")
            ok_line = all(abs(norm(l["direction"]) - 1.0) < 1e-7 and
                          abs(norm(sub(l["end"], l["start"])) - l["length"]) < 1e-6
                          for l in d["lines"])
            rep.check(ok_line, f"{rel}: line directions unit and length == |end-start|")
            rep.check(d["summary"]["plane_count"] == len(d["planes"]) and
                      d["summary"]["line_count"] == len(d["lines"]) and
                      d["summary"]["residual_count"] == d["residual_count"],
                      f"{rel}: summary counts match arrays")
        elif key == "anchor":
            rep.check(d["available"] == (d["ground_available"] and d["scale_available"] and d["frame_usable"]),
                      f"{rel}: available == ground & scale & frame_usable")
            rep.check(d["metric"] == d["scale_available"],
                      f"{rel}: metric == scale_available")
            rep.check((not d["scale_available"]) or d["scale_m_per_unit"] > 0.0,
                      f"{rel}: scale positive when scale_available")
            rep.check((d["metric"] and d["cell_m"] > 0) or ((not d["metric"]) and d["cell_m"] == 0.0),
                      f"{rel}: cell_m > 0 iff metric")
            rep.check(d["cell_units"] > 0.0, f"{rel}: cell_units positive")
            u, v, up = d["u_axis"], d["v_axis"], d["up_axis"]
            rep.check(abs(norm(u) - 1) < 1e-7 and abs(norm(v) - 1) < 1e-7 and
                      abs(norm(up) - 1) < 1e-7 and
                      norm(sub(cross(u, v), up)) < 1e-6 and abs(dot(u, up)) < 1e-7 and
                      abs(dot(v, up)) < 1e-7,
                      f"{rel}: u,v,up orthonormal right-handed (u x v = up)")
            if d["ground_available"] and d["ground_plane"] is not None:
                gp = d["ground_plane"]
                plane_err = abs(dot(gp["normal"], d["ground_anchor_point"]) + gp["d"])
                rep.check(plane_err < 2e-5, f"{rel}: ground_anchor_point lies on ground plane",
                          f"|n.o+d|={plane_err:.2e}")
                up_dot = dot(gp["normal"], up)
                rep.check(up_dot > 0.90,
                          f"{rel}: ground normal points to +up side (n.up={up_dot:.4f})")
                # The grid frame is horizontal in the caller's up frame; for a
                # tilted ground plane (e.g. manual hypothesis on real map) the
                # grid_origin corners need not lie exactly on that plane.
            if d["mode"] == "relative_unscaled_projection":
                rep.check((not d["available"]) and (not d["metric"]) and
                          (not d["gravity_aligned"]) and d["frame_usable"],
                          f"{rel}: relative mode is non-metric and non-gravity")
        elif key == "occupancy_grid":
            rep.check(len(d["cells"]) == d["cols"] * d["rows"],
                      f"{rel}: cells length == cols*rows")
            cnt = [d["cells"].count(i) for i in (0, 1, 2)]
            rep.check(cnt == [d["stats"]["unknown_cells"], d["stats"]["free_cells"],
                              d["stats"]["occupied_cells"]],
                      f"{rel}: stats counts match cell states", str(cnt))
            rep.check(cnt[0] + cnt[1] + cnt[2] == d["cols"] * d["rows"],
                      f"{rel}: cell state counts sum to grid size")
            rep.check(len(d["ascii"]) == d["rows"] and
                      all(len(r) == d["cols"] for r in d["ascii"]),
                      f"{rel}: ascii dimension matches rows x cols")
            rep.check((d["metric"] and d["cell_m"] > 0) or ((not d["metric"]) and d["cell_m"] == 0.0),
                      f"{rel}: grid cell_m consistency")
        elif key == "path":
            grid_path = os.path.join(os.path.dirname(os.path.join(root, rel)),
                                     base.replace("_path.json", "_grid.json"))
            if d["reached"]:
                rep.check(len(d["cells"]) == len(d["world_points"]) and len(d["cells"]) > 0,
                          f"{rel}: reached path has matching cells/world_points")
                rep.check(d["cells"][0] == d["start_cell"] and d["cells"][-1] == d["goal_cell"],
                          f"{rel}: path endpoints match start/goal cells")
                rep.check(not d["metric"] or d["path_length_m"] > 0.0,
                          f"{rel}: metric path has positive length in metres")
                if not d["metric"]:
                    rep.check(d["path_length_m"] == 0.0,
                              f"{rel}: non-metric path has path_length_m == 0")
                if os.path.exists(grid_path):
                    grid = loaded.get(os.path.relpath(grid_path, root), (None, None))[1]
                    if grid is not None:
                        ok = all(0 <= c[0] < grid["cols"] and 0 <= c[1] < grid["rows"]
                                 and grid["cells"][c[1] * grid["cols"] + c[0]] != 2
                                 for c in d["cells"])
                        rep.check(ok, f"{rel}: all path cells in-bounds and non-occupied in {os.path.basename(grid_path)}")
                        rep.check(not d["reached"] or abs(d["path_length_cells"] -
                                  sum(math.sqrt(2.0) if (abs(d["cells"][k][0] - d["cells"][k - 1][0]) == 1 and
                                                         abs(d["cells"][k][1] - d["cells"][k - 1][1]) == 1) else 1.0
                                      for k in range(1, len(d["cells"])))) < 1e-6,
                                  f"{rel}: path_length_cells equals step sum")
                        rep.check(not d["reached"] or d["smoothed_length_units"] <= d["path_length_units"] + 1e-6,
                                  f"{rel}: smoothed path no longer than raw")
        elif key == "benchmark":
            ns = [r["N"] for r in d["knn20"]]
            rep.check(ns == [5000, 20000, 50000, 100000], f"benchmark: Ns == 5k/20k/50k/100k", str(ns))
            rep.check(all(r["knn20"]["mismatches"] == 0 and r["radius"]["mismatches"] == 0 for r in d["knn20"]),
                      "benchmark: zero tree-vs-brute mismatches for kNN and radius at every N")
            rep.check(all(r["knn20"]["speedup_mean"] > 1.0 for r in d["knn20"]),
                      "benchmark: tree kNN20 faster than brute force at every N")
            rep.check([r["knn20"]["speedup_mean"] for r in d["knn20"]] ==
                      sorted(r["knn20"]["speedup_mean"] for r in d["knn20"]),
                      "benchmark: kNN speedup grows monotonically with N")
            rep.check(all(r["insert_ns_per_point"] > 0 and r["knn20"]["tree_p95_ms"] > 0 for r in d["knn20"]),
                      "benchmark: positive insert/query timings")
            v = d["incremental_voxel_dedup"]
            rep.check(v["total_inserted"] + v["total_duplicates"] == v["total_input"] and
                      v["active_points"] == v["total_inserted"],
                      "benchmark: voxel dedup totals consistent (inserted+duplicates==input, active==inserted)")
        elif key == "ikd_map_stats":
            rep.check(d["valid"] is True and d["inserted"] + d["duplicate_voxels"] == d["input_points"] and
                      d["active_points"] == d["inserted"],
                      f"{rel}: ikd map stats consistent")

    # ---- explicit expectations for the checked-in real / synthetic artifacts ----
    real_anchor = loaded.get("out/real_map_anchor.json", (None, None))[1]
    if real_anchor is not None:
        rep.check(real_anchor["available"] is False and real_anchor["ground_available"] is False and
                  real_anchor["scale_available"] is False and
                  real_anchor["mode"] == "relative_unscaled_projection",
                  "REAL default anchor: available=false, no fabricated gravity/ground/scale")
        rep.check("no gravity" in real_anchor["reason"] and "no metric scale anchor" in real_anchor["reason"],
                  "REAL default anchor: explicit no-gravity / no-scale reasons")
    real_geom = loaded.get("out/real_map_geometry.json", (None, None))[1]
    if real_geom is not None:
        rep.check(real_geom["planes"] and real_geom["input_point_count"] == 600,
                  "REAL geometry: 600-point map with planes reported", f"planes={len(real_geom['planes'])}")
    real_path = loaded.get("out/real_map_path.json", (None, None))[1]
    if real_path is not None:
        rep.check(real_path["metric"] is False and real_path["path_length_m"] == 0.0,
                  "REAL relative path: metric=false, path_length_m=0")
    room_anchor = loaded.get("out/synthetic_room_anchor.json", (None, None))[1]
    if room_anchor is not None:
        rep.check(room_anchor["available"] and room_anchor["ground_available"] and
                  room_anchor["scale_available"] and room_anchor["gravity_aligned"] and
                  room_anchor["mode"] == "gravity_height" and
                  0.97 < room_anchor["scale_m_per_unit"] < 1.03,
                  "synthetic room anchor: metric gravity_height, scale ~1.0")
    nav_path = loaded.get("out/synthetic_nav_path.json", (None, None))[1]
    if nav_path is not None:
        rep.check(nav_path["reached"] and nav_path["status"] == "ok" and nav_path["metric"] and
                  nav_path["path_length_m"] > 7.0 and nav_path["expanded"] > 20,
                  "synthetic nav path: reached metric detour (>7 m)")
    manual_anchor = loaded.get("out/manual_hypothesis/real_map_anchor.json", (None, None))[1]
    if manual_anchor is not None:
        rep.check(manual_anchor["available"] and manual_anchor["ground_available"] and
                  manual_anchor["scale_available"],
                  "manual-hypothesis real anchor: available with caller-supplied up+H (clearly labelled manual)")
        rep.check("CALLER-SUPPLIED" in manual_anchor.get("note", ""),
                  "manual-hypothesis anchor note clearly states caller-supplied up, not measured gravity")

    print("\n==================== SPATIAL OUTPUT VALIDATION SUMMARY ====================")
    print(f"TOTAL CHECKS: {rep.passed + rep.failed}")
    print(f"PASS: {rep.passed}")
    print(f"FAIL: {rep.failed}")
    if rep.failures:
        print("Failed checks:")
        for f in rep.failures:
            print("  -", f)
    print("RESULT: " + ("PASS" if rep.failed == 0 else "FAIL"))
    return 0 if rep.failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
