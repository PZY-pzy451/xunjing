#!/usr/bin/env python3
"""Write the JSON Schema (draft-07) files for spatial_map host outputs.

Usage: python3 scripts/make_schemas.py [--dir schemas]
The schemas describe the JSON emitted by tools/spatial_demo.cpp and
tools/bench_ikd.cpp.  scripts/validate_outputs.py validates the generated
artifacts against these schemas and extra cross-field invariants.
"""

import argparse
import json
import os


def obj(required, properties, **kw):
    d = {"type": "object", "required": required, "properties": properties}
    d.update(kw)
    return d


def vec(n):
    return {"type": "array", "items": {"type": "number"}, "minItems": n, "maxItems": n}


def num(minimum=None, maximum=None):
    d = {"type": "number"}
    if minimum is not None:
        d["minimum"] = minimum
    if maximum is not None:
        d["maximum"] = maximum
    return d


def integer(minimum=None):
    d = {"type": "integer"}
    if minimum is not None:
        d["minimum"] = minimum
    return d


DRAFT = "http://json-schema.org/draft-07/schema#"


def plane_schema():
    return obj(
        ["id", "normal", "d", "centroid", "extent_min", "extent_max", "inlier_count",
         "inlier_ratio", "rms", "orientation", "inlier_indices"],
        {
            "id": integer(0),
            "normal": vec(3),
            "d": num(),
            "centroid": vec(3),
            "extent_min": vec(3),
            "extent_max": vec(3),
            "inlier_count": integer(0),
            "inlier_ratio": num(0.0, 1.0),
            "rms": num(0.0),
            "orientation": {"type": "string", "enum": ["horizontal", "vertical", "slanted", "unknown"]},
            "inlier_indices": {"type": "array", "items": integer(0)},
        },
    )


def line_schema():
    return obj(
        ["id", "point", "direction", "start", "end", "inlier_count", "length", "rms", "inlier_indices"],
        {
            "id": integer(0),
            "point": vec(3),
            "direction": vec(3),
            "start": vec(3),
            "end": vec(3),
            "inlier_count": integer(0),
            "length": num(0.0),
            "rms": num(0.0),
            "inlier_indices": {"type": "array", "items": integer(0)},
        },
    )


def geometry_schema():
    return {
        "$schema": DRAFT,
        "$id": "xunjing.spatial.geometry.v1",
        "title": "Xunjing spatial geometry output (planes/lines/residuals)",
        **obj(
            ["schema", "schema_version", "dataset", "input_point_count", "plane_parameters",
             "planes", "line_parameters", "lines", "residual_count", "residual_indices",
             "residual_points", "summary"],
            {
                "schema": {"const": "xunjing.spatial.geometry.v1"},
                "schema_version": {"type": "string"},
                "dataset": {"type": "string"},
                "input_path": {"type": "string"},
                "note": {"type": "string"},
                "units": {"type": "string"},
                "input_point_count": integer(0),
                "plane_parameters": {"type": "object"},
                "planes": {"type": "array", "items": plane_schema()},
                "line_parameters": {"type": "object"},
                "lines": {"type": "array", "items": line_schema()},
                "residual_count": integer(0),
                "residual_indices": {"type": "array", "items": integer(0)},
                "residual_points": {"type": "array", "items": vec(3)},
                "line_residual_count": integer(0),
                "summary": obj(
                    ["plane_count", "line_count", "plane_inlier_total", "residual_count",
                     "residual_ratio", "hypotheses_plane", "hypotheses_line"],
                    {
                        "plane_count": integer(0),
                        "line_count": integer(0),
                        "plane_inlier_total": integer(0),
                        "residual_count": integer(0),
                        "residual_ratio": num(0.0, 1.0),
                        "hypotheses_plane": integer(0),
                        "hypotheses_line": integer(0),
                    },
                ),
            },
        ),
    }


def anchor_schema():
    return {
        "$schema": DRAFT,
        "$id": "xunjing.spatial.anchor.v1",
        "title": "Xunjing spatial anchor / grid frame / mono scale output",
        **obj(
            ["schema", "schema_version", "dataset", "available", "ground_available",
             "scale_available", "metric", "gravity_aligned", "frame_usable", "mode",
             "gravity_source", "reason", "notes", "up_axis", "ground_plane_index",
             "manual_ground", "ground_plane", "reference_camera_position_unit",
             "ground_anchor_point", "grid_origin", "u_axis", "v_axis", "heading_world",
             "camera_height_units", "scale_m_per_unit", "cell_m", "cell_units",
             "grid_cols", "grid_rows", "normal_alignment", "ground_inlier_ratio",
             "ground_rms", "confidence", "confidence_note", "inputs"],
            {
                "schema": {"const": "xunjing.spatial.anchor.v1"},
                "schema_version": {"type": "string"},
                "dataset": {"type": "string"},
                "input_path": {"type": "string"},
                "note": {"type": "string"},
                "available": {"type": "boolean"},
                "ground_available": {"type": "boolean"},
                "scale_available": {"type": "boolean"},
                "metric": {"type": "boolean"},
                "gravity_aligned": {"type": "boolean"},
                "frame_usable": {"type": "boolean"},
                "mode": {"type": "string"},
                "gravity_source": {"type": "string"},
                "reason": {"type": "string"},
                "notes": {"type": "array", "items": {"type": "string"}},
                "up_axis": vec(3),
                "ground_plane_index": integer(),
                "manual_ground": {"type": "boolean"},
                "ground_plane": {"oneOf": [{"type": "null"}, plane_schema()]},
                "reference_camera_position_unit": vec(3),
                "ground_anchor_point": vec(3),
                "grid_origin": vec(3),
                "u_axis": vec(3),
                "v_axis": vec(3),
                "heading_world": vec(3),
                "camera_height_units": num(),
                "scale_m_per_unit": num(0.0),
                "cell_m": num(0.0),
                "cell_units": num(0.0),
                "grid_cols": integer(0),
                "grid_rows": integer(0),
                "normal_alignment": num(0.0, 1.0),
                "ground_inlier_ratio": num(0.0, 1.0),
                "ground_rms": num(0.0),
                "confidence": num(0.0, 1.0),
                "confidence_note": {"type": "string"},
                "inputs": {"type": "object"},
            },
        ),
    }


def grid_schema():
    return {
        "$schema": DRAFT,
        "$id": "xunjing.spatial.occupancy_grid.v1",
        "title": "Xunjing 2D occupancy / traversability grid",
        **obj(
            ["schema", "schema_version", "dataset", "status", "cols", "rows", "cell_units",
             "cell_m", "scale_m_per_unit", "metric", "gravity_aligned", "anchor_mode",
             "origin", "u_axis", "v_axis", "up_axis", "states", "cells", "ascii_legend",
             "ascii", "trajectory_cells", "stats", "options"],
            {
                "schema": {"const": "xunjing.spatial.occupancy_grid.v1"},
                "schema_version": {"type": "string"},
                "dataset": {"type": "string"},
                "note": {"type": "string"},
                "status": {"type": "string"},
                "cols": integer(0),
                "rows": integer(0),
                "cell_units": num(0.0),
                "cell_m": num(0.0),
                "scale_m_per_unit": num(0.0),
                "metric": {"type": "boolean"},
                "gravity_aligned": {"type": "boolean"},
                "anchor_mode": {"type": "string"},
                "origin": vec(3),
                "u_axis": vec(3),
                "v_axis": vec(3),
                "up_axis": vec(3),
                "states": {"type": "object"},
                "cells": {"type": "array", "items": {"type": "integer", "enum": [0, 1, 2]}},
                "ascii_legend": {"type": "object"},
                "ascii": {"type": "array", "items": {"type": "string"}},
                "trajectory_cells": {"type": "array", "items": vec(2)},
                "stats": obj(
                    ["input_points", "obstacle_points_used", "ground_points_used",
                     "points_outside_bounds", "trajectory_cells", "dilated_cells",
                     "free_cells", "occupied_cells", "unknown_cells"],
                    {
                        "input_points": integer(0),
                        "obstacle_points_used": integer(0),
                        "ground_points_used": integer(0),
                        "points_outside_bounds": integer(0),
                        "trajectory_cells": integer(0),
                        "dilated_cells": integer(0),
                        "free_cells": integer(0),
                        "occupied_cells": integer(0),
                        "unknown_cells": integer(0),
                    },
                ),
                "options": {"type": "object"},
            },
        ),
    }


def path_schema():
    return {
        "$schema": DRAFT,
        "$id": "xunjing.spatial.path.v1",
        "title": "Xunjing A* 2D grid path output",
        **obj(
            ["schema", "schema_version", "dataset", "reached", "status", "message",
             "start_world", "goal_world", "start_cell", "goal_cell", "cells",
             "world_points", "path_length_cells", "path_length_units", "path_length_m",
             "path_cost", "expanded", "metric", "smoothed_world_points",
             "smoothed_length_units", "smoothed_length_m", "options"],
            {
                "schema": {"const": "xunjing.spatial.path.v1"},
                "schema_version": {"type": "string"},
                "dataset": {"type": "string"},
                "note": {"type": "string"},
                "reached": {"type": "boolean"},
                "status": {"type": "string"},
                "message": {"type": "string"},
                "start_world": vec(3),
                "goal_world": vec(3),
                "start_cell": vec(2),
                "goal_cell": vec(2),
                "cells": {"type": "array", "items": vec(2)},
                "world_points": {"type": "array", "items": vec(3)},
                "path_length_cells": num(0.0),
                "path_length_units": num(0.0),
                "path_length_m": num(0.0),
                "path_cost": num(0.0),
                "expanded": integer(0),
                "metric": {"type": "boolean"},
                "smoothed_world_points": {"type": "array", "items": vec(3)},
                "smoothed_length_units": num(0.0),
                "smoothed_length_m": num(0.0),
                "options": {"type": "object"},
            },
        ),
    }


def benchmark_schema():
    knn_item = obj(
        ["N", "seed", "insert_ms", "insert_ns_per_point", "insert_batch_size",
         "insert_batch_mean_ms", "height", "rebuilds", "rebuilds_balance",
         "stored_nodes", "tree_node_bytes", "tree_memory_mb", "vector_memory_mb",
         "knn20", "radius"],
        {
            "N": integer(1),
            "seed": integer(0),
            "insert_ms": num(0.0),
            "insert_ns_per_point": num(0.0),
            "insert_batch_size": integer(1),
            "insert_batch_mean_ms": num(0.0),
            "height": integer(1),
            "rebuilds": integer(0),
            "rebuilds_balance": integer(0),
            "stored_nodes": integer(1),
            "tree_node_bytes": integer(1),
            "tree_memory_mb": num(0.0),
            "vector_memory_mb": num(0.0),
            "knn20": obj(
                ["k", "queries", "tree_mean_ms", "tree_p50_ms", "tree_p95_ms", "brute_mean_ms",
                 "brute_p50_ms", "brute_p95_ms", "speedup_mean", "speedup_p95", "mismatches"],
                {
                    "k": integer(1),
                    "queries": integer(1),
                    "tree_mean_ms": num(0.0),
                    "tree_p50_ms": num(0.0),
                    "tree_p95_ms": num(0.0),
                    "brute_mean_ms": num(0.0),
                    "brute_p50_ms": num(0.0),
                    "brute_p95_ms": num(0.0),
                    "speedup_mean": num(0.0),
                    "speedup_p95": num(0.0),
                    "mismatches": {"type": "integer", "const": 0},
                },
            ),
            "radius": obj(
                ["radius", "queries", "tree_mean_ms", "tree_p95_ms", "brute_mean_ms",
                 "brute_p95_ms", "speedup_mean", "mismatches"],
                {
                    "radius": num(0.0),
                    "queries": integer(1),
                    "tree_mean_ms": num(0.0),
                    "tree_p95_ms": num(0.0),
                    "brute_mean_ms": num(0.0),
                    "brute_p95_ms": num(0.0),
                    "speedup_mean": num(0.0),
                    "mismatches": {"type": "integer", "const": 0},
                },
            ),
        },
    )
    return {
        "$schema": DRAFT,
        "$id": "xunjing.spatial.benchmark.v1",
        "title": "Xunjing ikd-Tree incremental map benchmark",
        **obj(
            ["schema", "schema_version", "compiler", "build", "method", "knn20",
             "incremental_voxel_dedup", "notes"],
            {
                "schema": {"const": "xunjing.spatial.benchmark.v1"},
                "schema_version": {"type": "string"},
                "compiler": {"type": "string"},
                "build": {"type": "string"},
                "method": {"type": "object"},
                "knn20": {"type": "array", "minItems": 3, "items": knn_item},
                "incremental_voxel_dedup": obj(
                    ["voxel_size", "frames", "points_per_frame", "total_input", "total_inserted",
                     "total_duplicates", "dedup_ratio", "active_points", "total_ms",
                     "ms_per_frame", "ns_per_input_point", "per_frame"],
                    {
                        "voxel_size": num(0.0),
                        "frames": integer(1),
                        "points_per_frame": integer(1),
                        "total_input": integer(1),
                        "total_inserted": integer(0),
                        "total_duplicates": integer(0),
                        "dedup_ratio": num(0.0, 1.0),
                        "active_points": integer(0),
                        "total_ms": num(0.0),
                        "ms_per_frame": num(0.0),
                        "ns_per_input_point": num(0.0),
                        "per_frame": {"type": "array"},
                    },
                ),
                "notes": {"type": "array", "items": {"type": "string"}},
            },
        ),
    }


def ikd_map_stats_schema():
    return {
        "$schema": DRAFT,
        "$id": "xunjing.spatial.ikd_map_stats.v1",
        "title": "Xunjing IncrementalSpatialMap summary stats",
        **obj(
            ["schema", "dataset", "voxel_size", "input_points", "inserted",
             "duplicate_voxels", "elapsed_ms", "active_points", "stored_nodes", "height",
             "valid", "rebuilds"],
            {
                "schema": {"const": "xunjing.spatial.ikd_map_stats.v1"},
                "dataset": {"type": "string"},
                "voxel_size": num(0.0),
                "voxel_note": {"type": "string"},
                "input_points": integer(1),
                "inserted": integer(0),
                "duplicate_voxels": integer(0),
                "elapsed_ms": num(0.0),
                "active_points": integer(0),
                "stored_nodes": integer(0),
                "height": integer(0),
                "valid": {"type": "boolean"},
                "rebuilds": integer(0),
                "knn20_returned": integer(0),
                "knn20_visited": integer(0),
                "knn20_pruned": integer(0),
            },
        ),
    }


def scene_schema():
    return {
        "$schema": DRAFT,
        "$id": "xunjing.spatial.scene.v1",
        "title": "Xunjing spatial scene snapshot (for visualisation)",
        **obj(
            ["schema", "dataset", "units"],
            {
                "schema": {"const": "xunjing.spatial.scene.v1"},
                "dataset": {"type": "string"},
                "units": {"type": "string"},
                "input_path": {"type": "string"},
                "name": {"type": "string"},
                "source": {"type": "string"},
                "scale_is_metric": {"type": "boolean"},
                "camera_position": vec(3),
                "camera_forward": vec(3),
                "gravity_up": vec(3),
                "camera_height_m": num(),
                "start_world": vec(3),
                "goal_world": vec(3),
                "points": {"type": "array", "items": vec(3)},
                "map_points": {"type": "array", "items": vec(3)},
                "trajectory": {"type": "array", "items": vec(3)},
                "trajectory_forward": {"type": "array", "items": vec(3)},
                "semantic_points": {"type": "array", "items": vec(3)},
                "object_centers": {"type": "array", "items": vec(3)},
            },
        ),
    }


SCHEMAS = {
    "geometry.schema.json": geometry_schema,
    "anchor.schema.json": anchor_schema,
    "occupancy_grid.schema.json": grid_schema,
    "path.schema.json": path_schema,
    "benchmark.schema.json": benchmark_schema,
    "ikd_map_stats.schema.json": ikd_map_stats_schema,
    "scene.schema.json": scene_schema,
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default="schemas")
    args = ap.parse_args()
    os.makedirs(args.dir, exist_ok=True)
    for name, fn in SCHEMAS.items():
        path = os.path.join(args.dir, name)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(fn(), f, ensure_ascii=False, indent=2)
            f.write("\n")
        print("wrote", path)
    index = {
        "schema": "xunjing.spatial.schema_index.v1",
        "schemas": {
            "geometry": "geometry.schema.json",
            "anchor": "anchor.schema.json",
            "occupancy_grid": "occupancy_grid.schema.json",
            "path": "path.schema.json",
            "benchmark": "benchmark.schema.json",
            "ikd_map_stats": "ikd_map_stats.schema.json",
            "scene": "scene.schema.json",
        },
        "matching": {
            "out/*geometry.json": "geometry",
            "out/*anchor.json": "anchor",
            "out/*grid.json": "occupancy_grid",
            "out/*path.json": "path",
            "out/*scene.json": "scene",
            "out/*ikd_map.json": "ikd_map_stats",
            "benchmark.json": "benchmark",
        },
    }
    with open(os.path.join(args.dir, "index.json"), "w", encoding="utf-8") as f:
        json.dump(index, f, ensure_ascii=False, indent=2)
        f.write("\n")
    print("wrote", os.path.join(args.dir, "index.json"))


if __name__ == "__main__":
    main()
