#!/usr/bin/env python3
"""Verify C++ embedded COCO-80 labels (dumped by `yolo_cli labels`) match labels_coco80_zh.json."""
import json
import os
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    cli = os.path.join(ROOT, "build", "yolo_cli")
    dump_path = os.path.join(ROOT, "results", "labels_cpp_dump.json")
    os.makedirs(os.path.dirname(dump_path), exist_ok=True)
    subprocess.run([cli, "labels", "--out", dump_path], check=True)
    with open(dump_path, "r", encoding="utf-8") as f:
        cpp = json.load(f)
    with open(os.path.join(ROOT, "labels_coco80_zh.json"), "r", encoding="utf-8") as f:
        asset = json.load(f)
    assert len(cpp["labels"]) == 80 and len(asset["labels"]) == 80
    mismatches = []
    for a, b in zip(cpp["labels"], asset["labels"]):
        if (a["id"], a["en"], a["zh"]) != (b["id"], b["en"], b["zh"]):
            mismatches.append((a, b))
    print(f"labels compared: {len(cpp['labels'])}; mismatches: {len(mismatches)}")
    if mismatches:
        for a, b in mismatches[:5]:
            print("  C++:", a, "JSON:", b)
        return 1
    indoor = asset["indoor_common_ids"]
    print(f"indoor_common_ids: {len(indoor)} classes: {indoor}")
    print("OK: C++ labels == labels_coco80_zh.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
