#!/usr/bin/env python3
"""Generate labels_coco80_zh.json (English + Chinese COCO-80 labels for Android UI).

The C++ detector embeds the same tables (include/xunjing/semantic/yolo_detector.hpp +
src/yolo_detector.cpp); this JSON is the asset for Kotlin/Java UI layers and is
cross-checked against the C++ output by scripts/check_labels.py.
"""
import json
import os

EN = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat",
    "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack",
    "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball",
    "kite", "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket",
    "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
    "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair",
    "couch", "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator",
    "book", "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush",
]
ZH = [
    "人", "自行车", "汽车", "摩托车", "飞机", "公交车", "火车", "卡车", "船",
    "交通信号灯", "消防栓", "停车标志", "停车计时器", "长椅", "鸟", "猫",
    "狗", "马", "羊", "牛", "大象", "熊", "斑马", "长颈鹿", "背包",
    "雨伞", "手提包", "领带", "行李箱", "飞盘", "滑雪板", "单板滑雪板", "运动球",
    "风筝", "棒球棒", "棒球手套", "滑板", "冲浪板", "网球拍",
    "瓶子", "红酒杯", "杯子", "叉子", "刀", "勺子", "碗", "香蕉", "苹果",
    "三明治", "橙子", "西兰花", "胡萝卜", "热狗", "披萨", "甜甜圈", "蛋糕", "椅子",
    "沙发", "盆栽", "床", "餐桌", "马桶", "电视", "笔记本电脑", "鼠标",
    "遥控器", "键盘", "手机", "微波炉", "烤箱", "烤面包机", "水槽", "冰箱",
    "书", "时钟", "花瓶", "剪刀", "泰迪熊", "吹风机", "牙刷",
]
# COCO-80 class ids commonly seen in indoor / warehouse scenes.
INDOOR_COMMON = {
    "person", "backpack", "umbrella", "handbag", "suitcase", "bottle", "wine glass", "cup",
    "fork", "knife", "spoon", "bowl", "chair", "couch", "potted plant", "bed", "dining table",
    "toilet", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave", "oven",
    "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
    "hair drier", "toothbrush",
}

assert len(EN) == 80 and len(ZH) == 80, (len(EN), len(ZH))
assert len(set(EN)) == 80

out = {
    "schema": "xunjing.semantic.labels_coco80/1",
    "dataset": "COCO 2017 detection (80 object classes)",
    "languages": ["en", "zh-CN"],
    "note": (
        "English names follow the canonical COCO-80 class order (class_id 0..79). "
        "Chinese labels are display translations for the xunjing semantic map MVP. "
        "Class ids match the model output channel order of the bundled YOLOv8n ONNX. "
        "Model weights are AGPL-3.0 (Ultralytics); label text and dataset annotations are not part of the model."
    ),
    "indoor_common_ids": [i for i, n in enumerate(EN) if n in INDOOR_COMMON],
    "labels": [
        {"id": i, "en": EN[i], "zh": ZH[i], "indoor_common": EN[i] in INDOOR_COMMON}
        for i in range(80)
    ],
}

if __name__ == "__main__":
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    path = os.path.join(root, "labels_coco80_zh.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=2)
        f.write("\n")
    print("wrote", path, "classes=", len(out["labels"]), "indoor_common=", len(out["indoor_common_ids"]))
