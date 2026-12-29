"""Shared mappings for the v3 indoor model comparison.

TAXONOMY: unified indoor semantic taxonomy used ONLY for the same-data comparison
between the old COCO-80 YOLOv8n and the new OIV7 YOLOv8n-oiv7. Both models' native
labels and the OIV7 GT annotations are mapped into these categories; duplicates that
map to the same category are merged by class-aware NMS (IoU 0.6). This avoids the
OIV7 multi-label overlap problem (e.g. Person + Man + Woman on the same box) while
still separating semantically distinct objects (chair vs couch vs table, ...).
'common' marks classes that the COCO-80 baseline can in principle detect (both models
support them), so a common-subset mAP can be reported separately.
"""

TAXONOMY = [
    # key, zh, OIV7 class names, COCO-80 class names, common?
    ("person", "人", ["Person", "Man", "Woman", "Boy", "Girl"], ["person"], True),
    ("chair", "椅子", ["Chair"], ["chair"], True),
    ("couch_sofa", "沙发", ["Couch", "Loveseat", "Sofa bed", "Studio couch"], ["couch"], True),
    ("table", "桌子/餐桌/茶几", ["Table", "Coffee table", "Kitchen & dining room table"], ["dining table"], True),
    ("desk", "书桌", ["Desk"], [], False),
    ("bed", "床", ["Bed", "Infant bed"], ["bed"], True),
    ("cabinet_shelf", "柜子/书架/架子", ["Cabinetry", "Cupboard", "Wardrobe", "Shelf", "Bookcase",
                                       "Bathroom cabinet", "Chest of drawers", "Filing cabinet",
                                       "Closet", "Drawer"], [], False),
    ("tv_monitor", "电视/显示器", ["Television", "Computer monitor"], ["tv"], True),
    ("laptop", "笔记本电脑", ["Laptop"], ["laptop"], True),
    ("keyboard", "键盘", ["Computer keyboard"], ["keyboard"], True),
    ("mouse", "鼠标", ["Computer mouse"], ["mouse"], True),
    ("phone_remote", "手机/遥控器", ["Mobile phone", "Telephone", "Corded phone", "Remote control"],
     ["cell phone", "remote"], True),
    ("bottle", "瓶子", ["Bottle"], ["bottle"], True),
    ("cup_mug", "杯子/马克杯", ["Mug", "Coffee cup"], ["cup"], True),
    ("wine_glass", "红酒杯", ["Wine glass"], ["wine glass"], True),
    ("plate_bowl", "盘子/碗", ["Plate", "Bowl", "Saucer", "Platter"], ["bowl"], True),
    ("utensils", "刀叉勺/餐具", ["Fork", "Knife", "Spoon", "Kitchen knife", "Chopsticks", "Ladle",
                              "Spatula", "Whisk"], ["fork", "knife", "spoon"], True),
    ("book", "书", ["Book"], ["book"], True),
    ("potted_plant", "盆栽/植物", ["Houseplant", "Flowerpot", "Plant", "Flower"], ["potted plant"], True),
    ("vase", "花瓶", ["Vase"], ["vase"], True),
    ("sink", "水槽", ["Sink"], ["sink"], True),
    ("bathtub_shower", "浴缸/淋浴", ["Bathtub", "Shower", "Jacuzzi"], [], False),
    ("toilet", "马桶", ["Toilet", "Bidet"], ["toilet"], True),
    ("refrigerator", "冰箱", ["Refrigerator"], ["refrigerator"], True),
    ("microwave_oven", "微波炉/烤箱/灶", ["Microwave oven", "Oven", "Gas stove", "Toaster"],
     ["microwave", "oven", "toaster"], True),
    ("box", "盒子", ["Box"], [], False),
    ("door", "门", ["Door"], [], False),
    ("window", "窗户", ["Window"], [], False),
    ("lamp", "台灯", ["Lamp"], [], False),
    ("clock", "时钟", ["Clock", "Wall clock", "Digital clock", "Alarm clock"], ["clock"], True),
    ("pillow", "枕头", ["Pillow"], [], False),
    ("curtain", "窗帘", ["Curtain", "Window blind"], [], False),
    ("towel", "毛巾", ["Towel"], [], False),
    ("toy", "玩具/玩偶", ["Teddy bear", "Toy", "Doll"], ["teddy bear"], True),
    ("picture_frame", "相框/海报", ["Picture frame", "Poster"], [], False),
    ("mirror", "镜子", ["Mirror"], [], False),
    ("stairs", "楼梯", ["Stairs"], [], False),
    ("fireplace", "壁炉", ["Fireplace"], [], False),
    ("whiteboard", "白板", ["Whiteboard"], [], False),
    ("bag_luggage", "包/行李箱", ["Backpack", "Handbag", "Suitcase", "Briefcase", "Luggage and bags"],
     ["backpack", "handbag", "suitcase"], True),
    ("umbrella", "雨伞", ["Umbrella"], ["umbrella"], True),
    ("candle", "蜡烛", ["Candle"], [], False),
]

TAX_KEYS = [t[0] for t in TAXONOMY]
TAX_ZH = {t[0]: t[1] for t in TAXONOMY}
TAX_COMMON = {t[0]: t[4] for t in TAXONOMY}

# ---- OIV7 -> COCO-80 mapping for evaluating OIV7 on COCO80-labelled data ----
# Only semantically defensible mappings; multiple OIV7 classes may map to one COCO
# class and are merged with class-aware NMS IoU 0.7 before COCO-80 evaluation.
OIV7_TO_COCO80 = {
    "Person": "person", "Man": "person", "Woman": "person", "Boy": "person", "Girl": "person",
    "Bicycle": "bicycle", "Car": "car", "Motorcycle": "motorcycle", "Airplane": "airplane",
    "Bus": "bus", "Train": "train", "Truck": "truck", "Boat": "boat",
    "Traffic light": "traffic light", "Fire hydrant": "fire hydrant", "Stop sign": "stop sign",
    "Parking meter": "parking meter", "Bench": "bench", "Bird": "bird", "Cat": "cat", "Dog": "dog",
    "Horse": "horse", "Sheep": "sheep", "Cow": "cow", "Elephant": "elephant", "Bear": "bear",
    "Zebra": "zebra", "Giraffe": "giraffe", "Backpack": "backpack", "Umbrella": "umbrella",
    "Handbag": "handbag", "Tie": "tie", "Suitcase": "suitcase",
    "Flying disc": "frisbee", "Ski": "skis", "Snowboard": "snowboard", "Ball": "sports ball",
    "Kite": "kite", "Baseball bat": "baseball bat", "Baseball glove": "baseball glove",
    "Skateboard": "skateboard", "Surfboard": "surfboard", "Tennis racket": "tennis racket",
    "Bottle": "bottle", "Wine glass": "wine glass", "Mug": "cup", "Coffee cup": "cup",
    "Fork": "fork", "Knife": "knife", "Spoon": "spoon", "Bowl": "bowl", "Banana": "banana",
    "Apple": "apple", "Sandwich": "sandwich", "Orange": "orange", "Broccoli": "broccoli",
    "Carrot": "carrot", "Hot dog": "hot dog", "Pizza": "pizza", "Doughnut": "donut", "Cake": "cake",
    "Chair": "chair", "Couch": "couch", "Houseplant": "potted plant", "Flowerpot": "potted plant",
    "Bed": "bed", "Table": "dining table", "Kitchen & dining room table": "dining table",
    "Toilet": "toilet", "Television": "tv", "Computer monitor": "tv", "Laptop": "laptop",
    "Computer mouse": "mouse", "Remote control": "remote", "Computer keyboard": "keyboard",
    "Mobile phone": "cell phone", "Microwave oven": "microwave", "Oven": "oven", "Toaster": "toaster",
    "Sink": "sink", "Refrigerator": "refrigerator", "Book": "book", "Clock": "clock",
    "Wall clock": "clock", "Digital clock": "clock", "Alarm clock": "clock", "Vase": "vase",
    "Scissors": "scissors", "Teddy bear": "teddy bear", "Hair dryer": "hair drier",
    "Toothbrush": "toothbrush",
}


def build_maps():
    """Returns (tax_from_oiv7_name, tax_from_coco_name, tax_from_oiv7_id, tax_from_coco_id)."""
    oiv = {}
    coco = {}
    for key, zh, oiv_names, coco_names, common in TAXONOMY:
        for n in oiv_names:
            oiv[n] = key
        for n in coco_names:
            coco[n] = key
    return oiv, coco


if __name__ == "__main__":
    oiv, coco = build_maps()
    print("taxonomy classes:", len(TAXONOMY), "common:", sum(1 for t in TAXONOMY if t[4]))
    print("oiv7 names mapped:", len(oiv), "coco names mapped:", len(coco))
