#!/usr/bin/env python3
"""Build v3 labels + per-class fixed colors + semantic groups + indoor allowlists.

Outputs (UTF-8):
  labels/labels_oiv7_601_zh.json   id/en/zh/group/indoor/core/extended (+ legend)
  labels/class_colors.json         id -> fixed color (hex/rgb/argb), ARGB for Android, groups, allowlists
  class_colors.json                same file at repo root (Android-ready)
  labels/oiv7_allowlists.json      {"core":[...], "extended":[...]}
  labels/coco80_colors.json        COCO-80 fallback colors aligned to equivalent OIV7 semantic class
  include/xunjing/semantic/oiv7_labels.hpp  generated C++ tables (601 labels/group/color/indoor/core)
  include/xunjing/semantic/coco80_colors.hpp generated COCO-80 colors + mapping
  labels/legend_groups.json        Chinese legend groups with color family and class lists

Design:
  * Color is a pure deterministic function of (group, class id). Every one of the 601
    classes gets a UNIQUE hex color. Same class_id -> same color for 2D boxes, 3D
    points, object centers, legend and saved map JSON (App must look up by class_id).
  * Semantic group families follow the product spec: person red/orange, furniture
    blue/cyan, electronics purple/pink, tableware green, plant/decor lime,
    food yellow/amber, vehicle orange, animal teal-green, structure grey-blue,
    other neutral grey. Colors are checked for uniqueness and WCAG contrast against
    the dark map background (#0B1118; >= 4.0:1 target).
"""
import colorsys
import json
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import taxonomy as TAX

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DARK_BG = "#0B1118"

GROUPS = [
    # id, zh, color_family_zh, hue window (deg) or None for neutral, mode
    {"id": "person", "zh": "人物 / 服饰", "family": "红 / 橙红", "hue": (352, 374), "kind": "hue",
     "sat": (0.72, 0.94), "light": (0.58, 0.74)},
    {"id": "furniture", "zh": "家具 / 家居", "family": "青 / 蓝", "hue": (186, 232), "kind": "hue",
     "sat": (0.68, 0.92), "light": (0.56, 0.74)},
    {"id": "electronics", "zh": "电子 / 电器", "family": "紫 / 粉", "hue": (262, 318), "kind": "hue",
     "sat": (0.68, 0.94), "light": (0.58, 0.76)},
    {"id": "tableware", "zh": "餐具 / 容器", "family": "绿", "hue": (108, 145), "kind": "hue",
     "sat": (0.64, 0.92), "light": (0.52, 0.72)},
    {"id": "plant", "zh": "植物 / 装饰 / 文具", "family": "黄绿 lime", "hue": (68, 100), "kind": "hue",
     "sat": (0.68, 0.94), "light": (0.50, 0.68)},
    {"id": "food", "zh": "食品 / 饮品", "family": "黄 / 琥珀", "hue": (42, 60), "kind": "hue",
     "sat": (0.72, 0.96), "light": (0.52, 0.70)},
    {"id": "vehicle", "zh": "交通 / 载具", "family": "橙", "hue": (18, 34), "kind": "hue",
     "sat": (0.78, 0.96), "light": (0.54, 0.70)},
    {"id": "animal", "zh": "动物 / 自然", "family": "青绿", "hue": (152, 172), "kind": "hue",
     "sat": (0.62, 0.90), "light": (0.54, 0.74)},
    {"id": "structure", "zh": "建筑 / 门窗 / 卫浴", "family": "灰蓝", "hue": (204, 214), "kind": "hue",
     "sat": (0.28, 0.42), "light": (0.64, 0.80)},
    {"id": "other", "zh": "其他", "family": "中性灰", "hue": (0, 360), "kind": "grey",
     "sat": (0.04, 0.16), "light": (0.60, 0.86)},
]
GROUP_BY_ID = {g["id"]: g for g in GROUPS}

PERSON = {
    "Person", "Man", "Woman", "Boy", "Girl", "Clothing", "Shirt", "Trousers", "Dress", "Skirt",
    "Jeans", "Coat", "Jacket", "Suit", "Boot", "Footwear", "Sandal", "Hat", "Fedora", "Sun hat",
    "Cowboy hat", "Helmet", "Glove", "Scarf", "Tie", "Belt", "Glasses", "Sunglasses", "Watch",
    "Backpack", "Handbag", "Briefcase", "Suitcase", "Luggage and bags", "Umbrella", "Brassiere",
    "Sock", "Shorts", "Swimwear", "High heels", "Necklace", "Earrings", "Fashion accessory",
    "Human arm", "Human beard", "Human body", "Human ear", "Human eye", "Human face", "Human foot",
    "Human hair", "Human hand", "Human head", "Human leg", "Human mouth", "Human nose", "Diaper",
    "Swim cap", "Tie",
}
VEHICLE = {
    "Aircraft", "Airplane", "Ambulance", "Barge", "Bicycle", "Bicycle wheel", "Boat", "Bus", "Canoe",
    "Car", "Cart", "Golf cart", "Helicopter", "Jet ski", "Land vehicle", "Limousine", "Motorcycle",
    "Segway", "Snowmobile", "Snowplow", "Submarine", "Taxi", "Tire", "Train", "Truck", "Van",
    "Vehicle", "Watercraft", "Wheel", "Vehicle registration plate", "Auto part", "Bicycle helmet",
    "Motorcycle", "Bus", "Gondola", "Rocket", "Missile", "Tank", "Cannon",
}
FOOD = {
    "Apple", "Artichoke", "Bagel", "Baked goods", "Banana", "Beer", "Bell pepper", "Bread",
    "Broccoli", "Burrito", "Cabbage", "Cake", "Candy", "Cantaloupe", "Carrot", "Cheese", "Chicken",
    "Cocktail", "Coconut", "Coffee", "Cookie", "Cooking spray", "Cream", "Croissant", "Cucumber",
    "Dairy Product", "Dessert", "Drink", "Doughnut", "Egg (Food)", "Fast food", "French fries",
    "Fruit", "Garden Asparagus", "Grape", "Grapefruit", "Guacamole", "Hamburger", "Hot dog",
    "Ice cream", "Juice", "Lemon", "Mango", "Milk", "Muffin", "Mushroom", "Orange", "Pancake",
    "Pasta", "Pastry", "Peach", "Pear", "Pineapple", "Pizza", "Popcorn", "Potato", "Pretzel",
    "Pumpkin", "Radish", "Salad", "Sandwich", "Seafood", "Snack", "Squash (Plant)", "Strawberry",
    "Submarine sandwich", "Sushi", "Taco", "Tart", "Tea", "Tomato", "Vegetable", "Waffle",
    "Watermelon", "Winter melon", "Zucchini", "Common fig", "Pomegranate", "Honeycomb",
}
PLANT_DECOR = {
    "Christmas tree", "Common sunflower", "Flower", "Flowerpot", "Houseplant", "Lavender (Plant)",
    "Lily", "Maple", "Palm tree", "Plant", "Rose", "Tree", "Willow", "Candle", "Lantern", "Vase",
    "Sculpture", "Teddy bear", "Toy", "Doll", "Picture frame", "Poster", "Balloon",
    # books / stationery / small decor are grouped with decor (lime family)
    "Book", "Pen", "Ruler", "Stapler", "Scissors", "Calculator", "Envelope", "Whiteboard",
    "Office supplies", "Eraser", "Ring binder", "Pencil case", "Pencil sharpener", "Paper cutter",
    "Adhesive tape", "Tape",
}
TABLEWARE = {
    "Bottle", "Bottle opener", "Bowl", "Cake stand", "Can opener", "Chopsticks", "Cocktail shaker",
    "Coffee cup", "Container", "Cutting board", "Drinking straw", "Fork", "Frying pan", "Jug",
    "Kitchen knife", "Kitchen utensil", "Kitchenware", "Ladle", "Measuring cup", "Mixing bowl",
    "Mug", "Pitcher (Container)", "Plate", "Platter", "Salt and pepper shakers", "Saucer",
    "Serving tray", "Spatula", "Tableware", "Teapot", "Tin can", "Wok", "Whisk", "Wine glass",
    "Plastic bag", "Waste container", "Box", "Barrel", "Scale", "Kettle", "Bottle", "Pizza cutter",
    "Can opener", "Corkscrew", "Knife", "Spoon", "Fork", "Ladle", "Chopsticks",
}
ANIMAL = {
    "Alpaca", "Ant", "Antelope", "Armadillo", "Bat (Animal)", "Bear", "Bee", "Beetle", "Bird",
    "Blue jay", "Brown bear", "Bull", "Butterfly", "Camel", "Canary", "Carnivore", "Cat",
    "Caterpillar", "Cattle", "Centipede", "Cheetah", "Chicken", "Crab", "Crocodile", "Deer",
    "Dinosaur", "Dog", "Dolphin", "Dragonfly", "Duck", "Eagle", "Elephant", "Falcon", "Fish", "Fox",
    "Frog", "Giraffe", "Goat", "Goldfish", "Goose", "Hamster", "Harbor seal", "Hedgehog",
    "Hippopotamus", "Horse", "Insect", "Invertebrate", "Isopod", "Jaguar (Animal)", "Jellyfish",
    "Kangaroo", "Koala", "Ladybug", "Leopard", "Lion", "Lizard", "Lobster", "Lynx", "Magpie",
    "Mammal", "Marine invertebrates", "Marine mammal", "Monkey", "Moths and butterflies", "Mule",
    "Ostrich", "Otter", "Owl", "Oyster", "Panda", "Parrot", "Penguin", "Pig", "Polar bear",
    "Porcupine", "Rabbit", "Raccoon", "Raven", "Rays and skates", "Red panda", "Reptile",
    "Rhinoceros", "Sea lion", "Sea turtle", "Seahorse", "Shark", "Sheep", "Shellfish", "Shrimp",
    "Skunk", "Snail", "Snake", "Sparrow", "Spider", "Squid", "Squirrel", "Starfish", "Swan", "Tick",
    "Tiger", "Tortoise", "Turkey", "Turtle", "Whale", "Woodpecker", "Worm", "Zebra", "Animal",
    "Beehive", "Cricket ball",
}
FURNITURE = {
    "Furniture", "Chair", "Couch", "Loveseat", "Sofa bed", "Studio couch", "Table", "Coffee table",
    "Kitchen & dining room table", "Desk", "Bed", "Infant bed", "Dog bed", "Cat furniture",
    "Bookcase", "Cabinetry", "Bathroom cabinet", "Chest of drawers", "Cupboard", "Closet",
    "Wardrobe", "Shelf", "Drawer", "Filing cabinet", "Countertop", "Mirror", "Lamp", "Nightstand",
    "Stool", "Bench", "Fireplace", "Pillow", "Curtain", "Window blind", "Towel", "Clock",
    "Wall clock", "Digital clock", "Alarm clock", "Billiard table", "Training bench",
}
ELECTRONICS = {
    "Television", "Computer monitor", "Laptop", "Tablet computer", "Computer keyboard",
    "Computer mouse", "Remote control", "Mobile phone", "Telephone", "Corded phone", "Camera",
    "Headphones", "Microphone", "Printer", "Fax", "Calculator", "Ipod", "Light bulb",
    "Power plugs and sockets", "Light switch", "Ceiling fan", "Mechanical fan", "Heater",
    "Humidifier", "Home appliance", "Kitchen appliance", "Microwave oven", "Refrigerator", "Oven",
    "Gas stove", "Toaster", "Coffeemaker", "Blender", "Food processor", "Mixer", "Kettle",
    "Washing machine", "Dishwasher", "Hair dryer", "Hand dryer", "Slow cooker", "Pressure cooker",
    "Sewing machine", "Waffle iron", "Wood-burning stove", "Indoor rower", "Treadmill",
    "Stationary bicycle", "Stethoscope", "Medical equipment",
}
STRUCTURE = {
    "Building", "House", "Skyscraper", "Office building", "Convenience store", "Porch", "Stairs",
    "Door", "Door handle", "Window", "Lighthouse", "Tower", "Castle", "Tent", "Tree house",
    "Fountain", "Swimming pool", "Billboard", "Bathroom accessory", "Bidet", "Bathtub", "Shower",
    "Sink", "Tap", "Toilet", "Jacuzzi", "Toilet paper", "Soap dispenser", "Paper towel",
    "Facial tissue holder", "Plumbing fixture", "Poster", "Picture frame", "Light switch",
    "Power plugs and sockets", "Window blind", "Countertop", "Fireplace", "Mailbox",
}
# Priority order for group classification (first set containing the name wins).
GROUP_SETS = [("person", PERSON), ("vehicle", VEHICLE), ("food", FOOD), ("plant", PLANT_DECOR),
              ("tableware", TABLEWARE), ("animal", ANIMAL), ("furniture", FURNITURE),
              ("electronics", ELECTRONICS), ("structure", STRUCTURE)]

# Allowlists for Android / app-side filtering to reduce OIV7's out-of-scope noise.
CORE = {
    "Person", "Man", "Woman", "Boy", "Girl", "Backpack", "Handbag", "Suitcase", "Umbrella",
    "Chair", "Couch", "Loveseat", "Table", "Coffee table", "Kitchen & dining room table", "Desk",
    "Bed", "Bookcase", "Cabinetry", "Bathroom cabinet", "Cupboard", "Wardrobe", "Shelf", "Drawer",
    "Filing cabinet", "Nightstand", "Stool", "Bench", "Countertop", "Mirror", "Lamp",
    "Television", "Computer monitor", "Laptop", "Tablet computer", "Computer keyboard",
    "Computer mouse", "Remote control", "Mobile phone", "Camera", "Headphones", "Printer",
    "Microwave oven", "Refrigerator", "Oven", "Gas stove", "Toaster", "Coffeemaker", "Kettle",
    "Washing machine", "Dishwasher", "Hair dryer",
    "Bottle", "Mug", "Coffee cup", "Wine glass", "Plate", "Bowl", "Fork", "Knife", "Spoon",
    "Chopsticks", "Cutting board", "Frying pan", "Wok", "Pitcher (Container)", "Jug",
    "Measuring cup", "Serving tray", "Tin can", "Container", "Box", "Waste container",
    "Book", "Pen", "Scissors", "Calculator", "Stapler", "Whiteboard",
    "Houseplant", "Flowerpot", "Vase", "Flower", "Candle", "Pillow", "Curtain", "Towel",
    "Clock", "Wall clock", "Digital clock", "Alarm clock", "Teddy bear", "Picture frame", "Lantern",
    "Door", "Window", "Stairs", "Fireplace", "Sink", "Bathtub", "Shower", "Toilet", "Bidet",
    "Toilet paper", "Light bulb", "Power plugs and sockets", "Light switch",
}
EXTENDED = CORE | {
    "Sofa bed", "Studio couch", "Chest of drawers", "Closet", "Infant bed", "Dog bed",
    "Cat furniture", "Window blind", "Blender", "Food processor", "Mixer", "Dishwasher",
    "Slow cooker", "Pressure cooker", "Microwave oven", "Humidifier", "Heater", "Ceiling fan",
    "Mechanical fan", "Telephone", "Corded phone", "Microphone", "Fax", "Light switch",
    "Monitor", "Microphone", "Bottle opener", "Can opener", "Ladle", "Spatula", "Whisk",
    "Mixing bowl", "Platter", "Plastic bag", "Drinking straw", "Salt and pepper shakers",
    "Teapot", "Cocktail shaker", "Saucer", "Cake stand", "Tableware", "Kitchenware",
    "Kitchen utensil", "Kitchen appliance", "Home appliance", "Bathroom accessory", "Jacuzzi",
    "Tap", "Soap dispenser", "Paper towel", "Facial tissue holder", "Sculpture", "Toy", "Doll",
    "Poster", "Plant", "Flower", "Flowerpot", "Apple", "Banana", "Orange", "Bread", "Cake",
    "Pizza", "Sandwich", "Hamburger", "Doughnut", "Cookie", "Cheese", "Egg (Food)", "Milk",
    "Coffee", "Tea", "Juice", "Drink", "Beer", "Wine", "Cocktail", "Office supplies", "Ruler",
    "Eraser", "Ring binder", "Envelope", "Pencil case", "Pencil sharpener", "Paper cutter",
    "Tape", "Adhesive tape", "Hot dog", "French fries", "Popcorn", "Snack", "Fruit",
    "Bowl", "Plate", "Spoon", "Fork", "Knife",
}

EXTRA_ZH = {
    "Tap": "水龙头", "Jug": "带柄水壶", "Kettle": "电热水壶", "Studio couch": "转角沙发",
    "Kitchenware": "厨房器皿", "Gondola": "贡多拉船", "Ipod": "iPod", "Mug": "马克杯",
    "Couch": "沙发", "Loveseat": "双人沙发", "Sofa bed": "沙发床", "Table": "桌子",
    "Kitchen & dining room table": "餐桌", "Person": "人", "Houseplant": "盆栽",
    "Flowerpot": "花盆", "Toilet": "马桶", "Bathtub": "浴缸", "Shower": "淋浴",
    "Sink": "水槽", "Refrigerator": "冰箱", "Microwave oven": "微波炉", "Oven": "烤箱",
    "Television": "电视", "Laptop": "笔记本电脑", "Computer monitor": "电脑显示器",
    "Computer keyboard": "电脑键盘", "Computer mouse": "鼠标", "Mobile phone": "手机",
    "Book": "书", "Bottle": "瓶子", "Wine glass": "红酒杯", "Coffee cup": "咖啡杯",
    "Dining room table": "餐桌", "Cabinetry": "橱柜", "Cupboard": "橱柜", "Wardrobe": "衣柜",
    "Shelf": "架子", "Drawer": "抽屉", "Bookcase": "书架", "Filing cabinet": "文件柜",
    "Nightstand": "床头柜", "Stool": "凳子", "Bench": "长凳", "Mirror": "镜子", "Lamp": "台灯",
    "Clock": "时钟", "Wall clock": "挂钟", "Pillow": "枕头", "Curtain": "窗帘", "Towel": "毛巾",
    "Candle": "蜡烛", "Vase": "花瓶", "Flower": "花", "Box": "盒子", "Waste container": "垃圾桶",
    "Door": "门", "Window": "窗户", "Stairs": "楼梯", "Fireplace": "壁炉", "Whiteboard": "白板",
}

# Overlapping OIV7 hierarchy labels for the same semantic "person" (OIV7 often gives
# Man/Woman/Boy/Girl higher confidence than Person). Apps that want one clean
# semantic object per person can map these ids to canonical Person (381) and use
# Person's label/color for 3D objects/legend; raw 2D boxes may keep their OIV7 label.
CANONICAL_PERSON = [322, 594, 63, 216]  # Man, Woman, Boy, Girl -> Person (381)


def hex_to_rgb(h):
    h = h.lstrip("#")
    return [int(h[i:i + 2], 16) for i in (0, 2, 4)]


def rel_luminance(rgb):
    def chan(c):
        c = c / 255.0
        return c / 12.92 if c <= 0.03928 else ((c + 0.055) / 1.055) ** 2.4
    r, g, b = rgb
    return 0.2126 * chan(r) + 0.7152 * chan(g) + 0.0722 * chan(b)


def contrast_vs_bg(rgb, bg=DARK_BG):
    l1 = rel_luminance(rgb)
    l2 = rel_luminance(hex_to_rgb(bg))
    hi, lo = max(l1, l2), min(l1, l2)
    return (hi + 0.05) / (lo + 0.05)


def hsl_to_hex(h, s, l):
    # colorsys uses h in [0,1), s,l in [0,1]
    r, g, b = colorsys.hls_to_rgb((h % 360) / 360.0, l, s)
    return "#{:02X}{:02X}{:02X}".format(int(round(r * 255)), int(round(g * 255)), int(round(b * 255)))


def build_group_candidates(group, count, rng):
    """Generate a shuffled pool of unique, readable candidate colors for a group."""
    pool = set()
    hue0, hue1 = group["hue"]
    if group["kind"] == "grey":
        for hi in range(12):
            h = (hi * 31) % 360
            for si in range(6):
                s = group["sat"][0] + (group["sat"][1] - group["sat"][0]) * si / 5.0
                for li in range(16):
                    l = group["light"][0] + (group["light"][1] - group["light"][0]) * li / 15.0
                    hx = hsl_to_hex(h, s, l)
                    if contrast_vs_bg(hex_to_rgb(hx)) >= 4.2:
                        pool.add(hx)
    else:
        span = hue1 - hue0
        for hi in range(40):
            h = (hue0 + span * hi / 39.0) % 360
            for si in range(5):
                s = group["sat"][0] + (group["sat"][1] - group["sat"][0]) * si / 4.0
                for li in range(8):
                    l = group["light"][0] + (group["light"][1] - group["light"][0]) * li / 7.0
                    hx = hsl_to_hex(h, s, l)
                    if contrast_vs_bg(hex_to_rgb(hx)) >= 4.2:
                        pool.add(hx)
    pool = sorted(pool)
    rng.shuffle(pool)
    return pool


def main():
    names = {int(k): v for k, v in json.load(open(os.path.join(ROOT, "labels", "oiv7_names_raw.json"), encoding="utf-8")).items()}
    en_zh = {c["id"]: c for c in json.load(open(os.path.join(ROOT, "labels", "oiv7_en_zh.json"), encoding="utf-8"))["classes"]}
    assert len(names) == 601 and len(en_zh) == 601

    class_group = {}
    for i in range(601):
        nm = names[i]
        grp = "other"
        for gid, nameset in GROUP_SETS:
            if nm in nameset:
                grp = gid
                break
        class_group[i] = grp

    # Assign unique colors per group (deterministic, seeded).
    used = set()
    colors = {}
    rng = random.Random(20261228)
    for g in GROUPS:
        items = [i for i in range(601) if class_group[i] == g["id"]]
        cand = build_group_candidates(g, len(items), rng)
        if len(cand) < len(items):
            raise RuntimeError(f"not enough colors for group {g['id']}: need {len(items)} have {len(cand)}")
        chosen = []
        for hx in cand:
            if hx in used:
                continue
            chosen.append(hx)
            used.add(hx)
            if len(chosen) == len(items):
                break
        assert len(chosen) == len(items), (g["id"], len(chosen), len(items))
        for i, hx in zip(items, chosen):
            colors[i] = hx

    assert len(set(colors.values())) == 601, "colors must be unique"
    # group membership order: stable sort by class id for hue distribution
    classes_out = []
    canonical = {str(i): i for i in range(601)}
    for _cid in CANONICAL_PERSON:
        canonical[str(_cid)] = 381
    for i in range(601):
        nm = names[i]
        grp = GROUP_BY_ID[class_group[i]]
        hx = colors[i]
        rgb = hex_to_rgb(hx)
        argb = (0xFF << 24) | (rgb[0] << 16) | (rgb[1] << 8) | rgb[2]
        zh = EXTRA_ZH.get(nm, en_zh[i]["zh"])
        classes_out.append({
            "id": i, "en": nm, "zh": zh, "group": grp["id"], "group_zh": grp["zh"],
            "color": hx, "rgb": rgb, "argb": argb, "argb_hex": "0x%08X" % argb,
            "indoor": nm in EXTENDED, "allowlist": ("core" if nm in CORE else ("extended" if nm in EXTENDED else "none")),
            "canonical_id": canonical[str(i)],
            "canonical_en": names[canonical[str(i)]],
            "canonical_zh": EXTRA_ZH.get(names[canonical[str(i)]], en_zh[canonical[str(i)]]["zh"]),
            "contrast_vs_bg": round(contrast_vs_bg(rgb), 2),
        })

    core_ids = [c["id"] for c in classes_out if c["en"] in CORE]
    ext_ids = [c["id"] for c in classes_out if c["en"] in EXTENDED]
    # OIV7-only indoor classes: taxonomy classes that the COCO-80 baseline cannot detect
    # (cabinet_shelf, desk, door, window, lamp, pillow, curtain, towel, picture_frame,
    #  mirror, stairs, fireplace, whiteboard, candle, box, bathtub_shower).
    oiv_tax, _ = TAX.build_maps()
    new_indoor_ids = [c["id"] for c in classes_out
                      if TAX.TAX_COMMON.get(oiv_tax.get(c["en"], ""), None) is False]
    # Allowlist must cover requested key classes.
    for need in ["Person", "Chair", "Couch", "Kitchen & dining room table", "Television", "Laptop",
                 "Bottle", "Mug", "Coffee cup", "Book", "Houseplant", "Bed", "Sink", "Cabinetry",
                 "Shelf", "Box", "Door", "Window"]:
        assert need in CORE, need

    groups_out = []
    for g in GROUPS:
        members = [c["id"] for c in classes_out if c["group"] == g["id"]]
        groups_out.append({
            "id": g["id"], "zh": g["zh"], "color_family": g["family"],
            "count": len(members), "class_ids": members,
            "color_samples": [colors[m] for m in members[:8]],
        })
    legend_groups = []
    for g in groups_out:
        legend_groups.append({
            "id": g["id"], "zh": g["zh"], "color_family": g["color_family"], "count": g["count"],
            "classes": [{"id": c["id"], "en": c["en"], "zh": c["zh"], "color": c["color"]}
                        for c in classes_out if c["group"] == g["id"] and c["id"] in set(ext_ids)],
        })

    # ---------------- COCO80 fallback colors: same semantic class -> same OIV7 color ----------------
    coco = json.load(open(os.path.join(ROOT, "labels", "labels_coco80_zh.json"), encoding="utf-8"))
    # import FROM v1 if not copied yet
    if not coco.get("labels"):
        v1 = json.load(open(os.path.join(ROOT, "..", "semantic_mvp", "labels_coco80_zh.json"), encoding="utf-8"))
        coco = v1
        json.dump(coco, open(os.path.join(ROOT, "labels", "labels_coco80_zh.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    COCO2OIV = {
        "person": "Person", "bicycle": "Bicycle", "car": "Car", "motorcycle": "Motorcycle",
        "airplane": "Airplane", "bus": "Bus", "train": "Train", "truck": "Truck", "boat": "Boat",
        "traffic light": "Traffic light", "fire hydrant": "Fire hydrant", "stop sign": "Stop sign",
        "parking meter": "Parking meter", "bench": "Bench", "bird": "Bird", "cat": "Cat", "dog": "Dog",
        "horse": "Horse", "sheep": "Sheep", "cow": "Cow", "elephant": "Elephant", "bear": "Bear",
        "zebra": "Zebra", "giraffe": "Giraffe", "backpack": "Backpack", "umbrella": "Umbrella",
        "handbag": "Handbag", "tie": "Tie", "suitcase": "Suitcase", "frisbee": "Flying disc",
        "skis": "Ski", "snowboard": "Snowboard", "sports ball": "Ball", "kite": "Kite",
        "baseball bat": "Baseball bat", "baseball glove": "Baseball glove", "skateboard": "Skateboard",
        "surfboard": "Surfboard", "tennis racket": "Tennis racket", "bottle": "Bottle",
        "wine glass": "Wine glass", "cup": "Mug", "fork": "Fork", "knife": "Knife", "spoon": "Spoon",
        "bowl": "Bowl", "banana": "Banana", "apple": "Apple", "sandwich": "Sandwich",
        "orange": "Orange", "broccoli": "Broccoli", "carrot": "Carrot", "hot dog": "Hot dog",
        "pizza": "Pizza", "donut": "Doughnut", "cake": "Cake", "chair": "Chair", "couch": "Couch",
        "potted plant": "Houseplant", "bed": "Bed", "dining table": "Kitchen & dining room table",
        "toilet": "Toilet", "tv": "Television", "laptop": "Laptop", "mouse": "Computer mouse",
        "remote": "Remote control", "keyboard": "Computer keyboard", "cell phone": "Mobile phone",
        "microwave": "Microwave oven", "oven": "Oven", "toaster": "Toaster", "sink": "Sink",
        "refrigerator": "Refrigerator", "book": "Book", "clock": "Clock", "vase": "Vase",
        "scissors": "Scissors", "teddy bear": "Teddy bear", "hair drier": "Hair dryer",
        "toothbrush": "Toothbrush",
    }
    oiv_name_to = {c["en"]: c for c in classes_out}
    coco_colors = []
    for c in coco["labels"]:
        nm = COCO2OIV.get(c["en"])
        base = oiv_name_to.get(nm) if nm else None
        if base is None:
            base = oiv_name_to.get("Person")  # never expected for the mapped COCO80 set
        # COCO-only classes with no direct OIV7 equivalent get a neutral but unique derived color.
        if nm is None:
            hx = hsl_to_hex((c["id"] * 137.5) % 360, 0.25, 0.68)
        else:
            hx = base["color"]
        rgb = hex_to_rgb(hx)
        argb = (0xFF << 24) | (rgb[0] << 16) | (rgb[1] << 8) | rgb[2]
        coco_colors.append({
            "id": c["id"], "en": c["en"], "zh": c["zh"], "color": hx, "rgb": rgb, "argb": argb,
            "argb_hex": "0x%08X" % argb, "oiv7_equivalent": nm,
            "oiv7_class_id": base["id"] if base else None,
            "group": base["group"] if base else "other", "group_zh": base["group_zh"] if base else "其他",
        })

    labels_out = {
        "schema": "xunjing.semantic.labels/3",
        "model": "YOLOv8n-oiv7 (Open Images V7, 601 classes)",
        "num_classes": 601,
        "languages": ["en", "zh-CN"],
        "source": {
            "names": "Ultralytics YOLOv8n-oiv7 class names (OIV7 boxable taxonomy, 601 entries incl. Zucchini; Google rounds to 600)",
            "zh": "Google gtx zh-CN + curated overrides for indoor/semantic classes",
        },
        "indoor_allowlists": {"core": core_ids, "extended": ext_ids},
        "legend_groups": [{"id": g["id"], "zh": g["zh"], "color_family": g["color_family"], "count": g["count"]} for g in groups_out],
        "classes": classes_out,
    }
    colors_out = {
        "schema": "xunjing.semantic.class_colors/3",
        "palette_version": "xunjing-indoor-v3-20261228",
        "description": "Each semantic class (OIV7 class id) has one fixed, unique color shared by 2D boxes, 3D points, object centers, legends and saved maps. Look up by class_id; never hash separately per view.",
        "lookup_rule": "color = classes[class_id].color / .argb ; groups[].classes gives legend subset",
        "dark_background_reference": DARK_BG,
        "contrast_policy": "all 601 colors unique; WCAG contrast vs #0B1118 >= 4.2:1 (min computed); for text drawn on a swatch use black if relative luminance > 0.35 else white",
        "min_contrast_vs_bg": round(min(c["contrast_vs_bg"] for c in classes_out), 2),
        "max_contrast_vs_bg": round(max(c["contrast_vs_bg"] for c in classes_out), 2),
        "groups": [{"id": g["id"], "zh": g["zh"], "color_family": g["color_family"], "count": g["count"]} for g in groups_out],
        "allowlists": {
            "core": {"description": "Recommended default for the SLAM semantic map: people, furniture, electronics, tableware, indoor plants/decor, doors/windows, key bathroom/kitchen items. Reduces OIV7's 601-class noise.", "ids": core_ids, "count": len(core_ids)},
            "extended": {"description": "Broader indoor allowlist adding more decor/food/office/small appliances.", "ids": ext_ids, "count": len(ext_ids)},
            "new_indoor": {"description": "OIV7-only indoor classes that the COCO-80 baseline cannot detect at all (cabinet/shelf, desk, box, door, window, lamp, pillow, curtain, towel, picture frame, mirror, stairs, fireplace, whiteboard, candle, bathtub/shower). Use this as the OIV7 auxiliary allowlist in the COCO-primary hybrid; indoor_filter=3 in the C++ detector.", "ids": new_indoor_ids, "count": len(new_indoor_ids)},
        },
        "coco80_fallback": {
            "description": "Colors for the old COCO-80 model, aligned to the equivalent OIV7 semantic class so the same object keeps the same color across models. Used only if COCO model is selected as fallback.",
            "indoor_allowlist": {
                "description": "COCO-80 classes considered indoor-relevant (drop car/bus/airplane/outdoor animals etc. to reduce false positives in indoor scenes). Apply as an allowlist while the COCO model is the primary detector.",
                "names": [l["en"] for l in coco["labels"] if l["en"] in {
                    "person", "backpack", "umbrella", "handbag", "tie", "suitcase", "bottle", "wine glass", "cup",
                    "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange", "broccoli", "carrot",
                    "hot dog", "pizza", "donut", "cake", "chair", "couch", "potted plant", "bed", "dining table",
                    "toilet", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave", "oven",
                    "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
                    "hair drier", "toothbrush"}],
                "ids": [l["id"] for l in coco["labels"] if l["en"] in {
                    "person", "backpack", "umbrella", "handbag", "tie", "suitcase", "bottle", "wine glass", "cup",
                    "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange", "broccoli", "carrot",
                    "hot dog", "pizza", "donut", "cake", "chair", "couch", "potted plant", "bed", "dining table",
                    "toilet", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave", "oven",
                    "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
                    "hair drier", "toothbrush"}],
            },
            "classes": coco_colors,
        },
        "canonicalization": {
            "description": "Optional alias merge for overlapping OIV7 labels of the same semantic object. Man/Woman/Boy/Girl (OIV7 often scores these higher than Person) -> canonical Person (381). If the app wants one semantic object per person, map class_id through this table and use the canonical class's label/color for 3D points, object centers, map JSON and legend; raw 2D boxes may keep the raw OIV7 label/color. Every non-alias class maps to itself; every class still has its own unique fixed color.",
            "map": canonical,
            "aliases": {str(k): 381 for k in CANONICAL_PERSON},
            "note": "Canonicalization does NOT mean these are different colors for the same semantic class when canonicalized: after mapping, use canonical_id's color (Person red-orange) consistently."
        },
        "classes": classes_out,
        "legend_groups": legend_groups,
    }

    os.makedirs(os.path.join(ROOT, "labels"), exist_ok=True)
    os.makedirs(os.path.join(ROOT, "include", "xunjing", "semantic"), exist_ok=True)
    json.dump(labels_out, open(os.path.join(ROOT, "labels", "labels_oiv7_601_zh.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    for p in [os.path.join(ROOT, "labels", "class_colors.json"), os.path.join(ROOT, "class_colors.json")]:
        json.dump(colors_out, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    json.dump({"schema": "xunjing.semantic.allowlists/1", "core": core_ids, "extended": ext_ids},
              open(os.path.join(ROOT, "labels", "oiv7_allowlists.json"), "w", encoding="utf-8"), indent=1)
    json.dump({"schema": "xunjing.semantic.legend_groups/1", "groups": legend_groups},
              open(os.path.join(ROOT, "labels", "legend_groups.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    json.dump({"schema": "xunjing.semantic.coco80_colors/1", "classes": coco_colors},
              open(os.path.join(ROOT, "labels", "coco80_colors.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    # ---------------- C++ tables ----------------
    def cstr(s):
        return '"' + s.replace("\\", "\\\\").replace('"', '\\"') + '"'
    hpp = []
    hpp.append("// AUTO-GENERATED by scripts/build_labels_colors.py -- do not edit by hand.")
    hpp.append("// OIV7 601-class labels, groups, fixed ARGB colors, core/extended allowlists.")
    hpp.append("#ifndef XUNJING_SEMANTIC_OIV7_LABELS_HPP")
    hpp.append("#define XUNJING_SEMANTIC_OIV7_LABELS_HPP")
    hpp.append("#include <cstdint>")
    hpp.append("namespace xunjing { namespace semantic { namespace oiv7 {")
    hpp.append("constexpr int kNumClasses = 601;")
    hpp.append("constexpr uint32_t kColors[601] = {")
    for i in range(0, 601, 8):
        hpp.append("    " + ", ".join("0x%08Xu" % classes_out[j]["argb"] for j in range(i, min(i + 8, 601))) + ",")
    hpp.append("};")
    hpp.append("constexpr int kCoreCount = %d;" % len(core_ids))
    hpp.append("constexpr uint8_t kCoreMask[601] = {" + ",".join("1" if c["id"] in set(core_ids) else "0" for c in classes_out) + "};")
    hpp.append("constexpr uint8_t kExtendedMask[601] = {" + ",".join("1" if c["id"] in set(ext_ids) else "0" for c in classes_out) + "};")
    hpp.append("constexpr uint8_t kNewOnlyMask[601] = {" + ",".join("1" if c["id"] in set(new_indoor_ids) else "0" for c in classes_out) + "};")
    hpp.append("static const char* const kEn[601] = {")
    for i in range(0, 601, 4):
        hpp.append("    " + ", ".join(cstr(classes_out[j]["en"]) for j in range(i, min(i + 4, 601))) + ",")
    hpp.append("};")
    hpp.append("static const char* const kZh[601] = {")
    for i in range(0, 601, 4):
        hpp.append("    " + ", ".join(cstr(classes_out[j]["zh"]) for j in range(i, min(i + 4, 601))) + ",")
    hpp.append("};")
    hpp.append("static const char* const kGroupId[601] = {")
    for i in range(0, 601, 6):
        hpp.append("    " + ", ".join(cstr(classes_out[j]["group"]) for j in range(i, min(i + 6, 601))) + ",")
    hpp.append("};")
    hpp.append("static const char* const kGroupZh[601] = {")
    for i in range(0, 601, 4):
        hpp.append("    " + ", ".join(cstr(classes_out[j]["group_zh"]) for j in range(i, min(i + 4, 601))) + ",")
    hpp.append("};")
    hpp.append("} } }  // namespace xunjing::semantic::oiv7")
    hpp.append("#endif")
    open(os.path.join(ROOT, "include", "xunjing", "semantic", "oiv7_labels.hpp"), "w", encoding="utf-8", newline="\n").write("\n".join(hpp) + "\n")

    chpp = []
    chpp.append("// AUTO-GENERATED by scripts/build_labels_colors.py -- do not edit by hand.")
    chpp.append("// COCO-80 fallback colors aligned to equivalent OIV7 semantic classes.")
    chpp.append("#ifndef XUNJING_SEMANTIC_COCO80_COLORS_HPP")
    chpp.append("#define XUNJING_SEMANTIC_COCO80_COLORS_HPP")
    chpp.append("#include <cstdint>")
    chpp.append("namespace xunjing { namespace semantic { namespace coco80colors {")
    chpp.append("constexpr uint32_t kColors[80] = {")
    for i in range(0, 80, 8):
        chpp.append("    " + ", ".join("0x%08Xu" % coco_colors[j]["argb"] for j in range(i, min(i + 8, 80))) + ",")
    chpp.append("};")
    chpp.append("} } }  // namespace xunjing::semantic::coco80colors")
    chpp.append("#endif")
    open(os.path.join(ROOT, "include", "xunjing", "semantic", "coco80_colors.hpp"), "w", encoding="utf-8", newline="\n").write("\n".join(chpp) + "\n")

    # ---------------- summary ----------------
    print(f"classes: {len(classes_out)} | unique colors: {len(set(colors.values()))} | contrast min {colors_out['min_contrast_vs_bg']} max {colors_out['max_contrast_vs_bg']}")
    print("groups:", [(g["id"], g["count"]) for g in groups_out])
    print(f"allowlists: core={len(core_ids)} extended={len(ext_ids)}")
    print(f"new_indoor oiv7-only: {len(new_indoor_ids)} -> {[names[i] for i in new_indoor_ids]}")
    for nm in ["Person", "Chair", "Couch", "Table", "Kitchen & dining room table", "Television", "Laptop", "Bottle", "Mug", "Coffee cup", "Book", "Houseplant", "Bed", "Sink", "Cabinetry", "Shelf", "Box", "Door", "Window", "Wine glass", "Bowl", "Fork", "Knife", "Spoon"]:
        c = oiv_name_to[nm]
        print(f"  {c['id']:3d} {nm:30s} {c['zh']:8s} {c['group']:12s} {c['color']} {c['argb_hex']} allow={c['allowlist']}")


if __name__ == "__main__":
    main()
