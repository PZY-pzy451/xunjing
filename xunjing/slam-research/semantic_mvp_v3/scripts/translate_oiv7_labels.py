#!/usr/bin/env python3
"""Translate the 601 Open Images V7 class names to Chinese (display labels).

Uses the public Google Translate gtx endpoint in batches (network required), then
applies curated overrides for indoor/semantic-map-critical classes so terminology
is consistent (e.g. Houseplant -> 盆栽, Kitchen & dining room table -> 餐桌).
Outputs labels/oiv7_en_zh.json; the raw names come from the OIV7 model itself
(Ultralytics YOLOv8n-oiv7 names, verified against oidv7-class-descriptions-boxable.csv).
"""
import json
import os
import time
import urllib.parse
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NAMES = os.path.join(ROOT, "labels", "oiv7_names_raw.json")
OUT = os.path.join(ROOT, "labels", "oiv7_en_zh.json")

# Curated Chinese names (semantic-map critical / terminology consistency).
OVERRIDES = {
    "Accordion": "手风琴", "Adhesive tape": "胶带", "Aircraft": "飞行器", "Airplane": "飞机",
    "Alarm clock": "闹钟", "Ambulance": "救护车", "Apple": "苹果", "Backpack": "背包",
    "Bathroom cabinet": "浴室柜", "Bathtub": "浴缸", "Bed": "床", "Bench": "长凳", "Bicycle": "自行车",
    "Bottle": "瓶子", "Bowl": "碗", "Box": "盒子", "Book": "书", "Bookcase": "书架", "Bread": "面包",
    "Cabinetry": "橱柜", "Cake": "蛋糕", "Calculator": "计算器", "Camera": "相机", "Candle": "蜡烛",
    "Chest of drawers": "五斗柜", "Chair": "椅子", "Clock": "时钟", "Closet": "衣柜间",
    "Coffee cup": "咖啡杯", "Coffee table": "茶几", "Coffeemaker": "咖啡机", "Computer keyboard": "电脑键盘",
    "Computer monitor": "电脑显示器", "Computer mouse": "鼠标", "Container": "容器", "Couch": "沙发",
    "Countertop": "台面", "Cupboard": "橱柜", "Curtain": "窗帘", "Cutting board": "砧板", "Desk": "书桌",
    "Digital clock": "电子钟", "Dishwasher": "洗碗机", "Door": "门", "Door handle": "门把手",
    "Drawer": "抽屉", "Filing cabinet": "文件柜", "Fireplace": "壁炉", "Flower": "花",
    "Flowerpot": "花盆", "Fork": "叉子", "Frying pan": "平底锅", "Gas stove": "燃气灶",
    "Hair dryer": "吹风机", "Handbag": "手提包", "Heater": "取暖器", "Houseplant": "盆栽",
    "Infant bed": "婴儿床", "Kettle": "水壶", "Kitchen & dining room table": "餐桌",
    "Kitchen knife": "菜刀", "Kitchenware": "厨房用具", "Knife": "刀", "Lamp": "台灯",
    "Laptop": "笔记本电脑", "Loveseat": "双人沙发", "Microwave oven": "微波炉", "Mirror": "镜子",
    "Mobile phone": "手机", "Mug": "马克杯", "Nightstand": "床头柜", "Oven": "烤箱",
    "Person": "人", "Picture frame": "相框", "Pillow": "枕头", "Pitcher (Container)": "水罐",
    "Plate": "盘子", "Poster": "海报", "Power plugs and sockets": "插座", "Printer": "打印机",
    "Refrigerator": "冰箱", "Remote control": "遥控器", "Saucer": "茶碟", "Scissors": "剪刀",
    "Shelf": "架子", "Shower": "淋浴", "Sink": "水槽", "Sofa bed": "沙发床", "Spoon": "勺子",
    "Stairs": "楼梯", "Stool": "凳子", "Studio couch": "沙发", "Suitcase": "行李箱",
    "Table": "桌子", "Tablet computer": "平板电脑", "Television": "电视", "Teddy bear": "泰迪熊",
    "Toaster": "烤面包机", "Toilet": "马桶", "Toilet paper": "卫生纸", "Towel": "毛巾",
    "Umbrella": "雨伞", "Vase": "花瓶", "Wardrobe": "衣柜", "Waste container": "垃圾桶",
    "Washing machine": "洗衣机", "Whiteboard": "白板", "Window": "窗户", "Window blind": "百叶窗",
    "Wine glass": "红酒杯", "Wok": "炒锅", "Wardrobe": "衣柜", "Bathroom accessory": "浴室配件",
    "Bidet": "坐浴盆", "Jacuzzi": "按摩浴缸", "Light bulb": "灯泡", "Light switch": "电灯开关",
    "Ceiling fan": "吊扇", "Blender": "搅拌机", "Food processor": "食品加工机", "Slow cooker": "慢炖锅",
    "Pressure cooker": "高压锅", "Measuring cup": "量杯", "Mixing bowl": "搅拌碗",
    "Serving tray": "托盘", "Platter": "大浅盘", "Tin can": "罐头盒", "Jug": "水壶",
    "Bottle opener": "开瓶器", "Can opener": "开罐器", "Ladle": "汤勺", "Spatula": "锅铲",
    "Whisk": "打蛋器", "Chopsticks": "筷子", "Drinking straw": "吸管", "Plastic bag": "塑料袋",
    "Bed": "床", "Picture frame": "相框", "Lantern": "灯笼", "Sculpture": "雕塑", "Toy": "玩具",
    "Man": "男人", "Woman": "女人", "Boy": "男孩", "Girl": "女孩", "Clothing": "衣物",
    "Shirt": "衬衫", "Trousers": "裤子", "Dress": "连衣裙", "Skirt": "裙子", "Jeans": "牛仔裤",
    "Coat": "外套", "Jacket": "夹克", "Suit": "西装", "Boot": "靴子", "Footwear": "鞋",
    "Sandal": "凉鞋", "Hat": "帽子", "Glove": "手套", "Scarf": "围巾", "Tie": "领带",
    "Belt": "腰带", "Glasses": "眼镜", "Sunglasses": "太阳镜", "Watch": "手表", "Backpack": "背包",
    "Briefcase": "公文包", "Luggage and bags": "箱包", "Helmet": "头盔", "High heels": "高跟鞋",
    "Fedora": "礼帽", "Sun hat": "遮阳帽", "Cowboy hat": "牛仔帽", "Necklace": "项链", "Earrings": "耳环",
    "Book": "书", "Pen": "笔", "Ruler": "尺子", "Stapler": "订书机", "Eraser": "橡皮",
    "Ring binder": "活页夹", "Envelope": "信封", "Office supplies": "办公用品",
    "Pencil case": "铅笔盒", "Pencil sharpener": "卷笔刀", "Paper cutter": "裁纸刀",
    "Apple": "苹果", "Banana": "香蕉", "Orange": "橙子", "Strawberry": "草莓", "Grape": "葡萄",
    "Watermelon": "西瓜", "Lemon": "柠檬", "Peach": "桃子", "Pear": "梨", "Pineapple": "菠萝",
    "Cake": "蛋糕", "Pizza": "披萨", "Sandwich": "三明治", "Hamburger": "汉堡", "Hot dog": "热狗",
    "Doughnut": "甜甜圈", "Cookie": "曲奇", "Bread": "面包", "Cheese": "奶酪", "Egg (Food)": "鸡蛋",
    "Coffee": "咖啡", "Tea": "茶", "Beer": "啤酒", "Wine": "葡萄酒", "Milk": "牛奶", "Juice": "果汁",
    "Cocktail": "鸡尾酒", "Drink": "饮料", "Animal": "动物", "Cat": "猫", "Dog": "狗", "Bird": "鸟",
    "Fish": "鱼", "Insect": "昆虫", "Plant": "植物", "Tree": "树", "Flower": "花",
}

ALIASES = {
    "Bat (Animal)": "Bat", "Drill (Tool)": "Drill", "Jaguar (Animal)": "Jaguar",
    "Kitchen & dining room table": "Kitchen & dining room table",
}


def translate_batch(texts):
    q = urllib.parse.quote("\n".join(texts))
    url = ("https://translate.googleapis.com/translate_a/single?client=gtx&sl=en&tl=zh-CN&dt=t&q=" + q)
    req = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0"})
    for attempt in range(4):
        try:
            raw = urllib.request.urlopen(req, timeout=30).read().decode("utf-8")
            data = json.loads(raw)
            segs = [s[0] for s in data[0]]
            joined = "".join(segs)
            parts = [p.strip() for p in joined.split("\n") if p.strip()]
            if len(parts) == len(texts):
                return parts
            # fallback: translate one by one
            break
        except Exception as e:
            print("retry", attempt, e)
            time.sleep(2 + attempt)
    out = []
    for t in texts:
        out.append(translate_one(t))
        time.sleep(0.05)
    return out


def translate_one(text):
    q = urllib.parse.quote(text)
    url = ("https://translate.googleapis.com/translate_a/single?client=gtx&sl=en&tl=zh-CN&dt=t&q=" + q)
    req = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0"})
    for attempt in range(4):
        try:
            data = json.loads(urllib.request.urlopen(req, timeout=30).read().decode("utf-8"))
            return "".join(s[0] for s in data[0]).strip()
        except Exception:
            time.sleep(2 + attempt)
    return text


def main():
    names = {int(k): v for k, v in json.load(open(NAMES, encoding="utf-8")).items()}
    order = [names[i] for i in range(601)]
    todo = [n for n in order if n not in OVERRIDES]
    trans = {}
    B = 20
    for i in range(0, len(todo), B):
        batch = todo[i:i + B]
        res = translate_batch(batch)
        for a, b in zip(batch, res):
            trans[a] = b
        print(f"translated {min(i+B,len(todo))}/{len(todo)}", flush=True)
        time.sleep(0.3)
    zh = {}
    for n in order:
        if n in OVERRIDES:
            zh[n] = OVERRIDES[n]
        else:
            t = trans.get(n, n)
            # clean stray spaces/punctuation; keep meaningful parentheticals
            t = t.replace("（", "(").replace("）", ")").strip("。 ")
            zh[n] = t or n
    out = {"schema": "xunjing.semantic.oiv7_en_zh/1", "num_classes": 601,
           "source": "Ultralytics YOLOv8n-oiv7 names (Open Images V7 boxable, 601 classes) + zh-CN translations (Google gtx, curated overrides)",
           "classes": [{"id": i, "en": order[i], "zh": zh[order[i]]} for i in range(601)]}
    with open(OUT, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    print("wrote", OUT)
    # show a sample
    for i in [0, 4, 15, 30, 34, 54, 57, 60, 62, 104, 127, 128, 136, 164, 258, 290, 304, 332, 381, 453, 460, 527, 574, 587, 600]:
        print(i, order[i], "->", zh[order[i]])


if __name__ == "__main__":
    main()
