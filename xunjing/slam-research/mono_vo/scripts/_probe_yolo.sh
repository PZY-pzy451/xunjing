#!/usr/bin/env bash
# temp probe: run semantic_mvp host YOLO on a few EuRoC / Isaac frames, inspect JSON schema.
set -u
SM=/mnt/d/视觉仓储/xunjing/slam-research/semantic_mvp
E=/mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/cam0/data
I=/mnt/d/视觉仓储/xunjing/slam-research/isaac_sim/out/warehouse_smoke_01/cam0
E0="$E/1403636579763555584.png"
E1=$(sed -n '31p' "$E/../data.csv" | cut -d, -f2)
E1="$E/$E1"
E2=$(sed -n '101p' "$E/../data.csv" | cut -d, -f2)
E2="$E/$E2"
E3=$(sed -n '301p' "$E/../data.csv" | cut -d, -f2)
E3="$E/$E3"
E4=$(sed -n '501p' "$E/../data.csv" | cut -d, -f2)
E4="$E/$E4"
imgs="$E0,$E1,$E2,$E3,$E4,$I/000000.png,$I/000030.png,$I/000060.png,$I/000090.png"
"$SM/build/yolo_cli" predict --model "$SM/models/yolov8n-320.onnx" --size 320 --images "$imgs" \
  --conf 0.20 --iou 0.45 --out /tmp/yolo_probe.json 2>&1 | tail -n 14
echo "--- JSON head ---"
head -c 1400 /tmp/yolo_probe.json
echo
echo "--- python summary ---"
python3 - <<'PY'
import json
d=json.load(open('/tmp/yolo_probe.json'))
print('top keys:', list(d.keys()))
for r in d.get('results', d.get('images', [])):
    im=r.get('image', r.get('path','?'))
    ds=r.get('detections',[])
    print(im.split('/')[-1], 'n=',len(ds))
    for x in ds[:8]:
        print('   ', x.get('label', x.get('class_name','?')), 'id=',x.get('class_id'), 'score=',round(x.get('score',0),2), 'box=',[round(x.get('box',{}).get(k,0),1) for k in ('x1','y1','x2','y2')] if isinstance(x.get('box'),dict) else x.get('box'))
PY
