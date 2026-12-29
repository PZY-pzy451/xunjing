# Third-party licenses / data provenance — home_indoor_det (task-47)

## Ultralytics YOLOv8n (AGPL-3.0)
- Pretrained COCO weight: models/pretrained/yolov8n.pt (Ultralytics assets v8.3.0; SHA256 f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36; 6549796 bytes); yolo11n.pt downloaded only, NOT used.
- Recommended ONNX yolov8n_zeroshot24_480.onnx = COCO-pretrained YOLOv8n 80-class detection head with 24 target class channels selected (no fine-tuning); derivative of AGPL-3.0 Ultralytics weights -> AGPL-3.0. Fine-tuned reference weights/ONNX are also AGPL-3.0 derivatives. APK distribution triggers AGPL obligations or needs Ultralytics Enterprise License (same as v3/v7). Full text: AGPL-3.0.txt.
- Ultralytics 8.4.264 (AGPL-3.0), PyTorch 2.16.0+cpu / torchvision 0.29.2 (BSD-3), ONNX Runtime (MIT), OpenCV 4.10 (Apache-2.0).

## COCO val2017 data
- Source: https://cocodataset.org/ — val2017 images (5000) + annotations_trainval2017.zip (instances_val2017.json), downloaded to .cache (annotations zip 252,907,541 bytes; 699 selected images fetched individually). Official COCO val2017 is held out from COCO train2017.
- Annotations: CC BY 4.0 (COCO terms). Images: Flickr, each image retains its original license (see COCO image pages; not redistributed in bulk here; 699 images stay in local .cache/dataset; 5 held-out sample images copied to samples/ for demo/report).
- Citation: Lin T.-Y. et al., Microsoft COCO: Common Objects in Context, ECCV 2014.
- Our 24-class subset / split / selection heuristic is derived from COCO; not a new collected home dataset; not endorsed by COCO. COCO has no home/indoor scene label.
