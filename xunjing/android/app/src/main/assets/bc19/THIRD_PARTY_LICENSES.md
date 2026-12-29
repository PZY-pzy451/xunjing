# Third-party licenses / provenance — warehouse_det (task-44)

## Ultralytics YOLOv8n / YOLO11n (AGPL-3.0)
- Pretrained COCO weights from Ultralytics assets release v8.3.0:
- yolov8n.pt — SHA256 f59b3d833e2ff32e194b5bb8e08d211dc7c5bdf144b90d2c8412c47ccfc83b36; 6549796 bytes
- yolo11n.pt — SHA256 0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1; 5613764 bytes
- URL: https://github.com/ultralytics/assets/releases/download/v8.3.0/ (yolov8n.pt, yolo11n.pt)
- Fine-tuned detection weights / ONNX are derivatives of these AGPL-3.0 Ultralytics weights → AGPL-3.0; redistribution in an APK triggers AGPL obligations (or Ultralytics Enterprise License). Full text: AGPL-3.0.txt (same policy as v3 OIV7/COCO assets).
- Ultralytics 8.4.264 (AGPL-3.0) used for training/export; PyTorch 2.16.0+cpu / torchvision 0.29.2 (BSD-3) toolchain.

## Training data (task-38)
- isaac_semantic/data_rl — Isaac Sim 6.2 P0 synthetic warehouse (warehouse_smoke_01), cam0 100 frames 640x480, P0 original RGB; labels = Isaac RTX semantic/instance annotator (RL) -> boxes2d (9567 boxes) -> YOLO det labels (labels_yolo_det/cam0); classes floor/wall/ceiling/shelf/pallet/carton/other.
- Data read-only; not modified; not redistributed here. Synthetic; no real warehouse images. Split train 70 (0-69) / val 15 (70-84) / test 15 (85-99), chronological temporal split of the same scene.
- Evaluation GT: boxes2d.json (tight visible boxes; all boxes / object-subset pixel_count>=64).
