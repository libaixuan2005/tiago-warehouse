"""独立运行本机训练的 YOLO，隔离 PyTorch 与 ROS 的 NumPy 依赖."""
import io
import json
import sys

import cv2
import numpy as np
import torch
from ultralytics import YOLO


def main():
    images = np.load(io.BytesIO(sys.stdin.buffer.read()), allow_pickle=False)
    model = YOLO(sys.argv[1])
    device = 0 if torch.cuda.is_available() else "cpu"
    # 货架上层遮光，补偿曝光后再检测。原始相机数据不变。
    inputs = [cv2.convertScaleAbs(image, alpha=1.9) for image in images]
    results = model.predict(inputs, imgsz=640, conf=0.45, device=device, verbose=False)
    boxes = []
    for result in results:
        boxes.append([
            {"bbox": row[:4], "confidence": row[4]}
            for row in result.boxes.data.cpu().tolist() if result.names[int(row[5])] == "box"
        ])
    print(json.dumps({"device": "cuda" if device == 0 else "cpu", "boxes": boxes}))


if __name__ == "__main__":
    main()
