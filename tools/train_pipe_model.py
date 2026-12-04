"""
Train the PIPE detection model (YOLOv8)
=======================================
Run on Google Colab (free GPU) or a laptop with an NVIDIA GPU - NOT on the Raspberry Pi.
See PIPE_TRAINING_GUIDE.md for the full step-by-step procedure.

    pip install ultralytics
    python train_pipe_model.py --data pipe_dataset/data.yaml
    python train_pipe_model.py --data pipe_dataset/data.yaml --epochs 150 --model yolov8s.pt

At the end it prints where best.pt is and the line to put in config.py.
"""
import argparse
import os

from ultralytics import YOLO


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True, help="data.yaml from the Roboflow 'YOLOv8' export")
    ap.add_argument("--model", default="yolov8n.pt", help="yolov8n.pt = small & fast (best for Raspberry Pi)")
    ap.add_argument("--epochs", type=int, default=100)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--name", default="pipe_yolov8n")
    args = ap.parse_args()

    model = YOLO(args.model)
    model.train(data=args.data, epochs=args.epochs, imgsz=args.imgsz, batch=args.batch,
                name=args.name, patience=30, plots=True)

    best = os.path.join(model.trainer.save_dir, "weights", "best.pt")
    metrics = YOLO(best).val(data=args.data, imgsz=args.imgsz)
    print("\n================ RESULT ================")
    print(f"best model : {best}")
    print(f"mAP50      : {metrics.box.map50:.3f}   (aim for > 0.80)")
    print(f"mAP50-95   : {metrics.box.map:.3f}")
    print(f"precision  : {metrics.box.mp:.3f}   recall: {metrics.box.mr:.3f}")
    print("\nCopy best.pt to the Raspberry Pi as  corrosion_detection/pipe_model/best.pt")
    print("and set in config.py:")
    print('    PIPE_MODEL_PATH = os.path.join(BASE_DIR, "corrosion_detection", "pipe_model", "best.pt")')


if __name__ == "__main__":
    main()
