"""
Test the pipe check + corrosion detection on a folder of photos
===============================================================
Runs EXACTLY the same logic as the drone (camera.py -> analyse):
    pipe?  no  -> "no_pipe"   (photo would be deleted)
           yes -> corrosion on the pipe?  no  -> "pipe_ok"   (deleted, logged)
                                          yes -> "corrosion" (SAVED)

Run from the project folder (laptop or Raspberry Pi, needs: pip install ultralytics):
    python tools/test_models.py --images test_photos
    python tools/test_models.py --images test_photos --pipe-model corrosion_detection/pipe_model/best.pt

Results: test_results/<photo>.jpg with boxes drawn (blue = pipe, red = corrosion on pipe,
grey = rust NOT on a pipe -> ignored) and test_results/results.csv
"""
import argparse
import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config  # noqa: E402

EXTS = (".jpg", ".jpeg", ".png", ".bmp", ".webp")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", required=True, help="folder with test photos")
    ap.add_argument("--out", default="test_results")
    ap.add_argument("--model", default=config.MODEL_PATH, help="corrosion model (best.pt)")
    ap.add_argument("--pipe-model", default=config.PIPE_MODEL_PATH,
                    help="separate pipe model (leave out if 'pipe' is a class of the corrosion model)")
    args = ap.parse_args()

    config.MODEL_PATH = args.model
    config.PIPE_MODEL_PATH = args.pipe_model
    config.DEMO_MODE = False
    from camera import Camera   # imported after the paths are set
    import cv2

    cam = Camera()
    if cam.model is None:
        print("Corrosion model could not be loaded:", args.model)
        return
    print(cam.pipe_check_note())
    os.makedirs(args.out, exist_ok=True)

    photos = sorted(f for f in os.listdir(args.images) if f.lower().endswith(EXTS))
    if not photos:
        print("No photos found in", args.images)
        return
    counts = {"no_pipe": 0, "pipe_ok": 0, "corrosion": 0}
    with open(os.path.join(args.out, "results.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["photo", "result", "pipes", "corrosion_on_pipe", "rust_not_on_pipe", "best_class", "best_conf"])
        for name in photos:
            path = os.path.join(args.images, name)
            a = cam.analyse(path)
            counts[a["result"]] = counts.get(a["result"], 0) + 1
            best = max(a["corrosion"], key=lambda d: d["confidence"]) if a["corrosion"] else None
            w.writerow([name, a["result"], len(a["pipes"]), len(a["corrosion"]), len(a["rejected"]),
                        best["class"] if best else "", f"{best['confidence']:.2f}" if best else ""])
            img = cam._draw(path, a["pipes"], a["corrosion"], a["rejected"])
            if img is not None:
                cv2.putText(img, a["result"].upper(), (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.4,
                            (0, 0, 255) if a["result"] == "corrosion" else (0, 160, 0), 3, cv2.LINE_AA)
                cv2.imwrite(os.path.join(args.out, os.path.splitext(name)[0] + ".jpg"), img)
            print(f"{name:40s} {a['result']:10s} pipes={len(a['pipes'])} corrosion={len(a['corrosion'])} "
                  f"ignored_rust={len(a['rejected'])}")
    print(f"\n{len(photos)} photos: {counts}")
    print(f"Annotated photos + results.csv saved in {args.out}/")


if __name__ == "__main__":
    main()
