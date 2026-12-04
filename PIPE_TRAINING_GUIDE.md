# Adding "pipe" detection: step-by-step guide

The drone should only run corrosion detection when a **pipe** is in the photo, and a
corrosion box only counts if it lies **on** a pipe (so rust on a gate or a vehicle is ignored).
For that, YOLO must learn one more thing: **what a pipe looks like.**

```
photo ─► pipe?  ──no──►  delete photo
           │
          yes
           ▼
     corrosion on the pipe? ──no──► delete photo, log "pipe OK" + GPS (green dot on map)
           │
          yes
           ▼
     SAVE photo with boxes + GPS + time (orange ⚠ on map)
```

The code already supports this. You only need to train the model and set **one line** in `config.py`.

---

## Which option?

| | **Option B: separate pipe model** ✅ recommended | Option A: add "pipe" to your corrosion model |
|---|---|---|
| What you label | Only pipes, in new photos | Pipes in **every** existing corrosion image **and** new photos |
| Your corrosion model | Untouched (no risk) | Retrained; results can change |
| Work | Less | More |
| Speed on Pi | 2 small models per photo (fine at 1 photo / 3 s) | 1 model |
| config.py | `PIPE_MODEL_PATH = ...` | nothing (class must be named exactly `pipe`) |

**Why Option A is more work:** if you add a "pipe" class, every old training image that shows a pipe
must also get a pipe box. Otherwise YOLO is told "this pipe is *not* a pipe" in those images, and the
pipe detection becomes unreliable. Option B avoids this completely.

> Both give the drone exactly the same behaviour. This guide follows **Option B**; the differences for
> Option A are at the end.

---

## Step 1: Collect photos (1–2 days)

You need **about 200–300 photos with pipes** and **50–100 photos without pipes**.

* Best source: **your own drone camera** (Camera Module 3) at the height and angle you will inspect from
  (e.g. 5–10 m, looking at the pipe racks). The model learns best from the same kind of photos it will see.
  * Easy way: fly manually (or hold the drone/Pi) and capture with
    `rpicam-still -o pipe_001.jpg`, or record a video and take every ~20th frame.
* Add variety: different pipes (thin/thick, painted/bare, horizontal/vertical, single/racks),
  morning/noon/evening light, near/far, partly hidden pipes, and **pipes with rust**. Your existing
  corrosion images can be reused here too.
* **Photos without pipes** (ground, roofs, walls, tanks, trees, vehicles) teach the model what is *not*
  a pipe. These are labelled as *empty* (no boxes).

Optional: public pipe datasets exist on **Roboflow Universe** (search "pipe"). You can add some, but check
the licence and keep most photos from your own plant.

---

## Step 2: Label the pipes in Roboflow (free, in the browser)

1. Go to **roboflow.com** → sign up (free) → **Create New Project**
   * Project type: **Object Detection**
   * Annotation group / class: `pipe`
2. **Upload** all photos (with and without pipes).
3. Open each photo → draw a **box** around every visible pipe:

   | ✅ Do | ❌ Don't |
   |---|---|
   | One box per pipe (or per straight section if it bends) | One giant box around a whole pipe rack |
   | Box the **visible** part, edge to edge | Include the pipe's shadow |
   | Label partly hidden pipes too | Skip small/far pipes that are clearly visible |
   | Keep labelling the same way in every photo | Change rules halfway |

   * Photos **without** a pipe: mark them **"Null"** (no boxes). In Roboflow, open the image and press
     *Mark Null*.
   * Speed-up: after ~50 labelled photos, Roboflow's **Label Assist** can suggest boxes. Just check and correct them.
4. **Generate** a dataset version:
   * Train / Valid / Test split: **70 / 20 / 10**
   * Preprocessing: **Auto-Orient**, **Resize → Stretch to 640×640**
   * Augmentation (makes the model robust): **Flip horizontal**, **Brightness ±25 %**, **Blur up to 1 px**,
     **Rotation ±10°**, output ×2 or ×3
5. **Export** → Format **YOLOv8** → **Download zip** (e.g. `pipe_dataset.zip`).
   It contains `train/`, `valid/`, `test/` folders and `data.yaml`.

---

## Step 3: Train on Google Colab (free GPU, ~20–40 min)

The Raspberry Pi is too slow for training. Use Colab:

1. Open **colab.research.google.com** → *New notebook*.
2. Menu **Runtime → Change runtime type → T4 GPU** → Save.
3. Click the 📁 folder icon on the left → upload `pipe_dataset.zip` and `tools/train_pipe_model.py`.
4. Run these cells one by one:

```python
!pip install ultralytics
!unzip -q pipe_dataset.zip -d pipe_dataset
!python train_pipe_model.py --data pipe_dataset/data.yaml --epochs 100
```

5. At the end it prints something like:

```
best model : runs/detect/pipe_yolov8n/weights/best.pt
mAP50      : 0.912   (aim for > 0.80)
```

6. Download `runs/detect/pipe_yolov8n/weights/best.pt` (right-click → Download).
   Also download `results.png` and `val_batch0_pred.jpg` from the same folder. They make good
   figures for your report.

**Reading the result:**

| mAP50 | Meaning | What to do |
|---|---|---|
| > 0.85 | Very good | Use it |
| 0.70 – 0.85 | OK | Usable; more/different photos will improve it |
| < 0.70 | Weak | Check labels are consistent, add more photos (especially the kinds it misses), train 150 epochs |

---

## Step 4: Put it on the Raspberry Pi

1. Copy `best.pt` to the Pi:
   ```
   uav/corrosion_detection/pipe_model/best.pt
   ```
2. In `config.py` set:
   ```python
   PIPE_CHECK = True
   PIPE_MODEL_PATH = os.path.join(BASE_DIR, "corrosion_detection", "pipe_model", "best.pt")
   PIPE_CONFIDENCE = 0.40
   ```
3. Start `python3 app.py`. The terminal shows `[YOLO] pipe model loaded ... classes=['pipe']`.
   The dashboard's camera section shows **"Pipe check active"**, and the corrosion-mission
   confirm dialog lists it under the pre-flight checks.

---

## Step 5: Test before flying

Put 20–30 photos you did **not** use for training into a folder `test_photos/` (some with pipes, some
without, some with rust on pipes, and if possible rust **not** on a pipe). Then run:

```bash
python3 tools/test_models.py --images test_photos \
        --pipe-model corrosion_detection/pipe_model/best.pt
```

Open `test_results/`. Each photo has blue pipe boxes, red corrosion-on-pipe boxes and grey "ignored rust"
boxes, plus `results.csv`. Check:

* Photos without pipes → `NO_PIPE`
* Clean pipes → `PIPE_OK`
* Rusty pipes → `CORROSION`
* Rust on something else → grey box, not counted

**Tuning (config.py):**

| Problem | Change |
|---|---|
| Pipes are missed | lower `PIPE_CONFIDENCE` (e.g. 0.30) |
| Non-pipes detected as pipes | raise `PIPE_CONFIDENCE` (e.g. 0.55) |
| Real corrosion at a pipe edge gets ignored | lower `CORROSION_ON_PIPE_MIN_OVERLAP` (e.g. 0.15) |
| Rust near (not on) pipes is counted | raise `CORROSION_ON_PIPE_MIN_OVERLAP` (e.g. 0.5) |

---

## Option A differences (one combined model)

1. Open your **existing corrosion dataset** in Roboflow (or upload it), add the class `pipe`.
2. Add **pipe boxes to every image that shows a pipe**, including all the old corrosion images.
3. Add the new pipe / no-pipe photos as in Step 1.
4. Train exactly as in Step 3, but the result replaces your corrosion model:
   `corrosion_detection/training_results/corrosion_yolov8n/weights/best.pt`. Keep a backup of the old one!
5. In `config.py` leave `PIPE_MODEL_PATH = None`. The code finds the `pipe` class automatically.
   The class name must be exactly `pipe` (or change `PIPE_CLASS_NAME`).

---

## What to write in your report

* **Two-stage detection:** stage 1 detects pipes (region of interest); stage 2 detects corrosion and
  accepts it only if ≥ 30 % of the corrosion box lies on a detected pipe.
* **Why:** it reduces false alarms (rust on non-pipe objects), saves storage (only evidence photos are
  kept) and gives an **inspection coverage map** (every inspected pipe section is logged with GPS even
  when it is clean).
* Report the dataset size, split, augmentation, epochs, and the mAP50 / precision / recall printed by
  `train_pipe_model.py`, plus `results.png`.
