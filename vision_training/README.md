# Vision: training a new Nemo robot detection model

This guide explains, step by step and for complete beginners, how to train a new
model that lets the camera recognize each Nemo robot. No prior knowledge of
machine learning is needed.

## Table of contents

- [The big picture](#the-big-picture)
- [Folder contents](#folder-contents)
- [Step 0: Setup](#step-0-setup)
- [Step 1: Take pictures](#step-1-take-pictures)
- [Step 2: Move the pictures into the Vision folder](#step-2-move-the-pictures-into-the-vision-folder)
- [Step 3: Label the pictures](#step-3-label-the-pictures)
- [Step 4: Split the pictures into three groups](#step-4-split-the-pictures-into-three-groups)
- [Step 5: Train the model](#step-5-train-the-model)
- [Step 6: Check that the model is good](#step-6-check-that-the-model-is-good)
- [Step 7: Use the new model in Aetherius](#step-7-use-the-new-model-in-aetherius)
- [Fixing labeling mistakes](#fixing-labeling-mistakes)
- [Command summary](#command-summary)
- [Troubleshooting](#troubleshooting)
- [Technical details](#technical-details)

---

## The big picture

The **model** (for example `best5.pt`) is a file that lets the camera recognize
each Nemo robot and tell them apart. It is a YOLO neural network: give it an
image, and it returns a box around each robot with the robot's name.

To learn, the model needs to see **hundreds of pictures** in which a human has
marked where each robot is and which robot it is. Marking a picture like this is
called **labeling**.

The process has 7 steps:

1. **Take pictures** of the robots with Aetherius (or any other camera).
2. **Move them** into the Vision folder.
3. **Label them**, with the help of `best9.pt` to go faster.
4. **Split them** into three groups (training / validation / test).
5. **Train** the new model.
6. **Check** that it is good.
7. **Use it** in Aetherius.

The training starts from the same base model as `best5.pt`, trains longer
(with automatic early stopping) and uses gentler, more realistic data augmentation:

| Parameter    | Value                                                         |
|--------------|---------------------------------------------------------------|
| Base model   | `yolo11n.pt` (YOLO11 nano, already knows common objects)      |
| Epochs       | up to 100, stops after 25 epochs without improvement          |
| Image size   | 640                                                           |
| Batch        | 16                                                            |
| Classes (ID) | 0 `Nemo_Y`, 1 `Nemo_T`, 2 `Nemo_R`, 3 `Nemo_B`, 4 `Nemo_N`    |
| Split        | 60 % train / 20 % valid / 20 % test                           |
| Augmentation | hue 0.005, saturation 0.3, brightness 0.5, vertical flip 0.5, zoom ±25 % |

All these settings live in [config.py](config.py).

---

## Folder contents

```
vision_training/
├── README.md             this guide
├── config.py             shared settings (classes, training values, paths)
├── 1_extract_frames.py   video -> images (only if you start from a video)
├── 2_prelabel.py         labeling assisted by best9.pt
├── 3_split_dataset.py    labeled images -> train / valid / test
├── 4_train.py            training + final evaluation on the test set
├── 5_test.py             live tracking test (same tracker as the dashboard)
├── evaluate.py           scores one or more models on the test pictures (any time)
├── requirements.txt      Python packages to install
├── models/
│   ├── best5.pt … best9.pt  trained models (best9.pt: current model, used for pre-labeling)
│   └── yolo11n.pt        starting point for training
├── runs/                 training results and test scores of each model
├── tools/
│   ├── labelImg.exe          manual labeling tool (Windows, not in the repository: see step 3b)
│   ├── move_empty_frames.py  moves unlabeled pictures with no robot out of data/frames
│   ├── propose_labels.py     best9.pt + color corrections -> data/proposals/
│   ├── remove_duplicates.py  moves near-identical pictures out of data/frames
│   └── xml_to_yolo.py        converts labelImg .xml files (PascalVOC) into .txt (YOLO)
└── data/
    ├── videos/               your raw videos (optional)
    ├── frames/               your pictures + their .txt label files
    ├── frames_empty/         created by move_empty_frames.py
    ├── frames_duplicates/    created by remove_duplicates.py
    ├── frames_xml_backup/    created by xml_to_yolo.py
    └── dataset/              created automatically by step 4
```

> **Not in the Git repository:** `data/` (pictures and dataset, about 2 GB) and
> `tools/labelImg.exe` are too big and are ignored by Git. After cloning, create
> the folder for your pictures with `mkdir -p data/frames`, and get labelImg as
> explained in [step 3b](#3b-manual-labeling-of-rejected-pictures).

---

## Step 0: Setup

### Open a terminal

Every command in this guide is typed in a **terminal**:
- **Mac**: open the *Terminal* application.
- **Windows**: open *Anaconda Prompt* or *PowerShell*.

Type the command, then press **Enter**.

### Go to the Vision folder

```bash
cd path/to/Stage_1_Cesure/Vision
```

`cd` means "go into this folder". Replace `path/to` with the real location, for
example `cd /Users/<you>/Documents/Stage_1_Cesure/Vision`.
**All the following commands must be run from this `Vision` folder.**

### Install the required packages (only once)

```bash
pip install -r requirements.txt
```

> If `pip` or `python` is not found, try `pip3` and `python3` instead.

---

## Step 1: Take pictures

### 1.1 Place the camera

Put the camera **exactly where it will be during real use**: same height, same
angle, same lighting. The model learns to recognize the robots *as the camera
sees them*. If the camera moves between training and use, detection gets worse.

### 1.2 Record pictures with Aetherius

Launch Aetherius (from the `system` folder):

```bash
cd path/to/Aetherius/system
../venv/bin/python main.py
```

In the dashboard, under the video, there are two buttons. Pictures are saved in
`system/Pic/`.

| Button             | What it does                                                                                                   |
|--------------------|----------------------------------------------------------------------------------------------------------------|
| **"Snapshot"**     | Saves **one single picture**. The indicator flashes **blue**. **Recommended.**                                  |
| **"Save Picture"** | Continuous recording: the indicator turns **green** and every camera frame is saved. Click again to stop (**red**). |

The saved pictures are the **raw camera images** (full resolution, without the
boxes and robot names you see in the dashboard). This is exactly what training
needs.

> **Good method:**
> 1. place the robots;
> 2. click **Snapshot**;
> 3. move the robots;
> 4. repeat.
>
> ⚠️ With **Save Picture**, several pictures are saved **per second**. If you
> leave it on without moving anything, you get hundreds of nearly identical
> pictures that teach the model nothing. Only use it while the robots are moving.

You can also use pictures taken another way (phone, other software), or a video
(see [Starting from a video](#starting-from-a-video) below).

### 1.3 Which pictures to take?

**Variety** is what makes a good model. Make sure you have:
- robots **everywhere** in the image: center, corners, edges;
- robots **facing every direction**;
- robots **close to each other**, even touching;
- **every robot** (Y, T, R, B, N), each one well represented;
- a few pictures with **no robot at all** (this teaches the model not to see
  robots where there are none);
- different **lighting** if the room changes during the day.

**Target: a few hundred pictures.** More and more varied = better.

### Starting from a video

If you have a video instead of pictures, put it in `data/videos/` and run:

```bash
python 1_extract_frames.py data/videos/my_video.mp4 --step 5
```

This saves the frames in `data/frames/`. `--step 5` keeps only 1 frame out of 5,
because consecutive frames are nearly identical. Each video gets its own file
name prefix, so you can extract several videos without overwriting anything.

**If you already have pictures, skip this.**

---

## Step 2: Move the pictures into the Vision folder

Move all the pictures from `system/Pic/` to `vision_training/data/frames/`
(drag and drop in the Finder / Explorer, or with this command on Mac):

```bash
mv ../system/Pic/*.png data/frames/
```

Accepted formats: `.jpg`, `.jpeg`, `.png`, `.bmp`.
iPhone `.heic` photos must be converted to `.jpg` first.
Every picture must have a unique file name.

---

## Step 3: Label the pictures

### What is a label?

For each picture `img_123.png`, a text file `img_123.txt` is created next to it.
It contains one line per robot:

```
2 0.512 0.334 0.061 0.098
```

Meaning: *"robot number 2 (`Nemo_R`) is in a box whose center is at 51 % of the
image width and 33 % of its height, and whose size is 6 % × 10 % of the image."*

**You never write these files by hand.** The tools do it for you.

Robot numbers:

| Number | Robot  |
|--------|--------|
| 0      | Nemo_Y |
| 1      | Nemo_T |
| 2      | Nemo_R |
| 3      | Nemo_B |
| 4      | Nemo_N |

### Recommended: remove duplicates first

With continuous recording, most pictures are nearly identical. They don't help
the model learn, they waste your labeling time, and they make the final test
score look better than it really is (the same scene ends up in both train and
test). Remove them before labeling:

```bash
python tools/remove_duplicates.py --dry-run
```
```bash
python tools/remove_duplicates.py
```

Two pictures are duplicates when they show the same robots, no robot moved more
than 15 px, and the robots did not turn (the pixels inside each box barely
changed). Pictures that are already labeled are kept first. Duplicates are moved
(with their `.txt`) to `data/frames_duplicates/`: nothing is deleted.

### Optional: remove pictures with no robot

Pictures with no robot are useful, but only a few of them (about **10 % of the
dataset**). Too many and the model mostly learns to detect nothing. Once you
have validated ~20–30 empty pictures with `s`, move the remaining empty ones
out of the way:

```bash
python tools/move_empty_frames.py
```

`best9.pt` checks every picture that has no `.txt` yet and moves those with no
robot to `data/frames_empty/`. Have a quick look in that folder: if a picture
there does contain a robot, move it back to `data/frames/`.
(Add `--dry-run` to only list them without moving anything.)

### 3a. Pre-labeling with best9.pt (most of the work)

`best9.pt` can already recognize the robots. It proposes the boxes, and you only
**accept or reject** each proposal.

```bash
python 2_prelabel.py
```

A window opens with the first picture and the proposed boxes.
**Click on the window first** so the keyboard acts on it, then look carefully:

| Key | When                                                                                       | What happens                                                    |
|-----|--------------------------------------------------------------------------------------------|-----------------------------------------------------------------|
| `s` | **Every** robot has a box, **every** box has the right name, **no** extra box              | The `.txt` is saved, next picture                               |
| `n` | **Any** mistake: missing robot, wrong name, box on something that is not a robot, bad box | Nothing is saved, next picture (you will fix it in step 3b)    |
| `q` | You want a break                                                                           | Quit. Run the command again later to resume where you stopped  |

The terminal shows the name of each picture, for example:

```
[57/300] img_1759752231456.png
   2 0.512 0.334 0.061 0.098
  -> saved
```

Note: a picture with **no robot and no box** is correct → press `s`.
But don't validate too many of them (see above): about 10 % of the dataset is enough.

Tip: consecutive camera frames are nearly identical. You don't need to validate
every one of them; variety matters more than quantity.

> ⚠️ **Be strict.** A wrong label saved with `s` teaches the model a mistake.
> When in doubt, press `n`. If you did save a mistake, see
> [Fixing labeling mistakes](#fixing-labeling-mistakes).

### 3a (alternative). Review improved proposals

best5.pt systematically calls the pink robot "Nemo_R" and misses half-hidden
robots. `tools/propose_labels.py` fixes most of this from the robots' colors
and writes proposals to `data/proposals/` (nothing is written to `data/frames/`):

```bash
python tools/propose_labels.py
```
```bash
python 2_prelabel.py --proposals data/proposals
```

Same keys as above (`s` / `n` / `q`). Box colors: **green** = best5 box,
**orange** = name corrected from color, **magenta** = robot added from its color
(box size estimated, look closely). Yellow notes at the bottom explain what was
changed. The color ranges were measured under the lab lighting: if the lighting
or the robots change, they must be measured again (see the top of the script).

### 3b. Manual labeling of rejected pictures

Pictures rejected with `n` have no `.txt` yet. Label them with **labelImg**.

**Install / launch:**
- **Windows**: run `tools/labelImg.exe` (not in the Git repository: download
  `windows_v1.8.1.zip` from the [labelImg releases](https://github.com/HumanSignal/labelImg/releases/tag/v1.8.1),
  unzip it and put `labelImg.exe` in `tools/`).
- **Mac / Linux**: labelImg is no longer maintained and **crashes with Python 3.10
  or newer** (`TypeError: arguments did not match any overloaded call: drawLine...`).
  Install it in a separate **Python 3.9** environment with Anaconda.

  Once:
  ```bash
  conda create -n labelimg python=3.9 -y
  ```
  ```bash
  conda activate labelimg
  ```
  ```bash
  pip install labelImg
  ```
  Every time you want to label:
  ```bash
  conda activate labelimg
  ```
  ```bash
  labelImg
  ```
  When you are done, go back to your usual environment to run the Vision scripts:
  ```bash
  conda deactivate
  ```
  The start of the terminal line shows the active environment: `(labelimg)` for
  labelImg, `(base)` for the Vision scripts. If `conda activate` asks for
  `conda init`, run `conda init zsh`, then close and reopen the terminal.

**In labelImg:**
1. **`Open Dir`** → choose `vision_training/data/frames`.
2. **`Change Save Dir`** → choose **the same folder**, `vision_training/data/frames`.
3. On the left, under the *Save* button, it says **`PascalVOC`**. Click it until
   it shows **`YOLO`**. **This is very important**: otherwise the files will not
   have the right format.
4. In the *View* menu, enable **Auto Save mode**.
5. Go to a picture without labels (pictures already validated show their boxes).
6. Press **`W`** and draw a **tight** rectangle around a robot (the whole robot,
   without too much margin).
7. A list of names appears: choose the right robot (`Nemo_Y`, `Nemo_T`, ...).
   **Never type a new name.**
8. Repeat for every visible robot, then click **`Next Image`** (or press `D`).

> ⚠️ **Never edit `data/frames/classes.txt`.** It defines which number is which
> robot. If the order changes, the model will mix up the robots.

### Adding a new robot

Add its name **at the end** of `CLASSES` in [config.py](config.py)
(for example `"Nemo_G"` → it gets number 5). `best5.pt` does not know this robot,
so it must be labeled manually in labelImg. Remember to update the dashboard too.

---

## Step 4: Split the pictures into three groups

```bash
python 3_split_dataset.py
```

The labeled pictures are copied into `data/dataset/`, **by blocks of time**:

| Group   | Share | What it is for                                                                                          |
|---------|-------|---------------------------------------------------------------------------------------------------------|
| `train` | 60 %  | Pictures the model **learns** from.                                                                      |
| `valid` | 20 %  | During training, used to check whether the model is really improving (it never learns from them).      |
| `test`  | 20 %  | At the very end, used to measure the final score on completely new pictures.                           |

**Why three groups?** A student who memorizes the answers gets 20/20 on exercises
they have already seen, but fails the exam. The `valid` and `test` groups are the
exam.

**Why blocks of time?** Two pictures taken a second apart are almost identical. If
one goes to `train` and the other to `test`, the model is tested on a picture it
has practically already seen, and the score looks better than it really is.
So pictures taken less than 10 seconds apart form one **block**, and a whole block
always goes to the same group. No `valid`/`test` picture is closer than 10 seconds
to a `train` picture.

Example output:

```
81 blocks of pictures (gap > 10 s between blocks)
train: 136 images (60%)
valid: 45 images (20%)
test : 45 images (20%)
```

If a group is far from its target share, the script says so: try another
`--seed`, or a smaller `--gap`. To separate the groups even more strictly, use a
bigger gap, for example `python 3_split_dataset.py --gap 30`.

Notes:
- Only pictures **with a `.txt`** are used. Rejected pictures you have not
  labeled yet are simply ignored.
- `data/frames/` is not modified: files are copied.
- `data/dataset/` is **deleted and rebuilt** each time you run this script, so
  run it again whenever you add or fix labels.
- The script also checks that every robot number is valid (0 to 4).

---

## Step 5: Train the model

```bash
python 4_train.py --name best7
```

`best7` is the name of the new model. Pick a name that does not exist yet
(`best7`, `best8`, ...).

### What happens

The model starts from `yolo11n.pt` (which already knows how to recognize common
objects) and looks at your pictures **up to 100 times**. Each full pass over the
pictures is called an **epoch**. If the score on the `valid` pictures has not
improved for 25 epochs, training stops early (the model has stopped learning).
See [Technical details](#technical-details) for how this differs from `best5.pt`.

The terminal shows one block per epoch:

```
Epoch    GPU_mem   box_loss   cls_loss   dfl_loss  ...
 12/100     0G      1.234      0.876      1.012   ...
                 Class  Images  Instances   P      R    mAP50  mAP50-95
                   all      60        280  0.91   0.88   0.93    0.71
```

- `12/40`: progress.
- The **`loss`** columns measure the model's error: they should **go down**.
- **`mAP50`** and **`mAP50-95`** measure quality on the validation pictures:
  they should **go up** towards 1.

### How long does it take?

**Several hours on a laptop CPU**, depending on the number of pictures. Keep the
computer plugged in and prevent it from going to sleep.

To go much faster:
- **Mac with an M1/M2/M3/... chip**: use its GPU
  ```bash
  python 4_train.py --name best7 --device mps
  ```
- **PC with an NVIDIA GPU**:
  ```bash
  python 4_train.py --name best7 --device 0
  ```

The result is then very close to, but not strictly identical with, the CPU recipe.

### Other options

| Option                     | Effect                                                                                          |
|----------------------------|-------------------------------------------------------------------------------------------------|
| `--start models/best5.pt`  | Start from best5 instead of yolo11n (*fine-tuning*). Useful to quickly add a few new situations. |
| `--epochs 60`              | Change the number of epochs.                                                                    |
| `--imgsz 640`              | Change the image size.                                                                          |
| `--batch 8`                | Change how many pictures are processed at once (lower it if you run out of memory).            |

### At the end

- The new model is saved as **`models/best7.pt`**.
- Graphs and details are in **`runs/best7/`**.
- The final score on the test pictures is printed and saved in
  **`runs/best7_test/`**.

---

## Step 6: Check that the model is good

### 6.1 Read the final score

At the end of training, a table like this is printed:

```
 Class    Images  Instances    P      R    mAP50  mAP50-95
   all        60        280  0.97   0.95   0.98    0.80
Nemo_Y        60         56  ...
Nemo_T        60         56  ...
```

- **P (precision)**: when the model says "this is Nemo_R", how often it is right.
- **R (recall)**: out of all the robots present, how many it finds.
- **mAP50**: the overall score. **Above 0.95 is very good.**

Also look at **each robot's line**: if one robot scores much lower than the
others, you need more pictures of that robot.

**Evaluate a model at any time**, without training again:

```bash
python evaluate.py models/best7.pt
```

To compare several models on the same test pictures:

```bash
python evaluate.py models/best7.pt models/best8.pt
```

A side-by-side table (mAP50 / recall per robot) is printed at the end. Graphs
are saved in `runs/best7_test/`, `runs/best8_test/`, ... (`--split valid` scores
the validation pictures instead).

> ⚠️ A model must be scored on pictures it was **not** trained on. If you ran
> `3_split_dataset.py` again after training a model, some of the new test
> pictures may have been in its training group, and its score will look too good.

### 6.2 Look at the graphs

Open the `runs/best7/` folder:

- **`results.png`**: the `loss` curves should go down and the `mAP` curves go up.
  If the `val/...loss` curves **go back up** at the end while the
  `train/...loss` curves keep going down, the model is **memorizing**
  (overfitting): add more varied pictures, or use fewer epochs.
- **`confusion_matrix.png`**: shows which robot is mistaken for which. Ideally
  everything is on the diagonal. If, say, Nemo_B and Nemo_N are often confused,
  add pictures where both appear together.
- **`val_batch0_pred.jpg`**: real examples of what the model detects.

### 6.3 Test live

```bash
python 5_test.py models/best7.pt 0
```

`0` is the webcam (try `1` if it opens the wrong camera). On a video:

```bash
python 5_test.py models/best7.pt data/videos/my_video.mp4
```

A window shows live tracking, and the terminal prints each robot's position.
Move the robots and check that names stay correct. Press **`q`** to quit.

### 6.4 Compare with the old model

```bash
python 5_test.py models/best9.pt 0
```

Only keep the new model if it does **better**.

---

## Step 7: Use the new model in Aetherius

1. **Copy** the new model (for example `vision_training/models/best10.pt`) into the `system/` folder.
2. Open `system/vision/tracker.py` and change the default model:
   ```python
   model_path: str = "best9.pt",
   ```
   becomes:
   ```python
   model_path: str = "best10.pt",
   ```
3. Restart Aetherius.

If anything goes wrong, put `"best9.pt"` back to return to the previous model.

---

## Fixing labeling mistakes

**I pressed `s` on a picture whose boxes were wrong.** No problem: just fix or
delete its `.txt` file.

### 1. Find the picture

In the terminal, just above `-> saved`, the script printed the picture's name:

```
[57/300] img_1759752231456.png
   2 0.512 0.334 0.061 0.098
  -> saved
```

The label file is `img_1759752231456.txt` in `data/frames/`.

### 2. Fix it (two options)

**Option A: delete the `.txt` and label again.**
Delete only the `.txt` file (not the picture!), in the Finder / Explorer or with:

```bash
rm data/frames/img_1759752231456.txt
```

The next time you run `2_prelabel.py`, this picture will be shown again: press
`n` this time, then label it manually in labelImg.

**Option B: fix it directly in labelImg.**
Open `data/frames` in labelImg (in `YOLO` format) and go to this picture: its
boxes are shown.
- **Wrong name**: double-click the robot name in the list on the right and pick
  the right one.
- **Extra box**: select it and press `Delete`.
- **Badly placed box**: move or resize it with the mouse.
- **Missing robot**: press `W` and draw the box.

Then save (**Cmd+S** / **Ctrl+S**).

### 3. Depending on where you are

- **Before step 4**: nothing else to do.
- **After step 4**: run `python 3_split_dataset.py` again so the dataset uses the
  fixed label.
- **After training**: the fix only counts if you train again (`4_train.py`).
  A single mistake among hundreds of pictures has very little effect, so this
  can wait until you have other fixes or new pictures to add.

---

## Command summary

```bash
cd path/to/Stage_1_Cesure/Vision
```
```bash
python 2_prelabel.py
```
```bash
python 3_split_dataset.py
```
```bash
python 4_train.py --name best7
```
```bash
python evaluate.py models/best7.pt
```
```bash
python 5_test.py models/best7.pt 0
```

(Plus `python 1_extract_frames.py <video> --step 5` if you start from a video.)

---

## Troubleshooting

| Problem                                              | Solution                                                                                                                  |
|------------------------------------------------------|---------------------------------------------------------------------------------------------------------------------------|
| `command not found: python` / `pip`                  | Use `python3` / `pip3`.                                                                                                   |
| `ModuleNotFoundError: No module named 'ultralytics'` | Run `pip install -r requirements.txt` (step 0).                                                                           |
| Keys `s` / `n` / `q` do nothing                      | Click on the picture window first.                                                                                        |
| `No labeled images` in step 4                        | No picture has a `.txt`: do step 3 first. Check that pictures are in `data/frames/`.                                     |
| `Invalid class ID` in step 4                         | A `.txt` contains a robot number above 4 (a new name was typed in labelImg). Open the file named in the message and fix it. |
| `Missing folder` in step 5                           | Run step 4 (`3_split_dataset.py`) first.                                                                                  |
| labelImg crashes on Mac with `TypeError: ... drawLine` | Python is too recent for labelImg: use a Python 3.9 environment (see step 3b).                                          |
| labelImg saves `.xml` files                          | The format is still `PascalVOC`: switch it to `YOLO`, then run `python tools/xml_to_yolo.py` to convert the existing `.xml` files (boxes are kept). |
| Training is very slow                                | Use `--device mps` (Mac) or `--device 0` (NVIDIA GPU).                                                                    |
| Out of memory during training                        | Lower the batch: `--batch 4`.                                                                                             |
| New model is worse than best5                        | More pictures, more varied, better labeled. Check the confusion matrix to see which robots to photograph together.       |
| The camera does not open in `5_test.py`              | Try another number: `1`, `2`, ...                                                                                         |

---

## Technical details

For those who want to know what the scripts do under the hood.

- **Training** starts from the original `Model.ipynb` cell:
  ```python
  YOLO("yolo11n.pt").train(data="data.yaml", epochs=40, imgsz=640, batch=8)
  ```
  but runs up to 100 epochs with `patience=25` (best7's validation loss was
  still decreasing at epoch 40) and a batch of 16.
  This is *transfer learning*: the network keeps what it learned on the COCO
  dataset and adapts its detection head to the 5 Nemo classes.
- **Data augmentation** (`AUGMENT` in [config.py](config.py)) differs from the
  Ultralytics defaults used for best5/best7. The robots are told apart mainly by
  colour, so hue and saturation jitter are lower (`hsv_h` 0.015 → 0.005,
  `hsv_s` 0.7 → 0.3): the strong defaults made Nemo_T look like Nemo_Y or
  Nemo_N. Brightness jitter is higher instead (`hsv_v` 0.4 → 0.5): best8, trained
  with 0.25, confused Nemo_N and Nemo_T in a video filmed with another exposure.
  Varying brightness while keeping hue stable makes the model rely on hue.
  The camera is fixed and looks straight down, so vertical flips are
  added (`flipud` 0.5) and the random zoom is reduced (`scale` 0.5 → 0.25).
- **Hold-out set** (`data/holdout/`): labeled pictures from the end of
  `mvmt_2_robots_10fps.mp4` (frames 170–232), never used for training. Its first
  part (frames 0–158) is in `data/frames/`. They check the model under a lighting
  that the test group does not contain:
  `python evaluate.py models/best9.pt --split holdout`.
- **`data.yaml`** is generated automatically by `4_train.py` in `data/dataset/`,
  with an **absolute path**. In the original repo, `path: Dataset5` + `../train`
  pointed outside the dataset, and lowercase folder names (`train`) did not match
  `Train`, which fails on Linux.
- **Pre-labeling** keeps detections with confidence ≥ 0.4 (same as the original
  `labeling.ipynb`).
- **Split** is made by blocks of time (`--gap 10` seconds by default): the capture
  time is read from the file name (`img_<ms>` from Aetherius, `<video>_<frame>`
  from `1_extract_frames.py`), otherwise from the file date. Blocks are assigned
  at random but reproducibly (`--seed 0` by default; change the seed to get a
  different split).
- **Tracking** in `5_test.py` uses ByteTrack (`model.track(..., persist=True,
  tracker="bytetrack.yaml")`), like the dashboard.
- **Aetherius "Save Picture"** saves the raw camera frame (BGR, full resolution),
  not the annotated 480×320 display frame.
- Hard-coded Windows paths from the original notebooks (`C:/Users/User/...`) are
  replaced with paths relative to the `Vision` folder.
