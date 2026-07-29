# Antenna-Inspired Tactile Sensing & Classification

Code and data for the paper **“Antenna-inspired classification”** (Lingsheng Meng).
This repository lets you (1) **simulate an insect-like antenna in MuJoCo** as it sweeps into
objects, (2) turn the resulting motion into a **tactile dataset**, (3) **decompose** it with
constrained convolutive NMF, (4) **classify** object shape/size/location, and (5) reproduce
every figure in the paper — plus a matching **robotic antenna** model for sim-to-real transfer.

> **New here / just want the MuJoCo model?** Jump to [Install](#install) → [Quick start](#quick-start-run-your-first-simulation).
> It takes ~5 minutes to see an antenna bend against a ball and write out a tactile trace.

---

## How the model works (read this first — it explains everything)

The antenna is **not** a special sensor model. It is a **serial chain of hinge-jointed
cylinder segments**, each with its own passive `stiffness` and `damping` (a spring that
returns the segment to straight). There are **no `<actuator>` and no `<sensor>` tags anywhere.**

- A heavy **collision object** (ball / box / triangle) is the only *driven* body: each step it
  moves at a constant velocity into the antenna.
- The antenna bends **passively** from the contact, then springs back.
- The **“tactile image” / “tactile fields” is simply the vector of hinge joint angles**
  (`data.qpos[7:]`) recorded over time. `qpos[0:7]` is the free-floating object’s pose;
  everything after is one angle per antenna segment.

So a simulation output is just a CSV: **column 0 = time (ms), columns 1…N = joint angles**
(N = 140 for the biological antenna, 8 for the robotic one).
Different object shapes/sizes/contact-points produce different angle patterns → that is different tactile fields.

---

## Install

### Python (for the MuJoCo simulations + parameter sweep)
```bash
conda create -n mujoco python=3.11 -y
conda activate mujoco
pip install -r requirements.txt
```
`requirements.txt` pins a known-good set (MuJoCo 3.10, NumPy 2.4, SciPy 1.17, scikit-learn 1.9,
glfw, PyOpenGL, imageio-ffmpeg …). MuJoCo ≥ 2.1 is required (native Python bindings).

- **Interactive GUI scripts** (`ImpulseSimulation.py`, `WallFollowingSimulation.py`) need a
  working **OpenGL/GLFW context** — run them on a machine with a display, or headless via
  `Xvfb` / EGL (`export MUJOCO_GL=egl`).
- **Dataset-generation scripts** run headless (`GUI2show=False`) — no display needed.

---

## Quick start: run your first simulation

```bash
conda activate mujoco
cd bio_antenna_model
python ImpulseSimulation.py          # opens a GUI window
```
You’ll see a 140-segment antenna get struck by a ball; segments are **colored by bending
magnitude** (blue = straight → red = strongly bent, via the `jet` colormap). When it finishes
it writes the joint-angle trace to `bio_antenna_model/results/demo_0.6_40_ball.csv`
(`0.6` = collision speed, `40` = contact location, `ball` = object).

Edit the hardcoded block at the top of `ImpulseSimulation.py` to change object/speed/location,
or point it at a different **mechanical profile** by switching the model path
(`models_for_CM_exp` → `models_for_CM_constant` / `models_for_CM_linear`).

**No display?** Generate the full dataset headless instead:
```bash
python ImpulseSimulation_for_ConfusionMatrix.py   # 90 sims -> results/results_for_ConfusionMatrix_demo/*.csv
```

---

## The three antenna models

| Model | Folder | Segments | Timestep | What it is |
|---|---|---|---|---|
| **Biological** | `bio_antenna_model/models/` | **140** hinges | 0.01–0.02 | The insect antenna used in the paper. |
| **Robotic** | `rob_antenna_model/models/` | **8** hinges | 0.5 | The physical robot antenna (for sim-to-real). |


**Mechanical profiles** (how per-segment stiffness decays base→tip) — switch by changing the
model subfolder / path: `exp` (exponential), `constant`, `linear`.

**Collision objects** — each model comes in 6 variants + a mesh:
`imp_ball.xml`, `imp_ballBig.xml`, `imp_box.xml`, `imp_boxBig.xml`, `imp_triangle.xml`,
`imp_triangleBig.xml` (triangles reference `triangle.STL`; ball/box use MuJoCo primitives).
Wall-following uses a long tilted wall instead: `bio_antenna_model/models/models_for_wall_following/opt_wall_{exp,constant,linear}.xml`.

To visualize any model directly: `python -m mujoco.viewer --mjcf bio_antenna_model/models/models_for_CM_exp/imp_ball.xml`

---

## Repository structure

```
main/
├── bio_antenna_model/          BIOLOGICAL antenna (140 seg)
│   ├── models/                 XMLs: 3 profiles × 6 objects + wall-following
│   ├── functions/run_impulse_simulation.py   core sim engine (run_simulation(...))
│   ├── ImpulseSimulation.py                   single GUI demo
│   ├── ImpulseSimulation_for_ConfusionMatrix.py   generate 90-sim tactile dataset
│   ├── WallFollowingSimulation.py             interactive wall-following (keys: r/i/s)
│   ├── data/initial_shape_wall.csv            pre-bent initial pose (140 angles)
│   └── results/                               output CSVs
├── rob_antenna_model/          ROBOTIC antenna (8 seg) for sim2real
│   ├── models/                 rob_*.xml (6 objects) + opt_rob.xml
│   ├── script/run_collision.py core sim engine
│   ├── Impulse_for_confusionMatrix.py         generate robotic tactile dataset
│   └── results/                30 CSVs used to train the sim2real SVM
```

---

## End-to-end workflow (raw → figures)

1. **Simulate the biological tactile dataset** → `bio_antenna_model/ImpulseSimulation_for_ConfusionMatrix.py`
   (90 sims = 6 objects × 3 speeds × 5 locations; switch profile via the XML path).
2. **Simulate the robotic dataset** → `rob_antenna_model/Impulse_for_confusionMatrix.py`.

---