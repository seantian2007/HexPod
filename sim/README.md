# MuJoCo simulation of the Macaroon hexapod

Step 1 of the Dec 18 plan: a rigid-body model of the robot, driven by the **same** gait and IK as
the real robot, so the sim can later supply the EKF's motion model (mean and covariance of the
body motion per walk command).

| file | what it is |
|---|---|
| `hexapod.xml` | MJCF model: body, 6 legs x 3 hinge joints, 18 position servos, rubber feet, IMU site |
| `hexsim.py` | `HexSim`: one `frame()` = one 20 ms firmware frame (shaper, Walker, body_ik, 3 deg clamp, odometry) + 20 physics steps of 1 ms |
| `run_walk.py` | walks straight like `Robot.walk()` and prints commanded odometry vs real motion |
| `replay.html` | 3D replay in a browser of a run saved with `--export` (open the file, then "打开自己导出的 JSON") |

## Run (from the repo root, the folder with `constants.py`)

```
pip install mujoco
python -m sim.run_walk                 # ripple, 1 x walk(300), prints s = real/odo
mjpython -m sim.run_walk --view        # 3D viewer, real time (macOS needs mjpython; Windows/Linux: python)
python -m sim.run_walk --export run.json   # save every frame for replay.html
python -m sim.run_walk --calls 6       # 6 x walk(50)
python -m sim.run_walk --gait tripod --calls 6
python -m sim.run_walk --friction 0.5 --kp 10
```

Viewer: drag = rotate, right-drag = pan, scroll = zoom, double-click a body to select it,
Ctrl + right-drag to push it. Space pauses. A CSV of every frame is written to `sim/logs/`.

## Model numbers that are estimates (refine by weighing / measuring)

- masses: body 1.00 kg, per leg 0.205 kg (two 60 g servos on the leg), total 2.14 kg
- servo: position actuator kp 20 N m/rad, torque limit 2.2 N m, joint damping 0.6 N m s/rad
  (back-EMF: 2.2 N m stall / ~200 deg/s no-load), armature 0.005 kg m^2
- foot: sphere r 6 mm, friction 0.9, contact solref 5 ms
- not modelled yet: servo backlash/deadband (tibia has the most), gyro drift, floor slope
