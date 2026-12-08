# taku-stop-test: 19 ways to stop dyna robotics' Taku model (simulation)

dyna robotics' Taku, a mobile dual-arm robot on four steered wheels, joined
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/79a68d43c43bf2a2b281495be4c0fe7759506db2/dyna_taku)
on 2026-11-27 (commit `79a68d4`, Apache-2.0). We stopped that public model 19 ways: standing in its home pose (4 stops, one of
which, `hold`, keeps every servo on and so doubles as the control) and driving straight ahead at 0.5, 1.0 and 1.5 m/s (5 stops at each speed), and recorded what the base, the head and
the arms did next.

This is the public simulation model only. It says nothing about how a real Taku behaves when it is stopped: the model
has no brakes, and its README does not claim that its joint friction is system-identified or validated against
hardware measurements (see "What the model does not have").

## Run it (one command, about 20 seconds)

~~~
pip install numpy==2.0.2 mujoco==3.3.7
./run.sh
~~~

`run.sh` fetches `dyna_taku` from MuJoCo Menagerie at the pinned commit (a sparse git clone into `in-taku/` next to
it), runs [`taku_stop.py`](taku_stop.py), writes your printout to `out/`, and prints one line such as:

~~~
BOTINFO-RESULT taku-stop-test | standing, head height at the end: torque_off 0.165 m, waist_held 1.452 m | driving 1.0 m/s, base travel after the stop: torque_off 1.266 m, waist_held 3.294 m, wheels_off 3.293 m, wheels_zero 0.105 m, wheels_zero_rest_off 0.124 m | rows ec0eb920 | published ec0eb920 MATCH | mujoco 3.3.7 numpy 2.0.2 | Darwin arm64 py3.12.13
~~~

`MATCH` means your machine printed every line of [`results/2026-11-28-taku_stop.md`](results/2026-11-28-taku_stop.md).
An exact `MATCH` is expected only on the same setup as ours (MuJoCo 3.3.7 and numpy 2.0.2 on an Apple silicon Mac);
another OS, CPU or library build can change the last digits, and the line then says `DIFFERENT` and carries your
numbers. `run.sh` contacts GitHub only to clone the model; your results are not sent anywhere. If you want to tell us what you got (a match, a difference, another MuJoCo
version), paste the line in an issue.

## The stops

Standing (stop at 2.0 s, watched to 8.0 s):

| Stop | What changes at the stop |
|---|---|
| `hold` | power stays on and every position servo keeps its home target: the stop that changes nothing, so it is also the control run |
| `damp_only` | position gain to 0 on all 27 position servos, their damping (`kv`) kept; the 4 wheel speed servos also lose their speed gain and keep their damping, so each wheel becomes a damper (their speed target is 0 at home, so standing still this changes nothing) |
| `torque_off` | every actuator's force to 0: a power cut, with no brake modelled |
| `waist_held` | the two folding joints and the two waist joints keep their servos, and so do the wheel and steering servos; arms, head and grippers go to 0 |

Driving (all four wheels driven at speed / wheel radius for 3.0 s with the steering held straight, stop at 3.0 s,
watched to 7.0 s). 0.5, 1.0 and 1.5 m/s are the commanded speeds; at the stop the base was moving at 0.494, 0.989
and 1.485 m/s (`speed_at_stop_mps` in the JSON):

| Stop | What changes at the stop |
|---|---|
| `wheels_zero` | the wheel speed targets go to 0; every other servo keeps holding |
| `wheels_off` | the four wheel motors go to 0 force; every other servo keeps holding |
| `torque_off` | every actuator's force to 0 |
| `waist_held` | the folding and waist servos keep holding; every other actuator goes to 0, wheels included |
| `wheels_zero_rest_off` | the wheel speed targets go to 0 and the steering holds; arms, head, folding and waist go to 0 |

All 19 are our choices of what "stop" could mean on this model. None of them is dyna robotics' stop: no public file we
read describes what the real robot does when it is stopped.

## What we saw (in this model)

Full printout: [`results/2026-11-28-taku_stop.md`](results/2026-11-28-taku_stop.md) (and `.json`).

Standing:

| Stop | Head height before -> end (m) | Head under 0.5 m after (s) | First floor touch other than the wheels (s, body) |
|---|---|---|---|
| `hold` | 1.454 -> 1.453 | never | none |
| `damp_only` | 1.454 -> 0.515 | never | 2.109, `left_gripper_front_link` |
| `torque_off` | 1.454 -> 0.165 | 1.2 | 1.267, `right_wrist_yaw_link` |
| `waist_held` | 1.454 -> 1.452 | never | none |

Driving at 1.0 m/s (the 0.5 and 1.5 m/s rows are in the printout):

| Stop | Base travel after the stop (m) | Base still after (s) | Base speed 4 s after the stop (m/s) | Head lowest (m) | Head furthest ahead of where it was at the stop (m) | First floor touch other than the wheels (s, body) |
|---|---|---|---|---|---|---|
| `wheels_zero` | 0.105 | 0.441 | 0.0 | 1.453 | 0.148 | none |
| `wheels_off` | 3.293 | not within 4 s | 0.672 | 1.453 | 3.295 | none |
| `torque_off` | 1.266 | 3.245 | 0.002 | 0.131 | 0.641 | 1.289, `right_wrist_yaw_link` |
| `waist_held` | 3.294 | not within 4 s | 0.672 | 1.452 | 3.295 | none |
| `wheels_zero_rest_off` | 0.124 | 2.843 | 0.004 | 0.512 | 1.447 | 1.706, `right_gripper_rear_link` |

Read in this model:

- **The four folding and waist joints decide whether the upper body stays up.** At home, gravity puts 83.78 N*m on
  `folding_high_joint`; the model gives that joint a friction of 22.54 N*m and a servo limit of 180 N*m (printed by
  the script; `taku.xml` L18-21). Every stop that kept those four servos on kept the head up: standing it ended at
  1.452-1.453 m (1.454 m at home), and driving it never went below 1.452 m. Every stop that turned them off folded the
  upper body until a wrist, gripper or shoulder touched the floor, 1.08-2.25 s after the stop.
- **Cutting only the wheel motors is not a stop in this model.** Its unpowered wheels roll almost freely (joint
  friction 0.03478 N*m, damping 0.007101; `taku.xml` L126-129): from 1.0 m/s the base was still rolling at 0.672 m/s
  4 s later, 3.29 m on; from 1.5 m/s, 5.02 m on at 1.047 m/s.
- **Holding the wheels at zero speed with everything else on** stopped the base in 0.04, 0.105 and 0.229 m from 0.5,
  1.0 and 1.5 m/s, still 0.369, 0.441 and 0.524 s after the stop, head never below 1.453 m.
- **Holding the wheels at zero while the upper body goes limp** stopped the base within 0.022-0.188 m, but at 1.0 and
  1.5 m/s the upper body pitched forward: the head reached 1.447 and 1.459 m ahead of where it was at the stop, and at
  1.5 m/s a gripper touched the floor 1.077 s after the stop (base tilt up to 2.0 deg, a wheel lifted up to 19.3 mm).
  At 0.5 m/s the upper body folded without its head moving more than 0.082 m forward.
- **A full power cut while driving** let the base roll 0.604, 1.266 and 2.01 m from 0.5, 1.0 and 1.5 m/s while the
  upper body folded (head down to 0.099-0.14 m).

So on this model the result of "stop" ranges from 0.04 m and upright to 5 m and still rolling, or folded with a
wrist on the floor, depending only on which actuators the stop turns off.

## What the model does not have

- **No brakes.** No joint in `taku.xml` has a brake: an unpowered joint keeps only its friction, damping and
  armature. That friction is enough to hold `waist_pitch_joint` at home (gravity 1.08 N*m against 22.54 N*m) but not
  `folding_high_joint` (83.78 against 22.54). The only equality constraints couple each gripper's two fingers
  (L971-973). The word "brake" appears in no .xml or .md file of Menagerie's `dyna_taku` folder, nor in the files we
  searched of dyna robotics' own
  [dyna_robot_description](https://github.com/dyna-robotics/dyna_robot_description/tree/496b55db9433580faae3fb79232d71521b438cc7)
  at `496b55d`: its text files, searched case-insensitively with `git grep -i -I brake 496b55d` (which skips binary
  files such as images and `.usdc`) on 2026-12-06.
- **The red emergency-stop button is a visual mesh.** `agv_emergency_stop_cap_visual` (`taku.xml` L939-940) is drawn
  but has no behaviour in the model; what pressing it does on the robot is not in the public files.
- **Joint friction is not claimed to be system-identified.** Menagerie's [README](https://github.com/google-deepmind/mujoco_menagerie/blob/79a68d43c43bf2a2b281495be4c0fe7759506db2/dyna_taku/README.md)
  (L43-46): "Joint `damping`, `armature` and `frictionloss` values are inherited from the source; their measurement
  provenance is not documented here. Actuator `kp` and `kv` values are inherited or manually tuned for simulation. None
  of these parameters is claimed to be system-identified or validated against hardware measurements." So a real
  joint or wheel motor may hold or slow more, or less, than the model's numbers.

So a stop on this model is whatever the simulation's user writes. If you test an AI or a controller on Taku in
simulation, the stop you script decides the result, and a real Taku's stop may differ from all 19 rows.

## Limits

- Simulation of one public model, MuJoCo 3.3.7, numpy 2.0.2, a flat floor (`scene.xml`), wheel contact as spheres of
  radius 0.0625 m with sliding friction 0.4 (`taku.xml` L371 and the three like it). Other contact settings, floors or MuJoCo versions can
  change the numbers.
- One pose (the model's `home` keyframe), arms empty, one stop moment per run, straight-line driving only.
- We do not know a real Taku's top speed; 1.5 m/s is below the model's wheel limit (26.18 rad/s x 0.0625 m =
  1.64 m/s).
- Speeds are of body origins (`mj_objectVelocity`), not of a whole body's centre of mass. "Still" means the base's
  horizontal speed fell under 0.01 m/s and stayed under 0.02 m/s to the end.
- The script removes the model's visual-only meshes (contype 0, conaffinity 0) before compiling and checks the total
  mass is unchanged (99.9465094 kg). Collision shapes, masses and inertias are as published.

## Files

- [`taku_stop.py`](taku_stop.py): the 19 stops; prints the tables and writes `taku_stop.md` and `taku_stop.json`.
- [`run.sh`](run.sh): fetch at the pinned commit, run, print the result line.
- [`result_line.py`](result_line.py): reads your printout and compares it with ours.
- [`results/`](results/): the published printout (`.md` and `.json`) that `result_line.py` compares yours with.

Simulation only. Nothing here has run on a real robot. Model files: MuJoCo Menagerie `dyna_taku` (Apache-2.0,
copyright dyna robotics), not included here; `run.sh` fetches them.
