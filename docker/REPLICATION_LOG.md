---
venue: ICRA
year: 2024
repo: newdexterity__Open-Biomanual-Manipulation-System
url: https://github.com/newdexterity/Open-Biomanual-Manipulation-System
commit: 696125c
paper: "The New Dexterity Modular, Dexterous, Anthropomorphic, Open-Source, Bimanual Manipulation Platform: Combining Adaptive and Hybrid Actuation Systems with Lockable Joints"
languages: C++, Python, Arduino C++
ros: ROS 1 Noetic
upstream_docker: "none for the demo (Software/moah_src/Dockerfile_moa is a dev-environment template needing build args and a base image; Software/CaptoGloveDocker is the Bluetooth glove bridge)"
replication_files: Dockerfile, docker/run_demo.bash, docker/launch/demo.launch, docker/evaluate.py, docker/set_polhemus_origin.py
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: "bundled (moah_bags/moah_paper_how_r_u_2_actual.7z, 6.9 MB -> 28 MB bag: 48 s Polhemus recording, 15 stations at 240 Hz, of the paper's \"How are you\" motion)"
demo: "Headless replay of the paper's recorded \"How are you\" Polhemus motion through the authors' functional-anthropomorphism ros_control controllers (NLopt COBYLA IK) on their fake driver for both arms; evaluator compares robot wrist/elbow frames with the operator's"
run_command: "docker build --progress=plain -t osrr/newdexterity__open-biomanual-manipulation-system:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=34 --name osrr_obmp osrr/newdexterity__open-biomanual-manipulation-system:demo"
result: partial
result_detail: "All 11 catkin packages build; full playback pipeline runs on the bundled 48 s recording (2 runs + 1 calibration variant, identical behaviour). Right wrist follows operator with median error 1.1 cm (0.6 cm before it freezes at t=34.7 s because every NLopt call then throws roundoff-limited, 54% of moving windows frozen); left arm settles at joint limits (elbow 0, shoulder rotation +90 deg) with 16.5 cm median offset. Pre-set criterion (median wrist error <= 5 cm both arms) FAIL. Paper closed-access, no numbers compared; peak sim wrist speed 0.34-0.36 m/s vs README 0.36 m/s. Hardware untested."
fixes: "apt source snapshots.ros.org (403) -> packages.ros.org with current ros.key; python-is-python3 for #!/usr/bin/env python scripts; chmod +x on polhemus_glove scripts in the image copy; map_2_polhemus placeholder origin replaced by the authors' commented calibration in a generated URDF copy; headless launch without RViz; catkin_ws dir owned by non-root user"
image_size: 4.96 GB
build_minutes: 3
work_minutes: 45
date: "2026-12-20"
---

## Summary

OpenBMP/MOAH is a hardware repository (CAD, BOM, firmware) with a ROS 1 workspace
(`Software/moah_src`) for tele-manipulation of the bimanual robot from a Polhemus Liberty
tracker and a CaptoGlove. The physical robot, tracker and glove are not available, but the repo
ships (a) a fake ros_control driver (`moa_driver`, which the authors use on the main computer
anyway; the real joints get the joint states forwarded over CAN by a Raspberry Pi) and (b) a
48 s Polhemus recording of the paper's "How are you" sign-language motion. The replication
builds the whole workspace in ROS Noetic and replays that recording through the authors'
functional-anthropomorphism controllers (`ndx_controllers/FuncAntroController`) for both arms,
headless, measuring how closely the simulated robot wrists/elbows follow the operator's.

The pipeline runs end to end and is deterministic across runs, but the motion is only partly
reproduced: the right arm tracks the operator's wrist to about 1 cm until NLopt starts throwing
`roundoff-limited` on every call at t≈35 s and the arm freezes; the left arm converges to joint
limits and stays about 16 cm away from the operator's wrist all the time. The pre-set criterion
fails. The paper is closed-access, so no paper numbers could be compared. Result: `partial`.

## Repository

- `Software/moah_src`: catkin packages `moa_description` (URDF), `moa_driver` (fake HW, 200 Hz,
  `pos = 0.8 pos + 0.2 cmd`, `hardware_interface.cpp:51-55`), `func_antro_controller`
  (NLopt `LN_COBYLA`, xtol_rel 1e-7, objective = 0.97·|wrist pos err|² + 0.03·|elbow pos err|²,
  wrist joints 5–7 then overwritten from palm/wrist relative RPY;
  `func_antro_controller.cpp:235, 258, 279-319, 392-393`), `moa_bringup`, `moa_servoing`
  (tf_router launch files), `polhemus_glove` (joint-state → degree command remapper for the
  real robot, finger angles for the hands), `polhemus_ros_driver`, `ndx_util`,
  `moa_moveit_config`, `captoglove_ros_msgs`.
- `Software/moah_src/moah_run_instruction` gives the run order: view_arm → moa_bringup →
  right/left track_pose → playback_start → rosserial ESP32.
- No tests, no evaluation scripts, no reference outputs.

## Steps

1. **Triage.** Hardware repo, but a simulation path exists (fake driver + recorded Polhemus
   bag), so not `not_replicable`. No neural networks. Paper: DOI 10.1109/ICRA57147.2024.10610343,
   closed access (Semantic Scholar `openAccessPdf.status: CLOSED`; README links only a
   ResearchGate page), so no table could be extracted. Quantitative statements available only
   from the README: end-point speed 0.27 m/s theoretical at 6 rpm joint speed, "reached speeds
   of 0.36 m/s during motion replication tasks"; reachable arm length 1000 mm.
2. **Bag inspection** (`rosbag info`): 48.0 s, `/tf` 172 800 msgs (polhemus_base →
   polhemus_station_1..15, 11 520 each = 240 Hz), `/leftservo_recorded` 1 467 msgs
   (CaptoGlove). The stations map to left palm/elbow/wrist = 1/2/3, right elbow/wrist/palm =
   4/5/6, right fingers 7–15 (`polhemus_glove/config/polhemus_sensor_layout.yaml`).
3. **Pass criterion, fixed before the first run** (constants in `docker/evaluate.py`): for each
   arm, median distance between robot wrist frame `human/<side>_arm_frame7` and the operator's
   Polhemus wrist station (in `map`), excluding the first 2 s, ≤ 5 cm; TF samples covering
   ≥ 90 % of the bag. This is my own criterion (no paper number available).
4. **Build 1**: `apt-get update` → `snapshots.ros.org/noetic/final ... 403 Forbidden`. Fixed:
   replace the list with `packages.ros.org` and the current `ros.key`.
   Build 2: `Permission denied: '/home/moah/catkin_ws/.catkin_tools'` (WORKDIR created as root);
   fixed by creating/chowning it. Build 3: **all 11 packages succeeded**
   (`catkin build -p1 -j3`, 36 s).
5. **Run 1** (upstream URDF as tracked): 18 160 × `nlopt failed: bounds 3 fail -1.5708 <= 1.5708
   <= 1.5708` and the robot barely moved (left wrist path 0.000 m, right 0.035 m vs operator 1.37
   / 2.64 m). Cause: the active `map_2_polhemus` origin in `dual_arm.xacro:106` is a placeholder
   (`0 -0.1 0.1`, rpy 0); with it the operator's poses lie outside the arm's reach, joint 3 is
   driven onto its bound and the fake driver's `0.8·pos+0.2·cmd` settles a rounding error above
   the bound, which NLopt 2.6.1 rejects as an invalid start point. The authors' calibrated
   origins are kept as comments in lines 104–105. Fix (setup, not code): `run_demo.bash`
   generates a URDF copy with the last commented origin (`cal2`: xyz 0 -0.8714 -0.5796,
   rpy 3.1414 -0.0233 1.5912) via `docker/set_polhemus_origin.py`; `cal1` (yaw 1.6412) and
   `upstream` remain selectable.
   Also found: the remapper `tf2bimanualarmhand_playback.py` never started
   (`/usr/bin/env: 'python': No such file or directory`); fixed with `python-is-python3`
   (the authors' own `Dockerfile_moa` installs it too). The scripts are tracked without the
   executable bit; `chmod +x` is applied to the copy inside the image.
6. **Run 2/3** (cal2, default image; identical within noise, run 3 shown in Result): pipeline
   runs for the whole bag. 11 717 / 11 859 × `nlopt failed: nlopt roundoff-limited`. The
   controller catches the exception and skips `setCommand` for that cycle
   (`func_antro_controller.cpp:279, 317-319`), so a joint configuration where COBYLA always ends
   roundoff-limited freezes the arm. Right arm: wrist error 0.6 cm median before the freeze,
   last movement at t = 34.7 s (of 49.2 s sampled), frozen in 574 of 1062 operator-moving 1 s
   windows. Left arm: never frozen, follows the shape of the motion (wrist path 1.34 m vs
   operator 1.38 m) but with a constant ≈15 cm offset in y; its commands show the elbow pinned
   at its lower bound (elbow command constant −90°, i.e. joint 0) and shoulder rotation at +90°
   (upper bound). Is this a local minimum of COBYLA started from the all-zero pose, a mirrored
   left-arm URDF, or the calibration? Not determined.
7. **Run 4** (cal1 origin): same picture (left 17.2 cm median, right 1.0 cm then frozen 54 %),
   so the outcome does not hinge on which of the two commented calibrations is used.
8. No code change was made to the method (NLopt tolerance, exception handling, start pose) to
   force a pass; that would no longer test the authors' controller.

## Result

Run 3 output (default image, cal2):

```
[run_demo] bag=/home/moah/data/moah_paper_how_r_u_2_actual.bag duration=47.99657654762268s rate=1.0 polhemus_origin=cal2 out=/out
[run_demo] nlopt failures in launch log: 11859
[eval] samples: 2463 at 50 Hz; joint_states msgs left=2514 right=5152
[eval] sampled span 49.2 s of 48.0 s bag (coverage 1.00)
[eval] left  wrist err: median 0.165 m, mean 0.158 m, p95 0.185 m, max 0.190 m
[eval] left  elbow err: median 0.080 m, mean 0.084 m, p95 0.131 m
[eval] left  wrist path: robot 1.340 m, operator 1.375 m; peak speed (0.1 s avg) robot 0.336 m/s, operator 0.218 m/s
[eval] left  operator-moving 1 s windows: 574, robot frozen in 0 (0%)
[eval] left  robot commands: 2514 msgs; range (deg) [0,29] [0,76] [-51,0] [0,90] [-90,-90]; peak rate (deg/s, 0.1 s avg) 267 597 327 797 0
[eval] left  criterion wrist median err <= 0.050 m: FAIL
[eval] right wrist err: median 0.011 m, mean 0.071 m, p95 0.288 m, max 0.293 m
[eval] right elbow err: median 0.198 m, mean 0.218 m, p95 0.275 m
[eval] right wrist path: robot 0.939 m, operator 2.635 m; peak speed (0.1 s avg) robot 0.355 m/s, operator 0.351 m/s
[eval] right operator-moving 1 s windows: 1062, robot frozen in 574 (54%)
[eval] right robot commands: 5156 msgs; range (deg) [-0,14] [0,90] [-38,0] [-0,90] [-90,8]; peak rate (deg/s, 0.1 s avg) 213 280 664 223 2214
[eval] right criterion wrist median err <= 0.050 m: PASS
[demo] RESULT: FAIL
```

All runs:

| Run | URDF origin | Left wrist median err | Right wrist median err | Right frozen | nlopt failures | Result |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | upstream placeholder (remapper not running) | 0.347 m | 0.150 m | robot moved 0.035 m in total | 18 160 (bounds) + 16 (roundoff) | FAIL |
| 2 | cal2 | 0.165 m | 0.010 m | from ≈35 s | 11 717 roundoff | FAIL |
| 3 | cal2 (final image) | 0.165 m | 0.011 m | 54 % of moving windows, from 34.7 s | 11 859 roundoff | FAIL |
| 4 | cal1 | 0.172 m | 0.010 m | 54 % | 9 774 roundoff | FAIL |

Comparison with the only published numbers available (README, not the paper):

| Quantity | README | Replication (sim, fake driver) |
| --- | --- | --- |
| End-point speed reached in motion replication | 0.36 m/s | peak robot wrist speed 0.34–0.36 m/s (cal2), 0.38–0.42 m/s (cal1), 0.1 s average |
| Theoretical end-point speed at 6 rpm joint speed | 0.27 m/s | not computed; the simulated commands reach 200–800 deg/s (0.1 s average), far above the 36 deg/s (6 rpm) joint limit stated in the README, so the fake driver does not model the real speed limit |

The speed agreement is not evidence of a match: the fake driver has no velocity limit, so the
simulated speed follows the operator's (right operator peak 0.35 m/s).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/newdexterity__Open-Biomanual-Manipulation-System.git
cd newdexterity__Open-Biomanual-Manipulation-System
docker build --progress=plain -t osrr/newdexterity__open-biomanual-manipulation-system:demo .
mkdir -p <out> && chmod 777 <out>
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=34 \
  -e DEMO_OUT=/out -v <out>:/out --name osrr_obmp \
  osrr/newdexterity__open-biomanual-manipulation-system:demo
# variants: -e DEMO_POLHEMUS_ORIGIN=cal1 | upstream ; -e DEMO_RATE=0.5
```

`<out>` receives `tracking.csv` (50 Hz robot/operator wrist and elbow positions), the generated
URDFs and the launch/eval/rosbag logs. Runtime ≈ 70 s. Build with at most 3 jobs
(`catkin build -p1 -j3`), container limited to 3 CPUs.

## Limitations / notes

- **Hardware not tested**: ODrive/CAN arms, harmonic drives, Bowden-cable elbow, lockable joints,
  ESP32 servo/Dynamixel hands, Polhemus Liberty, CaptoGlove, payload and speed experiments.
  Only the main-computer software and the recorded tele-manipulation input were exercised. The
  finger channel (`/leftservo`, `/rightservo`) was published by the remapper but not evaluated.
- **Paper not read**: closed access; the target and criterion are mine, derived from the repo's
  own run instructions. No paper numbers were compared.
- **Calibration**: the tracked URDF's polhemus origin is a placeholder; the replication uses the
  authors' commented calibration (selectable). Which calibration was active when the bag was
  recorded is unknown.
- **NLopt version**: Ubuntu 20.04 `libnlopt-cxx` 2.6.1 (the authors' `Dockerfile_moa` installs
  the same packages). Does an older NLopt (e.g. Ubuntu 18.04 / Melodic, mentioned in the README)
  throw `roundoff_limited` less often? Not tested.
- **Real-time on 3 CPUs**: controllers run at the fake driver's 200 Hz; joint_states arrived at
  50 Hz (left) as configured. The right namespace delivered about twice as many joint_states
  messages (5 152 vs 2 514); cause not investigated.
- Image runs as non-root user `moah`; outputs go to `DEMO_OUT` or a `mktemp` directory.
- Build logs, run logs (runs 1–4) and per-run output directories were kept by the replicators
  and are not included here.

## Reviewer note (2026-12-20)

Checked: all four run logs print `[demo] RESULT: FAIL`; run 3 gives left wrist median error 0.165 m and right wrist 0.011 m, as reported. `dual_arm.xacro:101-107` has the placeholder origin `0.0 -0.1 0.1` active and the two calibrated origins commented out, as described. README line 157 gives the 0.36 m/s figure; the speed match is not evidence because the fake driver has no velocity limit (the log says so). The authors' own `Software/moah_src/Dockerfile_moa` installs `python-is-python3`.

The result stays `partial`, not `failed`: the whole teleoperation pipeline builds and runs on the authors' recording, and the right arm tracks the operator (1.1 cm median) until NLopt starts throwing roundoff-limited at t = 34.7 s. The pre-set criterion FAILS (left arm stuck at joint limits, 16.5 cm), no paper numbers were compared (closed access), and no hardware was tested.
