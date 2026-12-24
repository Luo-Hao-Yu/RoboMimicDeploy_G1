# RoboMimicDeploy G1 · 23DoF Parkour Operator Guide

[中文版](README_zh.md)

This guide covers the **Unitree G1 23DoF** and the default **512envs** policy. On a new laptop, follow the [environment setup guide (Chinese)](SETUP_zh.md) first. The robot's onboard computer, PC2, already has an isolated environment for this project.

| Task | Where to run it | How to start | How to stop |
| --- | --- | --- | --- |
| [MuJoCo simulation](#mujoco-simulation) | Laptop, no robot connection required | The policy starts immediately. Use the gamepad by default or WASD in keyboard mode. | Center both sticks or press Space to clear commands. Close the main MuJoCo window to exit. |
| [Onboard control](#onboard-control-on-pc2) | PC2 starts in standby. Use the Unitree remote. | Hold and release the right function key. After the checks pass, press `Start`. Once `ready` and both feet are stable on the ground, press `A` to engage the policy. | Center both sticks. Confirm the harness can support the robot, then press `Select` or `F1`. |
| [Direct laptop control](#direct-laptop-control) | Laptop, with Ethernet connected throughout the test | Run the controller on the laptop and follow the same remote sequence as on PC2. | Follow the same shutdown procedure as on PC2. |

**Run only one controller on the robot network.** The current installation runs on PC2. When you connect over SSH, the laptop provides the terminal. Leave the laptop controller stopped.

## MuJoCo simulation

Start with the [standing check](#1-prepare-the-environment-and-check-standing), then try the [interactive controls](#3-stand-walk-turn-and-stop) and [fixed-speed tests](#4-test-forward-commands-offscreen). MuJoCo simulates the depth camera. You can run these tests without a robot, a RealSense camera or SSH.

### 1. Prepare the environment and check standing

Open a terminal on the laptop and enter the repository root. Use the same shell for the remaining simulation steps so the virtual environment and `sim_dir` stay available.

```bash
cd ~/RoboMimicDeploy_G1
source .venv-parkour/bin/activate
python -m pip check
mkdir -p logs/g1_23dof
sim_dir=$(mktemp -d "$PWD/logs/g1_23dof/run-XXXXXXXX")
echo "$sim_dir"
python scripts/validate_g1_23dof.py --seconds 10 --report "$sim_dir/standing.json"
```

The validator uses EGL for offscreen rendering by default. Check that `simulated_seconds` is close to 10 and both `fallen` and `off_course` are `false`. If EGL fails to initialize, check the graphics driver and GPU access in the current session. Interactive simulation also requires a graphical desktop.

### 2. Choose a gamepad or keyboard

**Gamepad (default).** Connect the gamepad to the laptop and check which Linux joystick device it uses. The default is `/dev/input/js0`.

```bash
ls -l /dev/input/js*
python deploy_mujoco/deploy_mujoco.py
```

For `js1`, run `python deploy_mujoco/deploy_mujoco.py --gamepad-device /dev/input/js1`. If the terminal shows `Gamepad unavailable`, the program holds all commands at zero and retries. Center the sticks again after reconnecting. If the sticks drift, try `--gamepad-deadzone 0.15` to increase the default deadzone of 0.12.

**Keyboard.** Close any running simulation and restart with keyboard input. Click the main MuJoCo window to give it focus, then use WASD.

```bash
python deploy_mujoco/deploy_mujoco.py --control keyboard
```

Both modes load the [simulation configuration](config/g1_23dof/parkour/params/deploy.yaml) and [exported models](config/g1_23dof/parkour/exported). The configured [shallow-gap course](g1_description/g1_23dof_parkour/scene.xml) uses the same geometry for depth and collisions. Gaps are 20 cm wide and 5 cm deep, matching the ShallowGap training course.

To compare with the previous enhanced view, add `--xml-path outputs/g1_gap_demo/planks.xml`. This automatically loads the [enhanced depth scene](outputs/g1_gap_demo/planks_depth_local.xml), which shows gaps 28 cm wide and 60 cm deep to the camera alone. With `model_55000.pt`, this mismatch can cause a fall near the first gap.

Look for `verified_export` and either `input=gamepad` or `input=keyboard` in the terminal. The depth preview opens by default. Physics runs at 200 Hz of simulation time and the policy updates at 50 Hz.

### 3. Stand, walk, turn and stop

The 23DoF simulation runs the policy immediately. The `Start` and `A` startup sequence applies only to the physical robot's remote. Observe the robot at zero command first, then practice moving, stopping and turning on the starting platform.

| Action | Gamepad | Keyboard (WASD) |
| --- | --- | --- |
| Stand at zero command | Center both sticks and wait for `Gamepad ready`. | Commands start at zero. Press Space to reset them. |
| Move forward | Gently push the left stick forward. Push farther to increase speed. | `W` increases the forward command. `S` reduces it to zero without changing the turn command. |
| Turn | Move the right stick left or right. | `A` increases yaw rate (left). `D` decreases it (right). |
| Walk straight after a turn | Keep the left stick forward and center the right stick. | Tap `D` after a left turn or `A` after a right turn to clear yaw while keeping the forward command. |
| Stop moving | Center both sticks. | Press Space to clear forward and turn commands. |
| Exit or restart | Close the main MuJoCo window. Run the command again to restart at the beginning of the course. | Same as for the gamepad. |

- **Keyboard commands persist after you release the key.** The increment is 1.0. Starting from zero, one press of `W` reaches 0.65 m/s. Pressing `A` or `D` once gives +1 or −1 rad/s, respectively. The current configuration disables reverse and lateral motion. Use the gamepad or the offscreen tests below for low speeds.
- The numeric keypad still works. Keys `6`, `4`, `9`, `3` and `5` correspond to `W`, `S`, `A`, `D` and Space, respectively.
- The interactive session runs for up to 600 seconds by default. Add `--simulation-duration 60` to limit it to a minute. Observe where the robot actually stops after you clear the command.

### 4. Test forward commands offscreen

Reuse `sim_dir` from step 1. Each command starts a separate 10-second simulation. The first 2 seconds use zero velocity, followed by 8 seconds at the requested forward command. Only the validation script accepts `--vx` and `--warmup`.

```bash
python scripts/validate_g1_23dof.py --seconds 10 --warmup 2 --vx 0.10 --report "$sim_dir/walk.json"
python scripts/validate_g1_23dof.py --seconds 10 --warmup 2 --vx 0.30 --report "$sim_dir/forward.json"
```

Inspect `trajectory`, `final_position`, `max_tilt_deg` and `max_cross_track_m`. The script exits with a nonzero status if `fallen` or `off_course` is `true`. Check actual travel even when both flags are `false`. In one local 512envs test, the robot advanced only about 5 cm between seconds 2 and 10 at a command of 0.10 m/s. At 0.30 m/s it advanced about 2.93 m. These short tests do not establish full-course completion or stability on hardware.

### 5. Optional path settings and ONNX model comparison

By default, the interactive simulator uses the pelvis position and heading at the start of each straight segment to define a reference line. It updates the line when you resume straight walking after a turn. The offscreen validator uses the fixed course centerline by default. Choose one of the following commands at a time and close the window before switching.

```bash
# Follow the known centerline of the plank course.
python deploy_mujoco/deploy_mujoco.py --path-mode path --path-reference fixed

# Correct heading only, as in the IMU-based hardware configuration.
python deploy_mujoco/deploy_mujoco.py --path-mode heading --path-reference current

# Disable path feedback and pass the requested velocities directly to the policy.
python deploy_mujoco/deploy_mujoco.py --path-mode off
```

You can add `--control keyboard` to any of these commands. On hardware, the default controller corrects heading using the pelvis IMU. It lacks the simulator's ground-truth XY position, so heading correction alone cannot keep the robot on the plank centerline. See [path feedback (Chinese)](docs/path_following.md).

To compare the 512envs and 4096envs exports, check that both `~/下载/exported-512envs` and `~/下载/exported-4096envs` contain all four files listed below. Adjust the download paths if your local directory has a different name.

- `0-depth_encoder.onnx`
- `actor.onnx`
- `policy_metadata.json`
- `verification.json`

The following commands create two independent configurations in the fresh `sim_dir` from step 1 and leave the repository's default models intact. Close the first window before starting the second run.

```bash
for n in 512 4096; do
    mkdir -p "$sim_dir/$n"
    cp config/g1_23dof/parkour/params/deploy.yaml "$sim_dir/$n/deploy.yaml"
    ln -sT "$HOME/下载/exported-${n}envs" "$sim_dir/$n/exported"
done
python deploy_mujoco/deploy_mujoco.py --config "$sim_dir/512/deploy.yaml" --control keyboard --path-reference fixed
python deploy_mujoco/deploy_mujoco.py --config "$sim_dir/4096/deploy.yaml" --control keyboard --path-reference fixed
```

Use the same start time and key sequence for both runs. Check `policy_dir` and `checkpoint` in the terminal. If verification fails, confirm that all four files in each directory belong to the same export. The `--config` overrides above apply to the interactive simulator. The validation script `validate_g1_23dof.py` always reads the repository's default configuration.

## Onboard control on PC2

### Operate from the handheld remote

The [g1-parkour.service](deploy_real/g1-parkour.service) unit runs `./parkour.sh --standby` at boot. In standby it listens to the remote without opening the camera or sending motor commands. No laptop, external Ethernet cable or SSH session is required. Keep internal `eth0` and the USB camera connected. Leave cables alone during motion. The service uses the default **0.30 m/s** forward command limit. It does not pick up a temporary `slow.yaml`.

Complete the [read-only checks](#2-run-the-read-only-checks) and [preflight checks](#4-prepare-for-motor-control). Keep the overhead harness in place, confirm the independent emergency stop works and rule out other controllers. **Do not launch another controller manually.**

1. **Query status.** Tap the right function key just below A and immediately left of START (verified as SDK `F2`). Listen for the current state in Chinese. If you hear nothing, check the logs before continuing.
2. **Wake PC2.** Center both sticks. Hold that key alone for about 3 seconds (accepted range 2–8 seconds), then release. PC2 checks LowState, depth and inference. Wait for “检查通过，等待按启动键接管”. To test wake-up alone, press Select here. The session times out after about 60 seconds without takeover.
3. **Take control.** Press and release Start. “关节姿态就绪” means the robot is holding joint positions without active balance. With both feet stable, torso upright and sticks centered, tap A. Once stable at zero command, ease the left stick forward and use the right stick to turn. See the [control table](#5-take-control-stand-and-walk-at-low-speed).
4. **Exit.** Center both sticks and confirm the harness can bear the weight. Press Select or F1. After takeover the program attempts roughly one second of damping before ending output. A new hold is required to wake it again. After a fault, tap the function key for the last error and investigate before retrying.

Speech reports program phases and commanded velocities. Messages may be delayed or combined. Observe actual motion even at zero command. Sustained stick input without corresponding updates for about 0.35 seconds triggers an exit. The separate remote stream can go silent at rest, so the program cannot reliably detect radio loss at rest. Use an independent emergency stop. See the [service and log guide (Chinese)](docs/sim2real_23dof.md#开机待命手柄唤醒和中文语音).

### Foreground testing over SSH

Complete the [read-only checks](#2-run-the-read-only-checks), optionally [cap the forward command](#3-optional-low-speed-configuration), then review the [preflight checks](#4-prepare-for-motor-control), [remote controls](#5-take-control-stand-and-walk-at-low-speed) and [shutdown procedure](#6-shut-down-and-review-the-logs).

### 1. Log in and verify the installation

Connect the laptop to the robot by Ethernet. On the configured laptop, the SSH alias `unitreeG1` uses key authentication for `unitree@192.168.123.164`. Run this command on the laptop.

```bash
ssh unitreeG1
```

Run the remaining steps **in the same terminal on PC2**. PC2 runs 512envs inference locally, reads the USB-connected RealSense D435i and communicates with the motion controller over `eth0`. The onboard deployment includes `parkour.sh`, which loads the project's private Python, DDS and Jetson libraries.

```bash
cd /home/unitree/RoboMimicDeploy_G1
sha256sum --quiet -c SHA256SUMS
sha256sum --quiet -c .install/models.sha256
ip -br -4 addr show dev eth0
```

Both checksum commands are silent on success. Confirm that `eth0` is `UP` at `192.168.123.164/24`. Investigate any checksum mismatch before continuing.

With the robot supported and the service in standby, run `sudo systemctl stop g1-parkour.service`. **Keep Ethernet connected and SSH open throughout foreground testing.** Losing the session can terminate the process. Manual `--enable` runs without voice prompts. Once the foreground program exits, run `sudo systemctl start g1-parkour.service` to restore standby.

### 2. Run the read-only checks

Center both sticks and release all remote buttons. Confirm that no other project is using the depth camera. Create a fresh report directory for each run and check the path printed by `echo`. Run each check separately and stop if any result is abnormal.

```bash
run_dir=$(mktemp -d "$PWD/logs/check-XXXXXXXX")
echo "$run_dir"
./parkour.sh --self-test --steps 200
./parkour.sh --state-only --seconds 10 --report "$run_dir/state.json"
./parkour.sh --camera-check --seconds 10 --report "$run_dir/camera.json"
./parkour.sh --seconds 60 --report "$run_dir/monitor.json"
```

| Check | What to verify before continuing |
| --- | --- |
| Offline inference | `Offline self-test PASS`, 200 steps and `action=23`. |
| Robot state | `tick` keeps advancing, `mode_machine=4` and all 23 entries in `motor_errors` are zero. Check these values even if the report says `PASS`. |
| Depth camera | `camera_check` is `PASS`, `unique_frames` shows fresh frames, `min_valid_crop_fraction` is at least 0.25 and the camera sees the floor ahead. |
| Read-only policy run | The terminal shows `MONITOR ONLY`. The run completes all 60 seconds with `status` set to `PASS`, `policy_hz` close to 50, regular depth updates and no timeouts. |

These checks send no motor commands and do not query or release the motion control service. You still need to verify control handover, latency under load and stability on the robot.

### 3. Optional low-speed configuration

The default forward command limit is 0.30 m/s. The following commands create a copy in `run_dir` for this test and reduce the limit to 0.10 m/s for both remote input and heading control. The original configuration and protection thresholds stay unchanged. Repeat the offline and read-only checks with the copy before using it.

```bash
.venv-parkour/bin/python -I -B - "$run_dir/slow.yaml" <<'PY'
import sys
from pathlib import Path
import yaml

cfg = yaml.safe_load(Path("deploy_real/config/g1_23dof.yaml").read_text())
for section in ("control", "path_control"):
    cfg[section]["max_forward_m_s"] = 0.10
with open(sys.argv[1], "x") as out:
    yaml.safe_dump(cfg, out, sort_keys=False)
PY
./parkour.sh --config "$run_dir/slow.yaml" --self-test --steps 200
./parkour.sh --config "$run_dir/slow.yaml" --seconds 60 --report "$run_dir/monitor-slow.json"
```

The cap limits the forward command sent to the policy. Actual speed, stopping distance and balance can vary. If you open another terminal, set `run_dir` to the directory for this run and verify `slow.yaml` before proceeding.

### 4. Prepare for motor control

- Have an operator familiar with the installed firmware verify the low-level control procedure, independent emergency stop and overhead fall protection. Assign a spotter for the entire test. Use level ground and clear the area the robot could reach or fall into. See [Unitree's deployment guide](https://github.com/unitreerobotics/unitree_rl_gym/blob/main/deploy/deploy_real/README.md) for hoisting and foot placement. Follow the remote sequence below for this project.
- Confirm that no other controller on PC2 or elsewhere on the network is publishing to `rt/lowcmd`. Read the shutdown procedure before starting. The robot may lose support when the program exits.
- **Choose one command and run a single foreground process.** The same process handles takeover, standing and walking. Avoid using `--seconds` to time a walk. The timer includes waiting and the posture transition, and the program exits when it expires.

If the capped configuration passed step 3, use this command for the 0.10 m/s test.

```bash
./parkour.sh --config "$run_dir/slow.yaml" --enable
```

If you choose the original configuration after it passes the read-only checks, use this command for the default 0.30 m/s limit.

```bash
./parkour.sh --enable
```

### 5. Take control, stand and walk at low speed

| Stage | Operator action | What to check |
| --- | --- | --- |
| Wait | Center both sticks and release all buttons. | Look for `ENABLED` and `phase=waiting`. Both `tick` and `policy_steps` should increase. The program sends no joint commands in this phase. |
| Take motor control | **Press and release Start.** | The program checks the current mode and requests release of the active motion service if needed. `Phase: ramp` starts a roughly 3-second transition to the default posture, followed by `settling`. |
| Verify posture | Keep both sticks centered and wait for `Phase: ready`. | **Ready holds joint targets without active balancing.** For a takeover-only test, leave A untouched and follow step 6 to exit. |
| Test standing at zero command | Keep the harness in place. Confirm both feet are firmly on the ground, the robot is upright and the phase is still `ready`. Center both sticks, then **press and release A**. | At `Phase: policy`, the controller blends in the policy over about 1 second. The robot may step or move even at zero command. Check stability before continuing. |
| Walk at low speed | Once stable, keep the right stick centered and gently push the left stick forward just past the 0.12 deadzone. | Start with a short straight walk and recenter early. Observe foot loading, body tilt, actual travel and stopping distance. |
| Turn | After stable walking and stopping tests, allow enough clearance and gently move the right stick left or right. | The default yaw command limit is ±0.5 rad/s. Centering the right stick while moving forward sets the current heading as the new IMU reference. Reverse and lateral commands are disabled. |
| Stop walking | Center both sticks. | Verify that the robot actually stops. Centering the sticks leaves the controller in `policy`. It does not brake instantly or return to `ready`. |

Press Start and A only at the indicated stages. Never hold either button in advance or press them together. Stop the test and save the report if the robot shakes severely, drags a foot or drifts persistently. Also stop if tracking protection activates, the camera reports an error or communication times out.

### 6. Shut down and review the logs

1. Center both sticks and confirm the overhead harness can support the robot's weight. Press **Select or F1** on the remote to request shutdown. You can also use `Ctrl+C` in the foreground terminal. In an emergency, follow the site's independent emergency stop procedure. Do not rely on SSH or software buttons.
2. After takeover, the program attempts to send damping commands for about 1 second on exit (`kp=0`, `kd=2`). Keep the fall protection in place. The program does not automatically restore the factory motion service. Confirm control ownership and physical support according to the robot's operating procedure before removing the harness.
3. Wait for the shell prompt and locate the report named in `Deployment report saved`. Without `--report`, successful runs use `real_session_*.json` and failures use `real_failure_*.json`.

```bash
ls -lt logs/sim2real/real_*.json | head
```

Start with `mode`, `status`, `phase_at_failure` and `error`, then review `recent_motor_commands`, `tracking_recovery` and `shutdown`. The command history covers only the last 5 seconds or so. Exiting normally during the waiting phase can also produce `PASS`. With `--report`, the program writes only to the specified path and overwrites an existing file of the same name.

| Symptom | What to check |
| --- | --- |
| `MotionSwitcher CheckMode failed: 3104, None` after Start | The program detected Start, but the mode query [timed out](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/unitree_sdk2py/rpc/internal.py). Verify who has control, check the deployment checksums and motion service, and look for DDS packet loss. Do not repeatedly press Start or bypass the check. |
| Prolonged `settling` or a return from `ready` | Check `worst` and `blocking` on the `posture` line and `stable` on the `settling` line. Joint position, joint speed and body angular velocity must stay within tolerance for 0.5 seconds. The timeout is 8 seconds. Keep A released until the robot qualifies. |
| LowState, depth or inference timeout | Check Ethernet communication, camera availability and inference load, respectively. The state, depth and policy action timeouts are 150, 200 and 100 ms. Keep these thresholds in place while investigating. |

See the [staged test guide (Chinese)](docs/sim2real_23dof.md) for the readiness thresholds and more troubleshooting details. On PC2, you can also run `cat ONBOARD.md` from the deployment directory.

## Direct laptop control

Use this section only when running the controller directly on the laptop. Confirm that the onboard controller has exited first. The laptop uses `enp49s0` for DDS and receives the camera stream over SSH. **Keep Ethernet connected for the entire test.** Verify the interface, SSH key paths and camera serial number in the [laptop configuration](deploy_real/config/g1_23dof.yaml). See [setup instructions (Chinese)](SETUP_zh.md) for dependencies.

```bash
cd ~/RoboMimicDeploy_G1
source .venv-parkour/bin/activate
python deploy_real/deploy_real.py --self-test --steps 200
ip -br addr show dev enp49s0
```

To check whether XR is using the camera, run `python3 "$HOME/unitree_sdk2/scripts/g1_camera_status.py"` on the laptop. Only run `python3 "$HOME/unitree_sdk2/scripts/g1_camera_status.py" --stop-xr` after confirming that the site can tolerate an interruption to XR video. This utility belongs to the separate `unitree_sdk2` project. See [switching camera services (Chinese)](docs/sim2real_23dof.md#切换-xr-相机服务) to restore XR.

Run each read-only check separately. Apply the same [acceptance criteria as on PC2](#2-run-the-read-only-checks).

```bash
mkdir -p logs/sim2real
run_dir=$(mktemp -d "$PWD/logs/sim2real/check-XXXXXXXX")
python deploy_real/deploy_real.py --state-only --seconds 10 --report "$run_dir/state.json"
python deploy_real/deploy_real.py --camera-check --seconds 10 --report "$run_dir/camera.json"
python deploy_real/deploy_real.py --seconds 60 --report "$run_dir/monitor.json"
```

Complete the [preflight checks](#4-prepare-for-motor-control) before running the command below on the laptop. Follow the same [remote control sequence](#5-take-control-stand-and-walk-at-low-speed) and [shutdown procedure](#6-shut-down-and-review-the-logs). In this setup, the laptop stores the reports in its project directory.

```bash
python deploy_real/deploy_real.py --enable
```
