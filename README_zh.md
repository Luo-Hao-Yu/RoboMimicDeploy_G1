# RoboMimicDeploy G1 · 23DoF Parkour 操作指南

本指南适用于 **Unitree G1 23DoF** 和仓库默认的 **512envs** 策略。新电脑先看[本机环境安装](SETUP_zh.md)。已部署的机器人上位机 PC2 使用项目内的独立环境，无需重装。

| 想做什么 | 在哪里操作 | 如何开始 | 如何停止 |
| --- | --- | --- | --- |
| [MuJoCo 仿真](#mujoco-仿真) | 笔记本，无需连接机器人 | 启动后策略直接运行，默认使用手柄，键盘模式使用 WASD | 双摇杆回中或按空格键清零，关闭 MuJoCo 主窗口退出 |
| [PC2 机载实机控制](#pc2-机载实机控制) | 开机待命，宇树遥控器控制，SSH 用于调试 | 长按右侧功能键并松开，检查通过后 `Start` 接管，等 `ready`，`A` 进入策略 | 回中，确认防坠装置能承重，再按 `Select` 或 `F1` |
| [笔记本直连实机](#笔记本直连实机) | 笔记本直接运行控制程序，网线全程连接 | 仅在选择该部署方式时使用，遥控流程同 PC2 | 按实机退出流程操作 |

**两种实机方式只能选一种。** 当前部署使用 PC2。通过 SSH 在 PC2 执行命令时，笔记本只提供终端。不要同时在笔记本上运行实机控制程序。

## MuJoCo 仿真

可按顺序完成[零速检查](#1-准备环境检查零速站立)、[手柄或键盘操作](#3-从站立到行走转向和退出)和[定速测试](#4-指定速度做离屏测试)。仿真使用虚拟深度相机，不需要机器人、RealSense 或 SSH。

### 1. 准备环境，检查零速站立

在笔记本打开终端，进入仓库根目录。此后仿真命令都在同一个已激活环境中执行。

```bash
cd ~/RoboMimicDeploy_G1
source .venv-parkour/bin/activate
python -m pip check
mkdir -p logs/g1_23dof
sim_dir=$(mktemp -d "$PWD/logs/g1_23dof/run-XXXXXXXX")
echo "$sim_dir"
python scripts/validate_g1_23dof.py --seconds 10 --report "$sim_dir/standing.json"
```

离屏检查默认用 EGL 渲染，不打开窗口。确认 `simulated_seconds` 约为 10、`fallen` 和 `off_course` 均为 `false`。如果 EGL 初始化失败，先检查本机图形驱动和当前会话的 GPU 访问权限。运行交互仿真还需要可用的图形桌面。

### 2. 选择手柄或键盘

**手柄模式（默认）**。将游戏手柄接到笔记本，检查 Linux 设备号。默认设备为 `/dev/input/js0`。

```bash
ls -l /dev/input/js*
python deploy_mujoco/deploy_mujoco.py
```

如果手柄是 `js1`，改用 `python deploy_mujoco/deploy_mujoco.py --gamepad-device /dev/input/js1`。看到 `Gamepad unavailable` 时，程序会保持零指令并重试。重新连接后需要再次回中。手柄漂移时可用 `--gamepad-deadzone 0.15` 调整默认的 0.12 死区。

**键盘模式**。关闭原仿真窗口，使用以下命令重新启动。点击 MuJoCo 主窗口使其获得键盘焦点，再用 WASD 控制。

```bash
python deploy_mujoco/deploy_mujoco.py --control keyboard
```

两种控制方式都会加载[仿真配置](config/g1_23dof/parkour/params/deploy.yaml)和[导出模型](config/g1_23dof/parkour/exported)。默认使用配置中的[原始浅沟场景](g1_description/g1_23dof_parkour/scene.xml)。深度相机和碰撞模型共用宽 20 cm、深 5 cm 的板缝，与 ShallowGap 策略的训练场景一致。

要对照旧版增强深度，可加 `--xml-path outputs/g1_gap_demo/planks.xml`。程序会自动加载[增强深度场景](outputs/g1_gap_demo/planks_depth_local.xml)，仅将相机看到的板缝放大为宽 28 cm、深 60 cm。使用 `model_55000.pt` 时，这种视觉差异可能导致机器人在第一道缝附近摔倒。

终端会显示 `verified_export` 以及 `input=gamepad` 或 `input=keyboard`。默认打开深度预览。物理仿真频率为 200 Hz，策略频率为 50 Hz。

### 3. 从站立到行走、转向和退出

23DoF 仿真启动后直接执行策略，无需实机遥控器的 `Start` 和 `A` 启动步骤。先观察零指令下的稳定性，再在起点平台练习前进、停止和转向。

| 操作 | 游戏手柄 | 键盘（WASD） |
| --- | --- | --- |
| 零速站立 | 双摇杆回中，等终端显示 `Gamepad ready` | 初始为零，或按空格键 |
| 前进 | 左摇杆轻推向前，前进指令随推量增大 | `W` 增加前进指令，`S` 减至零，转向指令保持不变 |
| 转向 | 右摇杆向左或向右 | `A` 增加偏航角速度（左转），`D` 减小偏航角速度（右转） |
| 转向后直行 | 保持左摇杆向前，右摇杆回中 | 左转时按一次 `D`，右转时按一次 `A`，保留前进指令 |
| 停止移动 | 双摇杆回中 | 按空格键同时清零前进和转向 |
| 退出或重试 | 关闭 MuJoCo 主窗口，重新运行命令可从起点开始 | 同左 |

- **松开按键后指令保持不变。** 当前步长为 1.0，从零按一次 `W` 即达到 0.65 m/s，按一次 `A` 或 `D` 分别达到 +1 或 −1 rad/s。当前配置禁用后退和横移。低速练习可用手柄或下一节的离屏命令。
- 仍可使用数字小键盘。`6`、`4`、`9`、`3`、`5` 分别对应 `W`、`S`、`A`、`D` 和空格键。
- 默认运行上限为 600 秒，可在启动命令后加 `--simulation-duration 60` 限制窗口运行时间。收杆或清零后仍要观察实际停止位置。

### 4. 指定速度做离屏测试

沿用第 1 步的 `sim_dir`。每条命令独立运行 10 秒仿真，前 2 秒为零指令，随后 8 秒给定前进指令。`--vx` 和 `--warmup` 仅供验证脚本使用。

```bash
python scripts/validate_g1_23dof.py --seconds 10 --warmup 2 --vx 0.10 --report "$sim_dir/walk.json"
python scripts/validate_g1_23dof.py --seconds 10 --warmup 2 --vx 0.30 --report "$sim_dir/forward.json"
```

看报告里的 `trajectory`、`final_position`、`max_tilt_deg` 和 `max_cross_track_m`。`fallen` 或 `off_course` 为 `true` 时脚本返回非零退出码。即使两项均为 `false`，也要检查实际位移。本机 512envs 一次测试中，0.10 m/s 指令下第 2 到第 10 秒仅向前移动约 5 cm，0.30 m/s 下约 2.93 m。短测结果不能证明走完木板路线或实机可稳定行走。

### 5. 可选，切换路径参考和 ONNX 模型

交互仿真默认按开始直行时的骨盆位置和朝向建立参考线，转向后重新直行会更新参考线。离屏脚本默认使用固定木板中线。下列命令每次选一条，关闭窗口后再切换。

```bash
# 使用已知木板中线
python deploy_mujoco/deploy_mujoco.py --path-mode path --path-reference fixed

# 只纠正航向，便于对照实机 IMU 控制方式
python deploy_mujoco/deploy_mujoco.py --path-mode heading --path-reference current

# 关闭路径反馈，直接使用操作者的速度指令
python deploy_mujoco/deploy_mujoco.py --path-mode off
```

以上命令均可加 `--control keyboard`。实机默认用骨盆 IMU 纠正航向，没有仿真中的 XY 真值，无法据此保证沿木板中线行走。详见[路径反馈说明](docs/path_following.md)。

如需复现本机的 512envs 和 4096envs 对比，确保 `~/下载/exported-512envs` 和 `~/下载/exported-4096envs` 各自包含 `0-depth_encoder.onnx`、`actor.onnx`、`policy_metadata.json`、`verification.json`。以下命令使用第 1 步新建的 `sim_dir` 保存两份独立配置，保留仓库默认模型。关闭第一个窗口后再启动第二个。

```bash
for n in 512 4096; do
    mkdir -p "$sim_dir/$n"
    cp config/g1_23dof/parkour/params/deploy.yaml "$sim_dir/$n/deploy.yaml"
    ln -sT "$HOME/下载/exported-${n}envs" "$sim_dir/$n/exported"
done
python deploy_mujoco/deploy_mujoco.py --config "$sim_dir/512/deploy.yaml" --control keyboard --path-reference fixed
python deploy_mujoco/deploy_mujoco.py --config "$sim_dir/4096/deploy.yaml" --control keyboard --path-reference fixed
```

比较时保持相同起步时间和按键顺序，核对终端里的 `policy_dir` 和 `checkpoint`。模型校验失败时检查四个文件是否来自同一次导出。`validate_g1_23dof.py` 固定读取仓库默认配置，以上 `--config` 只对交互仿真生效。

## PC2 机载实机控制

### 无需笔记本的手柄操作

机载 [g1-parkour.service](deploy_real/g1-parkour.service) 开机运行 `./parkour.sh --standby`，待命时只监听手柄，不打开相机或发送电机指令。不需要笔记本网线和 SSH。保留内部 `eth0` 和相机连接，运动中不要插拔线缆。服务使用默认前进上限 **0.30 m/s**，不会读取临时的 `slow.yaml`。

先完成[只读检查](#2-只读检查)和[现场确认](#4-启用电机前的现场确认)，保持吊装防坠，确认独立急停可用、没有其他控制程序。**不要同时运行手动启动命令。**

1. **短按查询**。单独短按 A 下方、START 紧左的右侧功能键（实测 SDK `F2`），听当前状态。无应答时先查日志。
2. **长按唤醒**。双摇杆回中，长按同一键约 3 秒再松开（有效范围 2–8 秒）。程序检查 LowState、深度和策略推理，未接管电机。等待“检查通过，等待按启动键接管”。仅测试唤醒时按 Select 退出。约 60 秒未接管会退回待命。
3. **接管和行走**。单独短按 Start 再松开，听到“关节姿态就绪”时仅保持关节姿态。确认双脚平稳接地、机身直立、摇杆回中，再短按 A 启动策略。零速稳定后，左摇杆轻推向前，右摇杆左右转向。见[操作表](#5-遥控接管站立和低速行走)。
4. **退出**。双摇杆回中，确认吊装可承重，按 Select 或 F1。接管后程序尝试发送约 1 秒阻尼再停止输出。返回待命后要重新长按才能唤醒。故障后先短按查询，查看日志并排除故障。

语音反映程序阶段和速度指令，可能延迟或合并。回中仍在策略中，需观察是否停稳。独立遥控数据在静止时可能停发，无法可靠判断静止时断链。持续非零摇杆输入缺少相应更新约 0.35 秒会触发退出。软件按键不能替代急停。详见[服务管理和日志](docs/sim2real_23dof.md#开机待命手柄唤醒和中文语音)。

### SSH 前台调试

依次完成[只读检查](#2-只读检查)、[可选限速](#3-可选创建低速测试副本)、[现场确认与启动](#4-启用电机前的现场确认)、[遥控操作](#5-遥控接管站立和低速行走)和[退出与排障](#6-正常退出异常处理和日志)。

### 1. 登录和检查部署

笔记本通过外接网线连接机器人。当前 SSH 别名 `unitreeG1` 对应 `unitree@192.168.123.164`，已配置密钥登录。请在笔记本终端执行以下命令。

```bash
ssh unitreeG1
```

以下步骤均在**同一个 PC2 终端**内进行。PC2 本地运行 512envs 推理、读取 USB 直连的 RealSense D435i，并通过 `eth0` 与运动控制机通信。`parkour.sh` 加载私有 Python、DDS 和 Jetson 运行库，只在机载部署目录中提供。

```bash
cd /home/unitree/RoboMimicDeploy_G1
sha256sum --quiet -c SHA256SUMS
sha256sum --quiet -c .install/models.sha256
ip -br -4 addr show dev eth0
```

两次校验成功时无输出。确认 `eth0` 为 `UP`，地址为 `192.168.123.164/24`。文件校验失败时先查清差异。仅在待命且已确认防坠时执行 `sudo systemctl stop g1-parkour.service`。以下 SSH 前台测试**全程保留网线和终端连接**。`--enable` 不带语音。手动程序退出后用 `sudo systemctl start g1-parkour.service` 恢复待命。

### 2. 只读检查

双摇杆回中，松开遥控器按键。确认其他项目没有占用深度相机。每轮新建一个报告目录，确认 `echo` 打印路径后逐条执行，任一项异常均停止。

```bash
run_dir=$(mktemp -d "$PWD/logs/check-XXXXXXXX")
echo "$run_dir"
./parkour.sh --self-test --steps 200
./parkour.sh --state-only --seconds 10 --report "$run_dir/state.json"
./parkour.sh --camera-check --seconds 10 --report "$run_dir/camera.json"
./parkour.sh --seconds 60 --report "$run_dir/monitor.json"
```

| 检查 | 继续前确认 |
| --- | --- |
| 离线推理 | `Offline self-test PASS`，200 步，`action=23` |
| 机器人状态 | `tick` 持续推进，`mode_machine=4`，23 个 `motor_errors` 全为 0。即使显示 `PASS` 也要核对这些值 |
| 深度相机 | `camera_check` 为 `PASS`，`unique_frames` 显示收到新帧，`min_valid_crop_fraction` 至少 0.25，视野覆盖前方地面 |
| 只读联调 | 终端显示 `MONITOR ONLY`，跑满 60 秒，`status` 为 `PASS`，`policy_hz` 接近 50，深度帧持续更新，无超时 |

此阶段不会发送电机指令，也不查询或释放运动控制服务。只读联调通过后，仍需现场验证控制权交接、带载时延和稳定性。

### 3. 可选，创建低速测试副本

原配置前进指令上限为 0.30 m/s。以下命令在本轮 `run_dir` 内创建副本，将遥控输入和航向控制的前进指令上限一起降至 0.10 m/s，保留原配置和保护阈值。使用副本前重新完成离线推理和只读联调。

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

限速只约束送给策略的前进指令，不能保证实际速度、停止距离或平衡。若更换终端，需要重新指定本轮报告目录，核对 `slow.yaml` 后再用。

### 4. 启用电机前的现场确认

- 由熟悉本机固件的人员确认低层控制流程、独立急停和防坠吊装有效。全程安排专人监护，使用平整地面，清空运动和跌倒范围。参考[宇树实机部署说明](https://github.com/unitreerobotics/unitree_rl_gym/blob/main/deploy/deploy_real/README.zh.md)中的吊装和落脚注意事项。
- 确认本机及网络中没有其他低层控制程序发布 `rt/lowcmd`。先读完下方退出步骤。退出时机器人可能失去支撑。
- **只选一条启动命令，前台运行一个进程。** 接管、站立和行走均在该进程内完成。不要用 `--seconds` 给行走计时，它包含等待和姿态过渡时间，到时会退出。

已完成第 3 步且限速副本联调通过时，使用本轮 0.10 m/s 配置。

```bash
./parkour.sh --config "$run_dir/slow.yaml" --enable
```

选择已通过只读检查的原配置时，使用默认 0.30 m/s 上限。

```bash
./parkour.sh --enable
```

### 5. 遥控接管、站立和低速行走

| 阶段 | 操作 | 确认后再继续 |
| --- | --- | --- |
| 等待 | 双摇杆回中，松开所有按键 | 看到 `ENABLED`、`phase=waiting`，`tick` 和 `policy_steps` 递增。此时尚未发送关节指令 |
| 真实电机接管 | **短按 Start 后松开** | 程序查询并尝试释放原运动控制服务。看到 `Phase: ramp` 后已开始关节过渡，约 3 秒后进入 `settling` |
| 姿态就绪 | 保持回中，等待 `Phase: ready` | **ready 只保持默认关节姿态，没有主动平衡。** 仅测接管时不要按 A，按第 6 步退出 |
| 零速站立 | 保持防坠保护，确认双脚平稳接地、机身直立且仍为 `ready`，双摇杆回中，**短按 A 后松开** | `Phase: policy` 表示已进入策略，约 1 秒渐入。零指令下也可能踏步或移动。观察能否稳定，异常时停止 |
| 低速前进 | 零速稳定后，右摇杆回中，左摇杆向前轻推，刚越过 0.12 死区即观察 | 先做短距离直行并提前回中。观察双脚承重、机身倾斜、实际前移和停止距离 |
| 转向 | 直行和停止均稳定且留有安全空间后，轻推右摇杆向左或向右 | 默认转向指令上限为 ±0.5 rad/s。松开右摇杆并继续前进时，IMU 以当前朝向为新参考。实机不提供后退和横移指令 |
| 停止行走 | 双摇杆回中 | 确认机器人实际停稳。回中后仍在 `policy`，不会自动切回 `ready`，也不能立即制动 |

不要提前按住 Start 或 A，也不要同时按下两键。出现剧烈抖动、拖脚、持续漂移、跟踪保护、相机异常或通信超时时停止测试，保留报告排查。

### 6. 正常退出、异常处理和日志

1. 双摇杆回中，确认防坠装置能够承重。按遥控器 **Select 或 F1** 请求退出。前台终端也可按 `Ctrl+C`。紧急情况按现场独立急停规程处理，不依赖 SSH 或软件按键。
2. 接管后退出时程序尝试发送约 1 秒阻尼指令（`kp=0`、`kd=2`）。保持防坠保护。程序不会自动恢复原厂运动服务，按本机规程确认控制权和支撑状态后再解除保护。
3. 等程序返回终端，按 `Deployment report saved` 找到本轮报告。未指定 `--report` 时，成功和失败报告分别为 `real_session_*.json` 和 `real_failure_*.json`。

```bash
ls -lt logs/sim2real/real_*.json | head
```

先看 `mode`、`status`、`phase_at_failure` 和 `error`，再核对 `recent_motor_commands`、`tracking_recovery` 与 `shutdown`。电机指令只保留最后约 5 秒。从等待阶段正常退出也可能显示 `PASS`。指定 `--report` 时只写指定文件，同名文件会被覆盖。

| 现象 | 处理 |
| --- | --- |
| 按 Start 后报 `MotionSwitcher CheckMode failed: 3104, None` | 已识别按键，模式查询[等待响应超时](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/unitree_sdk2py/rpc/internal.py)。先确认控制权，检查部署校验、模式服务和 DDS 丢包。避免反复按 Start 或跳过检查 |
| 长时间 `settling` 或从 `ready` 退回 | 查看 `posture` 行的 `worst`、`blocking` 和 `settling` 行的 `stable`。姿态、关节速度和机身角速度需连续达标 0.5 秒，超时为 8 秒。未达标不要按 A |
| LowState、深度或推理超时 | 分别检查有线通信、相机占用和推理负载。当前状态、深度、策略动作超时阈值依次为 150、200、100 ms。先排查原因，保留保护阈值 |

更多就绪判据和排查细节见[分阶段测试说明](docs/sim2real_23dof.md)。机载终端也可在项目目录执行 `cat ONBOARD.md`。


## 笔记本直连实机

仅当选择由笔记本运行控制程序时使用本节。先确认机载程序已退出。此方式依赖 `enp49s0` 的 DDS 通信和 SSH 相机数据流，**全程保留网线**。检查[笔记本实机配置](deploy_real/config/g1_23dof.yaml)中的网卡、SSH 密钥路径、相机序列号，依赖安装见 [SETUP_zh.md](SETUP_zh.md)。

```bash
cd ~/RoboMimicDeploy_G1
source .venv-parkour/bin/activate
python deploy_real/deploy_real.py --self-test --steps 200
ip -br addr show dev enp49s0
```

如需检查 XR 是否占用相机，可在笔记本执行 `python3 "$HOME/unitree_sdk2/scripts/g1_camera_status.py"`。只有在现场确认可以中断 XR 视频时，才使用 `python3 "$HOME/unitree_sdk2/scripts/g1_camera_status.py" --stop-xr`。这个工具来自相邻的 `unitree_sdk2` 项目。恢复 XR 的步骤见[相机服务切换](docs/sim2real_23dof.md#切换-xr-相机服务)。

逐条运行只读检查，按 PC2 一节的相同标准验收。

```bash
mkdir -p logs/sim2real
run_dir=$(mktemp -d "$PWD/logs/sim2real/check-XXXXXXXX")
python deploy_real/deploy_real.py --state-only --seconds 10 --report "$run_dir/state.json"
python deploy_real/deploy_real.py --camera-check --seconds 10 --report "$run_dir/camera.json"
python deploy_real/deploy_real.py --seconds 60 --report "$run_dir/monitor.json"
```

完成[实机现场确认](#4-启用电机前的现场确认)后，在笔记本运行以下命令，再按[遥控接管流程](#5-遥控接管站立和低速行走)和[退出流程](#6-正常退出异常处理和日志)操作。本方式的报告保存在笔记本项目目录。

```bash
python deploy_real/deploy_real.py --enable
```
