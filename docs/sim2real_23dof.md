# G1 23DoF Parkour 实机部署与分阶段测试

## 在已部署的 PC2 上启动

当前 G1 23DoF 使用 512envs 策略。PC2 上的 `parkour.sh` 会加载项目自己的 Python、DDS 和 Jetson 运行库。无需重新安装、激活虚拟环境或启动其他控制项目。不要在这台机器上套用 JetPack 6 安装模板或笔记本的启动命令。

### 开机待命、手柄唤醒和中文语音

PC2 的 `g1-parkour.service` 随系统启动，以 `unitree` 用户运行 `./parkour.sh --standby`。启动校验通过后只监听手柄，待命时不打开相机、不发送电机指令。机载模式无需笔记本网线或 SSH，保留机器人内部 `eth0` 通信和 USB 相机连接。请在机器人固定、程序待命时安排外接线缆，运动中不要插拔。

首次使用、换模型或故障后先完成下方只读检查。每轮确认吊装防坠和独立急停有效，按本机规程准备低层控制，清空活动范围，确认没有其他控制器。项目锁仅覆盖本目录下的 Parkour 进程。待命服务使用默认配置，前进指令上限 **0.30 m/s**，不会自动选用手动生成的 `slow.yaml`。

| 操作 | 应答与后续操作 |
| --- | --- |
| 单独短按右侧功能键（A 下方、START 紧左侧，实测 SDK `F2`） | 播报当前程序状态。故障返回待命后可查询上次故障。无应答时停止推进，查看日志 |
| 双摇杆回中，单独长按同一键约 3 秒再松开 | 连续 2–8 秒才唤醒。检查 LowState、深度和推理，至少 1 秒且完成 50 次推理后播报“检查通过，等待按启动键接管”。未接管约 60 秒后退回待命 |
| 听到检查通过后，单独短按 Start 并松开 | 才会尝试接管。等待“关节姿态就绪”。此时只保持关节姿态，仍需防坠，尚无主动平衡 |
| 双脚平稳着地、机身直立、摇杆回中，单独短按 A 并松开 | 确认策略已进入零速控制，观察是否稳定。左摇杆轻推向前，右摇杆左右转向。回中仍在策略中，零速指令下也可能踏步 |
| 回中并确认吊装能承重，按 Select 或 F1 | 请求退出。接管后会尝试发送约 1 秒阻尼再停止输出。程序回到待命，需重新长按唤醒。不会持续保持阻尼或自动恢复原厂运动服务 |

语音异步播报程序阶段和速度指令，快速切换时可能合并或延迟。请观察实际姿态和支撑。检测到故障时先确保防坠，查明原因再唤醒。实测手柄静止后会停发独立遥控数据。策略收到持续非零摇杆输入而约 0.35 秒缺少对应遥控更新时会请求退出。无法据此可靠判断静止时的无线断链或重复旧数据。软件按键和语音不能替代独立急停。

在 PC2 上查看服务和日志。各轮报告在项目的 `logs/sim2real/`。只在确认已退出控制且有防坠保护时停用或恢复服务。

```bash
systemctl status g1-parkour.service --no-pager
journalctl -u g1-parkour.service -b -n 60 --no-pager
# 停用并取消开机待命
sudo systemctl disable --now g1-parkour.service
# 重新启用开机待命
sudo systemctl enable --now g1-parkour.service
```

### 开机后短按 F2 没有应答

服务会先等机内 `eth0` 链路接通并取得 IPv4 地址，再启动 DDS。用上方命令检查本次开机日志，出现 `STANDBY: wireless input only` 后再短按 F2。若卡在 `Waiting for eth0 link and IPv4` 或出现 `eth0: does not match an available interface`，在 PC2 执行 `ip -br -4 addr show dev eth0`。本机应显示 `UP` 和 `192.168.123.164/24`。当前系统启动超时为 90 秒。若服务已进入 `failed`，确认网络就绪、机器人有防坠保护且无其他控制程序后，执行 `sudo systemctl start g1-parkour.service`。不要用 Start 或 A 排查语音。

### SSH 前台调试

手动调试前先在待命状态执行 `sudo systemctl stop g1-parkour.service`。以下前台流程全程保留网线和 SSH，`--enable` 沿用原有 Start / A 流程，不带语音。调试结束且程序已退出后可用 `sudo systemctl start g1-parkour.service` 恢复待命。

在已配置免密登录的笔记本上连接 PC2。

```bash
ssh unitreeG1
```

以下命令都在同一个 PC2 终端执行。先核对部署文件、模型和有线网卡。两次校验成功时没有输出，`eth0` 应为 `UP`，本机地址为 `192.168.123.164`。校验失败时先核对差异，不要重建清单跳过检查。

```bash
cd /home/unitree/RoboMimicDeploy_G1
sha256sum --quiet -c SHA256SUMS
sha256sum --quiet -c .install/models.sha256
ip -br -4 addr show dev eth0
```

### 1. 逐项检查，不发送电机指令

双摇杆回中，松开遥控器按键。相机检查和联调需要独占 USB 直连的 D435i，先确认没有其他项目在采集。逐条执行，任一项不通过就停止。每轮用新目录保存报告。确认 `run_dir` 指向刚创建的目录，后续步骤沿用该变量。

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
| LowState | `tick` 持续推进，`mode_machine=4`，23 个 `motor_errors` 全为 0。`state-only` 的 `PASS` 不会替你检查这些值 |
| 深度相机 | `camera_check` 为 `PASS`，`unique_frames` 显示持续收到新帧，`min_valid_crop_fraction` 至少 0.25，视野覆盖前方地面 |
| 只读联调 | 输出 `MONITOR ONLY`，跑满 60 秒，`status` 为 `PASS`，`policy_hz` 接近 50，`depth_frame_changes` 与推理步数接近，无状态、深度或推理超时 |

只读联调不接管控制权。它无法验证电机带载表现或站立稳定性。状态、深度和策略动作的超时分别为 150、200 和 100 ms。出现超时先排查，不放宽保护阈值。

### 2. 可选，给低速测试单独限制前进指令

默认前进指令上限为 0.30 m/s。如需将本轮上限降到 **0.10 m/s**，在上一步的报告目录中生成测试配置，同时修改遥控输入和航向控制的两处上限。原配置保持不变。用新配置重新做离线自检和只读联调，按上表验收。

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

此上限只约束策略的前进速度指令，无法保证实际步速、停止距离或平衡。测试副本仅在显式指定 `--config` 时生效。

### 3. 启用真实电机控制

**执行前先确认防坠和退出方式。** 由熟悉该机型的人员按当前固件要求准备低层控制，核实独立急停可用，平整地面和行走区域已清空。全程使用合适的防坠吊装并安排专人监护，人员远离关节和跌倒范围。确认 PC2、笔记本及其他设备上没有另一套程序发布 `rt/lowcmd`。参考[宇树官方实机部署说明](https://github.com/unitreerobotics/unitree_rl_gym/blob/main/deploy/deploy_real/README.zh.md)中的吊装、落脚和退出注意事项。遥控按键按本项目下表执行。

**只选一条命令，在前台运行一次。** 三项测试共用同一进程，靠遥控器逐步推进。`--seconds` 从主循环开始计时，包含等待和姿态过渡，到时会退出，不能用作行走计时器。

已完成第 2 步且限速配置联调通过时，使用本轮 0.10 m/s 副本。

```bash
./parkour.sh --config "$run_dir/slow.yaml" --enable
```

使用已验证的原配置时，前进指令上限为 0.30 m/s。

```bash
./parkour.sh --enable
```

启动后看到 `ENABLED` 和 `phase=waiting`。此时已创建发布器，尚未发送关节指令。保持双摇杆回中，先确认 `tick` 和 `policy_steps` 均在增加。每个按键均需按下后松开，不要提前按住，也不要同时按 Start 和 A。

| 测试阶段 | 遥控器操作 | 观察与停止条件 |
| --- | --- | --- |
| 电机接管和姿态过渡 | 双摇杆回中，按 **Start** 再松开 | 程序尝试释放原运动控制服务，开始发送关节指令。`Phase: ramp` 约 3 秒，再进入 `settling`。看到 `Phase: ready` 后仍只保持默认关节姿态，没有主动平衡。仅测接管时停在此处，**不按 A**，按下节退出 |
| 零速站立测试 | 保持防坠保护，按现场规程确认双脚平稳接地、机身直立，仍处于 `ready`，双摇杆回中，按 **A** 再松开 | 看到 `Phase: policy`，约 1 秒渐入策略。继续保持双摇杆回中，观察能否持续稳定。零指令下仍可能踏步或移动。若摇晃、拖脚或持续漂移，停止测试 |
| 平地低速行走 | 零速稳定、前方留有足够余量后，右摇杆保持回中，左摇杆轻推向前，刚越过死区即观察。短距离后提前回中 | 左摇杆死区为 0.12。IMU 航向反馈可能自动修正转向。回中后仍在 `policy`，确认机器人实际停稳。回中不能立即制动，也不会切回 `ready` |

`ready` 要求最大关节姿态误差不超过 0.25 rad、最大关节速度不超过 0.2 rad/s、机身角速度模长不超过 0.2 rad/s，连续满足 0.5 秒。若退回 `settling`，查看 `posture` 行的 `worst`、`blocking` 和 `settling` 行的 `stable`。8 秒内未达标会报错。出现异常抖动、跟踪保护、相机或通信异常时停止测试，保留日志，排查后再试。

### 4. 停止与复查

- 正常结束时先将双摇杆回中，确认防坠装置能承重，再按遥控器 **Select** 或 **F1**。前台终端也可用 `Ctrl+C` 请求退出。紧急情况按现场独立急停规程处理，不依赖 SSH 或软件按键。
- 接管后退出时，程序尝试发送约 1 秒的阻尼指令（`kp=0`、`kd=2`）。机器人可能失去支撑。程序不会自动恢复原厂运动服务。保持防坠保护，按本机规程确认控制权和支撑状态后再解除保护。
- 上述 `--enable` 命令未指定 `--report`，正常退出或捕获异常后按终端 `Deployment report saved` 提示查找本轮报告。若自行使用 `--report`，程序会写入指定路径，同名文件会被覆盖。

```bash
ls -lt logs/sim2real/real_*.json | head
```

复查 `mode` 是否为 `enabled`，再看 `status`、`phase_at_failure`、`error`、`tracking_recovery` 和 `shutdown` 的发送次数、成功次数及停止原因。`recent_motor_commands` 只保留最后约 5 秒，`phase` 显示所处阶段，`requested_command` 和 `command` 分别记录遥控请求与送给策略的指令。`PASS` 也可能只是从等待阶段正常退出，不能单凭它判定站立或行走成功。

### 按 Start 后出现 `MotionSwitcher CheckMode failed: 3104, None`

`3104` 是[宇树 SDK 的 RPC 响应超时](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/unitree_sdk2py/rpc/internal.py)。看到这个错误说明程序已识别 Start，无需长按。LowState 的 `tick` 和策略步数持续增加，也不能证明模式查询能收到回复。

PC2 上曾复现高频 LowState 解码占用 DDS 接收线程，伴随 UDP 接收队列积压和丢包。当前版本在独立线程读取状态，保留原来的模式查询、CRC 检查和超时保护。若再次超时，保持防坠保护，确认控制权，保存本次报告。先核对 `sha256sum --quiet -c SHA256SUMS` 和第 1 节的检查结果。常规只读联调不调用 `CheckMode`，需单独排查模式服务与 DDS 接收丢包。不要跳过模式检查或反复按 Start。

## 仅从笔记本直接控制时使用

以下设置用于笔记本运行 `deploy_real/deploy_real.py`、通过 SSH 访问机载相机的方案，启动命令见 [README](../README_zh.md)。在 PC2 运行 `parkour.sh` 时跳过本节。两端不能同时接管，未经现场确认不要停止其他项目的相机服务。

### 网卡和相机

默认配置为 [g1_23dof.yaml](../deploy_real/config/g1_23dof.yaml)。换电脑时，更新 `network` 以及 `camera` 下的 `ssh_host`、`identity_file`、`known_hosts` 和 `serial`。可以用 `--network` 临时指定网卡，或用 `--config` 选择另一份配置。

```bash
ip -br addr show dev enp49s0
```

### 切换 XR 相机服务

如需从 XR 切换到 Parkour 深度采集，在部署电脑上运行以下命令。脚本位于同级 `~/unitree_sdk2` 项目。

```bash
python3 "$HOME/unitree_sdk2/scripts/g1_camera_status.py"
python3 "$HOME/unitree_sdk2/scripts/g1_camera_status.py" --stop-xr
```

如需切回 XR，先退出 Parkour 深度采集，再在机载相机电脑上运行以下命令。

```bash
bash /home/unitree/start_teleimager.sh
```
