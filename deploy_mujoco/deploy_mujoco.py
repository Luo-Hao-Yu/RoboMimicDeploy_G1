"""Run the G1 23DoF Parkour deployment copied from ~/deploy_mujoco."""
from __future__ import annotations

import argparse
from pathlib import Path
import sys

# Resolve local imports both when run as a script and with ``python -m``.
PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from deploy_mujoco.deploy_mujoco_env import (
    DEFAULT_CONFIG,
    DEFAULT_FSM_CONFIG,
    run_deploy,
)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Unitree G1 23DoF Parkour MuJoCo deployment")
    parser.add_argument("--config", type=str, default=DEFAULT_CONFIG, help="Path to deploy.yaml")
    parser.add_argument(
        "--fsm-config",
        type=str,
        default=str(DEFAULT_FSM_CONFIG),
        help="FSM config for mimic motion lookup",
    )
    # --xml-path 指定物理仿真和主窗口使用的场景，优先于 deploy.yaml 中的 xml_path。
    # 默认 planks.xml 的板缝宽 20 cm、深 5 cm。程序自动加载同目录的 planks_depth_local.xml，
    # 仅将策略看到的板缝放大为宽 28 cm、深 60 cm，实际碰撞地形保持不变。
    # 使用原始深度图进行对照时，指定 --xml-path g1_description/g1_23dof_parkour/scene.xml。
    parser.add_argument("--xml-path", type=str, default="outputs/g1_gap_demo/planks.xml",
                        help="MuJoCo scene XML (default: %(default)s, with enhanced gap depth)")
    parser.add_argument("--simulation-dt", type=float, default=None)
    parser.add_argument("--simulation-duration", type=float, default=None)
    parser.add_argument("--control", choices=("keyboard", "gamepad"), default=None,
                        help="Override config control mode (Parkour defaults to gamepad)")
    parser.add_argument("--gamepad-device", default=None, help="Linux joystick path, e.g. /dev/input/js0")
    parser.add_argument("--gamepad-deadzone", type=float, default=None, help="Stick deadzone in [0, 1)")
    # --path-mode 决定直行时如何纠偏。off 直接使用输入指令，constant 直行时将偏航角速度设为 0。
    # heading（默认）只纠正朝向。path 还根据骨盆到参考线的横向偏差调整转向，逐步回到线上。
    parser.add_argument('--path-mode', choices=('off', 'constant', 'heading', 'path'), default='heading',
                        help='Override path feedback for baseline comparisons')
    # --path-reference 决定参考线的起点和方向。
    # current（默认）在每段直行开始时按骨盆位置和朝向重新定线，startup 使用仿真启动时的位姿。
    # fixed 使用配置中的 origin_xy 和 yaw_rad。沿木板中线行走可用 --path-mode path --path-reference fixed。
    parser.add_argument('--path-reference', choices=('current', 'fixed', 'startup'), default='current',
                        help='Current heading per straight segment, fixed centreline, or startup pose')
    parser.add_argument("--device", type=str, default="cpu", help="TorchScript device when exported/policy.pt is used")
    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()

    run_deploy(args.config, args)


if __name__ == "__main__":
    main()
