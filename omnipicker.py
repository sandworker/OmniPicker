"""Control the simulated OmniPicker through the Mobot ROS graph."""
import argparse
import math
import subprocess


def set_pos(x: float) -> None:
    """Publish a one-second target burst. Does not wait for a subscriber or feedback."""
    if not math.isfinite(x) or not 0 <= x <= 1:
        raise ValueError("OmniPicker 开度必须在 0.0 到 1.0 之间")
    subprocess.run([
        'ros2', 'topic', 'pub', '--rate', '10', '--times', '10', '-w', '0',
        '--keep-alive', '0.1', '--print', '10', '/joint_command', 'sensor_msgs/msg/JointState',
        f"{{name: ['finger_joint'], position: [{float(x)}]}}",
    ], check=True, timeout=5)


def interactive() -> None:
    print('输入 0 到 1 的开度或 set_pos(x)；输入 exit / quit 退出。')
    while True:
        try:
            text = input('OmniPicker> ').strip()
            if text.lower() in ('exit', 'quit'):
                return
            if text.startswith('set_pos(') and text.endswith(')'):
                text = text[8:-1]
            set_pos(float(text))
        except (EOFError, KeyboardInterrupt):
            print()
            return
        except ValueError:
            print('请输入 0 到 1 的开度，例如 0.5，或输入 exit 退出。')
        except subprocess.TimeoutExpired:
            print('ROS 发布超时，已停止本次发送。')
        except (subprocess.CalledProcessError, FileNotFoundError) as exc:
            print(f'ROS 发布失败：{exc}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('position', type=float, nargs='?', help='0 = closed, 1 = fully open; omit for interactive mode')
    args = parser.parse_args()
    if args.position is None:
        interactive()
    else:
        try:
            set_pos(args.position)
        except KeyboardInterrupt:
            raise SystemExit(130)
        except (ValueError, subprocess.SubprocessError, FileNotFoundError) as exc:
            parser.exit(1, f'发布失败：{exc}\n')
