"""中文日常菜单。只有选中操作后才启动对应工具；默认不连接设备。"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from detection_flags import obstacles_enabled, set_obstacles


ROOT = Path(__file__).resolve().parent.parent
SCRCPY = Path(r'E:\scrcpy\scrcpy-win64-v5.0.1')
CALIB = ROOT/'windows/field_calib.json'
ACTIONS = {
    '1': ('capture', '手机取图、拍照和场地标定'),
    '2': ('tag', 'Tag 和红块检测'),
    '3': ('task', '运行自主清扫（90 秒，车底估计达 9 块后推块，终盘停靠对方半区）'),
    '4': ('task-clusters', '直接逐群清扫（跳过收集，直接推块）'),
    '5': ('preview', '预览清扫策略（不接底盘）'),
    '6': ('keyboard', '键盘遥控小车'),
    '7': ('obstacles', '切换障碍（对方车体）检测开关'),
}
PREVIEWS = {
    '1': ('task-preview', '收集达 9 块后推块（默认比赛模式）'),
    '2': ('task-preview-clusters', '直接逐群清扫'),
}
TASK_OPTIONS = {
    'task': (),
    'task-clusters': ('--start-stage', 'clusters'),
    'task-config': ('--configure',),
    'task-preview': ('--preview',),
    'task-preview-clusters': ('--preview', '--start-stage', 'clusters'),
}


def enable_console_color():
    if not sys.stdout.isatty():
        return False
    if os.name != 'nt':
        return True

    import atexit
    import ctypes
    import msvcrt
    from ctypes import wintypes

    kernel = ctypes.windll.kernel32
    handle = wintypes.HANDLE(msvcrt.get_osfhandle(sys.stdout.fileno()))
    mode = wintypes.DWORD()
    if not kernel.GetConsoleMode(handle, ctypes.byref(mode)):
        return False
    vt_mode = mode.value | 0x0005  # Process output and ANSI control sequences.
    if mode.value == vt_mode:
        return True
    if not kernel.SetConsoleMode(handle, vt_mode):
        return False
    atexit.register(kernel.SetConsoleMode, handle, mode.value)
    return True


MENU_COLOR = os.environ.get('ROBOT_MENU_COLOR') == '1' and enable_console_color()


def menu_text(text, color):
    return f'\x1b[1;{color}m{text}\x1b[0m' if MENU_COLOR else text


def saved_text(text):
    return f'\x1b[1;32m{text}\x1b[0m' if enable_console_color() else text


def choose_batch():
    print('\n1  无车照片（第二批）\n2  带车照片（第一批）\n0  返回')
    value = input('请选择：').strip()
    return {'1': 'no_robot', '2': 'with_robot'}.get(value)


def command(action, *, batch='no_robot'):
    python = sys.executable
    camera = ['--scrcpy-dir', str(SCRCPY), '--rotate', '90', '--max-size', '1280']
    if action in TASK_OPTIONS:
        return [python, str(ROOT/'windows/run_task.py'), *camera, *TASK_OPTIONS[action]]
    if action in ('capture', 'tag', 'pose'):
        args = [python, str(ROOT/'windows/capture_hi.py'), *camera, '--no-fallback']
        if action == 'capture':
            args += ['--calibrate-out', str(CALIB)]
        if action == 'tag':
            args += ['--bench', '--detect-hz', '10']
        if action == 'pose':
            args += ['--config', str(CALIB), '--detect-hz', '10']
        return args
    if action == 'label':
        folder = 'field_no_robot_20261103' if batch == 'no_robot' else 'field_photos_20261103'
        return [python, str(ROOT/'windows/analyze_field_photos.py'),
                '--input', str(ROOT/'windows/test_data'/folder), '--annotate']
    if action == 'usb':
        return [str(SCRCPY/'adb.exe'), 'devices', '-l']
    if action == 'panel':
        return [python, str(ROOT/'hardware/firmware/WHEEL_SPEED_V1/motor-bringup/wheel_calibration_panel.py')]
    if action == 'keyboard':
        return [python, '-u', str(ROOT/'windows/keyboard_drive.py'), '--camera',
                '--scrcpy-dir', str(SCRCPY), '--rotate', '90']
    if action == 'bluetooth-probe':
        return [python, '-u', str(ROOT/'windows/probe_bluetooth.py')]
    if action == 'results':
        folder = ('field_no_robot_20261103/optimized_v2' if batch == 'no_robot'
                  else 'field_photos_20261103/regression_v2')
        return [str(ROOT/'log'/folder/'detections_contact.jpg')]
    raise ValueError(action)


def launch(action, *, batch=None, dry_run=False):
    if action == 'obstacles':
        enabled = not obstacles_enabled()
        if dry_run:
            print(json.dumps({'action': 'obstacles', 'obstacles': enabled}, ensure_ascii=False))
            return 0
        set_obstacles(enabled)
        state = '已打开' if enabled else '已关闭'
        print(menu_text(f'障碍（对方车体）检测{state}，下次启动清扫、预览、遥控或运动标定时生效。',
                        32 if enabled else 33))
        return 0
    if dry_run:
        print(json.dumps(command(action, batch=batch or 'no_robot'), ensure_ascii=False))
        return 0
    if action == 'usb':
        return 0 if check_phone(report_success=True) else 1
    if action in ('task', 'task-clusters'):
        print('给底盘上电并关闭调试面板。车可以从场内任意位置、任意朝向起步。')
        print('任务窗口按 B 选蓝方、Y 选黄方，显示 SPACE start 时按空格。Q 或 Esc 停车退出。')
    if action in ('results', 'label') and batch is None:
        batch = choose_batch()
        if batch is None:
            return 130
    args = command(action, batch=batch or 'no_robot')
    if action == 'results':
        if Path(args[0]).exists():
            os.startfile(args[0])
            print(menu_text('已打开识别结果。', 32))
            return 0
        print(menu_text(f'尚无结果图片：{args[0]}', 31))
        return 1
    if action == 'capture':
        print('S 拍照，点四角后回车保存。Q 从照片返回视频，Esc 从视频返回菜单。')
    if action in ('tag', 'pose'):
        print('窗口快捷键：S 保存，R 旋转，Q/Esc 退出。')
    if action == 'label':
        print('B 点红块，K 点四角，右键撤销，N 下一张，Q 保存退出。')
        if batch == 'no_robot':
            print('无车 01 缺真实地面角，不猜四角。')
    if action == 'panel':
        print('将打开轮速标定窗口。选择连接后，确认四轮架空才可开始标定。')
    if action == 'keyboard':
        print('正在打开直接 PWM 遥控。蓝牙和手机检测分别连接，蓝牙就绪后可操作。')
    if action == 'bluetooth-probe':
        print('车保持静止、只上电；探针只握手和发心跳，不下发运动指令。')
        print('先跑完整 CAPS、再跑缓存握手，两条结果一起看才能分清是 CAPS 突发还是连接层。')
    sys.stdout.flush()
    status = subprocess.run(args, cwd=ROOT).returncode
    if status not in (0, 130):
        print(menu_text(f'工具执行失败（退出码 {status}）。', 31))
    return status


def run_action(action, *, batch=None):
    try:
        if action == 'preview':
            for number, (_, title) in PREVIEWS.items():
                print(f'{number}  {title}')
            print('0  返回主菜单')
            while (choice := input('请选择：').strip()) not in PREVIEWS:
                if choice in ('', '0'):
                    return 0
                print(menu_text('请输入子菜单中的编号。', 31))
            action = PREVIEWS[choice][0]
        status = launch(action, batch=batch)
    except (EOFError, KeyboardInterrupt):
        status = 130
    except Exception as error:
        print(menu_text(f'操作出错：{error}', 31))
        return 1
    if status == 0 and action not in ('usb', 'results', 'obstacles'):
        print(menu_text('已结束。', 32))
    elif status == 130:
        print('已取消。')
    return status


def run_menu_action(choice):
    return run_action(ACTIONS[choice][0])


def show_menu():
    print('\n清扫机器人 · 日常工具')
    print(f"场地标定 {'已有' if CALIB.is_file() else '待完成'}，"
          f"障碍检测 {'已打开' if obstacles_enabled() else '已关闭'}")
    for number, (_, title) in ACTIONS.items():
        print(f'{number}  {title}')
    print('0  退出')


def adb_output(*args):
    try:
        return subprocess.check_output(
            [str(SCRCPY/'adb.exe'), *args], encoding='utf-8', errors='replace',
            stderr=subprocess.PIPE, timeout=12, cwd=ROOT,
        )
    except subprocess.CalledProcessError as error:
        detail = ' '.join((error.stderr or '').split())
        raise RuntimeError(detail or f'ADB 执行失败（退出码 {error.returncode}）。') from error
    except subprocess.TimeoutExpired as error:
        raise RuntimeError('ADB 响应超时，请检查手机 USB 连接。') from error


def check_phone(*, report_success=False):
    deadline = time.monotonic() + 5
    while True:
        output = adb_output('devices', '-l')
        _, _, rows = output.partition('List of devices attached')
        devices = [row.split() for row in rows.splitlines() if len(row.split()) >= 2]
        usb = [row for row in devices if ':' not in row[0] and not row[0].startswith('emulator-')]
        if usb or time.monotonic() >= deadline:
            break
        time.sleep(.4)
    ready = [row for row in usb if row[1] == 'device']
    if len(ready) == 1:
        if report_success:
            print(menu_text('USB 通过，已找到一台已授权手机。', 32))
        return ready[0][0]
    if len(ready) > 1:
        message = '检测到多台已授权 USB 手机，请只保留用于俯视的手机。'
    elif any(row[1] == 'unauthorized' for row in usb):
        message = '手机未授权。请解锁手机并允许 USB 调试。'
    elif any(row[1] == 'offline' for row in usb):
        message = '手机离线。请拔插数据线，等手机恢复连接后再重试。'
    else:
        message = '未检测到已授权 USB 手机。请检查数据线和 USB 调试。'
    print(menu_text(message, 31))
    return None


def scrcpy_channels(serial, *, output=None):
    """Return (forward lines, reverse lines) that name a scrcpy socket."""
    output = output or adb_output
    forwards = [line for line in output('forward', '--list').splitlines()
                if line.split()[:1] == [serial] and 'localabstract:scrcpy' in line]
    reverses = [line for line in output('-s', serial, 'reverse', '--list').splitlines()
                if 'localabstract:scrcpy' in line]
    return forwards, reverses


def scrcpy_server_running(serial, *, output=None):
    """True/False from the device process list; None when ps cannot answer."""
    output = output or adb_output
    for args in (('ps', '-Af'), ('ps', '-A'), ('ps',)):
        try:
            listing = output('-s', serial, 'shell', *args)
        except RuntimeError:
            continue
        if len(listing.splitlines()) < 2:
            continue
        return 'com.genymobile.scrcpy.Server' in listing
    return None


def port_in_use(port):
    """True/False when netstat answers, None when it cannot be read."""
    try:
        output = subprocess.check_output(
            ['netstat', '-ano'], encoding='utf-8', errors='replace',
            stderr=subprocess.PIPE, timeout=10,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    for row in output.splitlines():
        parts = row.split()
        if len(parts) >= 4 and parts[3] == 'ESTABLISHED' and parts[1].endswith(f':{port}'):
            return True
    return False


def channel_is_stale(serial, line, *, output=None):
    """A forward with no device-side server and no connected client is a leftover.

    Both answers must be positive facts; an unreadable process list or netstat
    keeps the old blocking behaviour.
    """
    parts = line.split()
    if len(parts) < 3 or not parts[1].startswith('tcp:'):
        return False
    if scrcpy_server_running(serial, output=output) is not False:
        return False
    return port_in_use(int(parts[1][4:])) is False


def clear_stale_channels(serial, forwards, *, output=None):
    output = output or adb_output
    for line in forwards:
        try:
            output('-s', serial, 'forward', '--remove', line.split()[1])
        except RuntimeError:
            return False
    return True


def camera_available(serial, *, output=None, report_busy=True):
    forwards, reverses = scrcpy_channels(serial, output=output)
    stale = [line for line in forwards if channel_is_stale(serial, line, output=output)]
    if stale and clear_stale_channels(serial, stale, output=output):
        print(menu_text('已清理上次取图留下的 scrcpy 通道。', 33))
        forwards = [line for line in forwards if line not in stale]
    if forwards or reverses:
        if report_busy:
            print(menu_text('手机已有 scrcpy 通道。请退出正在取图的窗口，再重试。', 31))
        return False
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    cli_actions = {action for action, _ in ACTIONS.values()} - {'preview'}
    cli_actions.update(TASK_OPTIONS, ('pose', 'results', 'label', 'usb', 'panel', 'bluetooth-probe'))
    modes.add_argument('--action', choices=sorted(cli_actions))
    modes.add_argument('--check-phone', action='store_true', help='仅检查 USB 识别与授权')
    parser.add_argument('--batch', choices=['no_robot', 'with_robot'])
    parser.add_argument('--dry-run', action='store_true', help='只打印命令，不启动工具')
    parser.add_argument('--list', action='store_true', help='只显示菜单，不启动工具')
    args = parser.parse_args()
    if args.list:
        show_menu()
        return
    if args.dry_run and not args.action:
        parser.error('--dry-run 需要 --action')
    if args.check_phone:
        return run_action('usb')
    if args.action:
        if args.dry_run:
            return launch(args.action, batch=args.batch, dry_run=True)
        return run_action(args.action, batch=args.batch)
    show_menu()
    while True:
        try:
            choice = input('输入编号（直接回车查看菜单）：').strip()
            if choice == '0':
                return 0
            if not choice:
                show_menu()
                continue
            if choice not in ACTIONS:
                print(menu_text('请输入菜单中的编号。', 31))
                continue
            run_menu_action(choice)
        except (EOFError, KeyboardInterrupt):
            return 0


if __name__ == '__main__':
    raise SystemExit(main())
