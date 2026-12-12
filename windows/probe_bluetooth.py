"""蓝牙握手静止探针：不驱动电机，只验证「CAPS 大回包」是不是断连的根因。

背景（2026-12-01 实测）：CAPS 是整套协议里唯一的突发大包。固件把它拆成
206 + 250 字节两次写，而 BluetoothSerial 的 `SPP_TX_MAX` 只有 330，第二次写
会先凑满 330 再补余量，等于一口气推 456 字节。蓝牙侧实测这条回包 0.867 s 才
收全，紧接着的 WHO 只要 0.008 s；一旦中途丢包，`_spp_send_buffer()` 会静默
丢弃已排队的字节，固件侧看不到任何错误，表现就是「CAPS 前半段到了、后半段
没了」→ 握手超时 → 关端口重连 → 再次撞同一条 CAPS → Windows 最后返回 121。

这个脚本把两条握手路径分开量：

    完整 CAPS（先清缓存）  vs  跳过 CAPS（用缓存）

- 两条都成功 → 蓝牙链路本身没坏，问题只在 CAPS 突发；
- 只有「跳过 CAPS」成功 → 故障点确认就是那条 456 字节回包；
- 两条都失败 → 连接层就有问题，先查供电和配对。

用法（车静止、只上电，不要按任何方向键）：

    python windows/probe_bluetooth.py --port COM6
    python windows/probe_bluetooth.py --port COM6 --seconds 60
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))

from chassis_link import CAPS_CACHE_PATH, ChassisError, ChassisLink  # noqa: E402

DEFAULT_LAYOUT = "CBDA"


def clear_cache(port):
    """删掉该端口的缓存，强制下一次走完整 CAPS。"""
    if not CAPS_CACHE_PATH.is_file():
        return False
    try:
        entries = json.loads(CAPS_CACHE_PATH.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return False
    if not isinstance(entries, dict) or entries.pop(port.upper(), None) is None:
        return False
    try:
        pending = CAPS_CACHE_PATH.with_suffix(CAPS_CACHE_PATH.suffix + ".tmp")
        pending.write_text(json.dumps(entries, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        pending.replace(CAPS_CACHE_PATH)
    except OSError:
        return False
    return True


def handshake(port, layout, label):
    """跑一次完整握手，返回 (是否成功, 耗时, 是否用了缓存, 错误)。"""
    link = ChassisLink(port, layout=f"{layout} 1 1 1 1", strict=True,
                       caps_cache=CAPS_CACHE_PATH)
    began = time.monotonic()
    link.start()
    try:
        link.wait_ready(link.connect_timeout_s)
        elapsed = time.monotonic() - began
        via = "跳过 CAPS（用缓存）" if link.caps_from_cache else "完整 CAPS"
        print(f"  {label}：成功 {elapsed:.2f} s · 握手={via}")
        if link.caps_cache_miss:
            print(f"  {label}：缓存被拒（{link.caps_cache_miss}），已退回完整 CAPS")
        return True, elapsed, link.caps_from_cache, None
    except ChassisError as error:
        elapsed = time.monotonic() - began
        print(f"  {label}：失败 {elapsed:.2f} s · {error}")
        return False, elapsed, False, str(error)
    finally:
        link.close()


def stationary(port, layout, seconds):
    """静止心跳：只让链路自己发 PING，不下发任何运动指令。"""
    link = ChassisLink(port, layout=f"{layout} 1 1 1 1", strict=True,
                       caps_cache=CAPS_CACHE_PATH)
    link.start()
    try:
        link.wait_ready(link.connect_timeout_s)
        began = time.monotonic()
        while time.monotonic() - began < seconds:
            if link.error:
                return False, str(link.error)
            time.sleep(.05)
        return link.ready and not link.error, link.error
    except ChassisError as error:
        return False, str(error)
    finally:
        link.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default="COM6", help="蓝牙传出串口（默认 COM6）")
    parser.add_argument("--layout", default=DEFAULT_LAYOUT, help="轮位（默认 CBDA）")
    parser.add_argument("--seconds", type=float, default=20.,
                        help="静止心跳保持的秒数（默认 20）")
    args = parser.parse_args()

    port = args.port.strip().upper()
    print(f"蓝牙静止探针 · {port} · 轮位 {args.layout}")
    print("车保持静止、不要按方向键；本脚本只握手和发心跳，不下发运动指令。\n")

    print("[1/2] 完整 CAPS（先清缓存）")
    if clear_cache(port):
        print(f"  已清除 {port} 的旧缓存")
    full_ok, _, _, _ = handshake(port, args.layout, "完整 CAPS")

    print("\n[2/2] 跳过 CAPS（用缓存，模拟正常重连）")
    cached_ok, _, used_cache, _ = handshake(port, args.layout, "缓存握手")

    print("\n静止心跳（不下发运动指令）")
    heart_ok, heart_err = stationary(port, args.layout, args.seconds)
    print(f"  {args.seconds:.0f} s 静止：{'稳定' if heart_ok else '中断'}"
          f"{'' if heart_ok else f' · {heart_err}'}")

    print("\n结论")
    if full_ok and cached_ok and heart_ok:
        print("  两条握手路径都通过，静止心跳稳定 → 蓝牙链路本身没坏。")
        print("  实车若仍频繁断连，重点不在 CAPS 突发，转查供电（发 CAPS 时掉压）与射频干扰。")
    elif cached_ok and not full_ok and used_cache:
        print("  只有跳过 CAPS 的握手成功 → 故障点就是 CAPS 这条 456 字节突发回包。")
        print("  缓存已生效，正常连接不会再撞它；固件侧拆包仍是根治手段。")
    elif cached_ok and not full_ok:
        print("  第一次完整 CAPS 失败、第二次完整 CAPS 成功（无缓存可跳过）→ 链路存在间歇性抖动。")
        print("  若需验证缓存路径，待缓存写盘后再运行一次本探针。")
    elif full_ok and not cached_ok:
        print("  完整 CAPS 能过、缓存反而失败 → 缓存内容与实物不符，已被自动丢弃。")
        print("  请把上面的「缓存被拒」原文一起反馈。")
    else:
        print("  两条路径都失败 → 连接层就有问题，不是 CAPS 突发。")
        print("  按顺序查：供电（ESP32 电源灯是否常亮）→ Windows 配对是否还有效 → 端口号是否变了。")
    if full_ok and not used_cache and cached_ok:
        print("  注：第二次握手没能用上缓存，说明缓存没写成功，检查 windows/chassis_caps.json 权限。")
    return 0 if (full_ok or cached_ok) else 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (EOFError, KeyboardInterrupt):
        raise SystemExit(130)
