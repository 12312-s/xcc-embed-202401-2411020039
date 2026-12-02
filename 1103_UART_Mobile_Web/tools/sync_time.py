#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
sync_time.py - 七字节串口校时工具（工程 1103_UART_Mobile_Web）

协议（无帧头、无长度、无序号、无校验、不附加 CR/LF）：
  字节下标  0        1     2     3        4     5     6
  含义      年        月    日    星期     时    分    秒
  取值      0..99    1..12 1..31 1..7     0..23 0..59 0..59
             ->2000..2099          Mon..Sun

  * 年份只发后两位；星期是独立的输入字段，设备不校验它与日期是否相符。
  * 所有字段都是「数值的十六进制」，不是 BCD。例如 41 分 = 0x29，33 秒 = 0x21。
  * 设备每处理 1 个字节，返回 1 个「累计计数」应答（不是原样回显），
    uint8 自然回绕 255 -> 0。非法包也有 7 个 ACK，ACK 不代表校时成功。

本工程有两个固件构建，累计计数的「线上格式」不同：
  1103_UART_Mobile_Web.hex          文本: ACK,<n>\\n / TIME,OK / ENV / ERR / BOOT
  1103_UART_Mobile_Web_BinaryACK.hex 旧版: 1 个裸计数字节（T8 恰好 280 字节）
请按所下载的固件选择：
  文本构建 -> --ack-mode text
  旧版构建 -> --ack-mode binary（默认）
两种模式的计数连续性与 255 -> 0 回绕检查完全相同。

用法示例：
  py sync_time.py --list
  py sync_time.py --port COM3 --now
  py sync_time.py --port COM3 --case T2 --ack-mode text
  py sync_time.py --port COM3 --case T2 --ack-mode binary
  py sync_time.py --port COM3 --hex "1A 0B 1C 06 09 29 21"
  py sync_time.py --port COM3 --case T8 --repeat 40 --interval 0.2 --ack-mode binary
  py sync_time.py --port COM3 --case T6 --week 3
  py sync_time.py --dry-run --case T2          # 不开串口，只演示字节换算

依赖：py -m pip install pyserial
注意：运行本工具时请关闭串口助手和 host/server.py，否则 COM 口被占用。
"""
import argparse
import datetime as dt
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

WEEK_NAMES = ["Monday", "Tuesday", "Wednesday", "Thursday",
              "Friday", "Saturday", "Sunday"]

# 验收用例（题目第六节），HEX 均为手工可复现的固定数据，不含随机数
CASES = {
    "T2": ("1A 0B 1C 06 09 29 21", "2026-11-28 Saturday 09:41:33，合法包"),
    "T3": ("1A 0D 1C 06 09 29 21", "月=13 非法，整组拒绝，原时钟继续走"),
    "T4": ("1A 02 1E 01 09 29 21", "2026-02-30 非法，整组拒绝"),
    "T5": ("1A 0B 1C 00 09 29 21", "星期=0 非法，整组拒绝且不越界"),
    "T6": ("1A 0B 1C 03 09 29 21", "星期=3 Wednesday（再用 --week 1 改 Monday）"),
    "T7": ("1A 0B 1C 06 09 29 21", "合法校时后停止发送，观察 10 秒"),
    "T8": ("1A 0B 1C 06 09 29 21", "连续 40 组，间隔 0.2 秒，共 280 个 ACK"),
}


def parse_hex(text):
    """'1A 0B 1C ...' -> bytes。只接受恰好 7 个字节。"""
    cleaned = text.replace(",", " ").replace("-", " ").split()
    try:
        data = bytes(int(x, 16) for x in cleaned)
    except ValueError:
        raise SystemExit("HEX 解析失败：请写成 '1A 0B 1C 06 09 29 21' 这样的形式")
    if len(data) != 7:
        raise SystemExit(f"必须是 7 个字节，当前 {len(data)} 个。错位请复位开发板后重试。")
    if any(b > 0xFF for b in data):
        raise SystemExit("字节超出 0..FF")
    return data


def describe(data):
    """把 7 字节翻译成人话，用于解释数据转换过程。"""
    y, m, d, w, h, mi, s = data
    week = WEEK_NAMES[w - 1] if 1 <= w <= 7 else f"非法({w})"
    return (f"年 0x{y:02X}={y} -> {2000 + y} | 月 0x{m:02X}={m} | "
            f"日 0x{d:02X}={d} | 星期 0x{w:02X}={w} -> {week} | "
            f"时 0x{h:02X}={h} | 分 0x{mi:02X}={mi} | 秒 0x{s:02X}={s}")


def make_now(week_override=None, offset_seconds=0):
    """用电脑本地日期时间生成 7 字节。星期默认按真实日历（Python weekday 0=Mon）。"""
    now = dt.datetime.now() + dt.timedelta(seconds=offset_seconds)
    year = now.year - 2000
    if not 0 <= year <= 99:
        raise SystemExit(f"年份 {now.year} 超出协议范围 2000..2099")
    week = week_override if week_override is not None else now.weekday() + 1
    data = bytes([year, now.month, now.day, week, now.hour, now.minute, now.second])
    return data, now


def expected_ack_check(received, label):
    """校验累计计数应答：第 1 个 ACK 作为基准，后续必须严格 +1（mod 256）。
    返回 (是否连续, 是否发生回绕, 丢失/多余字节数)。"""
    if not received:
        return False, False, 0
    base = received[0]
    expected = [((base + i) & 0xFF) for i in range(len(received))]
    bad = sum(1 for a, e in zip(received, expected) if a != e)
    wrapped = any(((base + i) & 0xFF) < ((base + i - 1) & 0xFF)
                  for i in range(1, len(received)))
    return bad == 0, wrapped, bad


def read_ack_group(ser, want, deadline, ack_mode, state):
    """读一组 ACK，返回计数值列表（0..255）。

    binary: 每个 ACK 就是 1 个裸字节。
    text  : 按行解析 "ACK,<n>"，忽略 ENV / ERR / TIME / BOOT 行；
            TIME 结果单独记录到 state['time'] 便于观察。
    """
    out = []
    if ack_mode == "binary":
        while len(out) < want and time.time() < deadline:
            chunk = ser.read(want - len(out))
            if chunk:
                out.extend(chunk)
            else:
                break
        return out

    while len(out) < want and time.time() < deadline:
        remaining = deadline - time.time()
        if remaining <= 0:
            break
        ser.timeout = min(0.2, max(0.02, remaining))
        chunk = ser.read(256)
        if not chunk:
            continue
        state["buf"] += chunk.decode("utf-8", errors="replace")
        while "\n" in state["buf"]:
            line, state["buf"] = state["buf"].split("\n", 1)
            line = line.strip()
            if line.startswith("ACK,"):
                try:
                    out.append(int(line.split(",")[1]) & 0xFF)
                except (ValueError, IndexError):
                    pass
            elif line.startswith("TIME,"):
                state["time"].append(line)
            # ENV / ERR / BOOT: 记录类型但不参与 ACK 计数
            elif line.startswith("ENV,"):
                state["counts"]["env"] += 1
            elif line.startswith("ERR,"):
                state["counts"]["err"] += 1
    return out


def send_packets(port, baud, data, repeat, interval, timeout, dry_run=False,
                 ack_mode="binary"):
    total_bytes = 7 * repeat
    print(f"[协议] HEX = {' '.join(f'{b:02X}' for b in data)}")
    print(f"[翻译] {describe(data)}")
    print(f"[模式] ACK 格式 = {ack_mode} "
          + ("(文本构建，按行解析 ACK,<n>)" if ack_mode == "text"
             else "(旧版构建，1 字节 1 个计数)"))
    print(f"[计划] {repeat} 组 x 7 字节 = {total_bytes} 字节，"
          f"间隔 {interval:.3f} 秒，期望 {total_bytes} 个累计计数 ACK")
    if dry_run:
        acks = [((1 + i) & 0xFF) for i in range(total_bytes)]
        ok, wrapped, bad = expected_ack_check(acks, "dry-run")
        print(f"[模拟] 不打开串口。假设 ACK 从 01 起："
              f"末尾 ACK=0x{acks[-1]:02X}，连续={ok}，发生回绕={wrapped}，错序={bad}")
        print("[模拟] 以上为软件模拟，不是实板结果，不能作为验收证据。")
        return 0

    if serial is None:
        raise SystemExit("缺少 pyserial，请先执行： py -m pip install pyserial")
    try:
        ser = serial.Serial(port, baud, timeout=timeout, write_timeout=1.0)
    except Exception as exc:
        raise SystemExit(f"打开 {port} 失败：{exc}\n"
                        "检查：串口助手/上位机是否已关闭、COM 号是否正确、数据线是否插好。")

    received = []
    state = {"buf": "", "time": [], "counts": {"env": 0, "err": 0}}
    with ser:
        ser.reset_input_buffer()
        for n in range(repeat):
            ser.write(data)                 # 恰好 7 字节，不含 CR/LF
            deadline = time.time() + timeout
            group = read_ack_group(ser, 7, deadline, ack_mode, state)
            received.extend(group)
            print(f"  第 {n + 1:2d} 组: 收到 {len(group)} 个 ACK -> "
                  f"{' '.join(f'{b:02X}' for b in group)}"
                  + ("  <-- 应答不足" if len(group) < 7 else ""))
            if interval > 0 and n + 1 < repeat:
                time.sleep(interval)

    print(f"[结果] 共收到 {len(received)} / {total_bytes} 个 ACK")
    if ack_mode == "text":
        print(f"[附带] 期间收到 ENV={state['counts']['env']} ERR={state['counts']['err']} "
              f"TIME={state['time'][-1] if state['time'] else '无'}")
    if received:
        ok, wrapped, bad = expected_ack_check(received, "serial")
        print(f"[结果] 首 ACK=0x{received[0]:02X}，末 ACK=0x{received[-1]:02X}，"
              f"计数连续={ok}，发生 255->0 回绕={wrapped}，错序字节={bad}")
        print("[说明] ACK 只证明「每字节都被处理」，不代表校时成功；"
              "请同时观察 LCD 是否更新为预期时间。")
        return 0 if (len(received) == total_bytes and ok) else 1
    print("[结果] 未收到任何应答。检查板子是否独立运行（已退出调试会话）、"
          "波特率是否 115200、HEX 发送是否关闭自动换行。")
    if ack_mode == "binary":
        print("[提示] 如果下载的是默认文本构建，请加 --ack-mode text；"
              "本模式只认裸计数字节。")
    else:
        print("[提示] 如果下载的是 BinaryACK 构建，请改用 --ack-mode binary。")
    return 1


def main():
    ap = argparse.ArgumentParser(description="七字节串口校时工具（1103_UART_Mobile_Web）")
    ap.add_argument("--port", help="串口号，例如 COM3")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--list", action="store_true", help="列出可用串口后退出")
    ap.add_argument("--hex", dest="hexstr", help="手工指定 7 字节 HEX")
    ap.add_argument("--now", action="store_true", help="用电脑本地日期时间生成 7 字节")
    ap.add_argument("--case", choices=sorted(CASES), help="使用内置验收用例")
    ap.add_argument("--week", type=int, choices=range(1, 8),
                    help="覆盖星期字段 1..7（T6 用 3 再 1）")
    ap.add_argument("--offset", type=int, default=0,
                    help="--now 的时间偏移秒数（便于与 LCD 对照）")
    ap.add_argument("--repeat", type=int, default=1, help="重复发送组数，T8 用 40")
    ap.add_argument("--interval", type=float, default=0.2, help="组间隔秒，T8 用 0.2")
    ap.add_argument("--timeout", type=float, default=1.0, help="等待单组 ACK 的秒数")
    ap.add_argument("--ack-mode", choices=("binary", "text"), default="binary",
                    help="binary=旧版裸计数字节(默认)；text=文本构建 ACK,<n> 行")
    ap.add_argument("--dry-run", action="store_true", help="不开串口，仅演示字节换算")
    args = ap.parse_args()

    if args.list:
        if serial is None:
            raise SystemExit("缺少 pyserial，请先执行： py -m pip install pyserial")
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            print("未发现串口设备")
        for p in ports:
            print(f"{p.device:10s}  {p.description}")
        return 0

    if args.case:
        hexstr, note = CASES[args.case]
        print(f"[用例 {args.case}] {note}")
    elif args.hexstr:
        hexstr = args.hexstr
    elif args.now:
        data, now = make_now(args.week, args.offset)
        hexstr = " ".join(f"{b:02X}" for b in data)
        print(f"[本地时间] {now.strftime('%Y-%m-%d %H:%M:%S')} "
              f"weekday={now.weekday() + 1}")
    else:
        ap.error("请指定 --hex / --now / --case 之一（或用 --list / --dry-run）")

    data = bytearray(parse_hex(hexstr))
    if args.week is not None:
        data[3] = args.week
        print(f"[覆盖] 星期字段改为 {args.week} -> {WEEK_NAMES[args.week - 1]}")
    if args.case == "T8" and args.repeat == 1:
        args.repeat = 40

    return send_packets(args.port, args.baud, bytes(data),
                        args.repeat, args.interval, args.timeout,
                        args.dry_run, args.ack_mode)


if __name__ == "__main__":
    sys.exit(main())
