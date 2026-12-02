#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
selftest.py - 上位机解析逻辑的软件自测（不需要开发板）

只喂给 TelemetryState 一些手工构造的、可复现的文本行，验证：
  ENV / ERR / ACK / TIME / BOOT 解析、最新有效样本、接收时间、
  历史最多 180 条、7 秒过期、错误时保留旧值、校时状态机。

【重要】这是纯软件模拟，不是实板数据，不能作为验收证据。
运行： py host/selftest.py
"""
import datetime as dt
import importlib.util
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("gateway", os.path.join(HERE, "server.py"))
gw = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gw)

passed = 0
failed = 0


def check(name, cond, detail=""):
    global passed, failed
    if cond:
        passed += 1
        print(f"  [OK]   {name} {detail}")
    else:
        failed += 1
        print(f"  [FAIL] {name} {detail}")


def main():
    now = dt.datetime.now()
    s = gw.TelemetryState("COM_TEST")

    print("1) BOOT / ACK / TIME 文本消息解析")
    s.handle_line("BOOT,OK\n", now)
    s.handle_line("ACK,1\n", now)
    s.handle_line("ACK,2\n", now)
    s.handle_line("TIME,OK\n", now)
    s.handle_line("TIME,INVALID\n", now)
    check("ACK 计数", s.ack["count"] == 2, f"count={s.ack['count']}")
    check("TIME,OK 与 TIME,INVALID 分开计数",
          s.counts["time_ok"] == 1 and s.counts["time_invalid"] == 1,
          f"ok={s.counts['time_ok']} invalid={s.counts['time_invalid']}")

    print("2) 200 条有效 ENV，历史上限 180，最新样本 = 最后一条")
    for i in range(200):
        s.handle_line(f"ENV,{i},{20 + i % 10}.0,{50 + i % 10}.0,OK\n", now)
    check("历史条数", len(s.history) == gw.HISTORY_LIMIT,
          f"len={len(s.history)} limit={gw.HISTORY_LIMIT}")
    check("最新样本序号", s.latest["seq"] == 199, f"seq={s.latest['seq']}")
    check("传感器状态正常", s.sensor_status["state"] == "ok",
          s.sensor_status["state"])

    print("3) ERR 只改状态，保留上次有效读数与接收时间")
    old_latest = dict(s.latest)
    s.handle_line("ERR,DHT11,3\n", now)
    check("读数未变", s.latest == old_latest, "latest 保持")
    check("状态标错", s.sensor_status["state"] == "error" and
          s.sensor_status["code"] == 3, s.sensor_status["message"])

    print("4) 7 秒过期判定（用旧时间戳，不改动系统时钟）")
    old = now - dt.timedelta(seconds=10)
    s2 = gw.TelemetryState("COM_TEST")
    s2.handle_line("ENV,7,21.0,55.0,OK\n", old)
    snap_old = s2.snapshot()
    check("超过 7 秒标记 stale", snap_old["stale"] is True,
          f"age={snap_old['age_seconds']}s")
    s2.handle_line("ENV,8,21.0,55.0,OK\n", now)
    snap_new = s2.snapshot()
    check("新样本恢复 fresh", snap_new["stale"] is False,
          f"age={snap_new['age_seconds']}s")

    print("5) 校时状态：只有 TIME,OK 才算成功")
    s3 = gw.TelemetryState("COM_TEST")
    s3.sync["status"] = "running"
    s3.handle_line("ACK,9\n", now)          # ACK 不应改变校时状态
    check("ACK 不等于校时成功", s3.sync["status"] == "running",
          s3.sync["status"])
    s3.handle_line("TIME,OK\n", now)
    check("TIME,OK 置为 success", s3.sync["status"] == "success",
          s3.sync["message"])
    s4 = gw.TelemetryState("COM_TEST")
    s4.sync["status"] = "running"
    s4.handle_line("TIME,INVALID\n", now)
    check("TIME,INVALID 不置 success", s4.sync["status"] == "running",
          s4.sync["status"])

    print("6) 断开状态与快照字段")
    s.connected = False
    snap = s.snapshot()
    check("connected=False 如实反映", snap["connected"] is False)
    check("快照含必要字段",
          all(k in snap for k in ("latest", "stale", "sensor_status",
                                  "history", "ack", "sync", "counts")))

    print()
    print(f"结果：{passed} 项通过，{failed} 项失败。")
    print("提醒：以上为软件模拟，不是实板数据，不能替代 T1—T10 硬件验收。")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
