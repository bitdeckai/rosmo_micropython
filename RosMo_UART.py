"""Thonny: upload uart2_protocol.py, then run this file with F5. Ctrl+C stops."""

import time
from machine import UART
from uart2_protocol import Decoder, GOTO, TELEMETRY


def monitor():
    uart = UART(1, baudrate=115200, rx=18, tx=17, rxbuf=4096, timeout=0)
    decoder = Decoder()
    state = None
    target = None
    previous = None
    received = frames = gaps = 0
    start = time.ticks_ms()
    print("RosMo UART2 v2 | RX GPIO18 | 115200 8N1 | Ctrl+C 退出")
    try:
        while True:
            chunk = uart.read(256)
            if chunk:
                received += len(chunk)
                for kind, msg in decoder.feed(chunk):
                    seq = msg["sequence"]
                    if previous is not None and seq != (previous + 1) % 65536:
                        gaps += 1
                    previous = seq
                    if kind == TELEMETRY:
                        state = msg
                        frames += 1
                    elif kind == GOTO:
                        target = msg
                        print("收到 GOTO #%d  %s XYZ(m)=(%.3f, %.3f, %.3f)  yaw=%.3f rad  %.2f s" %
                              (msg["command_id"], "相对" if msg["relative"] else "绝对",
                               msg["x_m"], msg["y_m"], msg["z_m"], msg["yaw_rad"], msg["duration_s"]))
            else:
                time.sleep_ms(2)

            now = time.ticks_ms()
            elapsed = time.ticks_diff(now, start)
            if elapsed < 1000:
                continue
            print("\nRX %d B | 遥测 %.1f Hz | 累计坏帧 %d | 序号不连续 %d 次" %
                  (received, frames * 1000 / elapsed, decoder.errors, gaps))
            if not received:
                print("无串口数据：检查飞控供电、TX2 → GPIO18、共地。")
            elif not frames:
                print("有字节但无有效遥测：检查 v2 固件、115200 波特率及接线。")
            else:
                print("帧 #%d  飞控时间 %d ms  电池 %.3f V  %d%%" %
                      (state["sequence"], state["time_ms"], state["vbat_V"], state["battery_pct"]))
                print("位置(m)    X %.3f  Y %.3f  Z %.3f" %
                      (state["x_m"], state["y_m"], state["z_m"]))
                print("姿态(度)   横滚 %.2f  俯仰 %.2f  偏航 %.2f" %
                      (state["roll_deg"], state["pitch_deg"], state["yaw_deg"]))
                print("速度(m/s)  X %.3f  Y %.3f  Z %.3f" %
                      (state["vx_mps"], state["vy_mps"], state["vz_mps"]))
                print("无线 RSSI:", state["rssi_raw"] if state["radio_active"] else "无近期收包",
                      " 飞行状态码:", state["supervisor"])
            if target:
                print("最近 GOTO #%d  XYZ(m)=(%.3f, %.3f, %.3f)" %
                      (target["command_id"], target["x_m"], target["y_m"], target["z_m"]))
            received = frames = 0
            start = now
    finally:
        uart.deinit()


if __name__ == "__main__":
    monitor()
