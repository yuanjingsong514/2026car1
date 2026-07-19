#!/usr/bin/env python3
"""
Yaw 卡尔曼录波查看器
====================
实时接收 MCU 串口的 CSV 数据并画 4 条曲线, 对比原始 vs 卡尔曼平滑。

MCU 输出格式 (UART1 PB6=TX, 115200 8N1), 每 20ms 一帧:
    yaw_raw,yaw_kf,gz_raw,gz_kf\r\n
    yaw_*: centidegree (1°=100)
    gz_*:  LSB (约 131 = 1°/s)

用法:
    pip install pyserial matplotlib
    python yaw_plot.py --port COM7
    (COM 号换成你的, 设备管理器里查 USB 串口)

按键:
    Ctrl+C 退出 (会保存最近 N 帧到 yaw_log.csv)
"""

import serial
import argparse
import csv
import time
import sys
from collections import deque

try:
    import matplotlib.pyplot as plt
except ImportError:
    print("请先装 matplotlib: pip install matplotlib")
    sys.exit(1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="串口号, 如 COM7")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--window", type=float, default=10.0,
                    help="显示窗口秒数 (默认 10s)")
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=1)

    # 4 路数据缓冲 (滑动窗口)
    N = int(args.window / 0.02)  # 20ms 一帧
    t_buf  = deque(maxlen=N)
    yraw   = deque(maxlen=N)     # yaw_raw
    ykf    = deque(maxlen=N)     # yaw_kf
    gzraw  = deque(maxlen=N)     # gz_raw
    gzkf   = deque(maxlen=N)     # gz_kf

    # 全量日志 (退出时存盘)
    all_rows = []

    plt.ion()
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 7))
    fig.suptitle("Yaw Kalman Filter - raw vs kf  (PB6 TX 115200)")
    line_yraw, = ax1.plot([], [], label="yaw_raw", color="C0")
    line_ykf,  = ax1.plot([], [], label="yaw_kf",  color="C1")
    ax1.set_ylabel("yaw (centidegree)")
    ax1.legend(loc="upper left"); ax1.grid(True)

    line_gzraw, = ax2.plot([], [], label="gz_raw", color="C2")
    line_gzkf,  = ax2.plot([], [], label="gz_kf",  color="C3")
    ax2.set_ylabel("gyro_z (LSB)")
    ax2.set_xlabel("time (s)")
    ax2.legend(loc="upper left"); ax2.grid(True)

    t0 = time.time()
    print(f"正在 {args.port} @ {args.baud} 接收... Ctrl+C 退出")

    try:
        while True:
            line = ser.readline().decode("ascii", errors="ignore").strip()
            if not line:
                continue
            parts = line.split(",")
            if len(parts) != 4:
                continue
            try:
                a, b, c, d = int(parts[0]), int(parts[1]), int(parts[2]), int(parts[3])
            except ValueError:
                continue

            t = time.time() - t0
            t_buf.append(t); yraw.append(a); ykf.append(b)
            gzraw.append(c); gzkf.append(d)
            all_rows.append((t, a, b, c, d))

            # 刷新曲线
            line_yraw.set_data(t_buf, yraw); line_ykf.set_data(t_buf, ykf)
            line_gzraw.set_data(t_buf, gzraw); line_gzkf.set_data(t_buf, gzkf)

            for ax in (ax1, ax2):
                if t_buf:
                    ax.set_xlim(t_buf[0], max(t_buf[-1], t_buf[0] + 1))
                ax.relim(); ax.autoscale_view()

            fig.canvas.draw_idle()
            fig.canvas.flush_events()

    except KeyboardInterrupt:
        print("\n退出, 保存日志到 yaw_log.csv ...")
    finally:
        ser.close()
        with open("yaw_log.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "yaw_raw", "yaw_kf", "gz_raw", "gz_kf"])
            w.writerows(all_rows)
        print(f"已存 {len(all_rows)} 帧 -> yaw_log.csv")
        plt.ioff()
        plt.show()


if __name__ == "__main__":
    main()