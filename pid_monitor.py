#!/usr/bin/env python3
"""
PID 实时监控上位机 — 2026 电赛循迹小车
=========================================
通过 USART2 (115200-8N1) 接收 STM32 遥测帧，实时绘制速度/PWM/传感器曲线。

帧格式: $PID,lt,la,lp,rt,ra,rp,se\r\n

用法:
    python pid_monitor.py                     # 自动检测串口
    python pid_monitor.py COM3                # 指定串口
    python pid_monitor.py COM3 115200         # 指定串口和波特率
    python pid_monitor.py --list              # 列出可用串口

依赖: pip install pyserial matplotlib
"""

import sys
import time
import threading
import argparse
from collections import deque

import serial
import serial.tools.list_ports
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import matplotlib.animation as animation


# ============== 配置 ==============
BAUDRATE = 115200
MAX_POINTS = 500          # 显示最近 500 帧 (~25秒)
FRAME_START = b'$PID,'    # 帧头

# ============== 全局数据缓冲区 ==============
t_data   = deque(maxlen=MAX_POINTS)
lt_data  = deque(maxlen=MAX_POINTS)  # left target
la_data  = deque(maxlen=MAX_POINTS)  # left actual
lp_data  = deque(maxlen=MAX_POINTS)  # left pwm
rt_data  = deque(maxlen=MAX_POINTS)
ra_data  = deque(maxlen=MAX_POINTS)
rp_data  = deque(maxlen=MAX_POINTS)
se_data  = deque(maxlen=MAX_POINTS)  # sensor

data_lock = threading.Lock()
running = True

# ============== 串口读取线程 ==============
def serial_reader(port: str):
    global running

    try:
        ser = serial.Serial(port, BAUDRATE, timeout=0.5)
    except Exception as e:
        print(f"[ERROR] 无法打开串口 {port}: {e}")
        running = False
        return

    print(f"[OK] 已连接 {port} @ {BAUDRATE} bps, 等待数据...")

    buf = bytearray()
    frame_count = 0

    while running:
        try:
            data = ser.read(ser.in_waiting or 1)
        except Exception:
            break

        if not data:
            continue

        buf.extend(data)

        # 查找完整帧
        while True:
            start = buf.find(FRAME_START)
            if start == -1:
                # 保留最后几个字节（防止帧头跨包）
                keep = min(len(buf), len(FRAME_START))
                buf = buf[-keep:] if keep else buf
                break

            end = buf.find(b'\n', start)
            if end == -1:
                break

            frame = buf[start:end].decode('ascii', errors='ignore')
            buf = buf[end + 1:]

            # 解析: $PID,lt,la,lp,rt,ra,rp,se
            try:
                parts = frame.split(',')
                if len(parts) != 8:
                    continue

                lt = int(parts[1])
                la = int(parts[2])
                lp = int(parts[3])
                rt = int(parts[4])
                ra = int(parts[5])
                rp = int(parts[6])
                se = int(parts[7], 16)

                with data_lock:
                    t = time.time()
                    t_data.append(t)
                    lt_data.append(lt)
                    la_data.append(la)
                    lp_data.append(lp)
                    rt_data.append(rt)
                    ra_data.append(ra)
                    rp_data.append(rp)
                    se_data.append(se)

                frame_count += 1
                if frame_count % 20 == 0:
                    print(f"  已接收 {frame_count} 帧, "
                          f"左:目标={lt} 实际={la} PWM={lp} | "
                          f"右:目标={rt} 实际={ra} PWM={rp} | "
                          f"传感器=0x{se:02X}")

            except (ValueError, IndexError):
                continue

    ser.close()
    print("[INFO] 串口已关闭")


# ============== 绘图 ==============
def setup_plot():
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    fig.canvas.manager.set_window_title('PID Monitor - 2026 Car')

    # ---------- 面板1: 目标 vs 实际速度 ----------
    ax1.set_ylabel('Speed (RPM)')
    ax1.set_title('PID 实时监控 — 等待数据...', fontsize=11)
    ax1.grid(True, alpha=0.3)

    line_lt, = ax1.plot([], [], 'b-',  linewidth=1.0, label='Left Target')
    line_la, = ax1.plot([], [], 'b--', linewidth=2.0, label='Left Actual')
    line_rt, = ax1.plot([], [], 'r-',  linewidth=1.0, label='Right Target')
    line_ra, = ax1.plot([], [], 'r--', linewidth=2.0, label='Right Actual')
    ax1.legend(loc='upper right', fontsize=8, ncol=2)
    ax1.set_ylim(-15, 15)

    # ---------- 面板2: PWM 输出 ----------
    ax2.set_ylabel('PWM')
    ax2.grid(True, alpha=0.3)
    line_lp, = ax2.plot([], [], 'b-', linewidth=1.5, label='Left PWM')
    line_rp, = ax2.plot([], [], 'r-', linewidth=1.5, label='Right PWM')
    ax2.legend(loc='upper right', fontsize=8)
    ax2.set_ylim(-1000, 1000)
    ax2.axhline(y=0, color='gray', linewidth=0.5)

    # ---------- 面板3: 传感器状态 ----------
    ax3.set_xlabel('Time (s)')
    ax3.set_ylabel('Sensor')
    ax3.grid(True, alpha=0.3)
    line_se, = ax3.plot([], [], 'g-', linewidth=1.5, label='Sensor (bit0~6)')
    ax3.legend(loc='upper right', fontsize=8)
    ax3.set_ylim(-1, 8)
    ax3.set_yticks([0,1,2,3,4,5,6,7])
    ax3.set_yticklabels(['R3','R2','R1','M0','L1','L2','L3','ALL'])

    lines = (line_lt, line_la, line_rt, line_ra, line_lp, line_rp, line_se)
    axes = (ax1, ax2, ax3)

    return fig, axes, lines


def update_plot(_frame, lines, axes):
    with data_lock:
        if len(t_data) == 0:
            return lines

        t0 = t_data[0]
        tx = [t - t0 for t in t_data]

        lt = list(lt_data); la = list(la_data); lp = list(lp_data)
        rt = list(rt_data); ra = list(ra_data); rp = list(rp_data)
        se = list(se_data)

    line_lt, line_la, line_rt, line_ra, line_lp, line_rp, line_se = lines
    ax1, ax2, ax3 = axes

    line_lt.set_data(tx, lt)
    line_la.set_data(tx, la)
    line_rt.set_data(tx, rt)
    line_ra.set_data(tx, ra)
    line_lp.set_data(tx, lp)
    line_rp.set_data(tx, rp)

    # 传感器位置解码为 Y 坐标
    se_y = []
    for s in se:
        # 找到最高置位的 bit
        if s == 0:
            se_y.append(-1)
        else:
            for b in range(7):
                if s & (1 << b):
                    se_y.append(b)
                    break
    line_se.set_data(tx, se_y)

    # 动态调整 X 轴
    if tx:
        ax3.set_xlim(max(0, tx[-1] - 25), max(tx[-1] + 1, 26))

    # 动态调整 Y 轴
    if la:
        all_rpm = la + ra + lt + rt
        max_rpm = max(abs(v) for v in all_rpm) + 2
        ax1.set_ylim(-max_rpm, max_rpm)
    if lp:
        all_pwm = lp + rp
        max_pwm = max(abs(v) for v in all_pwm) + 50
        ax2.set_ylim(-max_pwm, max_pwm)

    # 更新标题显示最新值
    if lt:
        ax1.set_title(
            f'PID 实时监控 | '
            f'左:目标={lt[-1]:>4d} 实际={la[-1]:>4d} PWM={lp[-1]:>4d} | '
            f'右:目标={rt[-1]:>4d} 实际={ra[-1]:>4d} PWM={rp[-1]:>4d} | '
            f'传感器=0x{se[-1]:02X}',
            fontsize=11
        )

    return lines


# ============== 串口列表 ==============
def list_ports():
    ports = serial.tools.list_ports.comports()
    if not ports:
        print("未发现可用串口")
        return None
    print("可用串口:")
    for p in ports:
        print(f"  {p.device} — {p.description}")
    return ports


# ============== 主函数 ==============
def main():
    parser = argparse.ArgumentParser(description='PID 实时监控上位机')
    parser.add_argument('port', nargs='?', default=None, help='串口 (如 COM3)')
    parser.add_argument('baudrate', nargs='?', type=int, default=BAUDRATE,
                        help=f'波特率 (默认 {BAUDRATE})')
    parser.add_argument('--list', action='store_true', help='列出可用串口')
    args = parser.parse_args()

    if args.list:
        list_ports()
        return

    port = args.port
    if port is None:
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            print("[ERROR] 未发现可用串口，请手动指定: python pid_monitor.py COM3")
            return
        # 自动选第一个
        port = ports[0].device
        print(f"[AUTO] 自动选择串口: {port} ({ports[0].description})")
    else:
        print(f"[INFO] 使用串口: {port}")

    # 启动串口读取线程
    thread = threading.Thread(target=serial_reader, args=(port,), daemon=True)
    thread.start()

    # 等待第一帧数据
    time.sleep(1.5)
    if not running:
        print("[ERROR] 串口线程启动失败")
        return

    # 设置绘图
    fig, axes, lines = setup_plot()

    ani = animation.FuncAnimation(
        fig, update_plot,
        fargs=(lines, axes),
        interval=100,       # 100ms 刷新
        blit=False,
        cache_frame_data=False
    )

    plt.tight_layout()
    plt.show()

    global running
    running = False
    thread.join(timeout=2)
    print("[INFO] 监控结束")


if __name__ == '__main__':
    main()
