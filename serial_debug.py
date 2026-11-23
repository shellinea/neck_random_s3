#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
脖子舵机驱动板 可视化串口调试工具
================================
功能：
  1. 实时彩色显示串口日志（自动高亮关键状态）
  2. 支持从终端发送调试指令参与排查
  3. 自动枚举可用串口，默认连接 COM8

用法：
  python serial_debug.py            # 默认 COM8, 115200
  python serial_debug.py COM8       # 指定串口
  python serial_debug.py COM8 115200 # 指定串口和波特率

交互指令（运行中直接键入回车发送）：
  1~8   : 触发对应标定动作（override 自动模式）
  s/m/f : 慢/中/快速度
  q/w/e : 短/中/长停留时间
  r     : 复位板子（拉 DTR/RTS 触发 EN）
  h     : 显示帮助
  Ctrl+C: 退出
"""

import sys
import time
import threading

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("[错误] 缺少 pyserial，请先安装：python -m pip install pyserial")
    sys.exit(1)


# ---------- 颜色 ----------
C_RESET = "\033[0m"
C_BOLD = "\033[1m"
C_DIM = "\033[2m"
COLORS = {
    "red": "\033[31m", "green": "\033[32m", "yellow": "\033[33m",
    "blue": "\033[34m", "magenta": "\033[35m", "cyan": "\033[36m",
    "white": "\033[37m",
}


def colorize(line: str) -> str:
    """根据日志内容高亮关键信息。"""
    l = line.rstrip("\r\n")
    # 关键状态高亮
    if "STANDBY" in l:
        return f"{COLORS['cyan']}{l}{C_RESET}"
    if "hold3s accepted" in l or "starting PWM" in l:
        return f"{C_BOLD}{COLORS['green']}{l}{C_RESET}"
    if "RUNNING" in l or "servo power ON" in l:
        return f"{C_BOLD}{COLORS['green']}{l}{C_RESET}"
    if "pulse_us" in l:
        # 重点：duty_read 决定 PWM 是否真正输出
        if "duty_read=0" in l:
            return f"{C_BOLD}{COLORS['red']}{l}{C_RESET}"
        return f"{COLORS['magenta']}{l}{C_RESET}"
    if "AUTO READY" in l or "AUTO action" in l:
        return f"{COLORS['blue']}{l}{C_RESET}"
    if "MANUAL" in l:
        return f"{COLORS['yellow']}{l}{C_RESET}"
    if "action=" in l and ("complete" in l or "replaced" in l):
        return f"{C_DIM}{l}{C_RESET}"
    if "shutdown" in l or "hold5s" in l or "armed" in l:
        return f"{COLORS['yellow']}{l}{C_RESET}"
    if "ESP-ROM" in l or "boot" in l or "reset_reason" in l:
        return f"{C_DIM}{l}{C_RESET}"
    return l


def list_ports():
    ports = list(serial.tools.list_ports.comports())
    print(f"{C_BOLD}可用串口：{C_RESET}")
    for p in ports:
        print(f"  {p.device}  -  {p.description}")
    return ports


def read_serial_loop(ser: serial.Serial, stop_event: threading.Event):
    """后台线程：持续读串口并彩色打印。"""
    while not stop_event.is_set():
        try:
            line = ser.readline()
        except serial.SerialException:
            break
        if line:
            text = line.decode("utf-8", errors="replace").rstrip("\r\n")
            ts = time.strftime("%H:%M:%S")
            print(f"{C_DIM}[{ts}]{C_RESET} {colorize(text)}", flush=True)


def send_instruction(ser: serial.Serial, cmd: str):
    """向板子发送单字节/字符串指令。"""
    if cmd in ("1", "2", "3", "4", "5", "6", "7", "8"):
        ser.write(cmd.encode())
        print(f"{COLORS['yellow']}>>> 已发送动作指令: {cmd}{C_RESET}", flush=True)
    elif cmd in ("s", "m", "f", "q", "w", "e"):
        ser.write(cmd.encode())
        print(f"{COLORS['yellow']}>>> 已发送设置指令: {cmd}{C_RESET}", flush=True)
    else:
        print(f"{COLORS['red']}[未知指令] {cmd}{C_RESET}", flush=True)


def show_help():
    print(f"""
{C_BOLD}===== 交互指令说明 ====={C_RESET}
  1~8    触发标定动作（1左看 2右看 3抬头 4左上 5右上 6低头 7左下 8右下）
  s/m/f  速度档位：慢 / 中 / 快
  q/w/e  停留时长：短(200ms) / 中(650ms) / 长(850ms)
  r      复位板子（拉 DTR/RTS 触发 EN 复位）
  h      显示本帮助
  Ctrl+C 退出程序
""")


def main():
    # 参数解析
    port = sys.argv[1] if len(sys.argv) > 1 else "COM8"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

    print(f"{C_BOLD}脖子舵机调试终端{C_RESET}")
    list_ports()

    # 打开串口（不自动触发复位）
    try:
        ser = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.2,
        )
        # 打开后关闭 DTR/RTS，避免触发 ESP32 自动复位
        ser.dtr = False
        ser.rts = False
    except serial.SerialException as e:
        print(f"{COLORS['red']}[错误] 无法打开 {port}: {e}{C_RESET}")
        print("提示：请确认串口号是否正确（用 --list 参数可列出所有串口）")
        sys.exit(1)

    print(f"{C_BOLD}{COLORS['green']}已连接 {port} @ {baud} 波特率{C_RESET}")
    print(f"{C_DIM}正在监听日志... 键入指令后按回车发送。按 h 查看帮助，Ctrl+C 退出。{C_RESET}")
    print("-" * 60, flush=True)

    stop_event = threading.Event()
    reader = threading.Thread(target=read_serial_loop, args=(ser, stop_event), daemon=True)
    reader.start()

    try:
        while True:
            cmd = input().strip().lower()
            if cmd in ("h", "help", "?"):
                show_help()
            elif cmd in ("r", "reset"):
                print(f"{COLORS['yellow']}>>> 复位板子...{C_RESET}", flush=True)
                ser.dtr = True
                ser.rts = True
                time.sleep(0.1)
                ser.dtr = False
                ser.rts = False
            elif cmd in ("q", "quit", "exit"):
                # q 是板子的停留指令，用 quit/exit 退出
                pass
            elif cmd:
                send_instruction(ser, cmd)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        stop_event.set()
        reader.join(timeout=1)
        ser.close()
        print(f"\n{C_DIM}已退出，串口已关闭。{C_RESET}")


if __name__ == "__main__":
    main()
