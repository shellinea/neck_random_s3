#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""抓取串口日志并保存到文件（后台运行，持续记录）。"""
import sys
import time
import serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM10"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
out = sys.argv[3] if len(sys.argv) > 3 else "log_good_board.txt"
duration = int(sys.argv[4]) if len(sys.argv) > 4 else 40

ser = serial.Serial(port, baud, timeout=0.2)
ser.dtr = False
ser.rts = False

start = time.time()
with open(out, "w", encoding="utf-8") as f:
    while time.time() - start < duration:
        try:
            line = ser.readline()
        except serial.SerialException:
            break
        if line:
            text = line.decode("utf-8", errors="replace").rstrip("\r\n")
            ts = time.strftime("%H:%M:%S")
            f.write(f"[{ts}] {text}\n")
            f.flush()

ser.close()
print(f"日志已保存到 {out}，共抓取 {duration} 秒")
