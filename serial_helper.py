# -*- coding: utf-8 -*-
"""
简易串口助手 —— 用于测试蓝桥杯单片机串口收发
默认：COM4 (CH340), 9600, 8N1
用法：
  python serial_helper.py            # 用默认 COM4 9600
  python serial_helper.py COM4 9600  # 手动指定
功能：
  - 后台线程持续接收，单片机发什么立刻打印（同时显示文本和HEX）
  - 你在终端输入文字回车，就发给单片机
  - 输入 /hex 41 42 43  这种，按十六进制发送字节
  - 输入 /quit 退出
"""
import sys
import threading
import serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM4"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 9600

try:
    ser = serial.Serial(port, baud, timeout=0.1)
except Exception as e:
    print(f"[错误] 打不开 {port}: {e}")
    print("提示：检查单片机是否接在该口、波特率是否一致、是否被其他软件(STC-ISP/Keil)占用")
    sys.exit(1)

print(f"[已连接] {port} @ {baud} 8N1")
print("收到的数据会自动显示。输入文字回车=发送；/hex 41 42=发字节；/quit=退出")
print("-" * 50)

stop = False

def reader():
    """后台线程：持续读串口并打印"""
    while not stop:
        data = ser.read(256)
        if data:
            try:
                text = data.decode("gbk", errors="replace")
            except Exception:
                text = repr(data)
            hexstr = " ".join(f"{b:02X}" for b in data)
            print(f"\n[收到] 文本: {text!r}")
            print(f"       HEX : {hexstr}")
            print(">> ", end="", flush=True)

t = threading.Thread(target=reader, daemon=True)
t.start()

try:
    while True:
        line = input(">> ")
        if line.strip() == "/quit":
            break
        if line.startswith("/hex"):
            parts = line.split()[1:]
            try:
                payload = bytes(int(x, 16) for x in parts)
                ser.write(payload)
                print(f"[已发HEX] {' '.join(f'{b:02X}' for b in payload)}")
            except ValueError:
                print("[格式错] 例: /hex 41 42 43")
        else:
            ser.write(line.encode("gbk"))
            print(f"[已发文本] {line!r}")
except (KeyboardInterrupt, EOFError):
    pass
finally:
    stop = True
    ser.close()
    print("\n[已关闭]")
