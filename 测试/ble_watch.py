import time, sys
import serial
from serial.tools import list_ports

EXCLUDE = {"COM15"}          # F407 调试口，别抢
BAUD = 115200

def find_b():
    for p in list_ports.comports():
        if p.device in EXCLUDE:
            continue
        desc = (p.description or "").lower()
        hwid = (p.hwid or "").upper()
        if "303A" in hwid or "serial device" in desc or "串行设备" in desc:
            return p.device
    return None

def log(msg):
    print(time.strftime("[%H:%M:%S] ", time.localtime()) + msg, flush=True)

seen = None
while True:
    port = find_b()
    if port is None:
        seen = None
        time.sleep(1.0)
        continue
    if port != seen:
        log("OPEN " + port)
        seen = port
    try:
        # 先建对象、拉低 DTR/RTS 再 open，避免开串口时的电平跳变把 ESP32-S3 复位。
        s = serial.Serial()
        s.port = port
        s.baudrate = BAUD
        s.timeout = 0.2
        s.dtr = False
        s.rts = False
        s.open()
    except Exception as e:
        log("open fail: %s" % e)
        time.sleep(1.0)
        continue
    try:
        while True:
            data = s.read(4096)
            if data:
                sys.stdout.write(time.strftime("[%H:%M:%S] ", time.localtime()))
                sys.stdout.write(data.decode("utf-8", "replace"))
                sys.stdout.flush()
    except Exception as e:
        log("read error: %s" % e)
    finally:
        try:
            s.close()
        except Exception:
            pass
        seen = None
    time.sleep(0.5)