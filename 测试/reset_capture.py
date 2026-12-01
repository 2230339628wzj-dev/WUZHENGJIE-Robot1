import sys, time
import serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM21"
hold = float(sys.argv[2]) if len(sys.argv) > 2 else 15.0


def open_port():
    try:
        s = serial.Serial()
        s.port = port
        s.baudrate = 115200
        s.timeout = 0.2
        s.dtr = False
        s.rts = False
        s.open()
        return s
    except Exception as e:
        return None


s = open_port()
if s is None:
    print("[reset] open fail")
    sys.exit(1)

# RTS 脉冲 = EN 复位（DTR 保持 False，从 flash 启动）
s.setRTS(True)
time.sleep(0.15)
s.setRTS(False)
print("[reset] pulse sent")

t0 = time.time()
while time.time() - t0 < hold:
    if s is None:
        time.sleep(0.1)
        s = open_port()
        continue
    try:
        d = s.read(4096)
        if d:
            sys.stdout.write(d.decode("utf-8", "replace"))
            sys.stdout.flush()
    except Exception as e:
        print("\n[reset] lost port: %s" % e)
        try:
            s.close()
        except Exception:
            pass
        s = None
if s is not None:
    s.close()
print("\n[reset] done")