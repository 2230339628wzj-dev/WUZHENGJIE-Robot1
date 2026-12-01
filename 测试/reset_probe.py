import serial, sys, time
from serial.tools import list_ports

port = sys.argv[1] if len(sys.argv) > 1 else "COM22"
hold = float(sys.argv[2]) if len(sys.argv) > 2 else 12.0

def log(m):
    print(time.strftime("[%H:%M:%S] ", time.localtime()) + m, flush=True)

def present():
    return port in [p.device for p in list_ports.comports()]

def try_open():
    if not present():
        return None
    try:
        s = serial.Serial()
        s.port = port; s.baudrate = 115200; s.timeout = 0.2
        s.dtr = False; s.rts = False
        s.open()
        return s
    except Exception as e:
        log("open fail: %s" % e)
        return None

s = try_open()
if s is None:
    log("port absent at start; will keep trying")
else:
    log("open ok, pulsing RTS")
    try:
        s.setRTS(True); time.sleep(0.15); s.setRTS(False)
    except Exception as e:
        log("pulse fail: %s" % e)
    try:
        s.close()
    except Exception:
        pass

t0 = time.time()
s = None
while time.time() - t0 < hold:
    if s is None:
        s = try_open()
        if s is None:
            time.sleep(0.3)
            continue
        log("opened")
    try:
        d = s.read(4096)
    except Exception as e:
        log("read error: %s" % e)
        try: s.close()
        except Exception: pass
        s = None
        continue
    if d:
        sys.stdout.write(d.decode("utf-8", "replace"))
        sys.stdout.flush()
if s is not None:
    try: s.close()
    except Exception: pass
log("done, present=%s" % present())