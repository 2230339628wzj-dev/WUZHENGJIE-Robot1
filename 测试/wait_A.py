import time, sys
from serial.tools import list_ports

limit = float(sys.argv[1]) if len(sys.argv) > 1 else 600.0
t0 = time.time()
prev = None
while time.time() - t0 < limit:
    ports = [p.device for p in list_ports.comports()]
    key = ",".join(sorted(ports))
    if key != prev:
        prev = key
        print(time.strftime("[%H:%M:%S] ", time.localtime()) + key, flush=True)
    if any(p != "COM21" and p != "COM15" for p in ports):
        print("[wait_A] A port present", flush=True)
        break
    time.sleep(1.0)
else:
    print("[wait_A] timeout", flush=True)