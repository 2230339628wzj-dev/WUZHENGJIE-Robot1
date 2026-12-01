import time, sys, json
from serial.tools import list_ports

EXCLUDE = {"COM15"}
limit = float(sys.argv[1]) if len(sys.argv) > 1 else 600.0
t0 = time.time()
prev = None
while time.time() - t0 < limit:
    ports = []
    for p in list_ports.comports():
        if p.device in EXCLUDE:
            continue
        ports.append({"port": p.device, "desc": p.description or "", "hwid": p.hwid or ""})
    ports.sort(key=lambda x: x["port"])
    key = json.dumps(ports, sort_keys=True)
    if key != prev:
        prev = key
        print(time.strftime("[%H:%M:%S] ", time.localtime()) + json.dumps(ports, ensure_ascii=False), flush=True)
    if len(ports) >= 2:
        print("[wait_ports] both present", flush=True)
        break
    time.sleep(2.0)
else:
    print("[wait_ports] timeout", flush=True)