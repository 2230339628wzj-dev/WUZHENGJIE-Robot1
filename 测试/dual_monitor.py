import serial, sys, time, threading

ports = sys.argv[1:] or ["COM22", "COM15"]
secs = 120.0
lock = threading.Lock()

def worker(port):
    while True:
        try:
            s = serial.Serial()
            s.port = port; s.baudrate = 115200; s.timeout = 0.2
            s.dtr = False; s.rts = False
            s.open()
            break
        except Exception as e:
            with lock:
                print(time.strftime("[%H:%M:%S] ", time.localtime()) + "%s open retry: %s" % (port, e), flush=True)
            time.sleep(0.5)
    t0 = time.time()
    while time.time() - t0 < secs:
        try:
            d = s.read(4096)
        except Exception as e:
            with lock:
                print(time.strftime("[%H:%M:%S] ", time.localtime()) + "%s lost: %s" % (port, e), flush=True)
            try: s.close()
            except Exception: pass
            time.sleep(0.5)
            try:
                s = serial.Serial()
                s.port = port; s.baudrate = 115200; s.timeout = 0.2
                s.dtr = False; s.rts = False
                s.open()
            except Exception:
                time.sleep(0.5)
                continue
            continue
        if d:
            text = d.decode("utf-8", "replace")
            with lock:
                for line in text.splitlines():
                    print("%s %s" % (port, line), flush=True)
    try: s.close()
    except Exception: pass

for p in ports:
    threading.Thread(target=worker, args=(p,), daemon=True).start()
time.sleep(secs)
print("[dual] done", flush=True)