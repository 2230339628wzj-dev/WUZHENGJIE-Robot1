import subprocess, sys, time, serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM22"
hold = float(sys.argv[2]) if len(sys.argv) > 2 else 15.0
ESPTOOL = r"C:/Users/wzj/AppData/Local/Arduino15/packages/esp32/tools/esptool_py/5.2.0/esptool.exe"

r = subprocess.run([ESPTOOL, "--chip", "esp32s3", "--port", port, "--after", "hard_reset", "read_mac"],
                   capture_output=True, text=True)
print("[esptool]", r.returncode, (r.stdout or "").strip().splitlines()[-1] if r.stdout else "", flush=True)

t0 = time.time()
s = None
while time.time() - t0 < hold:
    if s is None:
        try:
            s = serial.Serial(); s.port = port; s.baudrate = 115200
            s.timeout = 0.1; s.dtr = False; s.rts = False; s.open()
            print("[open] %.2fs" % (time.time() - t0), flush=True)
        except Exception:
            time.sleep(0.05); continue
    d = s.read(4096)
    if d:
        sys.stdout.write(d.decode("utf-8", "replace")); sys.stdout.flush()
if s is not None:
    s.close()
print("\n[done]", flush=True)