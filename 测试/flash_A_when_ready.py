import subprocess, sys, time
from serial.tools import list_ports

CLI = r"D:\ESP32S3--Arduino\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
FQBN = ("esp32:esp32:esp32s3:FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,"
        "PSRAM=disabled,CDCOnBoot=cdc,USBMode=hwcdc,FlashMode=dio,"
        "CPUFreq=240,UploadSpeed=115200")
BUILD = r"C:\Users\wzj\AppData\Local\Temp\build_A"
PORT = "COM22"
limit = float(sys.argv[1]) if len(sys.argv) > 1 else 900.0

t0 = time.time()
attempt = 0
while time.time() - t0 < limit:
    ports = [p.device for p in list_ports.comports()]
    if PORT in ports:
        attempt += 1
        print(time.strftime("[%H:%M:%S] ", time.localtime()) +
              "attempt %d: %s present, uploading" % (attempt, PORT), flush=True)
        time.sleep(0.4)
        r = subprocess.run([CLI, "upload", "--fqbn", FQBN, "--port", PORT,
                            "--input-dir", BUILD],
                           capture_output=True, text=True, encoding="utf-8", errors="replace")
        tail = "\n".join((r.stdout or "").strip().splitlines()[-4:])
        print(tail, flush=True)
        if r.returncode == 0 and "Hash of data verified" in (r.stdout or ""):
            print("[flash_A] SUCCESS", flush=True)
            sys.exit(0)
        print("[flash_A] failed rc=%d, waiting for port again" % r.returncode, flush=True)
        while PORT in [p.device for p in list_ports.comports()] and time.time() - t0 < limit:
            time.sleep(1.0)
    time.sleep(0.5)
print("[flash_A] timeout", flush=True)