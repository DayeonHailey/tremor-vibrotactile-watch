"""Write the cube application over SWD (J-Link): python upload.py firmware.bin  (called by `pio run -t upload`)

1. connects as a plain Cortex-M4, so the J-Link software never offers to mass-erase, and checks chip and SoftDevice
2. writes and verifies only the application, 0x26000–0x6D000. MBR + SoftDevice (below) and the calibration file
   system (0x6D000) stay. This cube has no bootloader.
"""
import os
import re
import subprocess
import sys
import tempfile

APP, APP_END = 0x26000, 0x6D000
PART = 0x8000
JLINK = os.path.expanduser("~/.platformio/packages/tool-jlink/JLink.exe")


def run(device, commands):
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "s.jlink")
        with open(p, "w") as f:
            f.write("\n".join(["exec DisableAutoUpdateFW", "ExitOnError 1", "connect", *commands, "q"]) + "\n")
        r = subprocess.run([JLINK, "-NoGui", "1", "-device", device, "-if", "SWD", "-speed", "1000",
                            "-CommanderScript", p], capture_output=True, text=True, errors="replace",
                           stdin=subprocess.DEVNULL, timeout=90)
    return r.returncode, r.stdout


def word(out, addr):
    m = re.search(rf"^{addr:08X} = ([0-9A-F]{{8}})", out, re.M)
    return int(m[1], 16) if m else None


def main():
    fw = os.path.abspath(sys.argv[1])
    size = os.path.getsize(fw)
    if not 1024 < size <= APP_END - APP:
        sys.exit(f"bad firmware size {size}")
    _, out = run("CORTEX-M4", ["mem32 0x10000100 1", "mem32 0x3008 1"])
    part, app = word(out, 0x10000100), word(out, 0x3008)
    if part is None:
        sys.exit("cube not reachable over SWD: check the cable and that the cube is on\n" + out[-600:])
    if part != 0x52832 or app != APP:
        sys.exit(f"unexpected chip or SoftDevice: PART {part:#x}, application start {app:#x}; nothing written")
    # The running firmware's watchdog (8 s) goes on through J-Link's soft reset: write in parts and feed it in between
    data = open(fw, "rb").read()
    with tempfile.TemporaryDirectory() as d:
        cmds = []
        for off in range(0, size, PART):
            p = os.path.join(d, f"{off:x}.bin")
            with open(p, "wb") as f:
                f.write(data[off:off + PART])
            cmds += ["w4 0x40010600 0x6E524635", f'loadbin "{p}" {APP + off:#x}']
        code, out = run("nRF52832_xxAA", [*cmds, "w4 0x40010600 0x6E524635", f'verifybin "{fw}" {APP:#x}', "r", "g"])
    if code or "Verify successful" not in out:
        sys.exit("WRITE OR VERIFY FAILED\n" + out[-1500:])
    print(f"written and verified: {size} bytes at {APP:#x}")


main()
