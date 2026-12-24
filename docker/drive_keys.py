"""Run build/wbmpc in a pseudo-terminal and press the keys of the readme video: drive_keys.py <log> <pose csv> <vx> <s>."""
import os
import pathlib
import pty
import select
import signal
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent


def main():
    log, pose, vx, secs = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
    keys = [(2.0, b"1"), (7.0, b"4")]
    keys += [(8.0 + 0.15 * i, b"w") for i in range(round(vx * 10))]
    keys += [(8.0 + secs, b" ")]
    recorder = subprocess.Popen([str(ROOT / "docker/bench/build/record_pose"), str(9 + secs), pose])
    master, slave = pty.openpty()
    with open(log, "wb") as out:
        ctl = subprocess.Popen([str(ROOT / "build/wbmpc")], cwd=ROOT / "build", stdin=slave, stdout=slave,
                               stderr=slave)
        os.close(slave)
        start = time.monotonic()
        while time.monotonic() - start < 25 + secs:
            while keys and time.monotonic() - start >= keys[0][0]:
                os.write(master, keys.pop(0)[1])
            if select.select([master], [], [], 0.01)[0]:
                try:
                    out.write(os.read(master, 65536))
                except OSError:
                    break
            elif ctl.poll() is not None:
                break
        if ctl.poll() is None:
            ctl.send_signal(signal.SIGTERM)
        ctl.wait(10)
    recorder.wait(10)


if __name__ == "__main__":
    main()
