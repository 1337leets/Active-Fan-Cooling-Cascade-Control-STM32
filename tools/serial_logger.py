#!/usr/bin/env python3
"""
serial_logger.py - writes the CSV log from the NUCLEO LPUART1 (ST-Link virtual COM) to a file
and, if asked, sends the commands of a scenario file at the right times.

Install:  pip install pyserial
Usage:
  python serial_logger.py --port COM5 --out log.csv
  python serial_logger.py --port COM5 --out step.csv --script scripts/step_test.txt
  (Linux/Mac: --port /dev/ttyACM0)

Scenario file: each line is "<seconds> <command>", for example
  0    M0
  0    H70
  900  F70
  1800 END      <- ends the log (heater off, fan at 100 %)

Commands can also be typed on the keyboard while logging (sent with Enter).
Ctrl+C turns the heater off (H0), sets the fan to 100 % (F100) and closes the file.
"""
import argparse
import sys
import threading
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial is missing:  pip install pyserial")


def send(ser, cmd):
    ser.write((cmd.strip() + "\n").encode())
    print(f">> {cmd.strip()}", flush=True)


def safe_stop(ser):
    try:
        send(ser, "H0")
        time.sleep(0.15)
        send(ser, "F100")
    except Exception:
        pass


def load_script(path):
    steps = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            t, cmd = line.split(None, 1)
            steps.append((float(t), cmd.strip()))
    return sorted(steps)


def keyboard(ser, stop):
    while not stop.is_set():
        try:
            line = input()
        except EOFError:
            return
        if line.strip():
            send(ser, line)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", required=True)
    ap.add_argument("--script")
    a = ap.parse_args()

    steps = load_script(a.script) if a.script else []
    ser = serial.Serial(a.port, a.baud, timeout=0.2)
    time.sleep(0.5)
    ser.reset_input_buffer()

    stop = threading.Event()
    threading.Thread(target=keyboard, args=(ser, stop), daemon=True).start()

    t0 = time.time()
    header_written = False
    buf = b""
    with open(a.out, "w", encoding="utf-8", newline="") as f:
        try:
            while True:
                now = time.time() - t0
                while steps and steps[0][0] <= now:
                    _, cmd = steps.pop(0)
                    if cmd.upper() == "END":
                        raise KeyboardInterrupt
                    send(ser, cmd)
                    f.write(f"# {now:.1f} cmd {cmd}\n")

                buf += ser.read(256)
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    line = raw.decode(errors="replace").strip()
                    if not line:
                        continue
                    if line.startswith("t,"):
                        if not header_written:
                            f.write("pc_t," + line + "\n")
                            header_written = True
                        continue
                    if line.startswith("#"):
                        print(line, flush=True)
                        f.write(line + "\n")
                        continue
                    if not header_written:   # if the board was already running, write the header ourselves
                        f.write("pc_t,t,mode,T_blk,T_amb,sp,heater,P,rpm,n_ref,fan_duty,fan_on,alarm\n")
                        header_written = True
                    f.write(f"{now:.2f},{line}\n")
                    f.flush()
                    cols = line.split(",")
                    if len(cols) >= 12:
                        print(f"{now:7.0f}s  mode={cols[1]}  T={cols[2]}  Ta={cols[3]}  sp={cols[4]}  "
                              f"H={cols[5]}%  rpm={cols[7]}  alarm={cols[11]}", flush=True)
        except KeyboardInterrupt:
            print("\nStopping: heater off, fan at 100 %.")
            safe_stop(ser)
        finally:
            stop.set()
            ser.close()


if __name__ == "__main__":
    main()
