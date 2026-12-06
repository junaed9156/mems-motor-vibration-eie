#!/usr/bin/env python3
"""Six-orientation static test recorder for the ESP32 + MPU-6050 node.

Two firmwares are supported:
  --mode old : the vehicle firmware ("Fault Detection/src/main.cpp", Adafruit library,
               115200 baud, protocol "S<ms>" -> CSV rows in m/s^2 and rad/s -> "END")
  --mode new : MPU_Static_Test/src/main.cpp (raw counts, 921600 baud, range selectable)

Examples (replace COM5 with the FT232RL port shown in VS Code / Device Manager):
  python tools/record_static.py --port COM5 --mode old
  python tools/record_static.py --port COM5 --mode new --range 2

The script names each orientation, waits until you press Enter, waits a few more
seconds so your hands are off the box, records 30 s and saves one CSV per recording:
  data_old_fw/posZ_r1.csv ...   or   data_new_2g/posZ_r1.csv ...
Install once:  pip install pyserial
"""
import argparse
import datetime as dt
import os
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial missing: run  pip install pyserial")

ORIENT = [
    ("posZ", "board face UP (box standing normally)"),
    ("negZ", "board face DOWN (box upside down)"),
    ("posX", "box tipped onto its RIGHT side"),
    ("negX", "box tipped onto its LEFT side"),
    ("posY", "box tipped FORWARD"),
    ("negY", "box tipped BACKWARD"),
]


def read_lines(ser, seconds, stop_on=None):
    end = time.time() + seconds
    buf = b""
    lines = []
    while time.time() < end:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf += chunk
            *done, buf = buf.split(b"\n")
            for l in done:
                s = l.decode("ascii", "replace").rstrip("\r")
                lines.append(s)
                if stop_on is not None and s.strip() == stop_on:
                    return lines
    return lines


def find_port(name):
    """'auto' -> the FT232RL (FTDI VID 0x0403) or, failing that, the only serial port."""
    if name.lower() != "auto":
        return name
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    ftdi = [p for p in ports if p.vid == 0x0403]
    if ftdi:
        return ftdi[0].device
    if len(ports) == 1:
        return ports[0].device
    sys.exit("Could not pick the port automatically. Ports: " + ", ".join(f"{p.device} ({p.description})" for p in ports)
             + "\nRun again with --port COMx")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="auto")
    ap.add_argument("--mode", choices=["old", "new"], required=True)
    ap.add_argument("--range", type=int, default=2, choices=[2, 4, 8, 16])
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--settle", type=float, default=3.0)
    a = ap.parse_args()

    baud = 115200 if a.mode == "old" else 921600
    out = "data_old_fw" if a.mode == "old" else f"data_new_{a.range}g"
    os.makedirs(out, exist_ok=True)
    port = find_port(a.port)
    print(f"Using port {port}")
    ser = serial.Serial(port, baud, timeout=0.05)
    time.sleep(2.0)
    boot = read_lines(ser, 0.5)
    ser.reset_input_buffer()

    header = [f"# recorded {dt.datetime.now().isoformat(timespec='seconds')} mode={a.mode} baud={baud}"]
    if a.mode == "new":
        ser.write(b"x"); time.sleep(0.2)
        ser.write({2: b"2", 4: b"4", 8: b"8", 16: b"6"}[a.range]); time.sleep(0.3)
        ser.write(b"i")
        info = [l for l in read_lines(ser, 1.0) if l.startswith("#")]
        if not any("CONFIG" in l for l in info):
            sys.exit("No reply from MPU_Static_Test firmware. Check the COM port, that the firmware is uploaded, "
                     "and press RESET on the board once.")
        header += info
        print("\n".join(info))
    else:
        ser.write(b"X\n"); time.sleep(0.3); ser.reset_input_buffer()
        ser.write(b"S2000\n")
        test = read_lines(ser, 4.0, stop_on="END")
        rows = [l for l in test if l[:1].isdigit()]
        if len(rows) < 20:
            sys.exit(f"Old firmware did not answer (got {len(rows)} rows). Lines seen: {test[:5] + boot[:5]}\n"
                     "Press RESET on the board, wait 2 s and run again. If it prints 'ERR,MPU6050 not responding', "
                     "the old firmware runs but cannot see the sensor.")
        header.append("# firmware = vehicle firmware (Fault Detection/src/main.cpp), units m/s^2 and rad/s")
        print(f"Old firmware answers ({len(rows)} rows in 2 s). Example: {rows[-1]}")

    for r in range(1, a.rounds + 1):
        for name, text in ORIENT:
            input(f"\n[Round {r}/{a.rounds}] Put the box: {text}  ->  press Enter, then let go")
            time.sleep(a.settle)
            ser.reset_input_buffer()
            print(f"  recording {a.seconds:.0f} s ... do not touch the table")
            if a.mode == "new":
                ser.write(b"s")
                lines = read_lines(ser, a.seconds)
                ser.write(b"x"); time.sleep(0.1); ser.reset_input_buffer()
                data = [l for l in lines if l and not l.startswith("#")]
            else:
                ser.write(f"S{int(a.seconds * 1000)}\n".encode())
                lines = read_lines(ser, a.seconds + 3.0, stop_on="END")
                data = [l for l in lines if l[:1].isdigit()]
            fn = os.path.join(out, f"{name}_r{r}.csv")
            with open(fn, "w", newline="\n") as f:
                f.write("\n".join(header + [f"# orientation={name} round={r}"] + lines) + "\n")
            print(f"  saved {fn}  ({len(data)} rows, {len(data) / a.seconds:.0f} rows/s)")
    ser.close()
    print(f"\nDone. Send the whole folder '{out}' (and old_firmware.bin if you made it).")


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--print-port":
        print(find_port("auto"))
        sys.exit(0)
    main()
