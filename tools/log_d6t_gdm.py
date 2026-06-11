#!/usr/bin/env python3
import argparse
import csv
import os
import signal
import shutil
import sys
import time
from collections import deque
from datetime import datetime

try:
    import serial
except ModuleNotFoundError:
    print(
        "Missing dependency: pyserial. Install with: "
        "python -m pip install -r requirements.txt",
        file=sys.stderr,
    )
    raise


CSV_HEADER = [
    "timestamp",
    "d6t_id",
    "raw",
    "calib",
    "delta",
    "status",
    "reason",
    "diff_calib_raw",
]

# Future GDM columns:
# "gdm_temp",
# "diff_raw_gdm",
# "diff_calib_gdm",
# "pass_fail",

def parse_args():
    parser = argparse.ArgumentParser(
        description="Log status and calibration data from five Omron D6T sensors."
    )
    parser.add_argument("--port", default="COM7", help="ATmega2560 serial port")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--csv", default="log_5d6t.csv", help="CSV output path")
    parser.add_argument("--append", action="store_true", help="Append to an existing CSV")
    parser.add_argument(
        "--distance-cm",
        type=int,
        choices=(15, 20, 25, 30),
        default=15,
        help="Calibration distance sent to the MCU (default: 15)",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=2.0,
        help="Serial read/write timeout in seconds",
    )
    parser.add_argument("--debug", action="store_true", help="Print all MCU serial lines")
    parser.add_argument(
        "--dashboard",
        action="store_true",
        help="Show realtime RAW and CALIB charts for all five sensors",
    )
    return parser.parse_args()


def parse_d6t_line(line):
    text = line.strip()
    if not text.startswith("[D6T] "):
        return None

    values = {}
    for token in text[len("[D6T] ") :].split():
        if "=" not in token:
            continue
        key, value = token.split("=", 1)
        values[key] = value

    if values.get("id") not in {"1", "2", "3", "4", "5"}:
        return None
    status = values.get("status")
    if status not in {"OK", "FAIL"}:
        return None

    sample = {
        "d6t_id": int(values["id"]),
        "raw": None,
        "calib": None,
        "delta": None,
        "max_x": None,
        "max_y": None,
        "status": status,
        "reason": values.get("reason", ""),
        "diff_calib_raw": None,
    }

    if status == "OK":
        required = ("raw", "calib", "delta", "max_x", "max_y")
        if any(name not in values for name in required):
            return None

        try:
            sample["raw"] = float(values["raw"])
            sample["calib"] = float(values["calib"])
            sample["delta"] = float(values["delta"])
            sample["max_x"] = int(values["max_x"])
            sample["max_y"] = int(values["max_y"])
        except ValueError:
            return None
        sample["diff_calib_raw"] = sample["calib"] - sample["raw"]

    return sample


def format_csv_value(value):
    if value is None:
        return ""
    if isinstance(value, float):
        return f"{value:.6f}"
    return str(value)


def make_csv_row(sample):
    return {
        "timestamp": datetime.now().isoformat(timespec="milliseconds"),
        "d6t_id": sample["d6t_id"],
        "raw": sample["raw"],
        "calib": sample["calib"],
        "delta": sample["delta"],
        "status": sample["status"],
        "reason": sample["reason"],
        "diff_calib_raw": sample["diff_calib_raw"],
    }


def ensure_append_schema(path):
    if not os.path.exists(path) or os.path.getsize(path) == 0:
        return

    with open(path, newline="", encoding="utf-8") as source_file:
        reader = csv.DictReader(source_file)
        existing_header = reader.fieldnames or []
        if existing_header == CSV_HEADER:
            return
        known_headers = {
            tuple(CSV_HEADER),
            tuple(name for name in CSV_HEADER if name != "reason"),
            (
                "timestamp",
                "d6t_id",
                "raw",
                "calib",
                "delta",
                "max_x",
                "max_y",
                "status",
                "reason",
                "diff_calib_raw",
            ),
            (
                "timestamp",
                "d6t_id",
                "raw",
                "calib",
                "delta",
                "max_x",
                "max_y",
                "status",
                "diff_calib_raw",
            ),
        }
        if tuple(existing_header) not in known_headers:
            raise ValueError(
                f"CSV header is incompatible with this logger: {existing_header}"
            )
        existing_rows = list(reader)

    backup_path = f"{path}.before_dashboard_schema.bak"
    if not os.path.exists(backup_path):
        shutil.copy2(path, backup_path)

    temporary_path = f"{path}.schema.tmp"
    with open(temporary_path, "w", newline="", encoding="utf-8") as target_file:
        writer = csv.DictWriter(target_file, fieldnames=CSV_HEADER)
        writer.writeheader()
        for row in existing_rows:
            converted_row = {name: row.get(name, "") for name in CSV_HEADER}
            writer.writerow(converted_row)

    os.replace(temporary_path, path)
    print(f"[INFO] upgraded CSV schema: {path}")
    print(f"[INFO] previous CSV preserved at: {backup_path}")


class D6TDashboard:
    def __init__(self, distance_cm, history_length=300):
        try:
            import matplotlib.pyplot as plt
        except ModuleNotFoundError as exc:
            raise RuntimeError(
                "Dashboard requires matplotlib. Install with: "
                "python -m pip install -r requirements.txt"
            ) from exc

        self.plt = plt
        self.history_length = history_length
        self.sample_counts = {sensor_id: 0 for sensor_id in range(1, 6)}
        self.x_values = {
            sensor_id: deque(maxlen=history_length) for sensor_id in range(1, 6)
        }
        self.raw_values = {
            sensor_id: deque(maxlen=history_length) for sensor_id in range(1, 6)
        }
        self.calib_values = {
            sensor_id: deque(maxlen=history_length) for sensor_id in range(1, 6)
        }

        plt.ion()
        self.figure, (self.raw_axis, self.calib_axis) = plt.subplots(
            2, 1, figsize=(12, 8), sharex=True
        )
        self.figure.suptitle(
            f"Omron D6T 5-Sensor Dashboard | Distance: {distance_cm} cm"
        )
        self.raw_axis.set_title("RAW Temperature")
        self.calib_axis.set_title("CALIB Temperature")
        self.raw_axis.set_ylabel("Temperature (°C)")
        self.calib_axis.set_ylabel("Temperature (°C)")
        self.calib_axis.set_xlabel("Sample index")
        self.raw_axis.grid(True, alpha=0.3)
        self.calib_axis.grid(True, alpha=0.3)

        self.raw_lines = {}
        self.calib_lines = {}
        for sensor_id in range(1, 6):
            label = f"D6T{sensor_id}"
            (self.raw_lines[sensor_id],) = self.raw_axis.plot([], [], label=label)
            (self.calib_lines[sensor_id],) = self.calib_axis.plot(
                [], [], label=label
            )

        self.raw_axis.legend(loc="upper left", ncol=5)
        self.calib_axis.legend(loc="upper left", ncol=5)
        self.figure.tight_layout(rect=(0, 0, 1, 0.95))
        plt.show(block=False)

    def is_open(self):
        return self.plt.fignum_exists(self.figure.number)

    def add_sample(self, sample):
        if sample["status"] != "OK":
            return

        sensor_id = sample["d6t_id"]
        self.sample_counts[sensor_id] += 1
        self.x_values[sensor_id].append(self.sample_counts[sensor_id])
        self.raw_values[sensor_id].append(sample["raw"])
        self.calib_values[sensor_id].append(sample["calib"])

        self.raw_lines[sensor_id].set_data(
            self.x_values[sensor_id], self.raw_values[sensor_id]
        )
        self.calib_lines[sensor_id].set_data(
            self.x_values[sensor_id], self.calib_values[sensor_id]
        )
        self.raw_axis.relim()
        self.raw_axis.autoscale_view()
        self.calib_axis.relim()
        self.calib_axis.autoscale_view()
        self.figure.canvas.draw_idle()
        self.plt.pause(0.001)

    def process_events(self):
        self.plt.pause(0.001)

    def close(self):
        if self.is_open():
            self.plt.close(self.figure)


# Future GDM support:
#
# def open_gdm_serial(port, baud, timeout):
#     return serial.Serial(
#         port=port,
#         baudrate=baud,
#         timeout=timeout,
#         write_timeout=timeout,
#     )
#
#
# def read_gdm_temp(gdm_serial):
#     gdm_serial.reset_input_buffer()
#     gdm_serial.write(b"READ?\r\n")
#     response = gdm_serial.readline().decode("ascii", errors="ignore").strip()
#     return float(response.split(",", 1)[0])
#
#
# def add_gdm_results(row, gdm_temp):
#     row["gdm_temp"] = gdm_temp
#     row["diff_raw_gdm"] = row["raw"] - gdm_temp
#     row["diff_calib_gdm"] = row["calib"] - gdm_temp
#     row["pass_fail"] = (
#         "PASS"
#         if abs(row["diff_calib_gdm"]) < abs(row["diff_raw_gdm"])
#         else "FAIL"
#     )


def main():
    args = parse_args()
    stop_requested = False
    dashboard = None

    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    mode = "a" if args.append else "w"
    if args.append:
        try:
            ensure_append_schema(args.csv)
        except (OSError, ValueError, csv.Error) as exc:
            print(f"[ERROR] cannot append CSV: {exc}", file=sys.stderr)
            return 1

    csv_has_data = os.path.exists(args.csv) and os.path.getsize(args.csv) > 0
    write_header = not (args.append and csv_has_data)

    if args.dashboard:
        try:
            dashboard = D6TDashboard(args.distance_cm)
        except RuntimeError as exc:
            print(f"[ERROR] {exc}", file=sys.stderr)
            return 1

    mcu_serial = None

    try:
        mcu_serial = serial.Serial(
            port=args.port,
            baudrate=args.baud,
            timeout=min(args.timeout, 0.1) if args.dashboard else args.timeout,
            write_timeout=args.timeout,
        )
        time.sleep(2.0)
        mcu_serial.reset_input_buffer()
        mcu_serial.write(f"DIST {args.distance_cm}\n".encode("ascii"))
        mcu_serial.flush()

        print(f"[INFO] MCU serial {args.port} @ {args.baud}")
        print(f"[INFO] distance_cm={args.distance_cm}")
        print(f"[INFO] writing CSV: {args.csv}")
        print(f"[INFO] dashboard={'enabled' if args.dashboard else 'disabled'}")

        with open(args.csv, mode, newline="", encoding="utf-8") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=CSV_HEADER)
            if write_header:
                writer.writeheader()
                csv_file.flush()

            while not stop_requested:
                if dashboard is not None:
                    if not dashboard.is_open():
                        stop_requested = True
                        continue
                    dashboard.process_events()

                raw_line = mcu_serial.readline()
                if not raw_line:
                    continue

                line = raw_line.decode("ascii", errors="ignore").strip()
                if args.debug:
                    print(line)

                sample = parse_d6t_line(line)
                if sample is None:
                    continue

                row = make_csv_row(sample)
                writer.writerow(
                    {key: format_csv_value(value) for key, value in row.items()}
                )
                csv_file.flush()

                if sample["status"] == "OK":
                    if dashboard is not None:
                        dashboard.add_sample(sample)
                    print(
                        f"D6T{sample['d6t_id']} OK "
                        f"distance={args.distance_cm}cm "
                        f"raw={sample['raw']:.2f} "
                        f"calib={sample['calib']:.2f} "
                        f"delta={sample['delta']:.2f}"
                    )
                else:
                    print(
                        f"D6T{sample['d6t_id']} FAIL "
                        f"distance={args.distance_cm}cm "
                        f"reason={sample['reason'] or 'unknown'}"
                    )
    except (OSError, serial.SerialException) as exc:
        print(f"[ERROR] serial failure: {exc}", file=sys.stderr)
        return 1
    finally:
        if mcu_serial is not None and mcu_serial.is_open:
            mcu_serial.close()
            print("[INFO] serial closed")
        if dashboard is not None:
            dashboard.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
