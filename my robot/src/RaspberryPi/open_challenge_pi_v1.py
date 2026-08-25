#!/usr/bin/env python3
import argparse, glob, subprocess, sys, time
import serial
from gpiozero import Button

MILESTONES = {"READY", "ARMED", "RUNNING", "STOPPED", "FINISHED"}


def ts():
    return time.strftime("%H:%M:%S")


def log(msg):
    print(f"[{ts()}] {msg}", flush=True)


def maybe_log_teensy_line(line):
    """Only print milestone/important lines from the Teensy -- skip the
    continuous per-loop telemetry so the log stays small and quiet."""
    if not line:
        return
    if line in MILESTONES or "FAILSAFE" in line or "ERR_STOP" in line:
        log(f"[teensy] {line}")


def wait_for_port(timeout=None, poll_every=1.0, status_every=5.0):
    t0 = time.time(); last_status = 0.0
    while True:
        candidates = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*"))
        if candidates:
            return candidates[0]
        now = time.time()
        if now - last_status >= status_every:
            log("Waiting for Teensy serial device..."); last_status = now
        if timeout is not None and now - t0 > timeout:
            return None
        time.sleep(poll_every)


def wait_for_ready(ser, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        line = ser.readline().decode(errors="ignore").strip()
        maybe_log_teensy_line(line)
        if line == "READY":
            return


def send_stop(ser, retries=3, wait_s=0.6):
    for attempt in range(1, retries + 1):
        ser.write(b"STOP\n"); ser.flush()
        t0 = time.time()
        while time.time() - t0 < wait_s:
            line = ser.readline().decode(errors="ignore").strip()
            if line:
                maybe_log_teensy_line(line)
                if line == "STOPPED":
                    return True
    log("WARNING: Teensy never confirmed STOP after several tries! Robot may still be moving.")
    return False


def run_one_lap(ser, button):
    log("Button pressed -> START")
    ser.reset_input_buffer(); ser.write(b"START\n"); ser.flush()
    button.wait_for_release()

    while True:
        if button.is_pressed:
            log("Button pressed again -> stopping early")
            break
        line = ser.readline().decode(errors="ignore").strip()
        if not line:
            continue
        maybe_log_teensy_line(line)
        if line == "FINISHED":
            break

    send_stop(ser)
    time.sleep(1.0)  # let button-release bounce settle before next press counts


def safe_shutdown(ser):
    log("Long press detected -> stopping car and shutting down Pi...")
    try:
        send_stop(ser)
    except Exception:
        pass
    time.sleep(0.5)
    subprocess.run(["sudo", "shutdown", "-h", "now"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--button-pin", type=int, default=17)
    ap.add_argument("--ready-timeout", type=float, default=5.0)
    ap.add_argument("--port-timeout", type=float, default=0)
    ap.add_argument("--shutdown-hold", type=float, default=3.0,
                     help="Seconds to hold the button to trigger a safe Pi shutdown")
    args = ap.parse_args()

    port = args.port or wait_for_port(timeout=(args.port_timeout or None))
    if not port:
        log("No serial device found."); sys.exit(1)

    log(f"Opening {port} @ {args.baud}...")
    ser = serial.Serial(port, args.baud, timeout=0.2)
    time.sleep(0.3); ser.reset_input_buffer()
    wait_for_ready(ser, args.ready_timeout)

    button = Button(args.button_pin, pull_up=True, bounce_time=0.25,
                     hold_time=args.shutdown_hold, hold_repeat=False)
    button.when_held = lambda: safe_shutdown(ser)

    log(f"Ready. Tap to start/stop, hold {args.shutdown_hold:.0f}s to shut down the Pi.")

    try:
        while True:
            button.wait_for_release()
            button.wait_for_press()
            run_one_lap(ser, button)
            log("Ready.")
    except KeyboardInterrupt:
        log("Ctrl+C, stopping...")
        send_stop(ser)
    finally:
        ser.close(); log("Closed.")


if __name__ == "__main__":
    main()