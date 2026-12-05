#!/usr/bin/env python3
"""
Helper CLI for BluePill SPI-MUX (Camino B: Dual USB CDC CLI/Sniffer + flashrom serprog).
Zero external Python dependencies (uses standard library + termios).

Examples:
  ./tools/spimux.py ports
  ./tools/spimux.py cmd "status"
  ./tools/spimux.py cmd "flash probe"
  ./tools/spimux.py cmd "mux a"
  ./tools/spimux.py cmd "mux b"
  ./tools/spimux.py monitor
  ./tools/spimux.py flash build/firmware.bin
  ./tools/spimux.py read backup_w25x40.bin
"""

import argparse
import glob
import os
import select
import subprocess
import sys
import termios
import time
import tty


USB_VID = "1209"
USB_PID = "0001"


def find_spimux_ports():
    """Find (cli_port, serprog_port) for BluePill SPI-MUX by USB VID:PID and interface number."""
    cli_port = None
    serprog_port = None

    for tty_path in sorted(glob.glob("/sys/class/tty/ttyACM*")):
        dev_dir = os.path.realpath(os.path.join(tty_path, "device"))
        # Interface directory has bInterfaceNumber; parent has idVendor/idProduct
        iface_num_file = os.path.join(dev_dir, "bInterfaceNumber")
        usb_dev_dir = os.path.dirname(dev_dir)
        vid_file = os.path.join(usb_dev_dir, "idVendor")
        pid_file = os.path.join(usb_dev_dir, "idProduct")
        try:
            with open(vid_file) as f:
                vid = f.read().strip().lower()
            with open(pid_file) as f:
                pid = f.read().strip().lower()
            with open(iface_num_file) as f:
                iface = int(f.read().strip(), 16)
        except OSError:
            continue

        if vid == USB_VID and pid == USB_PID:
            dev_node = "/dev/" + os.path.basename(tty_path)
            if iface == 0:
                cli_port = dev_node
            elif iface == 2:
                serprog_port = dev_node

    return cli_port, serprog_port


def open_raw_serial(port):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0  # iflag
    attrs[1] = 0  # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0  # lflag
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def cmd_send(port, command, wait_s=0.35):
    fd = open_raw_serial(port)
    try:
        # Drain any pending banner/sniffer text briefly
        time.sleep(0.05)
        while select.select([fd], [], [], 0.02)[0]:
            os.read(fd, 1024)

        os.write(fd, (command.strip() + "\r\n").encode("ascii"))
        deadline = time.monotonic() + wait_s
        out = bytearray()
        while time.monotonic() < deadline:
            r, _, _ = select.select([fd], [], [], 0.05)
            if r:
                chunk = os.read(fd, 1024)
                if chunk:
                    out.extend(chunk)
                    if b"spimux> " in out:
                        break
        sys.stdout.write(out.decode("utf-8", errors="replace"))
        sys.stdout.flush()
    finally:
        os.close(fd)


def cmd_monitor(port):
    print(f"Connected to {port} (Ctrl+] to exit)", file=sys.stderr)
    fd = open_raw_serial(port)
    stdin_fd = sys.stdin.fileno()
    old_tty = termios.tcgetattr(stdin_fd)
    try:
        tty.setraw(stdin_fd)
        while True:
            r, _, _ = select.select([fd, stdin_fd], [], [], 0.1)
            if fd in r:
                data = os.read(fd, 1024)
                if data:
                    os.write(sys.stdout.fileno(), data)
            if stdin_fd in r:
                ch = os.read(stdin_fd, 64)
                if b"\x1d" in ch:  # Ctrl+]
                    break
                os.write(fd, ch)
    finally:
        termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old_tty)
        os.close(fd)
        print("\nDisconnected.", file=sys.stderr)


def run_flashrom(serprog_port, action, filename, chip, speed):
    prog = f"serprog:dev={serprog_port}:115200"
    if speed:
        prog += f",spispeed={speed}"
    cmd = ["flashrom", "-p", prog]
    if chip:
        cmd += ["-c", chip]
    if action == "write":
        cmd += ["-w", filename]
    elif action == "read":
        cmd += ["-r", filename]
    elif action == "verify":
        cmd += ["-v", filename]
    elif action == "probe":
        pass

    print("Running:", " ".join(cmd))
    return subprocess.call(cmd)


def main():
    p = argparse.ArgumentParser(description="BluePill SPI-MUX host helper")
    p.add_argument("--cli-port", help="Override CLI/Sniffer port (default: auto)")
    p.add_argument("--serprog-port", help="Override serprog port (default: auto)")
    sub = p.add_subparsers(dest="subcmd", required=True)

    sub.add_parser("ports", help="Detect BluePill SPI-MUX USB CDC ports")

    p_cmd = sub.add_parser("cmd", help="Send a single CLI command to Port 0")
    p_cmd.add_argument("command", help="Command string (e.g. 'status', 'mux b', 'flash probe')")

    sub.add_parser("monitor", help="Open interactive CLI + live SPI sniffer monitor")

    for name, help_text in [
        ("flash", "Write image to W25X40 via flashrom serprog"),
        ("read", "Dump W25X40 to file via flashrom serprog"),
        ("verify", "Verify W25X40 against file via flashrom serprog"),
    ]:
        sp = sub.add_parser(name, help=help_text)
        sp.add_argument("file", help="Binary image path")
        sp.add_argument("--chip", default="W25X40", help="flashrom chip name (default: W25X40)")
        sp.add_argument("--speed", default="9M", help="SPI clock speed (default: 9M)")

    sp_probe = sub.add_parser("probe", help="Probe flash chip via flashrom serprog")
    sp_probe.add_argument("--chip", default=None, help="Optional chip name")
    sp_probe.add_argument("--speed", default="4M", help="SPI clock speed (default: 4M)")

    args = p.parse_args()
    auto_cli, auto_serprog = find_spimux_ports()
    cli_port = args.cli_port or auto_cli
    serprog_port = args.serprog_port or auto_serprog

    if args.subcmd == "ports":
        print(f"CLI / Sniffer : {cli_port or 'NOT FOUND'}")
        print(f"Serprog       : {serprog_port or 'NOT FOUND'}")
        sys.exit(0 if (cli_port and serprog_port) else 1)

    if args.subcmd in ("cmd", "monitor"):
        if not cli_port:
            sys.exit("Error: CLI port not found. Plug in BluePill or pass --cli-port /dev/ttyACM0")
        if args.subcmd == "cmd":
            cmd_send(cli_port, args.command)
        else:
            cmd_monitor(cli_port)
        return

    if not serprog_port:
        sys.exit("Error: serprog port not found. Plug in BluePill or pass --serprog-port /dev/ttyACM1")

    action_map = {"flash": "write", "read": "read", "verify": "verify", "probe": "probe"}
    fname = getattr(args, "file", None)
    rc = run_flashrom(serprog_port, action_map[args.subcmd], fname, args.chip, args.speed)
    sys.exit(rc)


if __name__ == "__main__":
    main()
