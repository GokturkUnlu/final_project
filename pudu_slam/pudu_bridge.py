#!/usr/bin/env python3
"""
PuduBot 2 - Python ADB Serial Bridge
Creates a local virtual serial port (PTY) that transparently bridges
to a device file on the PuduBot over ADB. Works over USB or Wi-Fi.

Bidirectional: data written to the local PTY goes to the device,
and data from the device appears on the local PTY.

Usage:
    python3 pudu_bridge.py /dev/ttyACM1              # auto-detect, bridge Lidar
    python3 pudu_bridge.py /dev/ttyACM2 --wifi        # Wi-Fi, bridge MCU
    python3 pudu_bridge.py /dev/ttyACM1 --usb         # USB, bridge Lidar
"""

import subprocess
import os
import sys
import pty
import select
import signal
import argparse
import time

# ── Defaults ─────────────────────────────────────────────
PUDU_WIFI_IP = "192.168.3.6"
PUDU_WIFI_PORT = "5555"
PUDU_USB_SERIAL = "52D3602B1341763"


def find_adb_device(mode="auto", wifi_ip=None, wifi_port=None):
    """Detect the PuduBot ADB serial. Returns the -s argument string."""
    ip = wifi_ip or PUDU_WIFI_IP
    port = wifi_port or PUDU_WIFI_PORT

    result = subprocess.run(["adb", "devices"], capture_output=True, text=True)
    lines = result.stdout.strip().split("\n")[1:]  # skip header
    devices = [l.split("\t")[0] for l in lines if "\tdevice" in l]

    if mode == "usb":
        if PUDU_USB_SERIAL in devices:
            print(f"✅ Found PuduBot via USB ({PUDU_USB_SERIAL})")
            return PUDU_USB_SERIAL
        print("❌ USB device not found.")
        return None

    wifi_addr = f"{ip}:{port}"

    if mode == "wifi":
        # try connecting
        subprocess.run(["adb", "connect", wifi_addr],
                        capture_output=True, text=True)
        result2 = subprocess.run(["adb", "devices"], capture_output=True, text=True)
        if wifi_addr in result2.stdout:
            print(f"✅ Connected via Wi-Fi ({wifi_addr})")
            return wifi_addr
        print(f"❌ Wi-Fi connection failed ({wifi_addr}).")
        return None

    # auto: try USB then known Wi-Fi address
    print("🔍 Auto-detecting PuduBot...")
    if PUDU_USB_SERIAL in devices:
        print(f"✅ Found via USB ({PUDU_USB_SERIAL})")
        return PUDU_USB_SERIAL

    if wifi_addr in devices:
        print(f"✅ Found via Wi-Fi ({wifi_addr})")
        return wifi_addr

    # try connecting to known wifi address
    print(f"⏳ Trying Wi-Fi ({wifi_addr})...")
    subprocess.run(["adb", "connect", wifi_addr], capture_output=True, text=True)
    result2 = subprocess.run(["adb", "devices"], capture_output=True, text=True)
    lines2 = result2.stdout.strip().split("\n")[1:]
    devices2 = [l.split("\t")[0] for l in lines2 if "\tdevice" in l]
    if wifi_addr in devices2:
        print(f"✅ Connected via Wi-Fi ({wifi_addr})")
        return wifi_addr

    # Fallback: use any single already-connected device
    if len(devices) == 1:
        print(f"✅ Using already-connected device: {devices[0]}")
        return devices[0]

    if len(devices) > 1:
        print(f"⚠️  Multiple ADB devices found. Use --ip or --usb to specify one:")
        for d in devices:
            print(f"   {d}")
        return None

    print("❌ No ADB device found. Run: adb connect <robot-ip>")
    return None


def create_pty_link(link_path):
    """Create a PTY pair and symlink the slave to link_path."""
    master_fd, slave_fd = pty.openpty()
    slave_name = os.ttyname(slave_fd)

    # Remove old symlink
    if os.path.islink(link_path) or os.path.exists(link_path):
        os.remove(link_path)
    os.symlink(slave_name, link_path)

    return master_fd, slave_fd, slave_name


def bridge(adb_serial, remote_port, link_path, baud=230400):
    """Bidirectional bridge between a local PTY and a remote device via ADB."""

    master_fd, slave_fd, slave_name = create_pty_link(link_path)
    print(f"🔌 Virtual serial port created:")
    print(f"   PTY:     {slave_name}")
    print(f"   Symlink: {link_path}")
    print(f"   Remote:  {remote_port}")
    print(f"")
    print(f"Press Ctrl+C to stop.\n")

    # Ensure the native C proxy is on the device.
    # Use a port-specific remote name (e.g. pudu_serial_proxy_ttyACM1) so that
    # two simultaneous bridges never overwrite each other's running executable —
    # replacing a live binary on Android causes the running process to crash.
    script_dir = os.path.dirname(os.path.abspath(__file__))
    proxy_local = os.path.join(script_dir, "pudu_serial_proxy")
    port_tag = os.path.basename(remote_port)          # e.g. "ttyACM1"
    proxy_remote = f"/data/local/tmp/pudu_serial_proxy_{port_tag}"
    print(f"📦 Uploading native C proxy as {proxy_remote} ...")
    
    # Kill any existing zombie processes holding the serial port open
    subprocess.run(["adb", "-s", adb_serial, "shell", f"pkill -f {proxy_remote}"], capture_output=True)
    time.sleep(0.5)
    
    subprocess.run(["adb", "-s", adb_serial, "push", proxy_local, proxy_remote], capture_output=True)
    subprocess.run(["adb", "-s", adb_serial, "shell", f"chmod +x {proxy_remote}"], capture_output=True)

    # Launch a single bidirectional adb shell running our native C proxy
    # This C proxy forces RAW mode, ignoring EOF/Int bytes seamlessly.
    shell_cmd = f"{proxy_remote} {remote_port} {baud}"
    proc = subprocess.Popen(
        ["adb", "-s", adb_serial, "shell", shell_cmd],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        bufsize=0,
    )

    running = True

    def shutdown(sig, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)

    bytes_rx = 0
    bytes_tx = 0
    last_status = time.time()

    try:
        while running and proc.poll() is None:
            readable, _, _ = select.select(
                [master_fd, proc.stdout], [], [], 0.1
            )

            # Data from local PTY → Android device (TX)
            if master_fd in readable:
                try:
                    data = os.read(master_fd, 4096)
                    if data:
                        try:
                            proc.stdin.write(data)
                            proc.stdin.flush()
                            bytes_tx += len(data)
                        except BrokenPipeError:
                            break
                except OSError:
                    # Linux raises EIO on master when the last slave is closed. Ignore it.
                    pass

            # Data from Android device → local PTY (RX)
            if proc.stdout in readable:
                data = proc.stdout.read1(4096) if hasattr(proc.stdout, 'read1') else os.read(proc.stdout.fileno(), 4096)
                if data:
                    os.write(master_fd, data)
                    bytes_rx += len(data)

            # Periodic status
            now = time.time()
            if now - last_status > 5.0:
                print(f"   📊 RX: {bytes_rx:,} bytes | TX: {bytes_tx:,} bytes", end="\r")
                last_status = now

    finally:
        print(f"\n\n🧹 Cleaning up...")
        proc.terminate()
        try:
            proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            proc.kill()

        os.close(master_fd)
        os.close(slave_fd)
        if os.path.islink(link_path):
            os.remove(link_path)
        print(f"   Total RX: {bytes_rx:,} bytes | TX: {bytes_tx:,} bytes")
        print("✅ Bridge stopped.")


def main():
    parser = argparse.ArgumentParser(
        description="PuduBot 2 ADB Serial Bridge",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  %(prog)s /dev/ttyACM1              # Auto-detect, bridge Lidar
  %(prog)s /dev/ttyACM2 --wifi       # Wi-Fi, bridge MCU
  %(prog)s /dev/ttyACM1 --usb        # USB, bridge Lidar
  %(prog)s /dev/ttyACM0              # Auto-detect, bridge ttyACM0
        """)

    parser.add_argument("port", help="Remote device path, e.g. /dev/ttyACM1")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--wifi", action="store_true", help="Force Wi-Fi connection")
    group.add_argument("--usb", action="store_true", help="Force USB connection")
    parser.add_argument("--ip", default=None,
                        help=f"Robot Wi-Fi IP (default: {PUDU_WIFI_IP})")
    parser.add_argument("--baud", type=int, default=230400,
                        help="Serial baud rate on the robot side (default: 230400 for LD06 lidar)")
    parser.add_argument("--link", default=None,
                        help="Local symlink path (default: ./vttyACMx)")

    args = parser.parse_args()

    mode = "wifi" if args.wifi else ("usb" if args.usb else "auto")
    serial = find_adb_device(mode, wifi_ip=args.ip)
    if not serial:
        sys.exit(1)

    # Default link name: ./vttyACM1 for /dev/ttyACM1
    if args.link:
        link_path = os.path.abspath(args.link)
    else:
        port_basename = os.path.basename(args.port)  # ttyACM1
        link_path = os.path.abspath(f"./v{port_basename}")

    print("==================================================")
    print("🤖 PuduBot 2 Serial Bridge (Python)")
    print(f"   Remote: {args.port}")
    print(f"   Local:  {link_path}")
    print(f"   Mode:   {mode}")
    print("==================================================")

    bridge(serial, args.port, link_path, baud=args.baud)


if __name__ == "__main__":
    main()
