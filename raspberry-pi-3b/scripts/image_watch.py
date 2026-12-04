
#!/usr/bin/env python3

import os
import sys
import time
import subprocess
from pathlib import Path

from image_tx import load_folder

PACKET_ROOT = Path("/home/adcs1/camera_packets")
TX_SCRIPT = Path("/home/adcs1/image_tx.py")

GS_IP = "192.168.152.63"
GS_PORT = 5003

CHECK_INTERVAL = 2
RETRY_DELAY = 10


def main():
    if not PACKET_ROOT.is_dir():
        sys.exit("ERROR: camera_packets directory not found")

    if not TX_SCRIPT.is_file():
        sys.exit("ERROR: image_tx.py not found")

    if not os.environ.get("CAM_IMAGE_KEY"):
        sys.exit("ERROR: CAM_IMAGE_KEY not configured")

    # Bo qua cac anh cu khi chuong trinh bat dau
    completed = {
        p.name for p in PACKET_ROOT.iterdir()
        if p.is_dir()
    }

    retry_at = {}

    print("[WATCH] Monitoring camera_packets")
    print(f"[WATCH] GS: {GS_IP}:{GS_PORT}")
    print(f"[WATCH] Skipping {len(completed)} old folders")
    print("[WATCH] Waiting for new captures...", flush=True)

    while True:
        folders = sorted(
            (
                p for p in PACKET_ROOT.iterdir()
                if p.is_dir() and p.name not in completed
            ),
            key=lambda p: p.stat().st_mtime
        )

        for folder in folders:

            if time.monotonic() < retry_at.get(folder.name, 0):
                continue

            # Cho packetizer ghi file xong
            if time.time() - folder.stat().st_mtime < 2:
                continue

            try:
                image_id, total, size, digest, packets = (
                    load_folder(folder)
                )
            except (OSError, ValueError):
                # Packet chua du, thu lai lan sau
                continue

            print(
                f"\n[WATCH] New image: {image_id:08X}",
                flush=True
            )
            print(
                f"[WATCH] {size} bytes, {total} packets",
                flush=True
            )

            command = [
                sys.executable,
                str(TX_SCRIPT),
                "--gs", GS_IP,
                "--port", str(GS_PORT),
                "--dir", str(folder)
            ]

            result = subprocess.run(command)

            if result.returncode == 0:
                completed.add(folder.name)
                print(
                    "[WATCH] Image transferred successfully",
                    flush=True
                )
            else:
                retry_at[folder.name] = (
                    time.monotonic() + RETRY_DELAY
                )
                print(
                    "[WATCH] Transfer failed; will retry",
                    flush=True
                )

        time.sleep(CHECK_INTERVAL)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n[WATCH] Stopped")
