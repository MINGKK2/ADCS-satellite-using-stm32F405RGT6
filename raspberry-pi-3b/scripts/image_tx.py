
#!/usr/bin/env python3
import argparse
import hashlib
import os
from pathlib import Path
import secrets
import socket
import struct
import sys
import time
import zlib

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.ciphers.aead import AESGCM

PACKET_HEADER = struct.Struct("!IBBHIIIIHHI")
MANIFEST = struct.Struct("!III32s")
ACK = struct.Struct("!I")

WIRE_MAGIC = b"CIMG"
WIRE_AAD = b"cfs-image-udp-v1"
CFS_MAGIC = 0x43414D50
MAX_IMAGE_SIZE = 64 * 1024 * 1024
MAX_PAYLOAD = 1024


def load_key():
    value = os.getenv("CAM_IMAGE_KEY", "").strip()
    if len(value) != 64:
        raise ValueError("CAM_IMAGE_KEY must be 64 hex characters")
    return bytes.fromhex(value)


def encrypt(aes, body):
    nonce = secrets.token_bytes(12)
    return WIRE_MAGIC + nonce + aes.encrypt(
        nonce, body, WIRE_AAD
    )


def decrypt(aes, datagram):
    if len(datagram) < 32 or datagram[:4] != WIRE_MAGIC:
        raise ValueError("Invalid encrypted packet")
    nonce = datagram[4:16]
    return aes.decrypt(nonce, datagram[16:], WIRE_AAD)


def parse_cfs_packet(raw):
    if len(raw) < PACKET_HEADER.size:
        raise ValueError("Packet too short")

    (
        magic, version, flags, header_size,
        image_id, seq, total, file_size,
        payload_len, reserved, crc
    ) = PACKET_HEADER.unpack_from(raw)

    payload = raw[PACKET_HEADER.size:]

    if magic != CFS_MAGIC or version != 1:
        raise ValueError("Invalid CAMP packet")

    if header_size != PACKET_HEADER.size:
        raise ValueError("Invalid header size")

    if not (1 <= payload_len <= MAX_PAYLOAD):
        raise ValueError("Invalid payload length")

    if len(payload) != payload_len:
        raise ValueError("Payload length mismatch")

    if not (1 <= seq <= total):
        raise ValueError("Invalid packet sequence")

    if not (0 < file_size <= MAX_IMAGE_SIZE):
        raise ValueError("Invalid image size")

    expected_total = (
        file_size + MAX_PAYLOAD - 1
    ) // MAX_PAYLOAD

    if total != expected_total:
        raise ValueError("Invalid total packets")

    expected_flags = (
        (1 if seq == 1 else 0) |
        (2 if seq == total else 0)
    )

    if flags != expected_flags:
        raise ValueError("Invalid packet flags")

    if seq < total and payload_len != MAX_PAYLOAD:
        raise ValueError("Invalid intermediate packet")

    if zlib.crc32(payload) & 0xffffffff != crc:
        raise ValueError("CRC mismatch")

    return image_id, seq, total, file_size, payload


def load_folder(folder):
    paths = sorted(folder.glob("packet_*.bin"))

    if not paths:
        raise ValueError(f"No packets found: {folder}")

    packets = {}
    metadata = None

    for path in paths:
        raw = path.read_bytes()

        image_id, seq, total, size, payload = (
            parse_cfs_packet(raw)
        )

        if metadata is None:
            metadata = (image_id, total, size)

        if metadata != (image_id, total, size):
            raise ValueError("Inconsistent packet metadata")

        if seq in packets:
            raise ValueError("Duplicate packet")

        packets[seq] = (raw, payload)

    image_id, total, size = metadata

    if len(packets) != total:
        raise ValueError("Missing packets")

    digest = hashlib.sha256()
    total_bytes = 0

    for seq in range(1, total + 1):
        if seq not in packets:
            raise ValueError(f"Missing packet {seq}")

        payload = packets[seq][1]
        digest.update(payload)
        total_bytes += len(payload)

    if total_bytes != size:
        raise ValueError("Image size mismatch")

    return image_id, total, size, digest.digest(), packets


def send_with_ack(
    sock, aes, destination, body,
    transfer_id, seq, timeout, retries
):
    for attempt in range(1, retries + 1):
        sock.sendto(encrypt(aes, body), destination)

        deadline = time.monotonic() + timeout

        while True:
            remaining = deadline - time.monotonic()

            if remaining <= 0:
                break

            sock.settimeout(remaining)

            try:
                incoming, sender = sock.recvfrom(4096)
            except socket.timeout:
                break

            if sender != destination:
                continue

            try:
                plaintext = decrypt(aes, incoming)
            except (ValueError, InvalidTag):
                continue

            if (
                len(plaintext) == 13
                and plaintext[:1] == b"A"
                and plaintext[1:9] == transfer_id
                and ACK.unpack(plaintext[9:])[0] == seq
            ):
                return

        print(
            f"No ACK {seq}, retry {attempt}/{retries}",
            flush=True
        )

    raise TimeoutError(f"Packet {seq} not acknowledged")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--gs", required=True)
    parser.add_argument("--port", type=int, default=5003)
    parser.add_argument("--dir", type=Path)
    parser.add_argument(
        "--root",
        type=Path,
        default=Path("/home/adcs1/camera_packets")
    )
    parser.add_argument("--timeout", type=float, default=1.0)
    parser.add_argument("--retries", type=int, default=12)
    args = parser.parse_args()

    aes = AESGCM(load_key())

    if args.dir:
        folder = args.dir
    else:
        folders = [
            p for p in args.root.iterdir()
            if p.is_dir()
        ]

        if not folders:
            raise ValueError("No packet directories")

        folder = max(
            folders,
            key=lambda p: p.stat().st_mtime
        )

    image_id, total, size, digest, packets = (
        load_folder(folder)
    )

    destination = (
        socket.gethostbyname(args.gs),
        args.port
    )

    transfer_id = secrets.token_bytes(8)

    print(f"Folder: {folder}")
    print(f"Image ID: {image_id:08X}")
    print(f"Size: {size} bytes")
    print(f"Packets: {total}")
    print(f"Destination: {destination}")

    with socket.socket(
        socket.AF_INET, socket.SOCK_DGRAM
    ) as sock:

        manifest = (
            b"M" + transfer_id +
            MANIFEST.pack(image_id, total, size, digest)
        )

        send_with_ack(
            sock, aes, destination, manifest,
            transfer_id, 0, args.timeout, args.retries
        )

        for seq in range(1, total + 1):
            body = (
                b"D" + transfer_id + packets[seq][0]
            )

            send_with_ack(
                sock, aes, destination, body,
                transfer_id, seq,
                args.timeout, args.retries
            )

            if seq % 100 == 0 or seq == total:
                print(
                    f"Confirmed {seq}/{total} packets",
                    flush=True
                )

    print("Transfer complete")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, TimeoutError) as exc:
        sys.exit(f"ERROR: {exc}")
