
#!/usr/bin/env python3
import argparse
from datetime import datetime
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

    return aes.decrypt(
        nonce, datagram[16:], WIRE_AAD
    )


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
        raise ValueError("Invalid sequence")

    if not (0 < file_size <= MAX_IMAGE_SIZE):
        raise ValueError("Invalid image size")

    expected_total = (
        file_size + MAX_PAYLOAD - 1
    ) // MAX_PAYLOAD

    if total != expected_total:
        raise ValueError("Invalid packet count")

    expected_flags = (
        (1 if seq == 1 else 0) |
        (2 if seq == total else 0)
    )

    if flags != expected_flags:
        raise ValueError("Invalid flags")

    if seq < total and payload_len != MAX_PAYLOAD:
        raise ValueError("Invalid intermediate payload")

    if (zlib.crc32(payload) & 0xffffffff) != crc:
        raise ValueError("CRC mismatch")

    return image_id, seq, total, file_size, payload


def send_ack(sock, addr, aes, transfer_id, index):
    body = (
        b"A" + transfer_id + ACK.pack(index)
    )

    sock.sendto(encrypt(aes, body), addr)


def handle_message(
    sock, aes, addr, plaintext,
    sessions, out_dir
):
    if len(plaintext) < 9:
        return

    message_type = plaintext[:1]
    transfer_id = plaintext[1:9]

    session_key = (
        addr[0], addr[1], transfer_id
    )

    if message_type == b"M":

        if len(plaintext) != 9 + MANIFEST.size:
            return

        image_id, total, file_size, digest = (
            MANIFEST.unpack(plaintext[9:])
        )

        if not (0 < file_size <= MAX_IMAGE_SIZE):
            return

        expected_total = (
            file_size + MAX_PAYLOAD - 1
        ) // MAX_PAYLOAD

        if total != expected_total:
            return

        state = sessions.get(session_key)

        if (
            state is None or
            state["manifest"] != (
                image_id, total, file_size, digest
            )
        ):
            if len(sessions) >= 8 and state is None:
                print("Too many active transfers")
                return

            state = {
                "manifest": (
                    image_id, total, file_size, digest
                ),
                "chunks": {},
                "finished": False,
                "last_seen": time.monotonic()
            }

            sessions[session_key] = state

            print(
                f"Incoming image {image_id:08X}: "
                f"{file_size} bytes, {total} packets",
                flush=True
            )
        else:
            state["last_seen"] = time.monotonic()

        send_ack(sock, addr, aes, transfer_id, 0)
        return

    if message_type != b"D":
        return

    state = sessions.get(session_key)

    if state is None:
        return

    state["last_seen"] = time.monotonic()

    try:
        image_id, index, total, size, payload = (
            parse_cfs_packet(plaintext[9:])
        )
    except ValueError:
        return

    (
        expected_id,
        expected_total,
        expected_size,
        expected_digest
    ) = state["manifest"]

    if (
        image_id, total, size
    ) != (
        expected_id, expected_total, expected_size
    ):
        return

    if state["finished"]:
        send_ack(
            sock, addr, aes, transfer_id, index
        )
        return

    old_payload = state["chunks"].get(index)

    if old_payload is not None and old_payload != payload:
        return

    state["chunks"][index] = payload

    if len(state["chunks"]) == expected_total:

        reconstructed = b"".join(
            state["chunks"][i]
            for i in range(1, expected_total + 1)
        )

        valid_size = (
            len(reconstructed) == expected_size
        )

        valid_hash = (
            hashlib.sha256(reconstructed).digest()
            == expected_digest
        )

        if not valid_size or not valid_hash:
            print(
                "Image integrity check FAILED",
                flush=True
            )
            return

        out_dir.mkdir(
            parents=True,
            exist_ok=True
        )

        stamp = datetime.now().strftime(
            "%Y%m%d_%H%M%S_%f"
        )[:-3]

        output = out_dir / (
            f"capture_received_{stamp}_"
            f"{image_id:08X}.jpg"
        )

        temporary = output.with_suffix(".part")

        with temporary.open("wb") as file:
            file.write(reconstructed)

        temporary.replace(output)

        state["finished"] = True
        state["chunks"].clear()

        print(
            f"SAVED: {output} "
            f"({expected_size} bytes)",
            flush=True
        )
        print(
            f"SHA-256: {expected_digest.hex()}",
            flush=True
        )

    send_ack(
        sock, addr, aes, transfer_id, index
    )

    if index % 100 == 0:
        print(
            f"Received {index}/{total} packets",
            flush=True
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--host", default="0.0.0.0"
    )
    parser.add_argument(
        "--port", type=int, default=5003
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=(
            Path(__file__).resolve().parent /
            "captures"
        )
    )
    parser.add_argument("--pi")
    args = parser.parse_args()

    aes = AESGCM(load_key())

    sessions = {}
    last_cleanup = time.monotonic()

    with socket.socket(
        socket.AF_INET, socket.SOCK_DGRAM
    ) as sock:

        sock.bind((args.host, args.port))
        sock.settimeout(5)

        print(
            f"Listening UDP {args.host}:{args.port}",
            flush=True
        )
        print(
            f"Output: {args.output}",
            flush=True
        )

        while True:
            try:
                datagram, addr = sock.recvfrom(2048)
            except socket.timeout:
                datagram, addr = None, None

            if datagram is not None:

                if args.pi and addr[0] != args.pi:
                    continue

                try:
                    plaintext = decrypt(aes, datagram)
                except (ValueError, InvalidTag):
                    continue

                handle_message(
                    sock, aes, addr, plaintext,
                    sessions, args.output
                )

            now = time.monotonic()

            if now - last_cleanup > 30:

                for key, state in list(sessions.items()):
                    timeout = (
                        600 if state["finished"]
                        else 120
                    )

                    if now - state["last_seen"] > timeout:
                        del sessions[key]

                last_cleanup = now


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nReceiver stopped")
    except (OSError, ValueError) as exc:
        sys.exit(f"ERROR: {exc}")
