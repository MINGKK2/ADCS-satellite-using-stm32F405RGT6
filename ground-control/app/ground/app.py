"""
TRẠM MẶT ĐẤT – chạy trên máy tính, liên lạc với vệ tinh (Raspberry Pi) qua WiFi bằng UDP.

  Trình duyệt <--WS /ws--> app.py <--WiFi / UDP--> Raspberry Pi (vệ tinh)

Giao thức UDP giữ NGUYÊN như udp_receiver.py:
  · Lệnh    : PC  -> PI_IP:5000   gói nhị phân 52 byte
              struct "<HBBI10f" = MAGIC 0xCAFE, VERSION 1, TYPE, SEQ, roll, pitch, yaw, 7 số 0.0
              + checksum "<I" = tổng 48 byte đầu & 0xFFFFFFFF
              TYPE: 1 = TARGET (góc đích roll/pitch/yaw), 3/4/5 = CALIB ROLL/PITCH/YAW
  · Telemetry: Pi -> PC:5001      dòng CSV 10 trường (UTF-8):
              temperature, pressure, roll, pitch, yaw, voltage, altitude, latitude, longitude, energy
  · Kết quả lệnh: không có ACK – lệnh thành công khi gói UDP gửi đi được (trả về Seq + Checksum).

Chạy:  SAT_HOST=192.168.1.199 uvicorn app:app --host 0.0.0.0 --port 8000
"""
import hashlib
import hmac
from functools import lru_cache

from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from cryptography.exceptions import InvalidTag

import asyncio, csv, json, math, os, socket, struct, time
from contextlib import asynccontextmanager, suppress
from datetime import datetime
from pathlib import Path

import cv2
import httpx
import numpy as np
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles

import sys

SIM_MODE = os.getenv("SIM_MODE", "").strip().lower() in ("1", "true", "yes", "on")

# ---------------------------------------------------------------------------
# 1. CẤU HÌNH UDP (giống udp_receiver.py)
# ---------------------------------------------------------------------------
PI_IP = os.getenv("SAT_HOST", "192.168.1.199")
COMMAND_PORT = int(os.getenv("CMD_PORT", "5000"))
TELEMETRY_PORT = int(os.getenv("TLM_PORT", "5001"))
ACK_PORT = 5002
HOST = "0.0.0.0"
BUFFER_SIZE = 256

MAGIC = 0xCAFE
VERSION = 1
TYPE_TARGET = 1
TYPE_CALIB_ROLL = 3
TYPE_CALIB_PITCH = 4
TYPE_CALIB_YAW = 5
TYPE_CAM_CAPTURE = 6
CALIB_TYPES = {"Roll": TYPE_CALIB_ROLL, "Pitch": TYPE_CALIB_PITCH, "Yaw": TYPE_CALIB_YAW}
TYPE_NAME = {TYPE_TARGET: "TARGET", TYPE_CALIB_ROLL: "CALIB ROLL", TYPE_CALIB_PITCH: "CALIB PITCH", TYPE_CALIB_YAW: "CALIB YAW", TYPE_CAM_CAPTURE: "CAM_CAPTURE",}
TLM_FIELDS = ("temperature", "pressure", "roll", "pitch", "yaw", "voltage", "altitude", "latitude", "longitude", "energy")


# Camera (không thuộc giao thức UDP): luồng MJPEG qua HTTP nếu Pi có phát; để trống = không dùng camera.
CAM_URL = ""
LINK_TIMEOUT = 3.0          # giây không có telemetry -> coi như mất liên lạc

BASE = Path(__file__).parent
CAP_DIR, LOG_DIR = BASE / "captures", BASE / "logs"
CAP_DIR.mkdir(exist_ok=True); LOG_DIR.mkdir(exist_ok=True)

AXES = ("roll", "pitch", "yaw")
PARAM_LIMITS = {"battery_low": (5, 50), "temp_high": (25, 60), "voltage_low": (8.0, 12.0)}
DEFAULT_PARAMS = {"battery_low": 20, "temp_high": 35, "voltage_low": 11.0}

state = {
    "temp": None, "pressure": None, "altitude": None, "voltage": None, "battery": None,
    "gps_lat": None, "gps_lon": None,
    "roll": 0.0, "pitch": 0.0, "yaw": 0.0, "target": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}, "moving": False,
    "camera_status": "Chưa có tín hiệu camera", "burst": None, "calibrating": None, "alerts": [], "uptime": 0,
    "params": dict(DEFAULT_PARAMS), "link": False, "source": None, "pi_ip": PI_IP,
    "cmd_port": COMMAND_PORT, "tlm_port": TELEMETRY_PORT, "tlm_hz": 0.0, "tlm_age": None, "last_cmd": None,
}
events: list[dict] = []
event_seq = 0
sequence = 0                                   # số thứ tự lệnh (giống udp_receiver.py)
tx_socket: socket.socket | None = None
last_tlm = 0.0
first_tlm = None
target_synced = False
rx_times: list[float] = []
last_push = 0.0
csv_w = csv_f = None
CSV_KEYS = ("source", "temp", "pressure", "altitude", "voltage", "battery", "roll", "pitch", "yaw", "gps_lat", "gps_lon")


class CmdError(Exception):
    pass


def wrap(a): return (a + 180) % 360 - 180


def diff(ax, a, b): return a - b if ax == "pitch" else wrap(a - b)


def num(src, key, lo=-math.inf, hi=math.inf):
    if key not in src or src[key] in (None, ""):
        raise CmdError(f"Thiếu tham số '{key}'")
    try:
        v = float(src[key])
    except (TypeError, ValueError):
        raise CmdError(f"'{key}' không phải số")
    if not math.isfinite(v) or not (lo <= v <= hi):
        raise CmdError(f"'{key}' phải nằm trong khoảng [{lo:g}, {hi:g}]")
    return v


class Manager:
    def __init__(self): self.conns: set[WebSocket] = set()

    async def broadcast(self, msg: dict):
        text = json.dumps(msg, ensure_ascii=False)
        for c in list(self.conns):
            try: await c.send_text(text)
            except Exception: self.conns.discard(c)


manager = Manager()
START_ID = f"{time.time():.0f}"


async def log_event(text, level="info"):
    global event_seq
    event_seq += 1
    now = datetime.now()
    ev = {"eid": f"{START_ID}-{event_seq}", "t": now.isoformat(timespec="seconds"),
          "ts": now.strftime("%H:%M:%S"), "level": level, "text": text}
    events.append(ev); del events[:-100]
    print(f"[tram] {text}", flush=True)
    await manager.broadcast({"type": "event", **ev})


# ---------------------------------------------------------------------------
# 2. GỬI LỆNH – build_packet / send_command giống udp_receiver.py
# ---------------------------------------------------------------------------
def build_packet(packet_type, roll=0.0, pitch=0.0, yaw=0.0):
    global sequence
    sequence = (sequence + 1) & 0xFFFFFFFF
    payload = struct.pack(
        "<HBBI10f",
        MAGIC, VERSION, packet_type, sequence,
        roll, pitch, yaw,
        0.0,  # Temperature
        0.0,  # Pressure
        0.0,  # Voltage
        0.0,  # RelativeAltitude
        0.0,  # Latitude
        0.0,  # Longitude
        0.0,  # RemainingEnergy
    )
    checksum = sum(payload) & 0xFFFFFFFF          # tổng 48 byte đầu
    return payload + struct.pack("<I", checksum), checksum


def send_command(packet_type, roll=0.0, pitch=0.0, yaw=0.0):
    """Trả về (thành công, checksum hoặc lỗi, seq) – giống udp_receiver.py."""
    try:
        packet, checksum = build_packet(packet_type, roll, pitch, yaw)
        tx_socket.sendto(packet, (PI_IP, COMMAND_PORT))
        return True, checksum, sequence
    except OSError as error:
        return False, str(error), sequence


def send_text_command(command: str):
    """Gửi nguyên lệnh ASCII tới thiết bị nhận lệnh text trên cổng UDP 5000."""
    try:
        packet = command.encode("ascii")
        tx_socket.sendto(packet, (PI_IP, COMMAND_PORT))
        return True, len(packet)
    except (OSError, UnicodeEncodeError) as error:
        return False, str(error)


async def send_text_commands(commands: list[str], label: str) -> str:
    seq = (sequence + 1) & 0xFFFFFFFF
    sent_bytes = 0
    for index, command in enumerate(commands):
        ok, result = send_text_command(command)
        if not ok:
            state["last_cmd"] = {
                "ok": False,
                "type": "TEXT COMMAND",
                "seq": seq,
                "sent_packets": index,
                "error": result,
                "ts": datetime.now().strftime("%H:%M:%S"),
            }
            raise CmdError(f"UDP ERROR: {result}")
        sent_bytes += result

    state["last_cmd"] = {
        "ok": True,
        "type": "TEXT COMMAND",
        "seq": seq,
        "checksum": None,
        "ts": datetime.now().strftime("%H:%M:%S"),
    }
    await log_event(f"Gửi lệnh: {' → '.join(commands)}")
    return f"TEXT_COMMAND SENT | {' → '.join(commands)} | {sent_bytes} bytes"


async def udp_send(packet_type, roll=0.0, pitch=0.0, yaw=0.0) -> str:
    ok, result, seq = send_command(packet_type, roll, pitch, yaw)
    name = TYPE_NAME.get(packet_type, str(packet_type))
    if not ok:
        state["last_cmd"] = {"ok": False, "type": name, "seq": seq, "error": result, "ts": datetime.now().strftime("%H:%M:%S")}
        raise CmdError(f"UDP ERROR: {result}")
    state["last_cmd"] = {"ok": True, "type": name, "seq": seq, "checksum": result,
                         "roll": roll, "pitch": pitch, "yaw": yaw, "ts": datetime.now().strftime("%H:%M:%S")}
    text = f"{name} SENT | Seq: {seq} | Checksum: {result}"
    if packet_type == TYPE_TARGET: text += f" | R:{roll:.2f} P:{pitch:.2f} Y:{yaw:.2f}"

    if packet_type == TYPE_CAM_CAPTURE:
        text = "Đã gửi lệnh chụp ảnh"

    return text

    return text


# ---------------------------------------------------------------------------
# 3. NHẬN TELEMETRY – CSV 10 trường trên cổng 5001, giống receive_telemetry()
# ---------------------------------------------------------------------------
def is_moving():
    return any(abs(diff(a, state["target"][a], state[a])) >= 0.5 for a in AXES)


def compute_alerts():
    s, p, out = state, state["params"], []
    if not s["link"]:
        out.append(f"Không nhận được telemetry UDP từ vệ tinh (cổng {TELEMETRY_PORT})")
        return out
    if s["battery"] is not None and s["battery"] < p["battery_low"]: out.append(f"Pin yếu (<{p['battery_low']:g}%)")
    if s["temp"] is not None and s["temp"] > p["temp_high"]: out.append(f"Nhiệt độ cao (>{p['temp_high']:g} °C)")
    if s["voltage"] is not None and s["voltage"] < p["voltage_low"]: out.append(f"Điện áp thấp (<{p['voltage_low']:g} V)")
    return out


def parse_telemetry(buffer: bytes):
    message = buffer.decode("utf-8").strip()
    fields = next(csv.reader([message]))
    if len(fields) != 10:
        raise ValueError("cần đúng 10 trường")
    values = [float(x) for x in fields]
    return dict(zip(TLM_FIELDS, values))


async def apply_tlm(t: dict, source: str):
    global last_tlm, first_tlm, target_synced, last_push
    s, now = state, time.time()
    was_link = s["link"]
    last_tlm = now
    if first_tlm is None: first_tlm = now
    rx_times.append(now)
    while rx_times and now - rx_times[0] > 5: rx_times.pop(0)

    # The Pi sends battery percentage in the voltage field and voltage in the energy field.
    s.update(temp=round(t["temperature"], 2), pressure=round(t["pressure"], 2), voltage=round(t["energy"], 2),
             altitude=round(t["altitude"], 2), gps_lat=t["latitude"], gps_lon=t["longitude"],
             battery=round(t["voltage"], 2), roll=round(t["roll"], 2), pitch=round(t["pitch"], 2), yaw=round(t["yaw"], 2),
             source=source, link=True, uptime=int(now - first_tlm))
    if not target_synced:                         # lần đầu có dữ liệu: góc đích = góc hiện tại
        s["target"] = {a: s[a] for a in AXES}; target_synced = True
    was_moving = s["moving"]
    s["moving"] = is_moving()
    s["tlm_hz"] = round((len(rx_times) - 1) / (rx_times[-1] - rx_times[0]), 1) if len(rx_times) > 1 and rx_times[-1] > rx_times[0] else 0.0
    s["tlm_age"] = 0.0
    s["alerts"] = compute_alerts()

    if not was_link:
        await log_event(f"Đang nhận telemetry UDP từ {source}", "ok")
        if source != PI_IP:
            await log_event(f"Lưu ý: telemetry đến từ {source} nhưng lệnh đang gửi tới {PI_IP} (đặt SAT_HOST={source} nếu cần)", "warn")
    if was_moving and not s["moving"]: await log_event("Đã đạt tư thế mục tiêu", "ok")
    if csv_w:
        csv_w.writerow([datetime.now().isoformat(timespec="milliseconds")] + [s[k] for k in CSV_KEYS])
        csv_f.flush()
    if now - last_push >= 0.1 or not was_link:     # cập nhật giao diện tối đa 10 lần/giây
        last_push = now
        await manager.broadcast({"type": "telemetry", "data": s})

class CaptureAckProtocol(asyncio.DatagramProtocol):

    def datagram_received(self, data, addr):
        if addr[0] != PI_IP:
            return

        try:
            parts = data.decode("ascii").strip().split(",")

            if len(parts) != 3 or parts[0] != "CAM_ACK":
                return

            seq = int(parts[1])
            status = parts[2]

            if status not in ("RECEIVED", "SUCCESS", "FAILED"):
                return

        except (ValueError, UnicodeDecodeError):
            return

        # Kiem tra ACK co dung lenh GS vua gui khong
        last = state.get("last_cmd")

        if not last:
            return

        if last.get("type") != "CAM_CAPTURE":
            return

        if last.get("seq") != seq:
            return

        last["capture_ack"] = status

        asyncio.create_task(
            manager.broadcast({
                "type": "capture_ack",
                "seq": seq,
                "status": status
            })
        )

        state["camera_status"] = {
            "RECEIVED": "Pi da nhan lenh chup",
            "SUCCESS": "Pi da chup anh thanh cong",
            "FAILED": "Pi chup anh that bai"
        }[status]

        level = (
            "ok" if status == "SUCCESS"
            else "error" if status == "FAILED"
            else "info"
        )

        asyncio.create_task(
            log_event(f"CAM_CAPTURE Seq={seq}: {status}", level)
        )

        asyncio.create_task(
            manager.broadcast({"type": "telemetry", "data": state})
        )

# AES-256-GCM TELEMETRY DECRYPTION

@lru_cache(maxsize=1)
def load_telemetry_key():
    key_path = Path.home() / ".cam_image_key"

    key_hex = key_path.read_text(
        encoding="ascii"
    ).strip()

    master_key = bytes.fromhex(key_hex)

    if len(master_key) != 32:
        raise ValueError("Invalid AES-256 key")

    # Must match the HMAC derivation used on Raspberry Pi
    telemetry_key = hmac.new(
        master_key,
        b"cfs-telemetry-v1",
        hashlib.sha256
    ).digest()

    return telemetry_key


def decrypt_telemetry(messagehash):
    # TLM1 | 12-byte nonce | ciphertext | 16-byte GCM tag
    if len(messagehash) < 33:
        raise ValueError("Encrypted telemetry too short")

    if messagehash[:4] != b"TLM1":
        raise ValueError("Invalid encrypted telemetry header")

    nonce = messagehash[4:16]
    ciphertext_and_tag = messagehash[16:]

    aes = AESGCM(load_telemetry_key())

    message = aes.decrypt(
        nonce,
        ciphertext_and_tag,
        b"TLM1"
    )

    return message

class TelemetryProtocol(asyncio.DatagramProtocol):
    def __init__(self): self.bad = 0

    def datagram_received(self, data, addr):
        try:
            if not SIM_MODE:
                data = decrypt_telemetry(data)
            t = parse_telemetry(data)

        except (ValueError, OSError, InvalidTag) as exc:
            self.bad += 1

            if self.bad in (1, 10, 100) or self.bad % 1000 == 0:
                asyncio.ensure_future(
                    log_event(
                        f"Telemetry AES-GCM khong hop le tu {addr[0]}: "
                        f"{type(exc).__name__}",
                        "warn"
                    )
                )

            return
        asyncio.ensure_future(apply_tlm(t, addr[0]))

    def error_received(self, exc):
        print(f"[RX ERROR] UDP socket error: {exc}", flush=True)


async def watchdog_loop():
    """Không có telemetry quá LINK_TIMEOUT giây -> báo mất liên lạc."""
    while True:
        await asyncio.sleep(0.5)
        if last_tlm: state["tlm_age"] = round(time.time() - last_tlm, 1)
        if state["link"] and time.time() - last_tlm > LINK_TIMEOUT:
            state["link"], state["moving"], state["tlm_hz"] = False, False, 0.0
            state["alerts"] = compute_alerts()
            await log_event(f"Mất telemetry UDP (>{LINK_TIMEOUT:g} s không có gói nào)", "error")
            await manager.broadcast({"type": "telemetry", "data": state})
        elif not state["link"]:
            await manager.broadcast({"type": "telemetry", "data": state})


# ---------------------------------------------------------------------------
# 4. CAMERA (tùy chọn): đọc luồng MJPEG, giữ khung mới nhất để xem và chụp
# ---------------------------------------------------------------------------
def placeholder(text="NO SIGNAL") -> bytes:
    f = np.zeros((360, 640, 3), np.uint8)
    cv2.putText(f, text, (200, 190), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (90, 90, 90), 2)
    return cv2.imencode(".jpg", f)[1].tobytes()


NO_SIGNAL = placeholder()
cam = {"jpg": None, "t": 0.0}


async def camera_loop():
    if not CAM_URL:
        state["camera_status"] = "San sang gui lenh chup qua WiFi";
        return
    reported = False
    while True:
        try:
            async with httpx.AsyncClient(timeout=httpx.Timeout(5.0, read=10.0)) as c:
                async with c.stream("GET", CAM_URL) as r:
                    if r.status_code != 200: raise RuntimeError(f"HTTP {r.status_code}")
                    buf = b""
                    async for chunk in r.aiter_raw():
                        buf += chunk
                        a = buf.find(b"\xff\xd8")
                        b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                        while a >= 0 and b >= 0:
                            cam["jpg"], cam["t"] = buf[a:b + 2], time.time()
                            if not reported:
                                reported = True; state["camera_status"] = "Camera: có tín hiệu"
                                await log_event(f"Đã nhận hình ảnh camera từ {CAM_URL}", "ok")
                            buf = buf[b + 2:]
                            a = buf.find(b"\xff\xd8"); b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                        if len(buf) > 4_000_000: buf = b""
        except asyncio.CancelledError:
            raise
        except Exception as e:
            if reported or state["camera_status"].startswith("Chưa"):
                state["camera_status"] = f"Không có tín hiệu camera ({CAM_URL})"
                if reported: await log_event(f"Mất tín hiệu camera: {type(e).__name__}", "warn")
            reported = False
        await asyncio.sleep(2)


# ---------------------------------------------------------------------------
# 5. ỨNG DỤNG WEB
# ---------------------------------------------------------------------------
@asynccontextmanager
async def lifespan(app):
    global csv_w, csv_f, tx_socket
    loop = asyncio.get_running_loop()
    tx_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        transport, _ = await loop.create_datagram_endpoint(TelemetryProtocol, local_addr=(HOST, TELEMETRY_PORT))
    except OSError as e:
        raise SystemExit(f"\n[LOI] Không mở được cổng UDP {TELEMETRY_PORT}: {e}\n"
                         f"      Có thể udp_receiver.py hoặc một trạm mặt đất khác đang chạy – hãy tắt nó trước.\n")
    # Mo cong UDP 5002 de nhan ACK tu Pi
    ack_transport, _ = await loop.create_datagram_endpoint(
        CaptureAckProtocol,
        local_addr=(HOST, ACK_PORT)
    )
    csv_f = open(LOG_DIR / f"telemetry_{datetime.now():%Y%m%d_%H%M%S}.csv", "w", newline="", encoding="utf-8")
    csv_w = csv.writer(csv_f)
    csv_w.writerow(["time", *CSV_KEYS])
    state["alerts"] = compute_alerts()
    print("====================================", flush=True)
    print(" TRAM MAT DAT (UDP) DA KHOI DONG", flush=True)
    print(f" Lenh gui toi      : {PI_IP}:{COMMAND_PORT}", flush=True)
    print(f" Nghe telemetry    : {HOST}:{TELEMETRY_PORT}", flush=True)
    print(f" Camera            : {CAM_URL or '(khong dung)'}", flush=True)
    print("====================================", flush=True)

    rx_proc = None
    if not SIM_MODE:
        # Tu dong khoi dong bo nhan anh AES-256-GCM
        rx_proc = await asyncio.create_subprocess_exec(
            sys.executable,
            "-u",
            str(BASE / "image_rx.py"),
            "--host", "0.0.0.0",
            "--port", "5003",
            "--pi", PI_IP,
            "--output", str(CAP_DIR),
            cwd=str(BASE),
        )

        await asyncio.sleep(0.5)

        if rx_proc.returncode is not None:
            raise RuntimeError(
                f"image_rx.py stopped with code {rx_proc.returncode}"
            )

        print("[GS] Image RX started on UDP 5003", flush=True)

    tasks = [asyncio.create_task(f()) for f in (watchdog_loop, camera_loop)]
    yield
    for t in tasks: t.cancel()
    if rx_proc is not None and rx_proc.returncode is None:
        rx_proc.terminate()
        await rx_proc.wait()
    # Dong cong ACK khi tat GS
    ack_transport.close()

    transport.close(); tx_socket.close(); csv_f.close()


app = FastAPI(lifespan=lifespan)
app.mount("/static", StaticFiles(directory=BASE / "static"), name="static")
app.mount("/captures", StaticFiles(directory=CAP_DIR), name="captures")

# Cho phep giao dien GS truy cap anh JPEG da nhan
app.mount(
    "/captures",
    StaticFiles(directory=CAP_DIR),
    name="captures"
)


# API lay danh sach anh JPEG moi nhat
@app.get("/api/received-images")
def get_received_images():
    images = sorted(
        CAP_DIR.glob("capture_received_*.jpg"),
        key=lambda p: p.stat().st_mtime,
        reverse=True
    )[:20]

    return {
        "images": [
            {
                "name": image.name,
                "url": f"/captures/{image.name}"
            }
            for image in images
        ]
    }


@app.get("/video_feed")
async def video_feed():
    async def gen():
        last = None
        while True:
            fresh = cam["jpg"] is not None and time.time() - cam["t"] < 3
            jpg = cam["jpg"] if fresh else NO_SIGNAL
            if jpg is not last or not fresh:
                yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n"
                last = jpg
            await asyncio.sleep(0.04 if fresh else 1.0)
    return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame")


@app.get("/", response_class=HTMLResponse)
async def index():
    return HTMLResponse((BASE / "templates" / "index.html").read_text(encoding="utf-8"))


def list_captures():
    return [f"/captures/{p.name}" for p in sorted(CAP_DIR.glob("*.jpg"))[-12:]][::-1]


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept(); manager.conns.add(ws)
    await ws.send_text(json.dumps({"type": "hello", "events": events[-100:], "captures": list_captures(),
                                   "limits": PARAM_LIMITS, "defaults": DEFAULT_PARAMS, "data": state}, ensure_ascii=False))
    try:
        while True:
            try:
                cmd = json.loads(await ws.receive_text())
                if not isinstance(cmd, dict): raise ValueError
            except (json.JSONDecodeError, ValueError):
                await ws.send_text(json.dumps({"type": "ack", "id": None, "ok": False, "text": "Lệnh không hợp lệ"})); continue
            if cmd.get("action") == "ping":
                await ws.send_text(json.dumps({"type": "pong", "t": cmd.get("t")})); continue
            asyncio.create_task(run_command(ws, cmd))
    except WebSocketDisconnect:
        pass
    finally:
        manager.conns.discard(ws)


async def run_command(ws, cmd):
    try:
        reply = {"ok": True, "text": await handle_command(cmd)}
    except CmdError as e:
        reply = {"ok": False, "text": str(e)}
    reply["last_cmd"] = state["last_cmd"]
    with suppress(Exception):
        await ws.send_text(json.dumps({"type": "ack", "id": cmd.get("id"), **reply}, ensure_ascii=False))


# ---------------------------------------------------------------------------
# 6. LỆNH TỪ GIAO DIỆN -> GÓI UDP
# ---------------------------------------------------------------------------
async def handle_command(cmd: dict) -> str:
    action, s = cmd.get("action"), state

    if action == "set_pid":
        enabled = cmd.get("enabled")
        if not isinstance(enabled, bool):
            raise CmdError("'enabled' của PID phải là true hoặc false")

        if enabled:
            axes = cmd.get("axes")
            if (
                not isinstance(axes, list)
                or len(axes) != 3
                or any(type(value) is not int or value not in (0, 1) for value in axes)
            ):
                raise CmdError("PID cần ba giá trị 0/1 theo thứ tự Roll, Pitch, Yaw")
            command = f"PID = {','.join(map(str, axes))}\\"
            label = "PID ON"
        else:
            command = "PID= 0,0,0\\"
            label = "PID OFF"

        return await send_text_commands([command], label)

    if action == "raw_command":
        command = str(cmd.get("command", "")).strip().upper()
        allowed = {
            "ZERO_YAW", "MODE,WORKING", "MODE,CHARGING", "ESTOP", "ESTOP_CLEAR",
            "CAL_GYRO", "CAL_MAG", "CAL_ACCEL_START", "CAL_ACCEL_CAPTURE", "CAL_ACCEL_CANCEL",
        }
        if command not in allowed:
            raise CmdError("Lệnh điều khiển không được hỗ trợ")

        return await send_text_commands(
            [f"{command}=0\\", f"{command}=1\\"],
            command,
        )

    if action == "set_attitude":
        roll = num(cmd, "roll", -180, 180)
        pitch = num(cmd, "pitch", -90, 90)
        yaw = num(cmd, "yaw", -180, 180)
        command = f"SET_ATTITUDE={roll:.2f},{pitch:.2f},{yaw:.2f}\\"
        return await send_text_commands([command], "SET_ATTITUDE")

    if action == "calibrate":
        ptype = CALIB_TYPES.get(cmd.get("sensor"))
        if ptype is None: raise CmdError("Trục hiệu chuẩn phải là Roll, Pitch hoặc Yaw")
        text = await udp_send(ptype)
        await log_event(f"Gửi lệnh calib {cmd['sensor']} (Seq {sequence})")
        return text

    if action == "set_orientation":
        tgt = s["target"]
        if cmd.get("stop"):                       # dừng tại chỗ = đặt góc đích bằng góc hiện tại
            new = {a: s[a] for a in AXES}
            text = await udp_send(TYPE_TARGET, new["roll"], new["pitch"], new["yaw"])
            tgt.update(new); await log_event("Dừng xoay: góc đích = góc hiện tại", "warn"); return text
        if cmd.get("reset"):
            text = await udp_send(TYPE_TARGET, 0.0, 0.0, 0.0)
            tgt.update(roll=0.0, pitch=0.0, yaw=0.0); await log_event("Đưa tư thế về 0°"); return text
        mode = cmd.get("mode", "delta")
        if mode not in ("delta", "absolute"): raise CmdError("Kiểu lệnh phải là 'delta' hoặc 'absolute'")
        new, notes = dict(tgt), []
        for ax in AXES:
            if ax not in cmd or cmd[ax] in (None, ""): continue
            if mode == "delta":
                v = num(cmd, ax, -360, 360)
                if v == 0: continue
                val = tgt[ax] + v
            else:
                val = num(cmd, ax, -90 if ax == "pitch" else -180, 90 if ax == "pitch" else 180)
            if ax == "pitch":
                if abs(val) > 90: notes.append("Pitch bị giới hạn ±90°")
                val = max(-90.0, min(90.0, val))
            else: val = wrap(val)
            new[ax] = round(val, 2); notes.append(f"{ax.capitalize()} → {new[ax]:g}°")
        if not notes: raise CmdError("Không có góc nào để xoay (để trống hoặc bằng 0)")
        # Gói TARGET luôn mang đủ 3 góc TUYỆT ĐỐI (trục không đổi giữ góc đích cũ)
        text = await udp_send(TYPE_TARGET, new["roll"], new["pitch"], new["yaw"])
        tgt.update(new)
        await log_event("Xoay: " + " · ".join(notes)); return text

    if action == "capture_image":
        # Gui lenh chup anh toi Raspberry Pi qua UDP
        result = await udp_send(TYPE_CAM_CAPTURE)

        s["camera_status"] = (
            "Da gui lenh chup anh toi Raspberry Pi"
        )

        await log_event(
            f"CAM_CAPTURE sent to {PI_IP}:{COMMAND_PORT} "
            f"(Seq {sequence})"
        )

        return result

    if action == "set_params":
        p = s["params"]
        if cmd.get("defaults"): new = dict(DEFAULT_PARAMS)
        else:
            new = cmd.get("params")
            if not isinstance(new, dict) or not new: raise CmdError("Thiếu 'params'")
            for k in new:
                if k not in PARAM_LIMITS: raise CmdError(f"Tham số không tồn tại: {k}")
                new[k] = num(new, k, *PARAM_LIMITS[k])
        for k, v in new.items(): p[k] = int(round(v)) if k in ("battery_low", "temp_high") else round(v, 2)
        s["alerts"] = compute_alerts()
        text = "Đã khôi phục ngưỡng mặc định" if cmd.get("defaults") else "Đã cập nhật " + ", ".join(f"{k}={p[k]:g}" for k in new)
        await log_event(text); return text

    if action == "set_mode":
        raise CmdError("Giao thức UDP chưa có lệnh đổi chế độ")

    raise CmdError(f"Lệnh không xác định: {action}")
