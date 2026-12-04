"""
GIẢ LẬP RASPBERRY PI theo giao thức UDP của udp_receiver.py – để chạy thử trạm mặt đất khi không có phần cứng.

  · Nghe lệnh trên cổng 5000: gói 52 byte "<HBBI10f" + checksum "<I" (MAGIC 0xCAFE)
  · Gửi telemetry CSV 10 trường tới <IP trạm>:5001 (mặc định 127.0.0.1; khi có lệnh đến thì gửi về IP đã gửi lệnh)

Chạy:  python tools/udp_pi_sim.py            (cùng máy với trạm mặt đất, đặt SAT_HOST=127.0.0.1)
"""
import argparse, math, os, random, socket, struct, time

ap = argparse.ArgumentParser()
ap.add_argument("--gcs", default=os.getenv("GCS_HOST", "127.0.0.1"), help="IP máy trạm mặt đất nhận telemetry")
ap.add_argument("--cmd-port", type=int, default=5000)
ap.add_argument("--tlm-port", type=int, default=5001)
ap.add_argument("--hz", type=float, default=10)
args = ap.parse_args()

MAGIC, VERSION = 0xCAFE, 1
NAMES = {1: "TARGET", 3: "CALIB ROLL", 4: "CALIB PITCH", 5: "CALIB YAW"}

rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rx.bind(("0.0.0.0", args.cmd_port)); rx.setblocking(False)
tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

gcs = args.gcs
att = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}
tgt = dict(att)
t0 = time.time()
print(f"[SIM PI] Nghe lệnh :{args.cmd_port} · gửi telemetry tới {gcs}:{args.tlm_port} ({args.hz:g} Hz)")

while True:
    while True:                                   # đọc hết lệnh đang chờ
        try:
            data, addr = rx.recvfrom(256)
        except BlockingIOError:
            break
        if len(data) != 52:
            print(f"[SIM PI] Bỏ qua gói {len(data)} byte từ {addr[0]}"); continue
        magic, ver, ptype, seq, r, p, y, *_ = struct.unpack("<HBBI10f", data[:48])
        (cs,) = struct.unpack("<I", data[48:])
        ok = magic == MAGIC and ver == VERSION and cs == (sum(data[:48]) & 0xFFFFFFFF)
        print(f"[SIM PI] {NAMES.get(ptype, ptype)} seq={seq} R={r:.2f} P={p:.2f} Y={y:.2f} checksum={'OK' if ok else 'SAI'}")
        if not ok: continue
        gcs = addr[0]
        if ptype == 1: tgt.update(roll=r, pitch=p, yaw=y)

    dt = 1 / args.hz
    for a in att:                                 # xoay dần về góc đích, 20°/s
        d = tgt[a] - att[a]
        if a != "pitch": d = (d + 180) % 360 - 180
        att[a] += max(-20 * dt, min(20 * dt, d))
        if a != "pitch": att[a] = (att[a] + 180) % 360 - 180
    t = time.time() - t0
    fields = [26 + 2 * math.sin(t / 20) + random.uniform(-.05, .05), 1013.2 + math.sin(t / 30),
              att["roll"], att["pitch"], att["yaw"], 11.6 + 0.4 * math.sin(t / 60), 1.5 * math.sin(t / 15),
              21.028511, 105.854201, 75 + 10 * math.sin(t / 60)]
    tx.sendto(",".join(f"{v:.6f}" for v in fields).encode(), (gcs, args.tlm_port))
    time.sleep(dt)
