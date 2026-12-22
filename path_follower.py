#!/usr/bin/env python3
"""
path_follower.py  (versi RViz)
Path following (pure pursuit) + penghindaran rintangan + FOTO BOX + tampilan RViz2.

Alur tugas:
  1. Dari kotak start, robot mengikuti jalur aman (menjauhi bola & box)
  2. Dekat BOX BIRU : berhenti -> menghadap box -> foto -> kembali menghadap jalur
  3. Dekat BOX HIJAU: berhenti -> menghadap box -> foto -> kembali menghadap jalur
  4. Lanjut sampai FINISH (kotak start) lalu berhenti
Foto disimpan di folder  foto/  (di samping file ini).

Untuk RViz2 (Fixed Frame = map) script ini mengirim:
  /viz/path_base   jalur asli (kuning)
  /viz/path_plan   jalur aman hasil planner (hijau)
  /viz/obstacles   bola, box, dan titik foto
  /viz/robot       badan robot + arah + status
  /viz/trail       jejak yang sudah dilewati robot (biru)

Butuh bridge: /cmd_vel, /odom, dan /camera/image
Jalankan:
    python3 path_follower.py
"""
import json
import math
import os
import struct
import time
import zlib

import numpy as np


# ======================================================================
#  Bagian murni (tanpa ROS) supaya mudah dites
# ======================================================================
def resample(path, ds):
    path = np.asarray(path, float)
    seg = np.hypot(*np.diff(path, axis=0).T)
    keep = np.concatenate([[True], seg > 1e-9])
    path = path[keep]
    seg = np.hypot(*np.diff(path, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    n = max(2, int(round(s[-1] / ds)) + 1)
    si = np.linspace(0.0, s[-1], n)
    return np.stack([np.interp(si, s, path[:, 0]), np.interp(si, s, path[:, 1])], axis=1)


def obstacle_clearance(Q, obstacles):
    """Jarak titik Q (M,2) ke PERMUKAAN rintangan terdekat (negatif = di dalam)."""
    best = np.full(len(Q), 1e9)
    for ob in obstacles:
        if ob["type"] == "circle":
            d = np.hypot(Q[:, 0] - ob["x"], Q[:, 1] - ob["y"]) - ob["r"]
        else:
            dx = np.abs(Q[:, 0] - ob["x"]) - ob["hx"]
            dy = np.abs(Q[:, 1] - ob["y"]) - ob["hy"]
            d = np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) + np.minimum(np.maximum(dx, dy), 0)
        best = np.minimum(best, d)
    return best


def plan_safe_path(base, obstacles, robot_r, margin=0.4, d_max=1.3, n_off=53,
                   max_slope=0.7, w_dev=1.0, w_obs=60.0, w_smooth=6.0, fix_len=2.0):
    """Geser jalur `base` ke samping agar menjauhi rintangan (dynamic programming)."""
    P = np.asarray(base, float)
    N = len(P)
    ds = float(np.mean(np.hypot(*np.diff(P, axis=0).T)))

    tang = np.gradient(P, axis=0)
    tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-9)
    k = np.ones(5) / 5.0
    for c in range(2):
        tang[:, c] = np.convolve(np.pad(tang[:, c], 2, mode="edge"), k, mode="valid")
    tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-9)
    nrm = np.stack([-tang[:, 1], tang[:, 0]], axis=1)

    offs = np.linspace(-d_max, d_max, n_off)
    Q = P[:, None, :] + offs[None, :, None] * nrm[:, None, :]
    clear = obstacle_clearance(Q.reshape(-1, 2), obstacles).reshape(N, n_off) - robot_r
    cost = (w_dev * offs[None, :] ** 2
            + w_obs * np.maximum(0.0, margin - clear) ** 2
            + 1e4 * (clear < 0.0))

    s_arc = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    k0 = n_off // 2
    fixed = (s_arc < fix_len) | (s_arc > s_arc[-1] - fix_len)
    mask = np.ones(n_off, bool)
    mask[k0] = False
    cost[np.ix_(fixed, mask)] = 1e9

    diff = (offs[:, None] - offs[None, :])
    trans = w_smooth * (diff / ds) ** 2
    trans[np.abs(diff) > max_slope * ds + 1e-9] = 1e9

    acc = np.zeros((N, n_off))
    back = np.zeros((N, n_off), int)
    acc[0] = cost[0]
    for i in range(1, N):
        tmp = acc[i - 1][None, :] + trans
        back[i] = np.argmin(tmp, axis=1)
        acc[i] = cost[i] + tmp[np.arange(n_off), back[i]]
    idx = np.zeros(N, int)
    idx[-1] = int(np.argmin(acc[-1]))
    for i in range(N - 1, 0, -1):
        idx[i - 1] = back[i, idx[i]]
    d = offs[idx]

    w = 9
    d = np.convolve(np.pad(d, w // 2, mode="edge"), np.ones(w) / w, mode="valid")
    d[fixed] *= 0.0
    d = np.convolve(np.pad(d, 2, mode="edge"), np.ones(5) / 5.0, mode="valid")
    d[s_arc < 0.5 * fix_len] = 0.0
    d[s_arc > s_arc[-1] - 0.5 * fix_len] = 0.0
    return P + d[:, None] * nrm, d


def plan_photo_tasks(path, targets, stand_off):
    """Titik PERTAMA pada jalur yang jaraknya <= stand_off dari pusat box
    = tempat robot berhenti untuk memotret. Diurutkan menurut urutan dilewati."""
    path = np.asarray(path, float)
    tasks = []
    for t in targets:
        d = np.hypot(path[:, 0] - t["x"], path[:, 1] - t["y"])
        ok = np.nonzero(d <= stand_off)[0]
        idx = int(ok[0]) if len(ok) else int(np.argmin(d))
        tasks.append({"name": t["name"], "idx": idx, "box": (t["x"], t["y"])})
    tasks.sort(key=lambda a: a["idx"])
    return tasks


def path_heading(path, i):
    a = path[max(0, i - 2)]
    b = path[min(len(path) - 1, i + 3)]
    return math.atan2(b[1] - a[1], b[0] - a[0])


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def turn_command(err, w_max=1.0, w_min=0.25, gain=1.5):
    w = gain * err
    mag = min(w_max, max(w_min, abs(w)))
    return math.copysign(mag, err)


def save_png(path, rgb):
    """Simpan array (H,W,3) uint8 sebagai PNG tanpa library tambahan."""
    rgb = np.ascontiguousarray(rgb, dtype=np.uint8)
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))

    def chunk(tag, data):
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    png = (b"\x89PNG\r\n\x1a\n"
           + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw, 6))
           + chunk(b"IEND", b""))
    with open(path, "wb") as f:
        f.write(png)


def color_fraction(rgb, name):
    """Perkiraan persentase piksel berwarna box di bagian tengah gambar."""
    h, w, _ = rgb.shape
    c = rgb[h // 4: 3 * h // 4, w // 4: 3 * w // 4].astype(int)
    r, g, b = c[..., 0], c[..., 1], c[..., 2]
    if name == "biru":
        m = (b > 120) & (b > r + 60) & (b > g + 50)
    elif name == "hijau":
        m = (g > 100) & (g > r + 50) & (g > b + 50)
    else:
        return 0.0
    return 100.0 * float(m.mean())


class PurePursuit:
    """Pure pursuit untuk robot diff-drive, dengan opsi berhenti di titik tertentu."""

    def __init__(self, path, v_max, lookahead, w_max, goal_tol, curve_slow=3.0, unit=1.0):
        self.P = np.asarray(path, float)
        seg = np.hypot(*np.diff(self.P, axis=0).T)
        self.s = np.concatenate([[0.0], np.cumsum(seg)])
        self.total = self.s[-1]
        self.v_max = v_max
        self.Ld = lookahead
        self.w_max = w_max
        self.goal_tol = goal_tol
        self.curve_slow = curve_slow
        self.unit = unit
        self.i0 = 0
        self.done = False

    def reset(self):
        self.i0 = 0
        self.done = False

    def _nearest(self, x, y):
        lo = max(0, self.i0 - 5)
        hi = min(len(self.P), self.i0 + 120)
        seg = self.P[lo:hi]
        d = np.hypot(seg[:, 0] - x, seg[:, 1] - y)
        j = lo + int(np.argmin(d))
        self.i0 = max(self.i0, j)
        return self.i0, float(np.hypot(*(self.P[self.i0] - (x, y))))

    def target(self, i, Ld, s_max):
        s_t = min(self.s[i] + Ld, s_max)
        j = min(int(np.searchsorted(self.s, s_t)), len(self.P) - 1)
        return self.P[j]

    def step(self, x, y, yaw, stop_index=None):
        """Return (v, w, info). Kalau stop_index diberikan, robot melambat dan
        berhenti di titik itu (info['arrived'] = True)."""
        i, cte = self._nearest(x, y)
        info = {"progress": self.s[i] / self.total, "cte": cte, "arrived": False}

        if stop_index is None:
            remaining = self.total - self.s[i]
            dist_end = float(np.hypot(*(self.P[-1] - (x, y))))
            if self.done or (remaining < 3 * self.Ld and dist_end < self.goal_tol):
                self.done = True
                info["status"] = "SELESAI"
                return 0.0, 0.0, info
            end = len(self.P) - 1
        else:
            end = min(int(stop_index), len(self.P) - 1)
            remaining = self.s[end] - self.s[i]
            dist_end = float(np.hypot(*(self.P[end] - (x, y))))
            if i >= end or dist_end < 0.25 * self.unit:
                info["arrived"] = True
                info["status"] = "TIBA di titik foto"
                return 0.0, 0.0, info
        s_max = self.s[end]

        tx, ty = self.target(i, self.Ld, s_max)
        dx, dy = tx - x, ty - y
        c, s_ = math.cos(yaw), math.sin(yaw)
        lx = c * dx + s_ * dy
        ly = -s_ * dx + c * dy
        d2 = lx * lx + ly * ly
        if lx < 0.0:
            info["status"] = "memutar ke arah jalur"
            return 0.0, math.copysign(self.w_max, ly if ly != 0 else 1.0), info

        kappa = 2.0 * ly / max(d2, 1e-9)
        v = self.v_max / (1.0 + self.curve_slow * abs(kappa) * self.unit)
        v = min(v, max(0.12 * self.v_max, 0.8 * max(remaining, 0.0)))
        w = v * kappa
        if abs(w) > self.w_max:
            v *= self.w_max / abs(w)
            w = math.copysign(self.w_max, w)
        info["status"] = "mengikuti jalur"
        return v, w, info


def min_clearance(x, y, yaw, obstacles, half_l, half_w, n=9):
    us = np.linspace(-half_l, half_l, n)
    vs = np.linspace(-half_w, half_w, n)
    U, V = np.meshgrid(us, vs)
    c, s = math.cos(yaw), math.sin(yaw)
    pts = np.stack([x + c * U.ravel() - s * V.ravel(),
                    y + s * U.ravel() + c * V.ravel()], axis=1)
    return float(obstacle_clearance(pts, obstacles).min())


def load_plan(data_file, avoid=True, margin=0.4, d_max=1.3):
    """Baca track_data.json -> (data, jalur_asli, jalur_aman, offset), satuan meter."""
    with open(data_file) as f:
        data = json.load(f)
    u = float(data["scale"])
    base = resample(np.array(data["path"]) / u, 0.15)
    obs = []
    for ob in data["obstacles"]:
        o = dict(ob)
        for k in ("x", "y", "r", "hx", "hy"):
            if k in o:
                o[k] = o[k] / u
        obs.append(o)
    rb = data["robot"]
    robot_r = 0.5 * (rb["half_width"] + math.hypot(rb["half_length"], rb["half_width"])) / u
    if avoid:
        path, offs = plan_safe_path(base, obs, robot_r, margin=margin, d_max=d_max)
    else:
        path, offs = base, np.zeros(len(base))
    return data, base * u, path * u, offs * u


# ======================================================================
#  Bagian ROS 2
# ======================================================================
FRAME = "map"          # Fixed Frame di RViz2
WARNA = {
    "merah": (0.9, 0.1, 0.1, 1.0), "hijau": (0.1, 0.8, 0.2, 1.0),
    "biru": (0.15, 0.3, 0.95, 1.0), "oranye": (0.95, 0.55, 0.1, 1.0),
    "putih": (1.0, 1.0, 1.0, 1.0), "kuning": (1.0, 0.9, 0.1, 1.0),
}


def main():
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from nav_msgs.msg import Odometry, Path
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from visualization_msgs.msg import Marker, MarkerArray
    try:
        from tf2_ros import StaticTransformBroadcaster
    except ImportError:
        StaticTransformBroadcaster = None

    class PathFollowerNode(Node):
        def __init__(self):
            super().__init__("path_follower")
            here = os.path.dirname(os.path.abspath(__file__))
            defaults = {
                "data_file": os.path.join(here, "track_data.json"),
                "foto_dir": os.path.join(here, "foto"),
                "speed": 1.0,        # kecepatan maks (satuan gambar / detik)
                "lookahead": 1.3,    # jarak pandang pure pursuit (satuan gambar)
                "w_max": 1.5,        # kecepatan putar maks saat mengikuti jalur (rad/s)
                "avoid": True,       # True = hindari bola & box
                "margin": 0.4,       # jarak aman ke rintangan (satuan gambar)
                "d_max": 1.3,        # geser maksimum dari jalur asli (satuan gambar)
                "goal_tol": 0.8,     # toleransi sampai finish (satuan gambar)
                "photo": True,       # True = berhenti & foto tiap box
                "stand_off": 2.0,    # jarak berhenti dari box (satuan gambar)
                "settle_time": 1.0,  # detik menunggu sebelum foto
                "viz": True,         # True = kirim tampilan ke RViz2
                "box_height": 0.8,   # tinggi box di RViz (satuan gambar), samakan dgn BOX_HEIGHT
            }
            for k, v in defaults.items():
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value

            self.data, self.base, self.path, offs = load_plan(
                g("data_file"), bool(g("avoid")), float(g("margin")), float(g("d_max")))
            self.u = float(self.data["scale"])
            u = self.u
            self.obstacles = self.data["obstacles"]
            self.half_l = self.data["robot"]["half_length"]
            self.half_w = self.data["robot"]["half_width"]
            self.pp = PurePursuit(self.path, g("speed") * u, g("lookahead") * u,
                                  g("w_max"), g("goal_tol") * u, unit=u)

            self.photo_on = bool(g("photo"))
            self.foto_dir = g("foto_dir")
            self.settle_time = float(g("settle_time"))
            self.tasks = plan_photo_tasks(self.path, self.data.get("targets", []),
                                          g("stand_off") * u) if self.photo_on else []
            self.task_i = 0
            self.state = "FOLLOW"
            self.state_t0 = 0.0
            self.stable = 0
            self.saved = []
            self.finish_logged = False

            st = self.data["start"]
            self.start = (st["x"], st["y"], st["yaw"])
            self.frame = None
            self.pose = None
            self.last_stamp = None
            self.done_pose = None
            self.min_clear = 1e9
            self.last_log = 0.0
            self.last_img = None
            self.img_count = 0
            self.img0 = 0

            # --- tampilan RViz2 ---
            self.viz_on = bool(g("viz"))
            self.box_h = float(g("box_height")) * u
            self.tick = 0
            self.trail = []
            if self.viz_on:
                self.pub_plan = self.create_publisher(Path, "/viz/path_plan", 5)
                self.pub_base = self.create_publisher(Path, "/viz/path_base", 5)
                self.pub_trail = self.create_publisher(Path, "/viz/trail", 5)
                self.pub_obs = self.create_publisher(MarkerArray, "/viz/obstacles", 5)
                self.pub_robot = self.create_publisher(MarkerArray, "/viz/robot", 5)
                self.tf_static = None
                if StaticTransformBroadcaster is not None:
                    try:
                        self.tf_static = StaticTransformBroadcaster(self)
                        t = TransformStamped()
                        t.header.stamp = self.get_clock().now().to_msg()
                        t.header.frame_id = FRAME
                        t.child_frame_id = "odom"
                        t.transform.rotation.w = 1.0
                        self.tf_static.sendTransform(t)
                    except Exception as e:  # tf tidak wajib
                        self.get_logger().warn(f"TF statis map->odom dilewati: {e}")

            self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.create_subscription(Odometry, "/odom", self.on_odom, 10)
            self.create_subscription(Image, "/camera/image", self.on_image, 5)
            self.create_timer(1.0 / 30.0, self.on_timer)
            urut = " -> ".join(t["name"] for t in self.tasks) or "(tanpa foto)"
            self.get_logger().info(
                f"Siap. jalur={len(self.path)} titik, rintangan={len(self.obstacles)}, "
                f"geser maks={np.abs(offs).max() / u:.2f} satuan, avoid={bool(g('avoid'))}. "
                f"Urutan foto: {urut} -> finish. "
                f"RViz2: Fixed Frame = {FRAME}, viz={self.viz_on}. Menunggu /odom ...")

        # ---------------------------------------------------------- input
        def on_image(self, msg):
            self.last_img = msg
            self.img_count += 1

        def reset(self, alasan):
            self.get_logger().info(f"Simulasi di-reset ({alasan}) -> mulai lagi dari awal jalur")
            self.pp.reset()
            self.frame = None
            self.pose = None
            self.done_pose = None
            self.min_clear = 1e9
            self.task_i = 0
            self.state = "FOLLOW"
            self.saved = []
            self.finish_logged = False
            self.trail = []

        def convert(self, msg):
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            sx, sy, syaw = self.start
            if self.frame is None:
                d_world = math.hypot(p.x - sx, p.y - sy)
                d_rel = math.hypot(p.x, p.y)
                self.frame = "world" if d_world <= d_rel else "relatif"
                self.get_logger().info(f"Odometri terdeteksi dalam frame: {self.frame}")
            if self.frame == "world":
                return (p.x, p.y, yaw)
            c, s = math.cos(syaw), math.sin(syaw)
            return (sx + c * p.x - s * p.y, sy + s * p.x + c * p.y, syaw + yaw)

        def on_odom(self, msg):
            u = self.u
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.last_stamp is not None and t < self.last_stamp - 1e-3:
                self.reset("waktu simulasi mundur")
            self.last_stamp = t

            new = self.convert(msg)
            if self.pose is not None and math.hypot(new[0] - self.pose[0],
                                                    new[1] - self.pose[1]) > 2.0 * u:
                self.reset("posisi robot melompat")
                new = self.convert(msg)
            if (self.pp.done and self.done_pose is not None and
                    math.hypot(new[0] - self.done_pose[0], new[1] - self.done_pose[1])
                    > max(0.5 * u, 0.2)):
                self.reset("robot dipindahkan setelah selesai")
                new = self.convert(msg)
            self.pose = new

        # ---------------------------------------------------------- foto
        def take_photo(self, name):
            msg = self.last_img
            if msg is None:
                return None
            if msg.encoding not in ("rgb8", "bgr8"):
                self.get_logger().error(f"Encoding gambar {msg.encoding} tidak didukung")
                return None
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
            img = img[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
            if msg.encoding == "bgr8":
                img = img[..., ::-1]
            os.makedirs(self.foto_dir, exist_ok=True)
            path = os.path.join(self.foto_dir, f"foto_box_{name}.png")
            save_png(path, img)
            return path, color_fraction(img, name)

        # ---------------------------------------------------------- RViz2
        def _stamp(self):
            return self.get_clock().now().to_msg()

        def make_path(self, pts):
            msg = Path()
            msg.header.frame_id = FRAME
            msg.header.stamp = self._stamp()
            for x, y in pts:
                ps = PoseStamped()
                ps.header.frame_id = FRAME
                ps.pose.position.x = float(x)
                ps.pose.position.y = float(y)
                ps.pose.orientation.w = 1.0
                msg.poses.append(ps)
            return msg

        def make_marker(self, ns, mid, mtype, x, y, z, sx, sy, sz, warna, yaw=0.0, text=""):
            m = Marker()
            m.header.frame_id = FRAME
            m.header.stamp = self._stamp()
            m.ns = ns
            m.id = int(mid)
            m.type = mtype
            m.action = Marker.ADD
            m.pose.position.x = float(x)
            m.pose.position.y = float(y)
            m.pose.position.z = float(z)
            m.pose.orientation.z = math.sin(yaw / 2.0)
            m.pose.orientation.w = math.cos(yaw / 2.0)
            m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
            r, g_, b, a = WARNA[warna]
            m.color.r, m.color.g, m.color.b, m.color.a = r, g_, b, a
            if text:
                m.text = text
            return m

        def publish_static_viz(self):
            u = self.u
            self.pub_plan.publish(self.make_path(self.path))
            self.pub_base.publish(self.make_path(self.base))
            arr = MarkerArray()
            for i, ob in enumerate(self.obstacles):
                nama = ob["name"]
                if ob["type"] == "circle":
                    warna = "merah" if "red" in nama else "hijau"
                    d = 2 * ob["r"]
                    arr.markers.append(self.make_marker(
                        "bola", i, Marker.SPHERE, ob["x"], ob["y"], ob["r"], d, d, d, warna))
                else:
                    warna = "biru" if "blue" in nama else "hijau"
                    arr.markers.append(self.make_marker(
                        "box", i, Marker.CUBE, ob["x"], ob["y"], self.box_h / 2,
                        2 * ob["hx"], 2 * ob["hy"], self.box_h, warna))
            for j, tk in enumerate(self.tasks):
                px, py = self.path[tk["idx"]]
                arr.markers.append(self.make_marker(
                    "titik_foto", j, Marker.CYLINDER, px, py, 0.01 * u,
                    0.6 * u, 0.6 * u, 0.02 * u, "kuning"))
                arr.markers.append(self.make_marker(
                    "label_foto", j, Marker.TEXT_VIEW_FACING, px, py, 0.9 * u,
                    0, 0, 0.45 * u, "putih", text=f"Foto box {tk['name']}"))
            self.pub_obs.publish(arr)

        def publish_robot_viz(self, x, y, yaw, status, progress):
            u = self.u
            arr = MarkerArray()
            arr.markers.append(self.make_marker(
                "robot", 0, Marker.CUBE, x, y, 0.12 * u + 0.125 * u,
                2 * self.half_l, 2 * self.half_w, 0.25 * u, "oranye", yaw))
            arr.markers.append(self.make_marker(
                "arah", 1, Marker.ARROW, x, y, 0.45 * u, 1.0 * u, 0.12 * u, 0.12 * u,
                "putih", yaw))
            arr.markers.append(self.make_marker(
                "status", 2, Marker.TEXT_VIEW_FACING, x, y, 1.3 * u, 0, 0, 0.45 * u,
                "putih", text=f"{status} {100 * progress:.0f}%"))
            self.pub_robot.publish(arr)
            if (not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1])
                    > 0.1 * u):
                self.trail.append((x, y))
                if len(self.trail) > 5000:
                    self.trail = self.trail[-5000:]
            self.pub_trail.publish(self.make_path(self.trail))

        # ---------------------------------------------------------- kontrol
        def turn(self, target_yaw, yaw, tol):
            err = wrap(target_yaw - yaw)
            if abs(err) < tol:
                self.stable += 1
                return 0.0, self.stable >= 5
            self.stable = 0
            return turn_command(err), False

        def goto(self, state):
            self.state = state
            self.state_t0 = time.monotonic()
            self.stable = 0

        def on_timer(self):
            if self.viz_on:
                self.tick += 1
                if self.tick % 30 == 1:                 # 1 Hz: jalur, rintangan
                    self.publish_static_viz()
            if self.pose is None:
                return
            x, y, yaw = self.pose
            u = self.u
            now = time.monotonic()
            v = w = 0.0
            status = self.state
            info = {"progress": self.pp.s[self.pp.i0] / self.pp.total, "cte": 0.0}

            if self.state == "FOLLOW":
                task = self.tasks[self.task_i] if self.task_i < len(self.tasks) else None
                v, w, info = self.pp.step(x, y, yaw, task["idx"] if task else None)
                status = info["status"]
                if info["arrived"]:
                    self.get_logger().info(f"Berhenti di dekat box {task['name']}, menghadap box ...")
                    self.goto("TURN_BOX")
                    v = w = 0.0

            elif self.state == "TURN_BOX":
                task = self.tasks[self.task_i]
                bx, by = task["box"]
                w, ok = self.turn(math.atan2(by - y, bx - x), yaw, 0.05)
                status = f"menghadap box {task['name']}"
                if ok:
                    self.img0 = self.img_count
                    self.goto("SETTLE")

            elif self.state == "SETTLE":
                task = self.tasks[self.task_i]
                status = f"menunggu gambar box {task['name']}"
                waited = now - self.state_t0
                fresh = self.img_count - self.img0
                if (waited >= self.settle_time and fresh >= 3) or waited > 8.0:
                    res = self.take_photo(task["name"]) if fresh >= 1 else None
                    if res is None:
                        self.get_logger().warn(
                            "Tidak ada gambar dari /camera/image. Pastikan bridge kamera aktif "
                            "dan world dibuat dengan ADD_CAMERA = True. Foto dilewati.")
                    else:
                        path, frac = res
                        self.saved.append(path)
                        self.get_logger().info(
                            f"FOTO box {task['name']} tersimpan: {path} "
                            f"(perkiraan piksel {task['name']} di tengah gambar: {frac:.0f}%)")
                    self.goto("TURN_BACK")

            elif self.state == "TURN_BACK":
                task = self.tasks[self.task_i]
                w, ok = self.turn(path_heading(self.path, task["idx"]), yaw, 0.08)
                status = "kembali menghadap jalur"
                if ok:
                    self.task_i += 1
                    self.goto("FOLLOW")

            cmd = Twist()
            cmd.linear.x = float(v)
            cmd.angular.z = float(w)
            self.pub.publish(cmd)
            if self.pp.done and self.done_pose is None:
                self.done_pose = (x, y)

            if self.viz_on and self.tick % 6 == 0:      # 5 Hz: robot & jejak
                self.publish_robot_viz(x, y, yaw, status, info["progress"])

            clr = min_clearance(x, y, yaw, self.obstacles, self.half_l, self.half_w)
            self.min_clear = min(self.min_clear, clr)
            if status == "SELESAI":
                if not self.finish_logged:
                    self.finish_logged = True
                    self.get_logger().info(
                        f"SELESAI | min jarak badan-rintangan={self.min_clear / u:.2f}. "
                        f"FINISH. Foto tersimpan: {self.saved if self.saved else 'tidak ada'}")
            elif now - self.last_log > 1.0:
                self.last_log = now
                self.get_logger().info(
                    f"{status} | progres={100 * info['progress']:.0f}% "
                    f"cte={info.get('cte', 0.0) / u:.2f} v={v / u:.2f} w={w:+.2f} "
                    f"jarak rintangan={clr / u:.2f} (min {self.min_clear / u:.2f})")

        def stop(self):
            self.pub.publish(Twist())

    rclpy.init()
    node = PathFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
