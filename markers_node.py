#!/usr/bin/env python3
"""
markers_node.py
Menampilkan isi arena di RViz: BOLA (merah & hijau), BOX (biru & hijau),
batas arena, jalur asli, dan jalur aman yang diikuti robot.

Data dibaca dari track_data.json (di samping file ini), jadi selalu sama
dengan world Gazebo hasil generate_track.py.

Topic keluaran : /arena_markers  (visualization_msgs/MarkerArray)
Frame marker   : odom            (samakan dengan Fixed Frame di RViz)

Jalankan (setelah Gazebo + bridge /odom jalan):
    python3 markers_node.py

Di RViz:  Add -> By topic -> /arena_markers -> MarkerArray

Parameter opsional (contoh):
    python3 markers_node.py --ros-args -p odom_frame:=world
      odom_frame : auto | world | relatif
                   world   = /odom memakai koordinat world Gazebo (sama dengan JSON)
                   relatif = /odom berpusat di posisi awal robot
                   auto    = ditebak dari pesan /odom pertama (sama seperti path_follower)
      box_height : tinggi box (satuan gambar), default 0.8 (sama dengan BOX_HEIGHT)
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

COLORS = {
    "green": (0.05, 0.75, 0.10),
    "red": (0.90, 0.05, 0.05),
    "blue": (0.10, 0.25, 0.95),
}
GRAY = (0.75, 0.75, 0.75)


def color_of(name):
    """Warna dari nama objek: bola_green_0, bola_red_10, box_blue_0, box_green_1, biru, hijau."""
    n = name.lower()
    for key, alias in (("green", "hijau"), ("red", "merah"), ("blue", "biru")):
        if key in n or alias in n:
            return COLORS[key]
    return GRAY


# ======================================================================
#  Bagian murni (tanpa ROS) supaya mudah dites
# ======================================================================
def detect_frame(px, py, start):
    """Tebak frame /odom dari posisi pertama (sama dengan path_follower)."""
    sx, sy, _ = start
    d_world = math.hypot(px - sx, py - sy)
    d_rel = math.hypot(px, py)
    return "world" if d_world <= d_rel else "relatif"


def world_to_frame(x, y, mode, start):
    """Koordinat world (JSON) -> koordinat di frame `odom`."""
    if mode == "world":
        return x, y
    sx, sy, syaw = start
    c, s = math.cos(syaw), math.sin(syaw)
    dx, dy = x - sx, y - sy
    return c * dx + s * dy, -s * dx + c * dy


def yaw_offset(mode, start):
    """Putaran yang harus ditambahkan pada yaw objek (box) di frame `odom`."""
    return 0.0 if mode == "world" else -start[2]


# ======================================================================
#  Bagian ROS 2
# ======================================================================
def main():
    import rclpy
    from geometry_msgs.msg import Point
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from visualization_msgs.msg import Marker, MarkerArray

    class ArenaMarkers(Node):
        def __init__(self):
            super().__init__("arena_markers")
            self.declare_parameter("data_file", os.path.join(HERE, "track_data.json"))
            self.declare_parameter("frame_id", "odom")
            self.declare_parameter("odom_frame", "auto")
            self.declare_parameter("box_height", 0.8)
            self.frame_id = self.get_parameter("frame_id").value
            mode = str(self.get_parameter("odom_frame").value).lower()

            with open(self.get_parameter("data_file").value) as f:
                self.data = json.load(f)
            st = self.data["start"]
            self.start = (st["x"], st["y"], st["yaw"])
            self.u = float(self.data["scale"])
            self.box_h = float(self.get_parameter("box_height").value) * self.u

            # jalur aman = jalur yang benar-benar diikuti path_follower (parameter default)
            self.raw_path = [tuple(p) for p in self.data["path"]]
            self.safe_path = None
            try:
                from path_follower import load_plan
                _, _, safe, _ = load_plan(self.get_parameter("data_file").value, True, 0.4, 1.3)
                self.safe_path = [tuple(p) for p in safe]
            except Exception as e:   # noqa: BLE001
                self.get_logger().warn(f"Jalur aman tidak bisa dihitung ({e}); hanya jalur asli ditampilkan.")

            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.pub = self.create_publisher(MarkerArray, "/arena_markers", qos)
            self.msg = None
            self.sub = None

            if mode in ("world", "relatif"):
                self.build(mode)
            else:
                self.sub = self.create_subscription(Odometry, "/odom", self.on_odom, 10)
                self.get_logger().info("Menunggu pesan /odom pertama untuk menentukan frame ...")
            self.create_timer(1.0, self.on_timer)

        # ------------------------------------------------------------
        def on_odom(self, msg):
            p = msg.pose.pose.position
            mode = detect_frame(p.x, p.y, self.start)
            self.destroy_subscription(self.sub)
            self.sub = None
            self.build(mode)

        def on_timer(self):
            if self.msg is not None:
                self.pub.publish(self.msg)

        # ------------------------------------------------------------
        def base(self, ns, mid, mtype):
            m = Marker()
            m.header.frame_id = self.frame_id          # stamp 0 = pakai transform terbaru
            m.ns = ns
            m.id = mid
            m.type = mtype
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        @staticmethod
        def rgba(m, c, a=1.0):
            m.color.r, m.color.g, m.color.b, m.color.a = c[0], c[1], c[2], a

        def line(self, ns, mid, pts, width, c, z, closed=False):
            m = self.base(ns, mid, Marker.LINE_STRIP)
            m.scale.x = width
            self.rgba(m, c)
            seq = list(pts) + ([pts[0]] if closed else [])
            for x, y in seq:
                fx, fy = world_to_frame(x, y, self.mode, self.start)
                m.points.append(Point(x=float(fx), y=float(fy), z=float(z)))
            return m

        def build(self, mode):
            self.mode = mode
            self.get_logger().info(f"Frame /odom dianggap: {mode}  (kalau posisi bola tidak pas, "
                                   f"jalankan ulang dengan -p odom_frame:=world atau relatif)")
            arr = MarkerArray()
            i = 0

            # --- bola & box (rintangan) ---
            for ob in self.data["obstacles"]:
                fx, fy = world_to_frame(ob["x"], ob["y"], mode, self.start)
                col = color_of(ob["name"])
                if ob["type"] == "circle":
                    r = ob["r"]
                    m = self.base("bola", i, Marker.SPHERE)
                    m.pose.position.x, m.pose.position.y, m.pose.position.z = fx, fy, r
                    m.scale.x = m.scale.y = m.scale.z = 2.0 * r
                else:
                    m = self.base("box", i, Marker.CUBE)
                    yaw = yaw_offset(mode, self.start)
                    m.pose.position.x, m.pose.position.y, m.pose.position.z = fx, fy, self.box_h / 2.0
                    m.pose.orientation.z = math.sin(yaw / 2.0)
                    m.pose.orientation.w = math.cos(yaw / 2.0)
                    m.scale.x, m.scale.y, m.scale.z = 2.0 * ob["hx"], 2.0 * ob["hy"], self.box_h
                self.rgba(m, col)
                arr.markers.append(m)
                i += 1

            # --- label tiap target foto ---
            for t in self.data.get("targets", []):
                fx, fy = world_to_frame(t["x"], t["y"], mode, self.start)
                m = self.base("label", i, Marker.TEXT_VIEW_FACING)
                m.pose.position.x, m.pose.position.y, m.pose.position.z = fx, fy, self.box_h + 0.6 * self.u
                m.scale.z = 0.6 * self.u
                m.text = f"FOTO {t['name'].upper()}"
                self.rgba(m, color_of(t["name"]))
                arr.markers.append(m)
                i += 1

            # --- batas arena ---
            if "arena_size" in self.data and "arena_center" in self.data:
                w, h = self.data["arena_size"]
                cx, cy = self.data["arena_center"]
                corners = [(cx - w / 2, cy - h / 2), (cx + w / 2, cy - h / 2),
                           (cx + w / 2, cy + h / 2), (cx - w / 2, cy + h / 2)]
                arr.markers.append(self.line("arena", i, corners, 0.1 * self.u, (1.0, 1.0, 1.0), 0.02, True))
                i += 1

            # --- jalur ---
            arr.markers.append(self.line("jalur_asli", i, self.raw_path, 0.05 * self.u, GRAY, 0.03))
            i += 1
            if self.safe_path is not None:
                arr.markers.append(self.line("jalur_aman", i, self.safe_path, 0.10 * self.u,
                                             (1.0, 0.85, 0.1), 0.05))
                i += 1

            self.msg = arr
            self.pub.publish(arr)
            self.get_logger().info(
                f"Marker dikirim ke /arena_markers: {len(arr.markers)} objek "
                f"(bola, box, label, batas arena, jalur). Add -> By topic -> /arena_markers -> MarkerArray")

    rclpy.init()
    node = ArenaMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
