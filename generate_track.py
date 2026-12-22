#!/usr/bin/env python3
"""
generate_track.py  (versi PATH FOLLOWING)

Membuat dua file:
  1. lintasan.sdf     -> world Gazebo: arena + bola + box + robot 2 roda
  2. track_data.json  -> data jalur & rintangan, dibaca oleh path_follower.py

Perbedaan dengan versi sebelumnya:
  - TIDAK ada garis hitam (jalur hanya ada sebagai data/koordinat)
  - penanda biru & hijau menjadi BOX 3D
  - robot tanpa kamera, memakai odometri (plugin OdometryPublisher)

Cara pakai:
    python3 generate_track.py
    gz sim -r lintasan.sdf
"""
import json
import math

# ======================= KONFIGURASI =======================
SCALE = 1.0          # 1 satuan gambar = SCALE meter
                     # 1.0 -> arena 30 m x 30 m | 0.1 -> 3 m x 3 m
ARENA = "kiri"       # "kiri" | "kanan" (cermin) | "keduanya" (robot hanya di arena pertama)
BALL_RADIUS = 0.30   # radius bola (satuan gambar)
BALL_GAP = 0.6       # jarak bebas bola ke jalur referensi (satuan gambar)
BOX_HEIGHT = 0.8     # tinggi box biru/hijau (satuan gambar)
LINE_WIDTH = 0.35    # lebar jalur referensi (dipakai untuk menempatkan bola)
CENTER_ARENA = True  # True = titik tengah arena di (0,0) Gazebo | False = pojok kiri-bawah di (0,0)
SHOW_LINE = False    # True = gambar garis hitam (hanya untuk perbandingan)
ADD_CAMERA = True    # True = pasang kamera di depan robot (topik Gazebo: /camera/image)
RENDER_ENGINE = "ogre2"   # kalau Gazebo berat / gambar kamera hitam, coba "ogre"
CAMERA_FPS = 10      # 10 sudah cukup untuk foto dan lebih ringan saat di-bridge ke ROS
CAMERA_RES = (640, 480)
CURVE_SAMPLES = 4
OUTPUT = "lintasan.sdf"
DATA_OUTPUT = "track_data.json"
# ===========================================================

# --- Digitasi dari gambar (piksel) -> satuan gambar ---
PX0, PY0, PXPER = 73.0, 457.0, 369.0 / 30.0


def conv(px, py):
    return ((px - PX0) / PXPER, (PY0 - py) / PXPER)


# Titik tengah jalur (urutan dari gambar: ujung kanan-bawah -> mengelilingi -> atas kotak start)
PATH_PX = [
    (386, 432), (350, 438), (300, 439), (255, 432), (215, 420), (170, 408),
    (135, 396), (113, 372), (108, 340), (112, 305), (124, 268), (131, 235),
    (150, 208), (185, 188), (230, 180), (290, 181), (340, 183), (375, 196),
    (392, 218), (396, 248), (386, 275), (376, 300), (374, 322), (384, 342),
    (390, 362), (388, 392),
]
START_PX = (386, 428)     # posisi awal robot (kotak start)

BALLS_GREEN_PX = [
    (229, 162), (251, 162), (274, 162), (296, 162),
    (119, 230), (101, 272), (98, 311),
    (377, 259), (361, 297), (373, 337),
]
BALLS_RED_PX = [
    (229, 183), (251, 183), (274, 183), (296, 183),
    (141, 235), (122, 272), (120, 307),
    (399, 263), (383, 297), (395, 337),
]

# BOX 3D: (x, y, lebar_px, tinggi_px, warna)
BOXES_PX = [
    (138, 380, 20, 9, "blue"),
    (171, 417, 18, 8, "green"),
]
# Penanda start: papan datar (bukan box), supaya robot tidak menabrak saat muncul
START_PAD_PX = (386, 428, 22, 24, "blue")

COLORS = {
    "black": (0.02, 0.02, 0.02),
    "white": (0.95, 0.95, 0.95),
    "red": (0.9, 0.05, 0.05),
    "green": (0.05, 0.75, 0.1),
    "blue": (0.1, 0.25, 0.95),
    "orange": (0.95, 0.5, 0.05),
    "gray": (0.35, 0.35, 0.35),
}

# Ukuran robot (satuan gambar, dikali SCALE)
ROBOT = dict(L=1.0, W=0.6, H=0.25, R=0.2, WW=0.12, RC=0.06, GAP=0.12)


def material(c):
    r, g, b = COLORS[c]
    return (f"<material><ambient>{r} {g} {b} 1</ambient>"
            f"<diffuse>{r} {g} {b} 1</diffuse></material>")


def catmull_rom(pts, samples):
    p = [pts[0]] + list(pts) + [pts[-1]]
    out = []
    for i in range(1, len(p) - 2):
        p0, p1, p2, p3 = p[i - 1], p[i], p[i + 1], p[i + 2]
        for s in range(samples):
            t = s / samples
            t2, t3 = t * t, t * t * t
            x = 0.5 * ((2 * p1[0]) + (-p0[0] + p2[0]) * t +
                       (2 * p0[0] - 5 * p1[0] + 4 * p2[0] - p3[0]) * t2 +
                       (-p0[0] + 3 * p1[0] - 3 * p2[0] + p3[0]) * t3)
            y = 0.5 * ((2 * p1[1]) + (-p0[1] + p2[1]) * t +
                       (2 * p0[1] - 5 * p1[1] + 4 * p2[1] - p3[1]) * t2 +
                       (-p0[1] + 3 * p1[1] - 3 * p2[1] + p3[1]) * t3)
            out.append((x, y))
    out.append(tuple(pts[-1]))
    return out


def mirror(pt):
    return (60.0 - pt[0], pt[1])


ARENA_W = 60 if ARENA == "keduanya" else 30

# Geser seluruh arena supaya TITIK TENGAH LANTAI berada di (0, 0) world Gazebo.
# (satuan gambar; lantai berukuran ARENA_W x 30, pusatnya (ARENA_W/2, 15))
OX = ARENA_W / 2.0 if CENTER_ARENA else 0.0
OY = 15.0 if CENTER_ARENA else 0.0


def transforms():
    """Daftar transformasi titik (satuan gambar). Semua objek (bola, box, papan start,
    jalur, posisi awal robot) melewati fungsi ini, jadi pergeseran ke tengah cukup di sini."""
    if ARENA == "kiri":
        base = [lambda p: p]
    elif ARENA == "kanan":
        base = [lambda p: (30.0 - p[0], p[1])]
    else:
        base = [lambda p: p, mirror]
    return [(lambda p, f=f: (f(p)[0] - OX, f(p)[1] - OY)) for f in base]


def nearest_on_path(path, c):
    best, best_d = None, 1e9
    for (x1, y1), (x2, y2) in zip(path[:-1], path[1:]):
        dx, dy = x2 - x1, y2 - y1
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((c[0] - x1) * dx + (c[1] - y1) * dy) / L2))
        px, py = x1 + t * dx, y1 + t * dy
        d = math.hypot(c[0] - px, c[1] - py)
        if d < best_d:
            best, best_d = (px, py), d
    return best, best_d


def push_ball(path, c, hint=None):
    min_d = LINE_WIDTH / 2 + BALL_RADIUS + BALL_GAP
    (nx, ny), d = nearest_on_path(path, c)
    if d >= min_d:
        return c
    if hint is not None and d < 0.3:
        ux, uy = hint
    else:
        ux, uy = (c[0] - nx) / d, (c[1] - ny) / d
    return (nx + ux * min_d, ny + uy * min_d)


# ---------------------------------------------------------------- SDF helpers
def visual(name, x, y, z, yaw, geom, color, collision=False):
    pose = f"<pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}</pose>"
    col = (f"<collision name='{name}_c'>{pose}{geom}</collision>" if collision else "")
    return f"{col}<visual name='{name}'>{pose}{geom}{material(color)}</visual>"


def model(name, content):
    return (f"\n    <model name='{name}'><static>true</static>"
            f"<link name='link'>{content}</link></model>")


def box_geom(a, b, c):
    return f"<geometry><box><size>{a:.5f} {b:.5f} {c:.5f}</size></box></geometry>"


def build_world():
    """Return (sdf_models, obstacles_json, targets_foto)."""
    s = SCALE
    out = []
    obstacles = []
    targets = []

    # --- lantai ---
    out.append(model("lantai_arena", visual(
        "lantai", (ARENA_W / 2.0 - OX) * s, (15.0 - OY) * s, 0.005, 0,
        box_geom(ARENA_W * s, 30 * s, 0.01), "white", True)))

    # --- jalur referensi (digunakan menempatkan bola) ---
    smooth = catmull_rom([conv(*p) for p in PATH_PX], CURVE_SAMPLES)

    # --- garis hitam (opsional) ---
    if SHOW_LINE:
        parts = []
        n = 0
        for tf in transforms():
            pts = [tf(p) for p in smooth]
            for i in range(len(pts) - 1):
                (x1, y1), (x2, y2) = pts[i], pts[i + 1]
                dx, dy = (x2 - x1) * s, (y2 - y1) * s
                length = math.hypot(dx, dy) * 1.12
                if length < 1e-6:
                    continue
                parts.append(visual(f"g{n}", (x1 + x2) / 2 * s, (y1 + y2) / 2 * s, 0.011,
                                    math.atan2(dy, dx),
                                    box_geom(length, LINE_WIDTH * s, 0.002), "black"))
                n += 1
        out.append(model("garis_hitam", "".join(parts)))

    # --- bola (rintangan, ada collision) ---
    r = BALL_RADIUS * s
    bg = f"<geometry><sphere><radius>{r:.5f}</radius></sphere></geometry>"
    parts = []
    n = 0
    for color, plist in (("green", BALLS_GREEN_PX), ("red", BALLS_RED_PX)):
        for idx, p in enumerate(plist):
            if idx < 4:
                hint = (0.0, 1.0) if color == "green" else (0.0, -1.0)
            elif color == "red" and idx in (4, 5, 6):
                hint = (1.0, 0.0)
            else:
                hint = None
            c = push_ball(smooth, conv(*p), hint)
            for q in [tf(c) for tf in transforms()]:
                parts.append(visual(f"b{n}_{color}", q[0] * s, q[1] * s, 0.01 + r, 0,
                                    bg, color, True))
                obstacles.append({"type": "circle", "name": f"bola_{color}_{n}",
                                  "x": q[0] * s, "y": q[1] * s, "r": r})
                n += 1
    out.append(model("bola_rintangan", "".join(parts)))

    # --- box 3D biru & hijau (rintangan, ada collision) ---
    parts = []
    n = 0
    h = BOX_HEIGHT * s
    nama = {"blue": "biru", "green": "hijau"}
    for (px, py, wpx, hpx, col) in BOXES_PX:
        c = conv(px, py)
        w, d = wpx / PXPER * s, hpx / PXPER * s
        for k, q in enumerate([tf(c) for tf in transforms()]):
            parts.append(visual(f"box{n}_{col}", q[0] * s, q[1] * s, 0.01 + h / 2, 0,
                                box_geom(w, d, h), col, True))
            obstacles.append({"type": "box", "name": f"box_{col}_{n}",
                              "x": q[0] * s, "y": q[1] * s, "hx": w / 2, "hy": d / 2})
            if k == 0:   # target foto hanya untuk arena tempat robot berada
                targets.append({"name": nama.get(col, col),
                                "x": q[0] * s, "y": q[1] * s})
            n += 1
    out.append(model("box_rintangan", "".join(parts)))

    # --- papan start (datar) ---
    px, py, wpx, hpx, col = START_PAD_PX
    c = conv(px, py)
    parts = []
    for i, q in enumerate([tf(c) for tf in transforms()]):
        parts.append(visual(f"start{i}", q[0] * s, q[1] * s, 0.011, 0,
                            box_geom(wpx / PXPER * s, hpx / PXPER * s, 0.002), col))
    out.append(model("papan_start", "".join(parts)))

    return "".join(out), obstacles, targets


# ---------------------------------------------------------------- robot
def robot_sdf(start_xy):
    s = SCALE
    L, W, H = ROBOT["L"] * s, ROBOT["W"] * s, ROBOT["H"] * s
    R, WW, RC, GAP = ROBOT["R"] * s, ROBOT["WW"] * s, ROBOT["RC"] * s, ROBOT["GAP"] * s
    track = W + WW
    M, MW = 2.0, 0.3
    sx, sy = start_xy

    def inertial(m, ixx, iyy, izz, pose=""):
        return (f"<inertial>{pose}<mass>{m}</mass><inertia><ixx>{ixx:.8f}</ixx>"
                f"<iyy>{iyy:.8f}</iyy><izz>{izz:.8f}</izz><ixy>0</ixy><ixz>0</ixz>"
                f"<iyz>0</iyz></inertia></inertial>")

    def vis(name, x, y, z, geom, color):
        return (f"<visual name='{name}'><pose>{x:.5f} {y:.5f} {z:.5f} 0 0 0</pose>"
                f"{geom}{material(color)}</visual>")

    ixx = M / 12 * (W * W + H * H)
    iyy = M / 12 * (L * L + H * H)
    izz = M / 12 * (L * L + W * W)
    zc = GAP + H / 2
    chassis = [
        "<link name='chassis'>",
        inertial(M, ixx, iyy, izz, f"<pose>0 0 {zc:.5f} 0 0 0</pose>"),
        f"<collision name='bodi_c'><pose>0 0 {zc:.5f} 0 0 0</pose>{box_geom(L, W, H)}</collision>",
        vis("bodi", 0, 0, zc, box_geom(L, W, H), "orange"),
        # penanda sisi depan (biru) supaya arah robot kelihatan
        vis("depan", 0.32 * s, 0, GAP + H + 0.004 * s, box_geom(0.25 * s, 0.4 * s, 0.008 * s), "blue"),
    ]
    sph = f"<geometry><sphere><radius>{RC:.5f}</radius></sphere></geometry>"
    for nm, cx in (("depan", 0.4 * s), ("belakang", -0.4 * s)):
        chassis.append(
            f"<collision name='caster_{nm}_c'><pose>{cx:.5f} 0 {RC:.5f} 0 0 0</pose>{sph}"
            f"<surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>")
        chassis.append(f"<visual name='caster_{nm}'><pose>{cx:.5f} 0 {RC:.5f} 0 0 0</pose>"
                       f"{sph}{material('gray')}</visual>")
    if ADD_CAMERA:
        # tiang + kotak kamera di bagian depan atas (visual), sensor menghadap ke depan
        cam_x, cam_z = 0.40 * s, GAP + H + 0.16 * s
        chassis.append(vis("tiang_kamera", cam_x - 0.04 * s, 0, GAP + H + 0.07 * s,
                           box_geom(0.04 * s, 0.04 * s, 0.14 * s), "gray"))
        chassis.append(vis("kotak_kamera", cam_x, 0, cam_z, box_geom(0.1 * s, 0.12 * s, 0.07 * s), "blue"))
        chassis.append(
            f"<sensor name='kamera_depan' type='camera'>"
            f"<pose>{cam_x + 0.06 * s:.5f} 0 {cam_z:.5f} 0 0.3 0</pose>"
            f"<always_on>true</always_on><update_rate>{CAMERA_FPS}</update_rate>"
            f"<topic>camera/image</topic>"
            f"<camera><horizontal_fov>1.4</horizontal_fov>"
            f"<image><width>{CAMERA_RES[0]}</width><height>{CAMERA_RES[1]}</height>"
            f"<format>R8G8B8</format></image>"
            f"<clip><near>{0.05 * s:.5f}</near><far>{80 * s:.5f}</far></clip></camera>"
            f"</sensor>")
    chassis.append("</link>")

    cxx = MW * (3 * R * R + WW * WW) / 12
    czz = MW * R * R / 2

    def wheel(name, y):
        cyl = (f"<geometry><cylinder><radius>{R:.5f}</radius>"
               f"<length>{WW:.5f}</length></cylinder></geometry>")
        return (f"<link name='{name}'><pose>0 {y:.5f} {R:.5f} -1.5707963 0 0</pose>"
                f"{inertial(MW, cxx, cxx, czz)}"
                f"<visual name='roda'>{cyl}{material('black')}</visual>"
                f"<visual name='jari'><geometry><box><size>{1.6 * R:.5f} {0.25 * R:.5f} "
                f"{WW * 1.05:.5f}</size></box></geometry>{material('white')}</visual>"
                f"<collision name='roda_c'>{cyl}<surface><friction><ode><mu>1.0</mu>"
                f"<mu2>1.0</mu2></ode></friction></surface></collision></link>")

    def joint(name, child):
        return (f"<joint name='{name}' type='revolute'><parent>chassis</parent>"
                f"<child>{child}</child><axis><xyz expressed_in='__model__'>0 1 0</xyz>"
                f"<limit><lower>-1.79769e+308</lower><upper>1.79769e+308</upper></limit>"
                f"</axis></joint>")

    return (f"\n    <model name='line_follower'>"
            f"<pose>{sx * s:.5f} {sy * s:.5f} 0.012 0 0 1.5707963</pose>"
            + "".join(chassis)
            + wheel("left_wheel", track / 2) + wheel("right_wheel", -track / 2)
            + joint("left_wheel_joint", "left_wheel")
            + joint("right_wheel_joint", "right_wheel")
            + "<plugin filename='gz-sim-diff-drive-system' name='gz::sim::systems::DiffDrive'>"
              "<left_joint>left_wheel_joint</left_joint>"
              "<right_joint>right_wheel_joint</right_joint>"
              f"<wheel_separation>{track:.5f}</wheel_separation>"
              f"<wheel_radius>{R:.5f}</wheel_radius>"
              "<topic>cmd_vel</topic>"
              "<odom_topic>model/line_follower/odometry_diffdrive</odom_topic>"
              "<tf_topic>model/line_follower/tf_diffdrive</tf_topic>"
              "</plugin>"
            + "<plugin filename='gz-sim-odometry-publisher-system' "
              "name='gz::sim::systems::OdometryPublisher'>"
              "<odom_frame>odom</odom_frame>"
              "<robot_base_frame>line_follower</robot_base_frame>"
              "<odom_publish_frequency>30</odom_publish_frequency>"
              "<odom_topic>odom</odom_topic>"
              "<dimensions>2</dimensions>"
              "</plugin>"
            + "</model>")


SDF = """<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="lintasan_world">

    <physics name="4ms" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
__SENSORS__
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -1</direction>
    </light>

    <model name="tanah">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
          <material><ambient>0.45 0.45 0.45 1</ambient><diffuse>0.45 0.45 0.45 1</diffuse></material>
        </visual>
      </link>
    </model>
%s
  </world>
</sdf>
"""


def build_route():
    """Jalur untuk robot: dari kotak start, naik ke sisi kanan, mengelilingi
    arena (berlawanan arah jarum jam), kembali ke kotak start."""
    pts = [conv(*START_PX)] + [conv(*p) for p in PATH_PX[::-1]]
    smooth = catmull_rom(pts, 14)
    tf = transforms()[0]
    return [tf(p) for p in smooth], tf(conv(*START_PX))


if __name__ == "__main__":
    world, obstacles, targets = build_world()
    route, start = build_route()

    sensors = (f"""    <plugin filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">
      <render_engine>{RENDER_ENGINE}</render_engine>
    </plugin>""" if ADD_CAMERA else "")
    with open(OUTPUT, "w") as f:
        f.write((SDF.replace("__SENSORS__", sensors)) % (world + robot_sdf(start)))

    s = SCALE
    data = {
        "scale": s,
        "arena": ARENA,
        "arena_size": [ARENA_W * s, 30 * s],                                  # lebar, tinggi (m)
        "arena_center": [(ARENA_W / 2.0 - OX) * s, (15.0 - OY) * s],           # pusat lantai (m)
        "start": {"x": start[0] * s, "y": start[1] * s, "yaw": math.pi / 2},
        "path": [[x * s, y * s] for x, y in route],
        "obstacles": obstacles,
        "targets": targets,
        "robot": {
            "half_length": ROBOT["L"] / 2 * s,
            "half_width": (ROBOT["W"] / 2 + ROBOT["WW"]) * s,   # termasuk roda
        },
    }
    with open(DATA_OUTPUT, "w") as f:
        json.dump(data, f)

    print(f"Selesai -> {OUTPUT} dan {DATA_OUTPUT}")
    print(f"Arena: {ARENA} | ukuran: {ARENA_W * s} m x {30 * s} m | "
          f"rintangan: {len(obstacles)} | titik jalur: {len(route)}")
    print("Jalankan bridge:  /cmd_vel dan /odom")
    if ADD_CAMERA:
        print("Kamera: topik Gazebo /camera/image (tampilkan lewat menu Image Display di Gazebo)")
