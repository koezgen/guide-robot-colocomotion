"""Replay a recorded Spot guide trial in the MuJoCo twin and render an MP4.

What is data and what is not:
  * Spot's base position and heading  <- control.csv odometry (odom_x/y/yaw), in the trial frame
  * Handle elevation                  <- imu.csv filtered pitch x pitch_sign (from metadata.json)
  * Chosen speed / actual speed / state <- adaptation.csv
  * Spot's LEG motion is an illustrative trot paced by the measured distance, NOT logged joint angles.
  * Handle geometry is the photo-estimated model in spot_handle.xml (not measured CAD).

Usage (from spot-twin/):
  .venv\\Scripts\\python.exe replay_trial.py ..\\spot_imu_control\\sessions\\20261011_175956_715792_P01_T01
Options: --out FILE.mp4  --fps 30  --pre 2  --post 1.5  --width 1280 --height 720
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent

# ----------------------------------------------------------------- palette
INK, INK2, GRID, SURFACE = "#1f1f1f", "#6b6b6b", "#e4e4e4", "#ffffff"
SERIES1, SERIES2 = "#257de0", "#f47230"            # chosen speed / measured
STATE_COLORS = {"SPEED_UP": "#257de0", "SLOW_DOWN": "#f47230", "HOLD_SPEED": "#6b6b6b",
                "SPEED_LIMIT": "#0e3d7e", "STABILIZING": "#6b6b6b"}
STATE_TEXT = {"SPEED_UP": "SPEED UP", "SLOW_DOWN": "SLOW DOWN", "HOLD_SPEED": "HOLD",
              "SPEED_LIMIT": "SPEED LIMIT", "STABILIZING": "STABILIZING"}


# ----------------------------------------------------------------- data
def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def col(rows, key, default=np.nan):
    out = []
    for r in rows:
        v = r.get(key, "")
        try:
            out.append(float(v))
        except (TypeError, ValueError):
            out.append(default)
    return np.array(out)


class Trial:
    def __init__(self, session: Path):
        self.session = session
        self.meta = json.loads((session / "metadata.json").read_text())
        self.pitch_sign = float(self.meta["config"].get("pitch_sign", 1.0))
        outcome_path = session / "outcome.json"
        self.outcome = json.loads(outcome_path.read_text()) if outcome_path.exists() else {}

        events = read_csv(session / "events.csv")
        start = [e for e in events if e["event"] == "trial_start"]
        if not start:
            raise SystemExit("No trial_start event: this session never started moving.")
        self.t0 = float(start[0]["host_unix_s"])
        info = json.loads(start[0]["detail"])
        a = info["anchor_odom"]
        self.anchor = (a["x"], a["y"], a["yaw"])
        self.neutral_pitch = info["neutral"]["pitch"]
        stops = [float(e["host_unix_s"]) for e in events if e["event"] == "stop_requested"]

        c = read_csv(session / "control.csv")
        self.ct = col(c, "host_unix_s")
        ox, oy, oyaw = col(c, "odom_x"), col(c, "odom_y"), np.unwrap(col(c, "odom_yaw"))
        dx, dy = ox - self.anchor[0], oy - self.anchor[1]
        cy, sy = math.cos(-self.anchor[2]), math.sin(-self.anchor[2])
        self.x, self.y = cy * dx - sy * dy, sy * dx + cy * dy
        self.yaw = oyaw - self.anchor[2]

        i = read_csv(session / "imu.csv")
        it = col(i, "host_unix_s")
        ip = col(i, "filtered_pitch_rad")
        ok = np.isfinite(it) & np.isfinite(ip)
        self.it, self.ipitch = it[ok], ip[ok]

        ad = read_csv(session / "adaptation.csv")
        self.at = col(ad, "host_unix_s")
        self.aspeed = col(ad, "speed")
        self.aactual = col(ad, "actual_speed_mps")
        self.astate = [r["state"] for r in ad]

        self.t_end = stops[0] if stops else float(self.ct[-1])

    # elevation of the handle above horizontal (deg), + = raised toward the walker's hand
    def elevation_deg(self, t):
        return np.degrees(self.pitch_sign * np.interp(t, self.it, self.ipitch))

    def neutral_elevation_deg(self):
        return math.degrees(self.pitch_sign * self.neutral_pitch)

    def pose(self, t):
        return (float(np.interp(t, self.ct, self.x)), float(np.interp(t, self.ct, self.y)),
                float(np.interp(t, self.ct, self.yaw)))

    def state(self, t):
        if t < self.at[0]:
            return None
        k = int(np.searchsorted(self.at, t, side="right") - 1)
        return self.astate[k]


# ----------------------------------------------------------------- scene
def build_model(route_len: float):
    import mujoco
    tree = ET.parse(ROOT / "spot_handle.xml")
    root = tree.getroot()
    # meshes are relative to spot-twin/
    root.find("compiler").set("meshdir", str(ROOT / "assets"))
    root.find("compiler").set("texturedir", str(ROOT / "assets"))
    vis = root.find("visual")
    glob = vis.find("global") if vis.find("global") is not None else ET.SubElement(vis, "global")
    glob.set("offwidth", "1920"); glob.set("offheight", "1080")
    ET.SubElement(vis, "quality", shadowsize="4096")
    asset = root.find("asset")
    ET.SubElement(asset, "texture", name="sky", type="skybox", builtin="gradient",
                  rgb1="1 1 1", rgb2=".86 .89 .93", width="512", height="512")
    ET.SubElement(asset, "texture", name="floorgrid", type="2d", builtin="checker",
                  rgb1=".80 .82 .84", rgb2=".76 .78 .81", width="512", height="512")
    ET.SubElement(asset, "material", name="floormat", texture="floorgrid", texrepeat="1 1",
                  texuniform="true", reflectance="0")
    world = root.find("worldbody")
    for light in world.findall("light"):
        light.set("directional", "true")
    floor = world.find("geom[@name='handle_floor']")
    floor.set("pos", f"{route_len / 2:.3f} 0 0")
    floor.set("size", f"{route_len / 2 + 4:.3f} 4 .01")
    floor.set("material", "floormat"); floor.attrib.pop("rgba", None)
    # metre marks, start line and goal line (visual only)
    for m in range(0, int(route_len) + 1):
        major = m in (0, int(route_len))
        rgba = ("0.12 0.55 0.28 1" if m == 0 else "0.75 0.22 0.17 1") if major else "0.62 0.64 0.67 1"
        ET.SubElement(world, "geom", type="box", pos=f"{m} 0 0.001",
                      size=f"{0.015 if major else 0.006} {0.9 if major else 0.5} 0.001",
                      rgba=rgba, contype="0", conaffinity="0")
    for side in (-1, 1):
        ET.SubElement(world, "geom", type="box", pos=f"{route_len / 2} {side * 0.9} 0.001",
                      size=f"{route_len / 2} 0.008 0.001", rgba="0.70 0.72 0.75 1",
                      contype="0", conaffinity="0")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


LEGS = ("fl", "fr", "hl", "hr")
LEG_SIGN = (1, -1, -1, 1)          # diagonal pairs (fl+hr) / (fr+hl), as in walk.py


def set_pose(model, data, home, x, y, yaw, elevation_deg, gait_phase, gait_amp):
    import mujoco
    q = home.copy()
    q[0], q[1] = x, y
    q[3:7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    for i, (leg, sign) in enumerate(zip(LEGS, LEG_SIGN)):
        ph = gait_phase + (0 if sign == 1 else math.pi)
        q[model.joint(f"{leg}_hy").qposadr[0]] = home[7 + 3 * i + 1] + gait_amp * .16 * math.sin(ph)
        q[model.joint(f"{leg}_kn").qposadr[0]] = home[7 + 3 * i + 2] - gait_amp * .18 * max(0., math.cos(ph))
    # handle: rotate pivot about its local y; negative angle lifts the rear-pointing tube
    th = -math.radians(elevation_deg)
    a = model.joint("handle_ball_joint").qposadr[0]
    q[a:a + 4] = [math.cos(th / 2), 0, math.sin(th / 2), 0]
    for k in (1, 2):
        q[model.joint(f"extension_{k}").qposadr[0]] = 0.22          # telescoped out, as in walk.py
    data.qpos[:] = q
    mujoco.mj_forward(model, data)


# ----------------------------------------------------------------- plots
def plot_strip(trial: Trial, t_lo, t_hi, width, height):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10})
    dpi = 100
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(width / dpi, height / dpi), dpi=dpi)
    fig.patch.set_facecolor(SURFACE)
    rel = lambda t: t - trial.t0

    tt = np.linspace(t_lo, t_hi, 2000)
    a1.plot(rel(tt), trial.elevation_deg(tt), color=SERIES1, linewidth=2)
    ne = trial.neutral_elevation_deg()
    a1.axhline(ne, color=INK2, linewidth=1, linestyle="--")
    a1.annotate("neutral grip", (rel(t_hi), ne), xytext=(-4, 4), textcoords="offset points",
                fontsize=9, color=INK2, ha="right")
    a1.set_title("Handle elevation (deg)  · from handle IMU", loc="left", fontsize=10, color=INK)

    m = (trial.at >= t_lo) & (trial.at <= t_hi)
    a2.step(rel(trial.at[m]), trial.aspeed[m], where="post", color=SERIES1, linewidth=2, label="chosen speed limit")
    a2.plot(rel(trial.at[m]), trial.aactual[m], color=SERIES2, linewidth=1.6, label="measured speed")
    a2.set_title("Speed (m/s)", loc="left", fontsize=10, color=INK)
    a2.legend(frameon=False, fontsize=9, loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=2,
              labelcolor=INK, borderaxespad=0.1, handlelength=1.4)
    a2.set_ylim(bottom=0)

    for ax in (a1, a2):
        ax.set_xlim(rel(t_lo), rel(t_hi))
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color(INK2)
        ax.tick_params(colors=INK2, labelcolor=INK, labelsize=9)
        ax.grid(True, color=GRID, linewidth=.7)
        ax.set_axisbelow(True)
        ax.axvline(0, color=INK2, linewidth=.8)
        ax.set_xlabel("time from trial start (s)", fontsize=9, color=INK2)
    fig.tight_layout(pad=0.6, w_pad=2.0)
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
    axes_px = []
    for ax in (a1, a2):
        bb = ax.get_window_extent()
        x0 = ax.transData.transform((rel(t_lo), 0))[0]
        x1 = ax.transData.transform((rel(t_hi), 0))[0]
        axes_px.append((x0, x1, int(height - bb.y1), int(height - bb.y0)))
    plt.close(fig)
    return img, axes_px


# ----------------------------------------------------------------- overlay
def load_font(size, bold=False):
    from PIL import ImageFont
    for name in (("segoeuib.ttf", "arialbd.ttf") if bold else ("segoeui.ttf", "arial.ttf")):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


def hex_rgb(h):
    return tuple(int(h[i:i + 2], 16) for i in (1, 3, 5))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("session", type=Path)
    p.add_argument("--out", type=Path)
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--pre", type=float, default=2.0, help="seconds before trial start")
    p.add_argument("--post", type=float, default=1.5, help="seconds after stop")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--still", type=float, help="render one PNG at this trial time (s) instead of a video")
    args = p.parse_args()

    import imageio.v2 as imageio
    import mujoco
    from PIL import Image, ImageDraw

    trial = Trial(args.session)
    route_len = float(trial.meta["route"][-1]["x"]) if trial.meta.get("route") else 8.0
    model = build_model(route_len)
    data = mujoco.MjData(model)
    home = model.key("home").qpos.copy()

    W, H = args.width, args.height
    strip_h = int(H * 0.30)
    scene_h = H - strip_h
    renderer = mujoco.Renderer(model, scene_h, W)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation, cam.distance = 120.0, -12.0, 2.7

    t_lo, t_hi = trial.t0 - args.pre, trial.t_end + args.post
    strip, axes_px = plot_strip(trial, t_lo, t_hi, W, strip_h)
    f_big, f_mid, f_small = load_font(26, True), load_font(18), load_font(14)

    sid = trial.meta.get("participant_id", "?"), trial.meta.get("trial_id", "?")
    date = datetime.fromtimestamp(trial.t0, tz=timezone.utc).astimezone().strftime("%Y-%m-%d %H:%M")
    reason = trial.outcome.get("error") or trial.outcome.get("status") or ""
    reason = reason.split(";")[0]

    times = [trial.t0 + args.still] if args.still is not None else \
        np.arange(t_lo, t_hi, 1.0 / args.fps)
    out = args.out or ROOT / "replays" / f"{args.session.name}.mp4"
    out.parent.mkdir(parents=True, exist_ok=True)
    writer = None if args.still is not None else imageio.get_writer(
        out, fps=args.fps, codec="libx264", quality=8, macro_block_size=8)

    gait_phase, last_x, cam_x = 0.0, None, None
    for t in times:
        x, y, yaw = trial.pose(t)
        dist = math.hypot(x, y)
        v = 0.0 if last_x is None else math.hypot(x - last_x[0], y - last_x[1]) * args.fps
        gait_phase += (0 if last_x is None else math.hypot(x - last_x[0], y - last_x[1])) * 2 * math.pi / 0.40
        last_x = (x, y)
        amp = min(1.0, v / 0.25)
        elev = trial.elevation_deg(t) if t >= trial.it[0] else trial.neutral_elevation_deg()
        set_pose(model, data, home, x, y, yaw, float(elev), gait_phase, amp)

        cam_x = x if cam_x is None else cam_x + 0.08 * (x - cam_x)
        cam.lookat[:] = [cam_x - 0.35, y * 0.5, 0.50]
        renderer.update_scene(data, cam)
        scene = renderer.render()

        frame = np.empty((H, W, 3), np.uint8)
        frame[:scene_h] = scene
        frame[scene_h:] = strip
        for x0, x1, top, bot in axes_px:                       # time cursor
            cx = int(round(x0 + (t - t_lo) / (t_hi - t_lo) * (x1 - x0)))
            frame[scene_h + top:scene_h + bot, max(cx - 1, 0):cx + 1] = hex_rgb(INK)

        img = Image.fromarray(frame)
        dr = ImageDraw.Draw(img, "RGBA")
        dr.rectangle([0, 0, W, 64], fill=(255, 255, 255, 215))
        dr.text((20, 10), f"Spot guide trial replay · {sid[0]} {sid[1]} · {date}", font=f_mid, fill=INK)
        dr.text((20, 38), "Spot pose & handle angle from logs · leg motion illustrative · handle geometry estimated",
                font=f_small, fill=INK2)
        rel = t - trial.t0
        if rel < 0:
            phase, phase_col = "GRIP · neutral captured", INK2
        elif t <= trial.t_end:
            st = trial.state(t)
            phase, phase_col = STATE_TEXT.get(st, st or "MOVING"), STATE_COLORS.get(st, INK)
        else:
            phase, phase_col = f"STOPPED · {reason}", INK2
        stats = f"t = {rel:+5.1f} s    distance {dist:4.2f} m    handle {elev:+5.1f}°"
        sw = dr.textlength(stats, font=f_mid)
        dr.text((W - sw - 20, 10), stats, font=f_mid, fill=INK)
        dr.rounded_rectangle([20, scene_h - 52, 20 + dr.textlength(phase, font=f_big) + 28, scene_h - 12],
                             radius=8, fill=hex_rgb(phase_col) + (235,))
        dr.text((34, scene_h - 50), phase, font=f_big, fill=(255, 255, 255))

        if writer is None:
            png = out.with_suffix(".png")
            img.save(png)
            print(png)
        else:
            writer.append_data(np.asarray(img))
    if writer is not None:
        writer.close()
        print(f"{out}  ({len(times)} frames, {len(times) / args.fps:.1f} s)")


if __name__ == "__main__":
    main()
