#!/usr/bin/env python3
"""Krok 3 filmu: nalozenie danych z przebiegu na render i montaz.

Na rendery z render_replay.py nakladane sa:
  - "mgla" nad podloga, ktorej kamera robota jeszcze nie widziala (ta sama klasa CoverageGrid
    i te same pozy kamery, z ktorych korzystal serwer akcji),
  - aktualne pole widzenia kamery, punkty z lidaru i przejechana trasa,
  - etykiety kostek od chwili ich potwierdzenia przez CubeTracker,
  - panele: obraz z kamery robota (/cube_search/debug_image), mapa i postep.

Nie wymaga ROS, tylko numpy, scipy, opencv, pillow, pyyaml i ffmpeg (zmienna FFMPEG):
    python3 make_video.py <katalog przebiegu> <hero|full> [--mp4 plik] [--webp plik] [--still N plik]
"""
import argparse
import bisect
import math
import os
import subprocess
import sys
from multiprocessing import Pool

import cv2
import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'src', 'cube_search'))
from cube_search.coverage import CoverageGrid  # noqa: E402
from cube_search.tracker import CubeTracker  # noqa: E402

W, H = 1920, 1080
PANEL_W, MARGIN, GAP = 560, 32, 20
TEAL, AMBER, RED = (45, 212, 178), (255, 184, 54), (255, 84, 84)
INK, MUTED, CARD = (240, 244, 248), (158, 172, 188), (14, 20, 30)
FLOOR_UNSEEN, FLOOR_SEEN, WALL = (47, 60, 80), (27, 128, 112), (150, 163, 180)
CAMERA_OFFSET, LIDAR_OFFSET = (0.069, -0.047), (-0.064, 0.0, 0.132)
FONTS = ('/usr/share/fonts/truetype/ubuntu/UbuntuSans[wdth,wght].ttf',
         '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf')


def font(size, weight='Bold', cache={}):  # noqa: B006
    if (size, weight) not in cache:
        path = next(p for p in FONTS if os.path.exists(p))
        f = ImageFont.truetype(path, size)
        if '[' in path:
            f.set_variation_by_name(weight)
        cache[size, weight] = f
    return cache[size, weight]


class RunData:
    """Przebieg odtworzony z nagranych wiadomosci tym samym kodem, ktorego uzywa serwer."""

    def __init__(self, run_dir, story):
        self.run_dir, self.story = run_dir, story
        run = np.load(os.path.join(run_dir, 'run.npz'))
        saved = np.load(os.path.join(run_dir, 'last_run.npz'))
        with open(os.path.join(REPO, 'src/cube_search/config/params.yaml')) as f:
            p = yaml.safe_load(f)['cube_search_server']['ros__parameters']
        self.t0, self.t1 = float(run['t_start']), float(run['t_end'])
        self.gt, self.image_t = run['gt'], run['image_t']
        self.scan_t, self.scans = run['scan_t'], run['scans']

        free = saved['free']
        self.res, (self.ox, self.oy) = float(saved['res']), saved['origin']
        grid = CoverageGrid(p['fov_deg'], p['range_max'], p['ray_step_deg'], p['target_clearance'])
        grid.set_map(np.where(free, 0, 100).ravel(), free.shape[1], free.shape[0], self.res,
                     self.ox, self.oy)
        poses = run['camera_pose']
        poses = poses[(poses[:, 0] >= self.t0) & (poses[:, 0] <= self.t1)]
        grid.reset(poses[0, 1], poses[0, 2])
        self.grid, self.free, self.target = grid, free, grid.target.copy()
        self.first_seen = np.full(free.shape, np.inf)
        for t, x, y, yaw in poses:
            grid.update(x, y, yaw)
            self.first_seen[grid.seen & np.isinf(self.first_seen)] = t
        self.seen_sorted = np.sort(self.first_seen[self.target & np.isfinite(self.first_seen)])
        self.recorded_coverage, self.elapsed = float(saved['coverage']), float(saved['elapsed'])

        tracker = CubeTracker(z_gate=p['z_gate'], max_distance=p['max_detection_distance'],
                              inlier_radius=p['inlier_radius'],
                              min_observations=p['min_observations'])
        self.confirmed_at = {}
        for t, i, x, y, z, d in run['detections']:
            if self.t0 <= t <= self.t1 and tracker.add(int(i), x, y, z, d):
                e = tracker.estimate(int(i))
                if int(i) not in self.confirmed_at and e and e.n >= tracker.min_observations:
                    self.confirmed_at[int(i)] = t
        self.cubes = {int(i): (x, y) for i, x, y in saved['cubes']}  # wynik akcji

        # sciany i meble sasiaduja z podloga, wiec "naleza" do mieszkania w promieniu 0.35 m
        size = 2 * int(0.35 / self.res) + 1
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
        self.inside = cv2.GaussianBlur(cv2.dilate(self.target_area(), self.kernel), (5, 5), 0)

        fr = np.load(os.path.join(run_dir, story, 'frames.npz'))
        self.frames = {k: fr[k] for k in fr.files}
        self.focal = W / 2 / math.tan(float(fr['hfov']) / 2)
        self.yaw = np.unwrap([math.atan2(2 * (q[3] * q[2] + q[0] * q[1]),
                                         1 - 2 * (q[1] ** 2 + q[2] ** 2))
                              for q in self.gt[:, 4:8]])

    def target_area(self):
        labels = cv2.connectedComponents(self.free.astype(np.uint8))[1]
        return (labels == labels[self.target][0]).astype(np.float32)

    def coverage(self, t):
        return bisect.bisect_right(self.seen_sorted, t) / np.count_nonzero(self.target)

    def robot_pose(self, t):
        return tuple(np.interp(t, self.gt[:, 0], v) for v in (self.gt[:, 1], self.gt[:, 2],
                                                              self.yaw))

    def view_polygon(self, t):
        """Widoczny wycinek podlogi (pole widzenia z modelu pokrycia) dla prawdziwej pozy."""
        x, y, yaw = self.robot_pose(t)
        cx = x + math.cos(yaw) * CAMERA_OFFSET[0] - math.sin(yaw) * CAMERA_OFFSET[1]
        cy = y + math.sin(yaw) * CAMERA_OFFSET[0] + math.cos(yaw) * CAMERA_OFFSET[1]
        g, pts = self.grid, [(cx, cy)]
        ranges = np.arange(0.0, g.range_max, 0.5 * self.res)
        for a in yaw + g._offsets:
            ix = ((cx + np.cos(a) * ranges - self.ox) / self.res).astype(int).clip(0, g.W - 1)
            iy = ((cy + np.sin(a) * ranges - self.oy) / self.res).astype(int).clip(0, g.H - 1)
            hit = np.flatnonzero(g.blocking[iy, ix] & (ranges > g.robot_body_radius))
            r = ranges[hit[0]] if len(hit) else g.range_max
            pts.append((cx + math.cos(a) * r, cy + math.sin(a) * r))
        return np.array(pts)

    def trail(self, t):
        m = (self.gt[:, 0] >= self.t0) & (self.gt[:, 0] <= t)
        xy = self.gt[m, 1:3]
        if len(xy) < 2:
            return np.empty((0, 2))
        s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])
        keep = np.flatnonzero(np.diff(np.floor(s / 0.05)) > 0)
        return np.vstack([xy[keep], xy[-1]])


class FilmCamera:
    def __init__(self, pose, focal):
        x, y, z, pitch, yaw = pose
        cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
        self.R = np.array([[cy * cp, -sy, cy * sp], [sy * cp, cy, sy * sp], [-sp, 0, cp]])
        self.t, self.f = np.array([x, y, z]), focal

    def unproject(self, depth):
        u = (np.arange(W, dtype=np.float32) - W / 2 + 0.5) / self.f
        v = (np.arange(H, dtype=np.float32) - H / 2 + 0.5) / self.f
        a, b = -u[None, :], -v[:, None]
        R = self.R.astype(np.float32)
        return [depth * (R[k, 0] + R[k, 1] * a + R[k, 2] * b) + np.float32(self.t[k])
                for k in range(3)]

    def project(self, pts):
        """Punkty (N, 3) -> piksele (N, 2) i glebia."""
        c = (np.asarray(pts, dtype=float).reshape(-1, 3) - self.t) @ self.R
        d = np.where(c[:, 0] > 0.05, c[:, 0], np.nan)
        return np.column_stack([W / 2 - c[:, 1] / d * self.f, H / 2 - c[:, 2] / d * self.f]), d

    def project_polygon(self, pts, near=0.2):
        """Jak project(), ale najpierw obcina czesc wieloboku lezaca za kamera."""
        c = (np.asarray(pts, dtype=float) - self.t) @ self.R
        out = []
        for a, b in zip(c, np.roll(c, -1, axis=0)):
            if a[0] >= near:
                out.append(a)
            if (a[0] >= near) != (b[0] >= near):
                out.append(a + (near - a[0]) / (b[0] - a[0]) * (b - a))
        return self.project(np.array(out).reshape(-1, 3) @ self.R.T + self.t)[0]


def smoothstep(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3 - 2 * x)


def on_floor(xy, z=0.0):
    return np.column_stack([xy, np.full(len(xy), z)])


def polyline(mask, px, width):
    for a, b in zip(px[:-1], px[1:]):
        if np.isfinite(a).all() and np.isfinite(b).all() and max(np.abs([*a, *b])) < 1e5:
            cv2.line(mask, tuple(int(v * 16) for v in a), tuple(int(v * 16) for v in b), 255,
                     width, cv2.LINE_AA, 4)


def blend(img, mask, color, alpha):
    a = (mask * alpha)[..., None] if mask.dtype != np.uint8 else \
        (mask.astype(np.float32) * (alpha / 255))[..., None]
    img += (np.array(color, np.float32) - img) * a


def draw_scene(data, n, t, speed):
    fr = data.frames
    name = os.path.join(data.run_dir, data.story, f'{fr["index"][n]:05d}')
    img = cv2.imread(name + '.jpg')[:, :, ::-1].astype(np.float32)
    depth = cv2.imread(name + '.png', cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000.0
    cam = FilmCamera(fr['camera'][n], data.focal)
    X, Y, Z = cam.unproject(np.where(depth > 0, depth, 1e4))
    floor = (np.abs(Z) < 0.02).astype(np.float32)

    # mgla: jasnosc zalezy od tego, czy kamera robota widziala juz to miejsce
    reveal = smoothstep((t - data.first_seen) / max(0.25 * speed, 0.3)).astype(np.float32)
    reveal = np.where(data.free, reveal, cv2.dilate(reveal, data.kernel))
    reveal = cv2.GaussianBlur(reveal, (5, 5), 0)
    mx, my = (((v - o) / data.res - 0.5).astype(np.float32) for v, o in ((X, data.ox), (Y, data.oy)))
    seen = cv2.remap(reveal, mx, my, cv2.INTER_LINEAR)
    inside = cv2.remap(data.inside, mx, my, cv2.INTER_LINEAR)
    rx, ry, ryaw = data.robot_pose(t)
    near = smoothstep(1.5 - np.hypot(X - rx, Y - ry) / 0.45)  # robot zawsze doswietlony
    light = np.maximum(seen, 0.75 * near)
    gray = img.mean(axis=2, keepdims=True)
    dark = (0.35 * img + 0.65 * gray) * np.array([0.27, 0.34, 0.46], np.float32)
    lit = img * np.array([0.93, 1.0, 0.985], np.float32)
    img = dark + (lit - dark) * light[..., None]
    img += (np.array([13, 18, 27], np.float32) - img) * (1 - inside)[..., None]

    # trasa i pole widzenia leza na podlodze, wiec zaslaniaja je sciany i robot
    layer = np.zeros((H, W), np.uint8)
    scale = data.focal / float(fr['camera'][n][2] / math.sin(fr['camera'][n][3]))  # px na metr
    polyline(layer, cam.project(on_floor(data.trail(t)))[0], max(2, int(0.022 * scale)))
    blend(img, layer.astype(np.float32) / 255 * floor, (255, 255, 255), 0.75)
    if t < data.t1:
        px = cam.project_polygon(on_floor(data.view_polygon(t)))
        if len(px) > 2:
            cone = np.zeros((H, W), np.uint8)
            cv2.fillPoly(cone, [np.round(px * 16).astype(np.int32)], 255, cv2.LINE_AA, 4)
            blend(img, cone.astype(np.float32) / 255 * floor, TEAL, 0.34)
            edge = np.zeros((H, W), np.uint8)
            polyline(edge, np.vstack([px, px[:1]]), 3)
            blend(img, edge.astype(np.float32) / 255 * floor, TEAL, 0.85)
        k = int(np.argmin(np.abs(data.scan_t - t)))
        r = data.scans[k]
        a = ryaw + np.arange(len(r)) * (6.28 / (len(r) - 1))
        ok = np.isfinite(r) & (r > 0.12) & (r < 3.45)
        lx = rx + math.cos(ryaw) * LIDAR_OFFSET[0]
        ly = ry + math.sin(ryaw) * LIDAR_OFFSET[0]
        hits = np.column_stack([lx + np.cos(a) * r, ly + np.sin(a) * r,
                                np.full(len(r), LIDAR_OFFSET[2])])[ok]
        px, d = cam.project(hits)
        dots = np.zeros((H, W), np.uint8)
        for (u, v), di in zip(px, d):
            if 0 <= u < W and 0 <= v < H:
                seen_d = depth[int(v), int(u)]
                if seen_d == 0 or di < seen_d + 0.12:
                    cv2.circle(dots, (int(u * 16), int(v * 16)),
                               int(16 * max(2.2, 0.006 * scale)), 255, -1, cv2.LINE_AA, 4)
        blend(img, dots, RED, 0.9)
    return np.clip(img, 0, 255).astype(np.uint8), cam


def card(canvas, box, title=None, value=None):
    d = ImageDraw.Draw(canvas)
    d.rounded_rectangle(box, 16, fill=CARD + (228,), outline=(255, 255, 255, 46), width=2)
    if title:
        d.text((box[0] + 18, box[1] + 24), title, font=font(25, 'SemiBold'), fill=INK, anchor='lm')
    if value:
        d.text((box[2] - 18, box[1] + 24), value, font=font(25), fill=TEAL, anchor='rm')
    return d


def draw_map(data, t, width):
    s = width / data.free.shape[1]
    inside = data.target_area() > 0
    img = np.zeros((*data.free.shape, 3), np.uint8)
    img[:] = CARD
    img[cv2.dilate(inside.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0] = WALL
    img[inside] = FLOOR_UNSEEN
    img[inside & (data.first_seen <= t)] = FLOOR_SEEN
    ss = 3  # nadprobkowanie
    img = cv2.resize(img, None, fx=s * ss, fy=s * ss, interpolation=cv2.INTER_NEAREST)

    def px(xy):
        return np.round((np.asarray(xy) - (data.ox, data.oy)) / data.res * s * ss).astype(np.int32)

    if t < data.t1:
        overlay = img.copy()
        cv2.fillPoly(overlay, [px(data.view_polygon(t))], TEAL, cv2.LINE_AA)
        img = cv2.addWeighted(overlay, 0.75, img, 0.25, 0)
    cv2.polylines(img, [px(data.trail(t)).reshape(-1, 1, 2)], False, (235, 240, 245), 5,
                  cv2.LINE_AA)
    for i, xy in data.cubes.items():
        if data.confirmed_at.get(i, np.inf) <= t:
            c = px(xy)
            cv2.rectangle(img, tuple(int(v) for v in c - 15), tuple(int(v) for v in c + 15),
                          AMBER, -1, cv2.LINE_AA)
    x, y, yaw = data.robot_pose(t)
    tip = [(0.75, 0), (-0.45, 0.45), (-0.2, 0), (-0.45, -0.45)]
    c, sn = math.cos(yaw), math.sin(yaw)
    cv2.fillPoly(img, [px([(x + c * a - sn * b, y + sn * a + c * b) for a, b in tip])],
                 (255, 255, 255), cv2.LINE_AA)
    img = cv2.resize(img[::-1], (width, int(round(width * img.shape[0] / img.shape[1]))),
                     interpolation=cv2.INTER_AREA)
    return Image.fromarray(img)


def draw_panels(data, t, speed):
    """Panele po prawej: kamera robota, mapa, postep."""
    layer = Image.new('RGBA', (W, H))
    x0, x1 = W - MARGIN - PANEL_W, W - MARGIN
    inner, head = PANEL_W - 8, 46

    def paste(im, y):
        mask = Image.new('L', im.size, 0)
        ImageDraw.Draw(mask).rounded_rectangle((0, -20, im.width - 1, im.height - 1), 12, fill=255)
        layer.paste(im, (x0 + 4, y), mask)

    y = MARGIN
    k = int(np.argmin(np.abs(data.image_t - t)))
    view = Image.open(os.path.join(data.run_dir, 'camera', f'{k:05d}.jpg')).convert('RGB')
    view = view.resize((inner, int(inner * view.height / view.width)), Image.LANCZOS)
    card(layer, (x0, y, x1, y + head + view.height + 4), 'Robot camera')
    paste(view, y + head)
    y += head + view.height + 4 + GAP

    grid = draw_map(data, t, inner)
    card(layer, (x0, y, x1, y + head + grid.height + 4), 'Floor seen by the camera',
         f'{100 * data.coverage(t):.0f}%')
    paste(grid, y + head)
    y += head + grid.height + 4 + GAP

    d = card(layer, (x0, y, x1, y + 148), 'Cubes found')
    found = sorted((ti, i) for i, ti in data.confirmed_at.items() if ti <= t and i in data.cubes)
    total = max(5, len(data.cubes))
    for n in range(total):
        bx = x0 + 18 + n * 64
        box = (bx, y + 50, bx + 52, y + 102)
        if n < len(found):
            age = (t - found[n][0]) / speed
            grow = 5 * float(1 - smoothstep(age / 0.5))
            d.rounded_rectangle((box[0] - grow, box[1] - grow, box[2] + grow, box[3] + grow), 9,
                                fill=AMBER)
            d.text((bx + 26, y + 76), str(found[n][1]), font=font(31), fill=CARD, anchor='mm')
        else:
            d.rounded_rectangle(box, 9, outline=MUTED, width=2)
    d.text((x1 - 18, y + 76), f'{len(found)}/{total}', font=font(50), fill=INK, anchor='rm')
    clock = round(max(0.0, min(t, data.t1) - data.t0))
    d.text((x0 + 18, y + 126), f'Simulated time {clock // 60}:{clock % 60:02d}',
           font=font(23, 'Medium'), fill=MUTED, anchor='lm')
    if t < data.t1:
        d.text((x1 - 18, y + 126), f'{speed:.0f}× speed', font=font(23, 'Medium'), fill=MUTED,
               anchor='rm')
    return layer


def draw_labels(canvas, data, cam, t, speed):
    d = ImageDraw.Draw(canvas)
    for i, (x, y) in data.cubes.items():
        age = (t - data.confirmed_at.get(i, np.inf)) / speed
        if age < 0:
            continue
        (base, top), depth = cam.project([(x, y, 0.09), (x, y, 0.42)])
        if not np.isfinite([base, top]).all():
            continue
        top[1] = min(top[1], base[1] - 34)
        if not (-100 < top[0] < W + 100 and -100 < top[1] < H + 100):
            continue
        pop = float(smoothstep(age / 0.25))
        text, f = f'ID {i}', font(30)
        w = d.textlength(text, font=f) + 28
        d.line([tuple(base), tuple(top)], fill=AMBER + (int(255 * pop),), width=4)
        d.rounded_rectangle((top[0] - w / 2, top[1] - 44 * pop, top[0] + w / 2, top[1]), 10,
                            fill=AMBER + (int(255 * pop),))
        if pop > 0.8:
            d.text((top[0], top[1] - 22), text, font=f, fill=CARD, anchor='mm')


def draw_summary(data, errors):
    layer = Image.new('RGBA', (W, H))
    elapsed = round(data.elapsed)
    minutes = f'{elapsed // 60}:{elapsed % 60:02d}'
    items = [(f'{len(errors)}/5', 'cubes found'),
             (f'{100 * np.mean(errors):.0f} cm', 'mean position error'),
             (f'{100 * data.recorded_coverage:.0f}%', 'of the floor seen'),
             (minutes, 'simulated time')]
    box = (W / 2 - 720, H - 158, W / 2 + 720, H - 28)
    d = card(layer, box)
    for k, (value, label) in enumerate(items):
        cx = box[0] + 180 + k * 360
        d.text((cx, box[1] + 48), value, font=font(58), fill=AMBER if k == 0 else INK, anchor='mm')
        d.text((cx, box[1] + 102), label, font=font(27, 'Medium'), fill=MUTED, anchor='mm')
    return layer


def fade(layer, alpha):
    layer.putalpha(layer.getchannel('A').point(lambda a: int(a * alpha)))
    return layer


def compose(n):
    data = DATA
    fr = data.frames
    t = float(fr['t'][n])
    speed = max(1.0, float(np.gradient(fr['t'], fr['video_t'])[n]))
    img, cam = draw_scene(data, n, t, speed)
    canvas = Image.fromarray(img).convert('RGBA')
    labels = Image.new('RGBA', (W, H))
    draw_labels(labels, data, cam, t, speed)
    canvas.alpha_composite(labels)
    overview = float(fr['overview'][n])
    if overview < 0.5:
        canvas.alpha_composite(fade(draw_panels(data, t, speed), 1 - smoothstep(overview / 0.5)))
    else:
        canvas.alpha_composite(fade(draw_summary(data, ERRORS), smoothstep(overview * 2 - 1)))
    return np.asarray(canvas.convert('RGB'))


def position_errors(data, path):
    with open(path) as f:
        rows = [line.replace(':', ' ').split() for line in f if line.startswith('Aruco')]
    truth = {int(r[1]): (float(r[3]), float(r[5])) for r in rows}
    return [math.dist(data.cubes[i], truth[i]) for i in data.cubes if i in truth]


def main():
    global DATA, ERRORS
    parser = argparse.ArgumentParser()
    parser.add_argument('run_dir')
    parser.add_argument('story', choices=('hero', 'full'))
    parser.add_argument('--mp4')
    parser.add_argument('--crf', type=int, default=24, help='jakosc mp4 (mniej = lepiej)')
    parser.add_argument('--webp')
    parser.add_argument('--webp-width', type=int, default=1200)
    parser.add_argument('--webp-fps', type=int, default=20)
    parser.add_argument('--quality', type=int, default=70)
    parser.add_argument('--still', nargs=2, action='append', default=[], metavar=('N', 'PLIK'))
    args = parser.parse_args()

    DATA = RunData(args.run_dir, args.story)
    ERRORS = position_errors(DATA, os.path.join(args.run_dir, 'ground_truth.txt'))
    print(f'pokrycie: odtworzone {DATA.coverage(DATA.t1):.1%}, zapisane przez serwer '
          f'{DATA.recorded_coverage:.1%}; kostki {sorted(DATA.cubes)}, blad sredni '
          f'{100 * np.mean(ERRORS):.1f} cm, potwierdzone po [s]: '
          f'{ {i: round(t - DATA.t0) for i, t in sorted(DATA.confirmed_at.items())} }')
    for n, path in args.still:
        Image.fromarray(compose(int(n))).save(path)
    if not (args.mp4 or args.webp):
        return
    count = len(DATA.frames['t'])
    fps = int(round((count - 1) / float(DATA.frames['video_t'][-1] - DATA.frames['video_t'][0])))
    ffmpeg = [os.environ.get('FFMPEG', 'ffmpeg'), '-y', '-loglevel', 'error']
    raw = ['-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(fps), '-i', '-']
    outputs = []
    if args.mp4:
        outputs += ['-c:v', 'libx264', '-preset', 'slow', '-crf', str(args.crf), '-pix_fmt', 'yuv420p',
                    '-movflags', '+faststart', args.mp4]
    if args.webp:
        outputs += ['-vf', f'fps={args.webp_fps},scale={args.webp_width}:-2:flags=lanczos',
                    '-c:v', 'libwebp_anim', '-quality', str(args.quality),
                    '-compression_level', '6', '-loop', '0', args.webp]
    encoder = subprocess.Popen(ffmpeg + raw + outputs, stdin=subprocess.PIPE)
    cv2.setNumThreads(1)
    with Pool(max(1, os.cpu_count() // 2)) as pool:
        for n, frame in enumerate(pool.imap(compose, range(count), chunksize=4)):
            encoder.stdin.write(frame.tobytes())
            if n % 200 == 0:
                print(f'klatka {n + 1}/{count}', flush=True)
    encoder.stdin.close()
    if encoder.wait() != 0:
        sys.exit('ffmpeg zakonczyl sie bledem')


if __name__ == '__main__':
    main()
