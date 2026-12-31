#!/usr/bin/env python3
"""Turn rendered pictures into the README visuals of docs/media/.

Sources (artifacts/, not committed):
  --shots     sim_newton/scripts/readme_shots.py: one mission in the realistic world, rendered from the log of its poses
  --run       output folder of that mission (scripts/e2e_mission.sh): what the arm believed about its crate
  --learning  learning/scripts/readme_media.py film and crowd: the arm during its training
Writes:
  demo.webp      one trip: drive, pick, next apples, empty the crate
  see.jpg        what the head camera sees, with the detections
  pick.webp      one pick by the arm, close view
  empty.webp     one apple taken out of the crate and put down, close view
  crate_view.jpg the crate seen by the wrist camera, with the apples the robot believes in
  learning.webp  the arm at four stages of its training, side by side
  crowd.jpg      many robots practising at the same time

Usage: scripts/make_media.py [--shots <folder>] [--run <OUT>] [--learning <folder>] [--only demo.webp ...]
The other images: scripts/plot_e2e.py --simple (search.png), scripts/plot_learning.py, scripts/gazebo_twin.py (the pair of images).
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
FPS = 12.5
STAGES = {'0000': 'untrained', '0150': '8 min', '0200': '10 min', '1897': '95 min'}   # iteration: training time
# Parts of demo.webp: shot, text, camera of the robot shown in a corner, and which corner (the robot is not under it)
TRIP = (('leave', 'Drive to the first tree', 'head', 'right'), ('pick', 'Pick with the learned skill', 'wrist', 'right'),
        ('tree1', 'Around the tree, until every apple seen is picked', 'head', 'left'), ('tree2', 'Next tree', 'head', 'left'),
        ('tree3', 'Third tree: the crate is full with ten apples', 'head', 'left'), ('arrive', 'Back to the depot', 'head', 'left'),
        ('empty', 'The arm empties the crate, with its own camera', 'wrist', 'left'), ('rows', 'One apple at a time, in rows', 'wrist', 'left'))


class Shot:
    """The pictures of one shot, and what readme_shots.py wrote about them."""

    def __init__(self, folder):
        self.folder = folder
        with open(os.path.join(folder, 'shot.json'), encoding='utf-8') as f:
            self.about = json.load(f)
        self.rows = self.about['pictures']

    def __len__(self):
        return len(self.rows)

    def image(self, view, k):
        return Image.open(os.path.join(self.folder, f'{view}_{k:04d}.jpg')).convert('RGB')


def fit(img, size):
    """Crop to the shape of `size` around the centre, then resize."""
    width, height = size
    scale = max(width / img.width, height / img.height)
    w, h = width / scale, height / scale
    x, y = (img.width - w) / 2, (img.height - h) / 2
    return img.resize(size, Image.LANCZOS, box=(x, y, x + w, y + h))


def label(img, left, right='', size=15):
    """Dark band at the bottom, white text."""
    band = int(size * 1.9)
    out = img.copy()
    draw = ImageDraw.Draw(out)
    font = ImageFont.truetype(FONT, size)
    draw.rectangle((0, out.height - band, out.width, out.height), fill=(25, 25, 25))
    y = out.height - band / 2
    draw.text((size * 0.7, y), left, font=font, fill='white', anchor='lm')
    draw.text((out.width - size * 0.7, y), right, font=font, fill=(255, 190, 90), anchor='rm')
    return out


def inset(img, small, width, side='right'):
    small = small.resize((width, round(small.height * width / small.width)), Image.LANCZOS)
    out = img.copy()
    x, y = out.width - width - 10 if side == 'right' else 10, 10
    ImageDraw.Draw(out).rectangle((x - 2, y - 2, x + small.width + 1, y + small.height + 1), fill='white')
    out.paste(small, (x, y))
    return out


def still(frames, threshold=7.0):
    """The noise of the renderer removed where nothing moves (camera that does not move): such places cost nothing in the file."""
    out, shown, smooth = [], None, None
    for frame in frames:
        now = np.asarray(frame)
        soft = cv2.GaussianBlur(now.astype(np.float32), (0, 0), 2.0)
        if shown is None:
            shown, smooth = now.copy(), soft
        else:
            change = (np.abs(soft - smooth).max(-1) > threshold).astype(np.uint8)
            change = cv2.dilate(cv2.morphologyEx(change, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)), np.ones((11, 11), np.uint8)) > 0
            shown, smooth = np.where(change[..., None], now, shown), np.where(change[..., None], soft, smooth)
        out.append(Image.fromarray(shown))
    return out


def write_webp(frames, path, fps=FPS, quality=60, hold=0):
    """Animated WebP: plays in a README like a GIF, all colors, several times lighter."""
    delays = [int(1000 / fps)] * len(frames)
    delays[-1] += hold
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=delays, loop=0, quality=quality, method=4,
                   kmin=299, kmax=300)          # few key frames: only what moves is stored


def demo(args):
    size, out = (720, 405), []
    for name, text, camera, side in TRIP:
        shot = Shot(os.path.join(args.shots, name))
        frames = still([fit(shot.image('film', k), size) for k in range(len(shot))])
        corner = still([shot.image(camera, k).resize((168, 126) if camera == 'wrist' else (200, 112), Image.LANCZOS) for k in range(len(shot))])
        for frame, small, row in zip(frames, corner, shot.rows):
            count = f"at the depot {row['laid']}" if name in ('empty', 'rows') else f"crate {row['crate']}"
            out.append(label(inset(frame, small, small.width, side), text, f"{count}   x{shot.about['speed']:g}", 14))
    return out, dict(quality=args.quality, hold=2500)


def close_view(name, box=(0, 0, 1280, 720)):
    def make(args):
        shot = Shot(os.path.join(args.shots, name))
        return still([fit(shot.image('film', k).crop(box), (480, 320)) for k in range(len(shot))]), dict(quality=args.quality, hold=600)
    return make


def learning(args):
    panels = {}
    for stage in STAGES:
        folder = os.path.join(args.learning, stage)
        panels[stage] = [os.path.join(folder, f) for f in sorted(os.listdir(folder))]
    out = []
    for k in range(max(map(len, panels.values()))):
        # A folder stops when the pick is over: its last image stays.
        tiles = [Image.open(files[min(k, len(files) - 1)]).convert('RGB') for files in panels.values()]
        done = [k >= len(files) for files in panels.values()]
        width, height = 240, 280
        img = Image.new('RGB', (width * len(tiles) + 6 * (len(tiles) - 1), height), 'white')
        for i, (tile, stage) in enumerate(zip(tiles, STAGES)):
            img.paste(label(fit(tile, (width, height)), STAGES[stage], 'picked' if done[i] else ''), (i * (width + 6), 0))
        out.append(img)
    return out, dict(fps=10 * args.learning_speed, hold=800, quality=60)


def see(args):
    """The detector of the robot on one picture of its head camera, with the places it computes, seen from the robot."""
    sys.path[:0] = [os.path.join(ROOT, 'src/applepic_perception')]
    from applepic_perception import detector
    from applepic_perception.projection import pixel_to_ray, project_pixel_to_plane, ray_hits_box, width_on_plane
    shot = Shot(os.path.join(args.shots, 'stills'))
    k = int(np.argmin([abs(r['t'] - args.see) for r in shot.rows]))
    picture, row = np.asarray(shot.image('head', k))[..., ::-1].copy(), shot.rows[k]
    height, width = picture.shape[:2]
    f = width / 2 / np.tan(1.780 / 2)                           # lens of the head camera, applepic.urdf.xacro
    lens = [f, 0, width / 2, 0, f, height / 2, 0, 0, 1]
    base, head = np.array(row['base']), np.array(row['head'])
    camera = np.linalg.inv(base) @ head                         # the robot knows how it leans (IMU): everything in its own frame
    out = Image.fromarray(picture[..., ::-1])
    draw, font = ImageDraw.Draw(out), ImageFont.truetype(FONT, 27)
    for d in detector.detect_apples(picture):
        if ray_hits_box(camera[:3, :3] @ pixel_to_ray(d.u, d.v, lens), camera[:3, 3], (-0.24, -0.25, 0.15), (0.15, 0.25, 0.26)):
            continue
        if width_on_plane(d.u, d.v, d.radius, lens, camera[:3, :3], camera[:3, 3], 0.04) < 0.03:
            continue
        spot = project_pixel_to_plane(d.u, d.v, lens, camera[:3, :3], camera[:3, 3], plane_z=0.04, max_range=3.0)
        if spot is None:
            continue
        r = d.radius + 7
        draw.ellipse((d.u - r, d.v - r, d.u + r, d.v + r), outline=(0, 230, 255), width=4)
        draw.text((d.u + r + 6, d.v), f'{np.hypot(*spot[:2]):.1f} m', font=font, fill='white', stroke_width=3, stroke_fill='black', anchor='lm')
    return out.crop((0, 60, 880, 720)).resize((800, 600), Image.LANCZOS)        # same shape as search.png


def crate_view(args):
    """One look of the wrist camera into the full crate, and the outlines of the apples the robot believed in at that time (unload.jsonl)."""
    sys.path[:0] = [os.path.join(ROOT, 'src/applepic_skills')]
    from applepic_skills import crate_view as cv
    shot = Shot(os.path.join(args.shots, 'stills'))
    k = int(np.argmin([abs(r['t'] - args.look) for r in shot.rows]))
    with open(os.path.join(args.run, 'unload', 'unload.jsonl'), encoding='utf-8') as f:
        believed = np.array(next(r for r in map(json.loads, f) if r['t'] > args.look)['seen'])
    with open(os.path.join(args.shots, 'applepic.urdf'), encoding='utf-8') as f:
        crate = cv.Crate(f.read())
    row, picture = shot.rows[k], np.asarray(shot.image('wrist', k))[..., ::-1].copy()
    height, width = picture.shape[:2]
    focal = width / 2 / np.tan(1.313 / 2)                       # lens of the wrist camera
    view = cv.View(crate, picture, np.linalg.inv(np.array(row['base'])) @ np.array(row['wrist']), (focal, focal, width / 2, height / 2))
    back = np.linalg.inv(crate.pose)
    spheres = np.column_stack([believed[:, :3] @ back[:3, :3].T + back[:3, 3], believed[:, 3] / 2])
    points, _, _, seen = view.outline(spheres)
    for line, there in zip(points, seen):
        if there:
            cv2.polylines(picture, [np.round(line * cv.SCALE * 8).astype(int)], True, (255, 230, 0), 3, cv2.LINE_AA, 3)
    return Image.fromarray(picture[..., ::-1])


def crowd(args):
    return Image.open(os.path.join(args.learning, 'crowd.jpg')).crop((0, 110, 1600, 640)).resize((1200, 398), Image.LANCZOS)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--shots', default=os.path.join(ROOT, 'artifacts/readme/shots'))
    ap.add_argument('--run', default=os.path.join(ROOT, 'artifacts/full_mission/step4/seed42'))
    ap.add_argument('--learning', default=os.path.join(ROOT, 'artifacts/media_raw/learning'))
    ap.add_argument('--out', default=os.path.join(ROOT, 'docs/media'))
    ap.add_argument('--only', nargs='+', help='names of the files to make')
    ap.add_argument('--see', type=float, default=207.0, help='simulated time of see.jpg, one of the stills')
    ap.add_argument('--look', type=float, default=462.0, help='simulated time of crate_view.jpg, one of the stills')
    ap.add_argument('--quality', type=int, default=42, help='of the films of the realistic world')
    ap.add_argument('--learning-speed', type=float, default=1.25, help='learning.webp, times real time')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    films = {'demo.webp': demo, 'pick.webp': close_view('pick'), 'empty.webp': close_view('empty', (50, 105, 790, 598)), 'learning.webp': learning}
    stills = {'see.jpg': see, 'crate_view.jpg': crate_view, 'crowd.jpg': crowd}
    for name in args.only or [*films, *stills]:
        path = os.path.join(args.out, name)
        if name in films:
            frames, options = films[name](args)
            write_webp(frames, path, **options)
            print(f'{name}: {len(frames)} pictures, {len(frames) / options.get("fps", FPS):.0f} s, {os.path.getsize(path) / 1024:.0f} KB', flush=True)
        else:
            stills[name](args).save(path, quality=86, optimize=True)
            print(f'{name}: {os.path.getsize(path) / 1024:.0f} KB', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
