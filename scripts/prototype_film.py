#!/usr/bin/env python3
"""Film the checks of the robot to build, for docs/prototype-tests.md. Each clip is the check itself, seen by extra cameras.

Used by scripts/film_prototype_tests.sh:
  world IN OUT [--slope DEG]    add the cameras, and ground marks every 50 cm (side view)
  record OUT --seconds S        next to a running simulation: OUT/<camera>/<sim_ms>.jpg and OUT/poses.jsonl
  images RAW                    docs/media/prototype/*
  pick FILM OUT VIDEO           a whole run of check_skill_pick.sh (FILM: its images, OUT: its results)
The slope of the checks is a tilted gravity on a flat ground: the side camera is rolled by the same angle, so that the
image shows the slope.
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_media import fit, label, write_webp, FPS          # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIDE_EYE, SIDE_FOV, SIDE_SIZE = (1.2, -4.5, 0.75), 1.0, (1920, 1080)     # looks along +y, level
ARM_EYE, ARM_TARGET = (1.35, -1.25, 1.05), (0.02, 0.02, 0.2)


def camera(name, pose, size, hfov, rate=FPS):
    return f"""
    <model name="{name}_camera"><static>true</static><pose>{' '.join(map(str, pose))}</pose><link name="link">
      <sensor name="{name}" type="camera"><topic>film/{name}</topic><update_rate>{rate}</update_rate><always_on>true</always_on>
        <camera><horizontal_fov>{hfov}</horizontal_fov>
          <image><width>{size[0]}</width><height>{size[1]}</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>120</far></clip></camera></sensor></link></model>"""


def world(args):
    sdf = open(args.input, encoding='utf-8').read()
    if 'gz-sim-sensors-system' not in sdf:
        sdf = sdf.replace('<plugin filename="gz-sim-imu-system"', '<plugin filename="gz-sim-sensors-system" '
                          'name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>\n'
                          '    <plugin filename="gz-sim-imu-system"', 1)
    extra = ''
    if args.view == 'side':
        extra += camera('side', (*SIDE_EYE, -math.radians(args.slope), 0, math.pi / 2), SIDE_SIZE, SIDE_FOV)
        marks = ''.join(f'<visual name="m{i}"><pose>{0.5 * i} 0 0.013 0 0 0</pose><geometry><box><size>0.02 1.6 0.002</size></box>'
                        '</geometry><material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>'
                        for i in range(-6, 24))
        extra += f'<model name="marks"><static>true</static><link name="link">{marks}</link></model>'
    else:
        d = np.subtract(ARM_TARGET, ARM_EYE)
        extra += camera('arm', (*ARM_EYE, 0, math.atan2(-d[2], math.hypot(d[0], d[1])), math.atan2(d[1], d[0])), (960, 720), 0.75)
    with open(args.output, 'w', encoding='utf-8') as f:
        f.write(sdf.replace('</world>', extra + '\n  </world>', 1))


def record(args):
    from gz.msgs10.image_pb2 import Image as ImageMsg
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node
    node, os_out = Node(), args.output
    os.makedirs(os_out, exist_ok=True)
    poses, last = open(os.path.join(os_out, 'poses.jsonl'), 'w', encoding='utf-8'), [-1.0]

    def on_poses(msg):
        t = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nsec
        for p in msg.pose:
            if p.name == 'applepic' and t - last[0] >= 0.03:
                last[0], q = t, p.orientation
                poses.write(json.dumps([round(t, 3), p.position.x, p.position.y, p.position.z,
                                        math.degrees(math.acos(max(-1, min(1, 1 - 2 * (q.x**2 + q.y**2)))))]) + '\n')

    def saver(name):
        os.makedirs(os.path.join(os_out, name), exist_ok=True)

        def save(msg):
            t = msg.header.stamp.sec * 1000 + msg.header.stamp.nsec // 1000000
            Image.frombuffer('RGB', (msg.width, msg.height), msg.data).save(f'{os_out}/{name}/{t:08d}.jpg', quality=92)
        return save

    topics = {'side': 'film/side', 'arm': 'film/arm'}
    if args.robot_cameras:
        topics |= {'head': 'camera/image_raw', 'wrist': 'wrist_camera/image_raw'}
    for name, topic in topics.items():
        node.subscribe(ImageMsg, topic, saver(name))
    node.subscribe(Pose_V, '/world/orchard/pose/info', on_poses)
    time.sleep(args.seconds)
    poses.close()


class Clip:
    def __init__(self, folder):
        self.folder = folder
        self.poses = np.array([json.loads(line) for line in open(os.path.join(folder, 'poses.jsonl'), encoding='utf-8')])

    def image(self, name, t):
        if not hasattr(self, name):
            setattr(self, name, sorted(int(f[:-4]) for f in os.listdir(os.path.join(self.folder, name))))
        times = getattr(self, name)
        near = min(times, key=lambda ms: abs(ms - 1000 * t))
        return Image.open(f'{self.folder}/{name}/{near:08d}.jpg').convert('RGB')

    def pose(self, t):
        return [float(np.interp(t, self.poses[:, 0], column)) for column in self.poses[:, 1:].T]

    def follow(self, t, slope, size, scale=1.0):
        """The side image cropped around the robot."""
        x, y, z, _ = self.pose(t)
        focal = SIDE_SIZE[0] / 2 / math.tan(SIDE_FOV / 2)
        depth, right, up = y - SIDE_EYE[1], x - 0.1 - SIDE_EYE[0], z + 0.22 - SIDE_EYE[2]
        a = math.radians(slope)
        # The image is turned so that ahead of the robot (right) goes down
        u, v = focal * right / depth, focal * up / depth
        cx = SIDE_SIZE[0] / 2 + u * math.cos(a) + v * math.sin(a)
        cy = SIDE_SIZE[1] / 2 - (v * math.cos(a) - u * math.sin(a))
        w, h = size[0] * scale, size[1] * scale
        cx, cy = np.clip(cx, w / 2, SIDE_SIZE[0] - w / 2), np.clip(cy, h / 2, SIDE_SIZE[1] - h / 2)
        return self.image('side', t).resize(size, Image.LANCZOS, box=(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2))


def beside(images):
    gap = 6
    out = Image.new('RGB', (sum(i.width for i in images) + gap * (len(images) - 1), images[0].height), 'white')
    x = 0
    for image in images:
        out.paste(image, (x, 0))
        x += image.width + gap
    return out


def moving_since(clip):
    return clip.poses[np.argmax(np.abs(clip.poses[:, 1] - clip.poses[len(clip.poses) // 20, 1]) > 0.03), 0]


def images(args):
    out = os.path.join(ROOT, 'docs/media/prototype')
    os.makedirs(out, exist_ok=True)

    def save(name, frames, **options):
        write_webp(frames, os.path.join(out, name), **{'quality': 45, **options})
        print(name, len(frames), 'images', os.path.getsize(os.path.join(out, name)) // 1024, 'KB')

    def speed(clip, t):
        return (clip.pose(t + 0.1)[0] - clip.pose(t - 0.1)[0]) / 0.2

    if 'brake' in args.only:
        clips = [(a, Clip(f'{args.raw}/base{a}')) for a in (0, 8)]
        starts = [moving_since(c) - 0.6 for _, c in clips]
        frames = []
        for k in range(int(5.6 * FPS)):
            t = k / FPS
            frames.append(beside([label(c.follow(s + t, a, (440, 330), 1.15), 'flat' if a == 0 else f'{a}° downhill',
                                        f'{abs(speed(c, s + t)):.1f} m/s') for (a, c), s in zip(clips, starts)]))
        save('brake.webp', frames, hold=800)
    if 'slide' in args.only:
        clip = Clip(f'{args.raw}/slide30')
        save('slide.webp', [label(clip.follow(1 + k / FPS, 30, (560, 420), 1.15), '30° downhill, wheels locked',
                                 f'slid {100 * clip.pose(1 + k / FPS)[0]:.0f} cm') for k in range(int(5 * FPS))], hold=800)
    if 'tip' in args.only:
        clips = [(a, Clip(f'{args.raw}/tip{a}')) for a in args.tip]
        frames = []
        for k in range(int(1.1 * FPS * 2)):
            t = 0.2 + k / FPS / 2
            frames.append(beside([label(c.follow(t, a, (440, 400), 1.15), f'{a}° downhill',
                                        'holds' if c.pose(t)[3] < 1 else 'tips over') for a, c in clips]))
        save('tip.webp', frames, hold=800)
    if 'bump' in args.only:
        clip = Clip(f'{args.raw}/bump')
        start = moving_since(clip) - 0.4
        save('bump.webp', [label(clip.follow(start + k / FPS, 0, (560, 420), 1.05), 'Three boards, 2 cm high',
                                f'{abs(speed(clip, start + k / FPS)):.1f} m/s') for k in range(int(5.2 * FPS))], hold=800)
    views = f'{args.raw}/views'
    if 'views' in args.only:
        crops = {'front': (165, 45, 1115, 805), 'side': (90, 45, 1040, 805), 'top': (240, 140, 1090, 820), 'back': (150, 40, 1100, 800)}
        tiles = []
        for name, box in crops.items():
            tiles.append(label(fit(Image.open(f'{views}/{name}.jpg').crop(box), (600, 480)), {'top': 'From above, front on the left'}.get(
                name, name.capitalize())))
        sheet = Image.new('RGB', (1206, 966), 'white')
        for k, tile in enumerate(tiles):
            sheet.paste(tile, (606 * (k % 2), 486 * (k // 2)))
        sheet.save(os.path.join(out, 'views.jpg'), quality=88)
        fit(Image.open(f'{views}/robot.jpg'), (960, 720)).save(os.path.join(out, 'robot.jpg'), quality=88)
        fit(Image.open(f'{views}/crate.jpg'), (960, 720)).save(os.path.join(out, 'crate.jpg'), quality=88)
        head = Image.new('RGB', (854, 510))              # the label below the image: the pick zone is at the bottom
        head.paste(fit(Image.open(f'{views}/head.jpg'), (854, 480)), (0, 0))
        label(head, 'Head camera, arm folded, full crate').save(os.path.join(out, 'head_view.jpg'), quality=88)
    if 'turn' in args.only:
        files = sorted(os.listdir(f'{views}/turn'))
        save('turn.webp', [fit(Image.open(f'{views}/turn/{f}'), (560, 420)) for f in files], fps=10)
    if 'fill' in args.only:
        files = sorted(os.listdir(f'{views}/fill'))
        save('fill.webp', [label(fit(Image.open(f'{views}/fill/{f}'), (560, 420)), 'Ten apples, 6 to 9 cm, put down one by one') for f in files],
             hold=1500)
    if 'tour' in args.only:
        clip = Clip(f'{args.raw}/tour')
        with open(f'{args.raw}/tour_check/tour.json', encoding='utf-8') as f:
            story = json.load(f)
        # The waits are the planner computing: left out
        times, faster = [], 2.5
        for a, b in story['moves']:
            a = max(a, times[-1] + faster / FPS) if times else a
            times += list(np.arange(a, b + 0.25, faster / FPS))
        frames = []
        for t in times:
            text = [e[1] for e in story['events'] if e[0] <= t + 0.05][-1]
            img = Image.new('RGB', (900, 480), 'white')
            img.paste(label(fit(clip.image('arm', t), (580, 480)), text, f'x{faster:g}'), (0, 0))
            img.paste(label(fit(clip.image('head', t), (314, 237)), 'head camera', size=12), (586, 0))
            img.paste(label(fit(clip.image('wrist', t), (314, 237)), 'wrist camera', size=12), (586, 243))
            frames.append(img)
        video(os.path.join(args.raw, 'tour.mp4'), frames)
        save('tour.webp', [f.resize((720, 384), Image.LANCZOS) for f in frames[::2]], fps=FPS / 2, hold=1000)


PHASES = {'look': 'looks with the wrist camera', 'reach': 'goes for the apple', 'lift': 'lifts it',
          'carry': 'brings it to the crate', 'fold': 'folds'}


def pick(args):
    """Every pick of the run, good or bad, without the pauses in between."""
    clip = Clip(args.film)
    with open(os.path.join(args.results, 'result.json'), encoding='utf-8') as f:
        picks = json.load(f)['picks']
    frames, stored = [], 0
    for k, one in enumerate(picks):
        phases = one['phases']
        if not one['in_crate']:
            end = f'missed: {one["message"] or "fell out of the crate"}'
        else:
            end = 'in the crate'
        looks = 0
        for t in np.arange(phases[0][0], phases[-1][0], args.speed / FPS):
            seen = [p for time_, p in phases if time_ <= t and p != 'end']
            looks, text = seen.count('look'), PHASES[seen[-1]]
            if looks > 1:
                text += f' (look {looks})'
            if seen[-1] == 'fold' or t > phases[-1][0] - 1.0:
                text = end
            img = Image.new('RGB', (980, 480), 'white')
            title = f'Apple {k + 1}, {one["diameter_cm"]:g} cm: {text}'
            img.paste(label(fit(clip.image('arm', t), (640, 480)), title, f'x{args.speed:g}'), (0, 0))
            img.paste(label(fit(clip.image('wrist', t), (334, 250)), 'wrist camera', size=12), (646, 0))
            img.paste(label(fit(clip.image('head', t), (334, 224)), f'head camera   |   in the crate: {stored}', size=12), (646, 256))
            frames.append(img)
        stored += one['in_crate']
    video(args.video, frames)
    if args.webp:
        write_webp([f.resize((720, 352), Image.LANCZOS) for f in frames[::2]], args.webp, fps=FPS / 2, hold=1000)


def video(path, frames):
    import cv2
    writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'), FPS, frames[0].size)
    for frame in frames:
        writer.write(np.array(frame)[:, :, ::-1])
    writer.release()
    print(os.path.basename(path), len(frames), 'images', os.path.getsize(path) // 1024, 'KB')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    p = sub.add_parser('world')
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--slope', type=float, default=0.0)
    p.add_argument('--view', choices=('side', 'arm'), default='side')
    p = sub.add_parser('record')
    p.add_argument('output')
    p.add_argument('--seconds', type=float, required=True)
    p.add_argument('--robot-cameras', action='store_true')
    p = sub.add_parser('images')
    p.add_argument('raw')
    p.add_argument('--tip', type=int, nargs=2, default=(34, 39))
    p.add_argument('--only', nargs='+', default=['views', 'turn', 'fill', 'tour', 'brake', 'bump', 'slide', 'tip'])
    p = sub.add_parser('pick')
    p.add_argument('film')
    p.add_argument('results')
    p.add_argument('video')
    p.add_argument('--webp')
    p.add_argument('--speed', type=float, default=2.5)
    args = parser.parse_args()
    {'world': world, 'record': record, 'images': images, 'pick': pick}[args.command](args)


if __name__ == '__main__':
    main()
