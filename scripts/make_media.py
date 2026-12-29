#!/usr/bin/env python3
"""Turn recorded frames into the README visuals of docs/media/.

Sources (artifacts/, not committed):
  --raw       scripts/record_media.py: the mission in Gazebo
  --learning  learning/scripts/readme_media.py film and crowd: the arm during its training
Writes:
  demo.gif      one trip: drive, pick, next apples, unload
  see.gif       what the robot's camera sees, with the detections
  pick.gif      one pick by the arm, close view
  learning.gif  the arm at four stages of its training, side by side
  overview.jpg  whole orchard
  crowd.jpg     many robots practising at the same time

Usage: scripts/make_media.py [--raw artifacts/media_raw] [--learning artifacts/media_raw/learning] [--only demo.gif ...]
"""
import argparse
import bisect
import json
import os
import sys

from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
FPS = 12.5            # GIF delays are multiples of 10 ms: 80 ms
STAGES = {'0000': 'untrained', '0100': '5 min', '0150': '7 min', '1697': '83 min'}   # iteration: training time


class Recording:
    def __init__(self, raw):
        self.raw, self.stats = raw, []
        with open(os.path.join(raw, 'events.jsonl'), encoding='utf-8') as f:
            for line in f:
                event = json.loads(line)
                if event['kind'] == 'stats':
                    self.stats.append(event)
        self.times = [s['t'] for s in self.stats]
        self.frames = {}

    def at(self, t):
        i = bisect.bisect_right(self.times, t) - 1
        return self.stats[i] if i >= 0 else {}

    def camera(self, name):
        if name not in self.frames:
            folder = os.path.join(self.raw, name)
            self.frames[name] = sorted((int(f[:-4]) / 1000, os.path.join(folder, f)) for f in os.listdir(folder))
        return self.frames[name]

    def image(self, name, t):
        frames = self.camera(name)
        i = bisect.bisect_left(frames, (t, ''))
        near = min(frames[max(0, i - 1):i + 1], key=lambda f: abs(f[0] - t))
        return Image.open(near[1]).convert('RGB')

    def picks(self):
        """(start, end) of each pick, from the frames of the arm camera (saved during picks only)."""
        times = [t for t, _ in self.camera('arm')]
        starts = [times[0]] + [b for a, b in zip(times, times[1:]) if b - a > 1.0]
        ends = [a for a, b in zip(times, times[1:]) if b - a > 1.0] + [times[-1]]
        return list(zip(starts, ends))

    def state(self, name):
        """(start, end) of the first time the mission is in this state."""
        i = next(i for i, s in enumerate(self.stats) if s['state'] == name)
        j = next((j for j in range(i, len(self.stats)) if self.stats[j]['state'] != name), len(self.stats) - 1)
        return self.times[i], self.times[j]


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


def inset(img, small, width):
    small = small.resize((width, round(small.height * width / small.width)), Image.LANCZOS)
    out = img.copy()
    x, y = out.width - width - 10, 10
    ImageDraw.Draw(out).rectangle((x - 2, y - 2, x + small.width + 1, y + small.height + 1), fill='white')
    out.paste(small, (x, y))
    return out


def write_gif(frames, path, fps=FPS, colors=128, hold=0):
    """One palette for all frames, from a mosaic of frames plus apple reds (rare pixels the quantizer would merge)."""
    tiles = frames[::max(1, len(frames) // 12)][:12]
    w, h = frames[0].size
    mosaic = Image.new('RGB', (w * len(tiles), h + 40))
    for i, tile in enumerate(tiles):
        mosaic.paste(tile, (i * w, 0))
    for i, red in enumerate(((200, 30, 30), (150, 20, 20), (230, 60, 50), (110, 15, 15))):
        mosaic.paste(red, (i * 60, h, i * 60 + 60, h + 40))
    palette = mosaic.quantize(colors=colors, method=Image.Quantize.MEDIANCUT)
    frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    delays = [int(1000 / fps)] * len(frames)
    delays[-1] += hold
    frames[0].save(path, save_all=True, append_images=frames[1:], duration=delays, loop=0, optimize=True)


def span(start, end, speed):
    """Simulated times shown between `start` and `end` at `speed` times real time."""
    step = speed / FPS
    return [start + i * step for i in range(max(1, int((end - start) / step)))]


def demo(rec, _args):
    size = (640, 480)
    picks = rec.picks()
    back, unload = rec.state('GOTO_BASE'), rec.state('UNLOAD')
    out = []

    def chase(times, text, speed):
        for t in times:
            img = inset(fit(rec.image('chase', t), size), rec.image('robot', t), 190)
            out.append(label(img, text, f"basket {rec.at(t)['picked'] - rec.at(t)['unloaded']}   x{speed:g}"))

    begin = rec.times[0] + 1
    chase(span(begin, picks[0][0], 6), 'Drive around the tree, look for apples', 6)
    for t in span(*picks[0], 2.5):
        out.append(label(fit(rec.image('arm', t), size), 'Pick with the learned skill', 'x2.5'))
    chase(span(picks[0][1], back[0], 16), 'Next apples, until the basket is full', 16)
    for t in span(unload[0] - 4, unload[1] + 1, 4):
        out.append(label(fit(rec.image('depot', t), size), 'Unload at the depot', 'x4'))
    return out, {'hold': 800}


def see(rec, args):
    times = span(*args.see, 1.5)
    return [rec.image('robot', t).resize((400, 300), Image.LANCZOS) for t in times], {}


def pick(rec, args):
    start, end = rec.picks()[args.pick]
    return [fit(rec.image('arm', t), (400, 300)) for t in span(start, end, 1.5)], {}


def learning(_rec, args):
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
    return out, {'fps': 10 * args.learning_speed, 'hold': 800}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--raw', default=os.path.join(ROOT, 'artifacts/media_raw'))
    ap.add_argument('--learning', default=os.path.join(ROOT, 'artifacts/media_raw/learning'))
    ap.add_argument('--out', default=os.path.join(ROOT, 'docs/media'))
    ap.add_argument('--only', nargs='+', help='names of the files to make')
    ap.add_argument('--pick', type=int, default=0, help='number of the pick shown in pick.gif')
    ap.add_argument('--see', type=float, nargs=2, default=(74.5, 82.0), help='simulated times shown in see.gif')
    ap.add_argument('--overview-t', type=float, default=12.0, help='simulated time of overview.jpg')
    ap.add_argument('--learning-speed', type=float, default=1.25, help='learning.gif, times real time')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    makers = {'demo.gif': demo, 'see.gif': see, 'pick.gif': pick, 'learning.gif': learning}
    names = args.only or [*makers, 'overview.jpg', 'crowd.jpg']
    rec = Recording(args.raw) if set(names) - {'learning.gif', 'crowd.jpg'} else None
    for name in names:
        path = os.path.join(args.out, name)
        if name == 'overview.jpg':
            rec.image('overview', args.overview_t).crop((150, 20, 1450, 750)).resize(
                (1200, 674), Image.LANCZOS).save(path, quality=88, optimize=True)
            frames = [None]
        elif name == 'crowd.jpg':
            Image.open(os.path.join(args.learning, name)).crop((0, 110, 1600, 640)).resize(
                (1200, 398), Image.LANCZOS).save(path, quality=88, optimize=True)
            frames = [None]
        else:
            frames, options = makers[name](rec, args)
            write_gif(frames, path, **options)
        print(f'{name}: {len(frames)} frames, {os.path.getsize(path) / 1024:.0f} KB')
    return 0


if __name__ == '__main__':
    sys.exit(main())
