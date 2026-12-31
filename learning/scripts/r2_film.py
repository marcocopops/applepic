"""R2, R3: film the trained policy on the robot of D35, from the pose where it looks at the apple.
More and more apples in the crate, sensor and motor errors included.

    env -u PYTHONPATH -u DISPLAY .venv/bin/python scripts/r2_film.py --checkpoint <model.pt> --visualizer newton_gl

Writes `docs/media/prototype/learned_pick.webp`. Real speed.
"""

import argparse
from pathlib import Path

import torch

from isaaclab.app import add_launcher_args, launch_simulation

from readme_media import actor, light, look

ROOT = Path(__file__).parents[2]
SHOWN = ((2, 0), (4, 13), (3, 26), (5, 39))        # (apple size, filling of the crate): 0, 3, 6 and 9 apples
EYE, TARGET = (1.05, -0.95, 0.85), (0.06, -0.01, 0.20)


def main():
    import numpy as np
    from PIL import Image, ImageDraw, ImageFont

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=14.0)
    parser.add_argument('--output', type=Path, default=ROOT / 'docs' / 'media' / 'prototype' / 'learned_pick.webp')
    add_launcher_args(parser)
    args = parser.parse_args()

    from isaaclab.envs import ManagerBasedRLEnv

    from applepic_learning.pick_apple import constants as c, mdp, world
    from applepic_learning.pick_apple.robust_cfg import RobustPickAppleEnvCfg

    cfg = RobustPickAppleEnvCfg()
    sizes = len(c.DIAMETERS)
    cfg.scene.num_envs, cfg.sim.device, cfg.seed = sizes * c.PILE_COUNT, args.device or 'cuda:0', 11
    cfg.events.pick.params.update(recorded_share=0.0, look_share=1.0, fixed_starts=True)
    cfg.sim.default_visualizer_cfg.window.size = (480, 400)
    world.seed = 1                       # crates never seen in training
    font = ImageFont.load_default(15)
    with launch_simulation(cfg, args):
        env = ManagerBasedRLEnv(cfg)
        policy = actor(args.checkpoint, env.device)
        observations, _ = env.reset()
        t, viewer = mdp.task(env), light(cfg, env)
        origins = env.scene.env_origins.cpu().numpy()
        shown = [size + sizes * pile for size, pile in SHOWN]
        last, over, frames = [None] * len(shown), [None] * len(shown), []
        for frame in range(int(args.seconds / env.step_dt)):
            if frame % 3 == 0:
                for k, i in enumerate(shown):
                    if over[k] is None:
                        look(viewer, origins[i] + EYE, origins[i] + TARGET)
                        last[k] = Image.fromarray(np.asarray(viewer.render_rgb_array())).convert('RGB')
                sheet = Image.new('RGB', (966, 806), 'white')
                draw = ImageDraw.Draw(sheet)
                for k, image in enumerate(last):
                    x, y = 486 * (k % 2), 406 * (k // 2)
                    sheet.paste(image.resize((480, 400)), (x, y))
                    count = int((t.others[shown[k], :, 2] > 0).sum())
                    draw.rectangle((x, y + 376, x + 479, y + 399), fill=(25, 25, 25))
                    text = f'{count} apples in the crate' + ('' if over[k] is None else f': {over[k]}')
                    draw.text((x + 8, y + 379), text, fill='white', font=font)
                frames.append(sheet)
            if all(over):
                break
            with torch.inference_mode():
                observations, _, terminated, timeout, _ = env.step(policy(observations['policy']))
            for k, i in enumerate(shown):
                if over[k] is None and bool(terminated[i] | timeout[i]):
                    won = bool(env.termination_manager.get_term('success')[i])
                    over[k] = f'done in {(frame + 1) * env.step_dt:.1f} s' if won else 'failed'
        env.close()
    print('FILM', over, len(frames))
    frames = [f.resize((580, 484), Image.LANCZOS) for f in frames]
    frames[0].save(args.output, save_all=True, append_images=frames[1:], duration=[100] * (len(frames) - 1) + [2500], loop=0, quality=30, method=4, kmin=299, kmax=300)
    print(args.output, args.output.stat().st_size // 1024, 'KB')


if __name__ == '__main__':
    main()
