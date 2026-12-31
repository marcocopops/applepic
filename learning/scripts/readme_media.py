"""Data and images of the learning section of the README, made from the checkpoints of the R2 and R3 runs.

    env -u PYTHONPATH .venv/bin/python scripts/readme_media.py curve --visualizer none            # exact sensors
    env -u PYTHONPATH .venv/bin/python scripts/readme_media.py curve --robust --visualizer none   # with errors
    env -u PYTHONPATH -u DISPLAY .venv/bin/python scripts/readme_media.py film --visualizer newton_gl

`curve` replays every checkpoint from the folded pose, all in parallel, and adds its success rate to
`reports/learning_curve.json`. `film` saves what a few checkpoints do as JPEG frames, one folder per checkpoint, and
`crowd` one wide image of many robots.
`scripts/make_media.py` (repository root) turns both into the images of `docs/media/`.
"""

import argparse
import json
from pathlib import Path

import torch

from isaaclab.app import add_launcher_args, launch_simulation

ROOT = Path(__file__).parents[1]
RUNS = ('pick_apple_state/*_r2a', 'pick_apple_robust/*_r2b', 'pick_apple_robust/*_r3a')
FILM = (0, 150, 200, 1897)   # iterations shown side by side


def checkpoints():
    """(iteration, minutes of training so far, phase, file) of every checkpoint, runs one after the other."""
    from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

    found, before = [], 0.0
    for phase, pattern in enumerate(RUNS):
        folder, = (ROOT / 'logs' / 'rsl_rl').glob(pattern)
        log = EventAccumulator(str(folder), size_guidance={'scalars': 0})
        log.Reload()
        times = {event.step: event.wall_time for event in log.Scalars('Loss/value')}
        first = min(times.values())
        for file in folder.glob('model_*.pt'):
            step = int(file.stem.split('_')[1])
            found.append((step, before + (times[step] - first) / 60, phase, file))
        before += (max(times.values()) - first) / 60
    return sorted(found)


def actor(file, device):
    """Mean action of the policy: observations normalized, then the network of the checkpoint."""
    state = torch.load(file, map_location=device, weights_only=False)['actor_state_dict']
    layers = sorted({int(name.split('.')[1]) for name in state if name.startswith('mlp.')})

    def act(x):
        x = (x - state['obs_normalizer._mean']) / (state['obs_normalizer._std'] + 1e-2)
        for i in layers:
            x = torch.nn.functional.linear(x, state[f'mlp.{i}.weight'], state[f'mlp.{i}.bias'])
            if i != layers[-1]:
                x = torch.nn.functional.elu(x)
        return x.clamp(-1.0, 1.0)
    return act


def make_env(args, num_envs):
    from isaaclab.envs import ManagerBasedRLEnv

    from applepic_learning.pick_apple import world
    from applepic_learning.pick_apple.env_cfg import PickAppleEnvCfg
    from applepic_learning.pick_apple.robust_cfg import RobustPickAppleEnvCfg

    cfg = RobustPickAppleEnvCfg() if args.robust else PickAppleEnvCfg()
    cfg.scene.num_envs, cfg.sim.device, cfg.seed = num_envs, args.device or 'cuda:0', 11
    cfg.events.pick.params.update(recorded_share=0.0, look_share=float(args.look), fixed_starts=True)
    world.seed = 1                       # grounds never seen in training
    return cfg, lambda: ManagerBasedRLEnv(cfg)


def curve(args):
    points = checkpoints()
    points = [p for i, p in enumerate(points) if i % args.every == 0 or i == len(points) - 1]
    each = args.picks
    cfg, build = make_env(args, each * len(points))
    with launch_simulation(cfg, args):
        env = build()
        policies = [actor(p[3], env.device) for p in points]
        observations, _ = env.reset()
        running = torch.ones(env.num_envs, dtype=torch.bool, device=env.device)
        won = torch.zeros_like(running)
        for _ in range(int(cfg.episode_length_s / env.step_dt)):
            with torch.inference_mode():
                blocks = observations['policy'].split(each)
                action = torch.cat([policy(block) for policy, block in zip(policies, blocks)])
            observations, _, terminated, timeout, _ = env.step(action)
            ended = running & (terminated | timeout)
            won |= ended & env.termination_manager.get_term('success')
            running &= ~ended
            if not running.any():
                break
        rates = won.float().reshape(-1, each).mean(1).tolist()
        env.close()
    path = args.curve
    data = json.loads(path.read_text()) if path.exists() else {}
    data['with_errors' if args.robust else 'exact'] = {
        'picks_per_point': each,
        'points': [{'iteration': step, 'minutes': round(minutes, 2), 'phase': phase, 'success': round(rate, 4)}
                   for (step, minutes, phase, _), rate in zip(points, rates)]}
    path.write_text(json.dumps(data, indent=1) + '\n')
    for (step, minutes, _, _), rate in zip(points, rates):
        print(f'{step:5d}  {minutes:5.1f} min  {rate:.3f}')


def look(viewer, eye, target):
    viewer.set_camera_view(eye.tolist(), target.tolist())


def light(cfg, env):
    """Less light than the default, which washes the colors out."""
    env.sim.visualizers[0]._viewer.renderer.exposure = 0.9
    return env.sim.visualizers[0]


def film(args):
    """The same apple picked by the policy of several checkpoints."""
    import numpy as np
    from PIL import Image

    from applepic_learning.pick_apple import mdp

    files = {step: file for step, _, _, file in checkpoints()[::-1]}
    steps = FILM + (FILM[-1],) * 3       # three more rows of robots, in the background of the last one
    sizes = 7                            # worlds per row: one per apple size
    cfg, build = make_env(args, len(steps) * sizes)
    cfg.sim.default_visualizer_cfg.window.size = (480, 560)
    with launch_simulation(cfg, args):
        env = build()
        policies = [actor(files[step], env.device) for step in steps]
        shown = [sizes * i + args.world for i in range(len(FILM))]
        env.reset()
        t = mdp.task(env)
        ids = torch.tensor(shown, device=env.device)
        joints = t.stowed_pose.expand(len(ids), -1).clone()
        apple = t.apple_position()[ids].clone()
        apple[:, :2] = apple.new_tensor(args.apple)
        mdp.write_state(env, ids, joints, joints.clone(), apple)
        env.sim.forward()
        env.scene.update(0.0)
        observations = env.observation_manager.compute()
        viewer = light(cfg, env)
        origins = env.scene.env_origins.cpu().numpy()
        ended = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
        for frame in range(int(args.seconds / env.step_dt)):
            if frame % args.step == 0:
                for step, i in zip(FILM, shown):
                    if ended[i]:         # no more images once the apple is in the basket and the arm folded
                        continue
                    look(viewer, origins[i] + args.eye, origins[i] + args.target)
                    folder = args.out / f'{step:04d}'
                    folder.mkdir(parents=True, exist_ok=True)
                    Image.fromarray(np.asarray(viewer.render_rgb_array())).save(folder / f'{frame:05d}.jpg', quality=92)
            with torch.inference_mode():
                blocks = observations['policy'].split(sizes)
                action = torch.cat([policy(block) for policy, block in zip(policies, blocks)])
            observations, _, terminated, timeout, _ = env.step(action)
            ended |= terminated | timeout
        env.close()


def crowd(args):
    """One wide image of many robots practising."""
    import numpy as np
    from PIL import Image

    cfg, build = make_env(args, args.robots)
    cfg.sim.default_visualizer_cfg.window.size = (1600, 640)
    with launch_simulation(cfg, args):
        env = build()
        policy = actor(checkpoints()[-1][3], env.device)
        observations, _ = env.reset()
        for frame in range(int(args.seconds / env.step_dt)):
            with torch.inference_mode():
                observations, *_ = env.step(policy(observations['policy']))
        viewer = light(cfg, env)
        origins = env.scene.env_origins.cpu().numpy()
        corner = origins[np.argmax(origins[:, 0] + origins[:, 1])]
        look(viewer, corner + (-6.5, -6.5, 3.2), corner + (-12.0, -12.6, 0.0))   # from inside the grid: no border in view
        args.out.mkdir(parents=True, exist_ok=True)
        Image.fromarray(np.asarray(viewer.render_rgb_array())).save(args.out / 'crowd.jpg', quality=92)
        env.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('mode', choices=('curve', 'film', 'crowd'))
    parser.add_argument('--look', action='store_true', help='start from the pose where the robot looks at the apple, not folded')
    parser.add_argument('--robust', action='store_true', help='with the sensor and motor errors of M18')
    parser.add_argument('--picks', type=int, default=192, help='curve: picks per checkpoint')
    parser.add_argument('--curve', type=Path, default=ROOT / 'reports' / 'learning_curve.json', help='curve: file to update')
    parser.add_argument('--every', type=int, default=1, help='curve: use one checkpoint out of N')
    parser.add_argument('--out', type=Path, default=ROOT.parent / 'artifacts' / 'media_raw' / 'learning')
    parser.add_argument('--seconds', type=float, default=9.0, help='film, crowd: simulated time')
    parser.add_argument('--step', type=int, default=3, help='film: one image every N policy steps (30 Hz)')
    parser.add_argument('--world', type=int, default=4, help='film: apple size, 0 (6 cm) to 6 (9 cm)')
    parser.add_argument('--apple', type=float, nargs=2, default=(0.32, 0.05), help='film: place of the apple, robot frame')
    parser.add_argument('--robots', type=int, default=1024, help='crowd: number of robots')
    parser.add_argument('--eye', type=float, nargs=3, default=(0.86, 0.56, 0.50))
    parser.add_argument('--target', type=float, nargs=3, default=(0.12, 0.00, 0.17))
    add_launcher_args(parser)
    args = parser.parse_args()
    {'curve': curve, 'film': film, 'crowd': crowd}[args.mode](args)


if __name__ == '__main__':
    main()
