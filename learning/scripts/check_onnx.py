"""Compare an exported ONNX policy (onnxruntime, CPU) with the torch policy that drove the simulation.

Runs `isaaclab play` on a checkpoint: it exports `exported/policy.onnx` next to the checkpoint, then plays the
torch policy on the GPU while this module records the observations and actions. The same observations are then
given to onnxruntime on the CPU, one at a time as on the robot.

    env -u PYTHONPATH uv run python scripts/check_onnx.py --checkpoint logs/.../model_799.pt [--output report.json]

Exit code 0 if the largest action difference is under 1e-4 and the median CPU time per step under 5 ms.
"""

import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np

NUM_ENVS = 4
STEPS = 250  # 8.3 s at 30 Hz: approach, grasp, transport and part of the insertion
MAX_DIFFERENCE = 1e-4
MAX_MEDIAN_MS = 5.0
RECORD_VARIABLE = 'APPLEPIC_ONNX_RECORD'


def record() -> list[str]:
    """`--external_callback` of `isaaclab play`: save what the policy saw and answered, then stop."""
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

    original_step = RslRlVecEnvWrapper.step
    observations, actions = [], []

    def recording_step(self, action):
        # Before the step, the environment still holds the observation the policy has just used.
        observations.append(self.get_observations()['policy'].cpu().numpy().copy())
        actions.append(action.cpu().numpy().copy())
        if len(actions) == STEPS:
            np.savez(os.environ[RECORD_VARIABLE], obs=np.concatenate(observations), actions=np.concatenate(actions))
            raise SystemExit(0)
        return original_step(self, action)

    RslRlVecEnvWrapper.step = recording_step
    return sys.argv[1:]


def play(checkpoint: Path, task: str, presets: str, recording: Path) -> None:
    environment = {**os.environ, RECORD_VARIABLE: str(recording), 'PYTHONPATH': str(Path(__file__).parent)}
    command = [
        str(Path(sys.executable).parent / 'isaaclab'), 'play', '--rl_library', 'rsl_rl', '--task', task,
        '--num_envs', str(NUM_ENVS), '--checkpoint', str(checkpoint), '--visualizer', 'none',
        '--external_callback', 'check_onnx.record', *([f'presets={presets}'] if presets else [])]
    result = subprocess.run(command, env=environment, capture_output=True, text=True, timeout=600)
    if not recording.exists():
        sys.exit(f'FAIL: nothing recorded, isaaclab play exit code {result.returncode}\n'
                 + (result.stdout + result.stderr)[-3000:])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--checkpoint', type=Path, required=True)
    parser.add_argument('--task', default='IsaacTutorial-Place-Vial-SO101')
    parser.add_argument('--presets', default='newton_mjwarp', help="'' for our tasks, which have none")
    parser.add_argument('--output', type=Path, help='also write the results as JSON')
    args = parser.parse_args()

    import onnxruntime

    checkpoint = args.checkpoint.resolve(strict=True)
    with tempfile.TemporaryDirectory() as folder:
        recording = Path(folder) / 'recording.npz'
        play(checkpoint, args.task, args.presets, recording)
        data = np.load(recording)
        observations, torch_actions = data['obs'], data['actions']

    model = checkpoint.parent / 'exported' / 'policy.onnx'
    options = onnxruntime.SessionOptions()
    options.intra_op_num_threads = 1
    session = onnxruntime.InferenceSession(str(model), options, providers=['CPUExecutionProvider'])
    name = session.get_inputs()[0].name

    onnx_actions = np.empty_like(torch_actions)
    times_ms = np.empty(len(observations))
    for index, observation in enumerate(observations):
        start = time.perf_counter()
        onnx_actions[index] = session.run(None, {name: observation[None]})[0][0]
        times_ms[index] = (time.perf_counter() - start) * 1000

    results = {
        'model': str(model),
        'model_bytes': sum(path.stat().st_size for path in model.parent.glob('policy.onnx*')),
        'samples': len(observations),
        'observation_size': observations.shape[1],
        'action_size': torch_actions.shape[1],
        'finite': bool(np.isfinite(observations).all() and np.isfinite(torch_actions).all()),
        'action_std': float(torch_actions.std()),
        'max_action_difference': float(np.abs(onnx_actions - torch_actions).max()),
        'cpu_ms_median': float(np.median(times_ms)),
        'cpu_ms_p99': float(np.percentile(times_ms, 99)),
        'cpu_threads': 1,
    }
    results['passed'] = bool(
        results['finite'] and results['samples'] >= 1000
        and results['max_action_difference'] < MAX_DIFFERENCE and results['cpu_ms_median'] < MAX_MEDIAN_MS)
    text = json.dumps(results, indent=2)
    print(text)
    if args.output:
        args.output.write_text(text + '\n')
    print('PASS' if results['passed'] else 'FAIL')
    return 0 if results['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
