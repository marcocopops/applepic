"""Check the learning environment: GPU, driver, torch build and a CUDA matrix product.

Run from `learning/`: `uv run python scripts/check_env.py`. Exit code 0 only if everything passes.
"""

import subprocess
import sys
from importlib.metadata import version

import torch

PACKAGES = ('isaaclab', 'newton', 'mujoco-warp', 'warp-lang', 'rsl-rl-lib-extras', 'onnxruntime')


def driver_version() -> str:
    try:
        result = subprocess.run(
            ['nvidia-smi', '--query-gpu=driver_version', '--format=csv,noheader'],
            capture_output=True, text=True, timeout=20)
    except (OSError, subprocess.TimeoutExpired) as error:
        return f'nvidia-smi failed: {error}'
    lines = (result.stdout or result.stderr).strip().splitlines()
    return lines[0] if lines else f'nvidia-smi exit code {result.returncode}'


def main() -> int:
    print(f'python            {sys.version.split()[0]}')
    print(f'torch             {torch.__version__} (built for CUDA {torch.version.cuda})')
    for package in PACKAGES:
        print(f'{package:<17} {version(package)}')
    print(f'driver            {driver_version()}')

    if not torch.cuda.is_available():
        print('FAIL: torch sees no CUDA device')
        return 1

    gpu = torch.cuda.get_device_properties(0)
    arch = f'sm_{gpu.major}{gpu.minor}'
    built_for = torch.cuda.get_arch_list()
    print(f'GPU               {gpu.name}, {gpu.total_memory / 2**30:.2f} GiB VRAM')
    print(f'capability        {gpu.major}.{gpu.minor} ({arch}); torch built for {" ".join(built_for)}')
    if arch not in built_for:
        print(f'FAIL: this torch build has no {arch} kernels')
        return 1

    # Same product on both devices: a wrong kernel would run but give other numbers.
    generator = torch.Generator().manual_seed(0)
    a = torch.randn(1024, 1024, generator=generator)
    b = torch.randn(1024, 1024, generator=generator)
    error = ((a.cuda() @ b.cuda()).cpu() - a @ b).abs().max().item()
    print(f'CUDA matmul       max difference with CPU {error:.1e}')
    if not error < 1e-2:
        print('FAIL: CUDA matmul differs from CPU')
        return 1

    print('PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
