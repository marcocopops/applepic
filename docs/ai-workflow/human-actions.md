# Human actions

## Now: NVIDIA driver (blocks M14)
Seen on 2026-12-27: the laptop runs kernel 7.0.0-56, but the NVIDIA modules are only installed for 7.0.0-44, so `nvidia-smi` fails.
This also moves the driver from 595.99.02 to 595.112.07. Reboot afterwards, then `nvidia-smi` must show the RTX 5070.
```bash
sudo apt install linux-modules-nvidia-595-open-generic-hwe-24.04
```

## Before M14 (learning environment)
- At least **25 GB of free disk** (22 GB free on 2026-12-27): free some space, then check with `df -h .`. Under 25 GB, sessions do not install.
- `uv` and `git lfs` are missing (Python 3.12 is there):
```bash
sudo apt install git-lfs && git lfs install
curl -LsSf https://astral.sh/uv/install.sh | sh
```
- Approve the NVIDIA docs MCP server (`.mcp.json`): run `claude` once in the repo and accept `nvidia-isaac-docs`.
- Train with the laptop plugged in and the `performance` profile (`powerprofilesctl set performance`). On battery and `balanced`,
  the GPU limit was 42 W (default 55 W, maximum 115 W) on 2026-12-27.

## From M20 (arm in Gazebo)
Sessions cannot use `sudo`.
```bash
sudo apt install ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers
```

## Publishing (when you decide to)
Create the GitHub repo and push yourself; sessions never do.

## After M22
Run `make demo` once on the machine with a screen and check the windows open and the arm picks apples.
