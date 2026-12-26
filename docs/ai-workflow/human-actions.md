# Human actions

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
