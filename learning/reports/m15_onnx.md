# M15 — ONNX export and CPU replay

Run on 2026-12-27 on the M14 policy (`model_799.pt`) with `scripts/check_onnx.py`.

| | Measured | Criterion |
|---|---|---|
| Observations compared | 1000 (4 environments x 250 steps from home) | 1000 |
| Maximum absolute action difference | 2.1e-6 | < 1e-4 |
| Median CPU time per step | 0.010 ms (99th percentile 0.015 ms) | < 5 ms |

- The reference actions are those that drove the simulation (torch, GPU). onnxruntime ran on the laptop CPU, one thread, one
  observation at a time. A Raspberry Pi 5 was not measured.
- The time is the network only: building the observation is not included.
- Network: 60 observations, 6 actions, 475 kB in two files, `policy.onnx` and `policy.onnx.data`: **copy both**.

## For M21
- **Clip the actions to [-1, 1].** The network does not: here its outputs have a standard deviation of 1.37. The simulation clips them
  (`clip_actions = 1.0` in the PPO configuration) before scaling.
- The observation normalization is inside the ONNX file: give it raw observations.
- The policy runs at 30 Hz, but the joint target `measured position + scale x action` is recomputed at 120 Hz.
