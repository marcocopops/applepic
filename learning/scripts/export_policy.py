"""Copy the ONNX export of `isaaclab play` to policies/: one file, without the paths of this computer, same outputs (CPU).

    env -u PYTHONPATH CUDA_VISIBLE_DEVICES= .venv/bin/python scripts/export_policy.py <run>/exported/policy.onnx policies/pick_crate.onnx
"""

import sys

import numpy as np
import onnx
import onnxruntime


def main():
    source, target = sys.argv[1:3]
    model = onnx.load(source)
    for item in (model, model.graph, *model.graph.node, *model.graph.input, *model.graph.output, *model.graph.value_info,
                 *model.graph.initializer):
        item.doc_string = ''
        del item.metadata_props[:]
    onnx.save(model, target, save_as_external_data=False)
    with open(target, 'rb') as f:
        assert b'/home' not in f.read(), 'a path is left in the file'
    a, b = (onnxruntime.InferenceSession(path, providers=['CPUExecutionProvider']) for path in (source, target))
    rows = np.random.default_rng(0).normal(size=(200, 1, *a.get_inputs()[0].shape[1:])).astype(np.float32)
    worst = max(np.abs(a.run(None, {'obs': x})[0] - b.run(None, {'obs': x})[0]).max() for x in rows)
    assert worst < 1e-5, worst
    print(target, 'largest difference', worst)


if __name__ == '__main__':
    main()
