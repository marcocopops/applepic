"""Images of the scene with OVRTX (NVIDIA RTX renderer), without the Isaac Sim application."""
import os
import tempfile

import numpy as np

# Usage data is sent to NVIDIA by default (ovrtx/TELEMETRY.md): off, before the library starts.
os.environ['NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED'] = '1'
import ovrtx  # noqa: E402

ovrtx.library_telemetry_opt_out()

MODES = {
    'pathtracing': {'omni:rtx:rendermode': ('Token', 'RealTimePathTracing')},
    'minimal': {'omni:rtx:rendermode': ('Token', 'MinimalRendering'), 'omni:rtx:minimal:mode': ('Int', 3),
                'omni:rtx:minimal:castShadows': ('Bool', True)},
}


class Images:
    def __init__(self, usd, bodies, log=os.path.join(tempfile.gettempdir(), 'applepic_ovrtx.log')):
        self.renderer = ovrtx.Renderer(ovrtx.RendererConfig(log_level='warn', log_file_path=log, suppress_deprecation_warnings=True))
        self.renderer.open_usd(str(usd))
        self.bodies = list(bodies)
        self.paths = [f'/World/bodies/{name}' for name in self.bodies]

    def place(self, poses):
        """`poses`: body name -> (4, 4)."""
        rows = np.stack([poses[name] for name in self.bodies]).transpose(0, 2, 1)
        self.renderer.write_attribute(self.paths, 'omni:xform', np.ascontiguousarray(rows, np.float64), semantic=ovrtx.Semantic.XFORM_MAT4x4)

    def render(self, names, elapsed):
        """RGB pictures (height, width, 3) of these cameras; `elapsed` [s] since the last call.

        Always ask for the same cameras: when the list changes, OVRTX builds its buffers again (T3a).
        """
        out = {}
        products = self.renderer.step({f'/Render/{name}' for name in names}, elapsed)
        for path, product in products.items():
            for frame in product.frames:
                with frame.render_vars['/Render/Vars/LdrColor'].map(device=ovrtx.Device.CPU) as pixels:
                    out[path.rsplit('/', 1)[-1]] = np.array(np.from_dlpack(pixels))[..., :3].copy()
        return out
