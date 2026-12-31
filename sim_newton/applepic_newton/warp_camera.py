"""The same scene with the ray tracer of Newton (Warp), for comparison: one sun, flat ambient light, no sky picture."""
import numpy as np
import warp as wp

import newton
from newton.sensors import SensorCamera

from .physics import transform
from .usd import FROM_OPTICAL


class Images:
    def __init__(self, parts, cameras, bodies):
        builder = newton.ModelBuilder()
        self.bodies, index = list(bodies), {'': -1}
        for name in self.bodies:
            index[name] = builder.add_body(label=name, mass=1.0, inertia=wp.mat33(np.eye(3, dtype=np.float32)))
        look = newton.ModelBuilder.ShapeConfig(density=0.0, has_shape_collision=False, has_particle_collision=False)
        for part in parts:
            mesh = newton.Mesh(part.vertices, part.faces.ravel(), normals=part.normals, uvs=part.uv, compute_inertia=False,
                               texture=part.material.picture or None)
            builder.add_shape_mesh(index[part.body], xform=None if part.offset is None else transform(part.offset), mesh=mesh, cfg=look,
                                   color=(1.0, 1.0, 1.0) if part.material.picture else part.material.color)
        self.model = builder.finalize(device='cuda:0')
        self.state = self.model.state()
        self.sensor = SensorCamera(self.model)
        self.sensor.create_default_light(enable_shadows=True)
        config = self.sensor.default_render_config
        config.enable_shadows = config.enable_textures = config.enable_ambient_lighting = True
        config.enable_backface_culling = False
        self.sensor.default_clear_data = SensorCamera.ClearData(clear_color=0xFFFFCCB3)
        self.cameras = {name: (camera, SensorCamera.compute_camera_rays_pinhole(
            camera['width'], camera['height'], fov=2 * float(np.arctan(np.tan(camera['hfov'] / 2) * camera['height'] / camera['width'])),
            device='cuda:0'), self.sensor.allocate_image_color(1, camera['width'], camera['height'])) for name, camera in cameras.items()}
        self.poses = {}

    def place(self, poses):
        self.poses = {**poses, '': np.eye(4)}
        self.state.body_q.assign([transform(poses[name]) for name in self.bodies])

    def render(self, names, elapsed):
        self.model.bvh_refit_shapes(self.state)
        out = {}
        for name in names:
            camera, rays, picture = self.cameras[name]
            place = wp.array([transform(self.poses[camera['body']] @ camera['offset'] @ FROM_OPTICAL)], dtype=wp.transformf, device='cuda:0')
            self.sensor.update(self.state, place, rays, color_image=picture)
            rgba = SensorCamera.Utils.to_rgba_from_color(picture).numpy()
            out[name] = rgba.reshape(camera['height'], camera['width'], 4)[..., :3].copy()
        return out
