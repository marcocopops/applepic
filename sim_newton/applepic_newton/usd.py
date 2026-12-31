"""Writes the scene and the cameras in a USD file for OVRTX. Moving bodies are Xforms under /World/bodies."""
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade, Vt

from .scene import DOWNLOADS

# OVRTX looks along -z with y up; the ROS optical frame looks along +z with y down.
FROM_OPTICAL = np.diag([1.0, -1.0, -1.0, 1.0])


def linear(color):
    """sRGB to linear light."""
    c = np.asarray(color, float)
    return tuple(np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4))


def gf_matrix(matrix):
    return Gf.Matrix4d(*np.asarray(matrix, float).T.ravel().tolist())     # USD multiplies row vectors


def _material(stage, material):
    path = f'/World/Looks/{material.name}'
    if stage.GetPrimAtPath(path):
        return UsdShade.Material.Get(stage, path)
    out = UsdShade.Material.Define(stage, path)
    surface = UsdShade.Shader.Define(stage, path + '/surface')
    surface.CreateIdAttr('UsdPreviewSurface')
    surface.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*linear(material.color)))
    surface.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(material.roughness)
    surface.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(0.0)
    if material.picture:
        reader = UsdShade.Shader.Define(stage, path + '/st')
        reader.CreateIdAttr('UsdPrimvarReader_float2')
        reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
        place = reader.CreateOutput('result', Sdf.ValueTypeNames.Float2)
        for name, file, kind, output, space in (
                ('diffuseColor', material.picture, Sdf.ValueTypeNames.Color3f, 'rgb', 'sRGB'),
                ('normal', material.normal, Sdf.ValueTypeNames.Normal3f, 'rgb', 'raw'),
                ('roughness', material.rough, Sdf.ValueTypeNames.Float, 'r', 'raw')):
            if not file:
                continue
            texture = UsdShade.Shader.Define(stage, f'{path}/{name}')
            texture.CreateIdAttr('UsdUVTexture')
            # OVRTX draws a picture it does not find in black, without a word
            texture.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(str(Path(file).resolve(strict=True)))
            texture.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(place)
            texture.CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('repeat')
            texture.CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('repeat')
            texture.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set(space)
            if name == 'normal':
                texture.CreateInput('scale', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(2, 2, 2, 1))
                texture.CreateInput('bias', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-1, -1, -1, 0))
            surface.CreateInput(name, kind).ConnectToSource(
                texture.CreateOutput(output, Sdf.ValueTypeNames.Float3 if output == 'rgb' else Sdf.ValueTypeNames.Float))
    out.CreateSurfaceOutput().ConnectToSource(surface.CreateOutput('surface', Sdf.ValueTypeNames.Token))
    return out


def write_scene(path, parts, cameras, settings, sky=1.0, sun=None):
    """`cameras`: name -> dict(body, offset (4, 4) of the optical frame in this body, width, height, hfov, near).

    `settings`: attributes of the render products, name -> (type name, value). `sun`: (strength, elevation, azimuth) or None:
    the sun of the sky picture only.
    """
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, '/World').GetPrim())
    bodies = {p.body for p in parts} | {c['body'] for c in cameras.values()}
    for body in sorted(bodies - {''}):
        UsdGeom.Xform.Define(stage, f'/World/bodies/{body}').AddTransformOp().Set(Gf.Matrix4d(1.0))
    for part in parts:
        mesh = UsdGeom.Mesh.Define(stage, f'/World/bodies/{part.body}/{part.name}' if part.body else f'/World/{part.name}')
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(part.vertices, np.float32)))
        mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(part.normals, np.float32)))
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(part.faces), 3, np.int32)))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.ascontiguousarray(part.faces.ravel(), np.int32)))
        mesh.CreateSubdivisionSchemeAttr('none')
        mesh.CreateDoubleSidedAttr(True)
        UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
            Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(part.uv, np.float32)))
        if part.offset is not None:
            mesh.AddTransformOp().Set(gf_matrix(part.offset))
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(_material(stage, part.material))
    dome = UsdLux.DomeLight.Define(stage, '/World/sky')
    dome.CreateIntensityAttr(sky)
    dome.CreateTextureFileAttr(str(next((DOWNLOADS / 'sky').glob('*.hdr'))))
    dome.CreateTextureFormatAttr('latlong')
    dome.AddRotateXYZOp().Set(Gf.Vec3f(90, 0, 0))       # the pictures have y up
    if sun:
        light = UsdLux.DistantLight.Define(stage, '/World/sun')
        light.CreateIntensityAttr(sun[0])
        light.CreateAngleAttr(0.53)
        light.CreateColorAttr(Gf.Vec3f(1.0, 0.95, 0.86))
        light.AddRotateXYZOp().Set(Gf.Vec3f(0, 90 - sun[1], sun[2]))
    for name, camera in cameras.items():
        prim = UsdGeom.Camera.Define(stage, f'/World/bodies/{camera["body"]}/{name}' if camera['body'] else f'/World/{name}')
        prim.AddTransformOp().Set(gf_matrix(camera['offset'] @ FROM_OPTICAL))
        aperture = 20.955
        prim.CreateHorizontalApertureAttr(aperture)
        prim.CreateVerticalApertureAttr(aperture * camera['height'] / camera['width'])
        prim.CreateFocalLengthAttr(aperture / 2 / np.tan(camera['hfov'] / 2))
        prim.CreateClippingRangeAttr(Gf.Vec2f(camera['near'], 200.0))
        product = stage.DefinePrim(f'/Render/{name}', 'RenderProduct')
        product.SetMetadata('apiSchemas', Sdf.TokenListOp.Create(prependedItems=['OmniRtxSettingsCommonAdvancedAPI_1']))
        product.CreateRelationship('camera').SetTargets([prim.GetPath()])
        product.CreateAttribute('resolution', Sdf.ValueTypeNames.Int2, custom=False).Set(Gf.Vec2i(camera['width'], camera['height']))
        color = stage.DefinePrim('/Render/Vars/LdrColor', 'RenderVar')
        color.CreateAttribute('sourceName', Sdf.ValueTypeNames.String, custom=False).Set('LdrColor')
        product.CreateRelationship('orderedVars').SetTargets([color.GetPath()])
        for key, (kind, value) in {'omni:rtx:background:source:type': ('Token', 'domeLight'),
                                   'omni:rtx:waitForEvents': ('TokenArray', ['AllLoadingFinished', 'OnlyOnFirstRequest']), **settings, **camera.get('settings', {})}.items():
            product.CreateAttribute(key, getattr(Sdf.ValueTypeNames, kind)).Set(value)
    stage.GetRootLayer().Save()
