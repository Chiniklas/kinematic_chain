"""Build the franka workcell's lab bench: walnut top on round metal legs.

Measured bench geometry (2026-08-26): 3 cm top and four 3 cm diameter tubular
metal legs. Defaults produce the 60 x 80 cm franka table used by the
forge_franka families; the top surface sits at local z=0 (same convention as
``walnut_table.usd``) and the leg bottoms reach ``--floor-z``.

    python -u assets/table/author_lab_bench_table.py \
        --size-x 0.8 --size-y 0.6 --floor-z -0.75 --output lab_bench_60x80.usd
"""

from __future__ import annotations

import argparse
from pathlib import Path

from isaaclab.app import AppLauncher


ASSET_DIR = Path(__file__).resolve().parent
OUTPUT_PATH = ASSET_DIR / "lab_bench_60x80.usd"
TEXTURE_ASSET_PATH = "./textures/walnut_albedo.png"

TABLE_SIZE_X = 0.80
TABLE_SIZE_Y = 0.60
TOP_THICKNESS = 0.03
FLOOR_Z = -0.75
LEG_DIAMETER = 0.03
# Keep the tube fully under the top, clear of the edge the robot works over.
LEG_INSET = 0.05

TOP_FALLBACK_COLOR = (0.22, 0.09, 0.035)
LEG_COLOR = (0.62, 0.64, 0.66)


def _box_mesh(stage, path, *, center, size, uv_scale=(1.0, 1.0)):
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics

    cx, cy, cz = center
    hx, hy, hz = (0.5 * value for value in size)
    points = [
        Gf.Vec3f(cx - hx, cy - hy, cz - hz),
        Gf.Vec3f(cx + hx, cy - hy, cz - hz),
        Gf.Vec3f(cx + hx, cy + hy, cz - hz),
        Gf.Vec3f(cx - hx, cy + hy, cz - hz),
        Gf.Vec3f(cx - hx, cy - hy, cz + hz),
        Gf.Vec3f(cx + hx, cy - hy, cz + hz),
        Gf.Vec3f(cx + hx, cy + hy, cz + hz),
        Gf.Vec3f(cx - hx, cy + hy, cz + hz),
    ]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr([4] * 6)
    mesh.CreateFaceVertexIndicesAttr(
        [
            0, 3, 2, 1,
            4, 5, 6, 7,
            0, 1, 5, 4,
            1, 2, 6, 5,
            2, 3, 7, 6,
            3, 0, 4, 7,
        ]
    )
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    u, v = uv_scale
    face_uvs = [
        Gf.Vec2f(0.0, 0.0),
        Gf.Vec2f(u, 0.0),
        Gf.Vec2f(u, v),
        Gf.Vec2f(0.0, v),
    ] * 6
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
        "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying
    )
    st.Set(face_uvs)
    mesh.CreateDisplayColorAttr().Set([Gf.Vec3f(*TOP_FALLBACK_COLOR)])
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    return mesh


def _leg_cylinder(stage, path, *, center, radius, height):
    """A real round leg: USD Cylinder geometry, collided as a capsule-free
    convex hull so PhysX keeps the circular cross-section."""
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

    cylinder = UsdGeom.Cylinder.Define(stage, path)
    cylinder.CreateAxisAttr(UsdGeom.Tokens.z)
    cylinder.CreateRadiusAttr(radius)
    cylinder.CreateHeightAttr(height)
    cylinder.CreateExtentAttr(
        [Gf.Vec3f(-radius, -radius, -0.5 * height), Gf.Vec3f(radius, radius, 0.5 * height)]
    )
    UsdGeom.Xformable(cylinder).AddTranslateOp().Set(Gf.Vec3d(*center))
    cylinder.CreateDisplayColorAttr().Set([Gf.Vec3f(*LEG_COLOR)])
    UsdPhysics.CollisionAPI.Apply(cylinder.GetPrim())
    mesh_collision = UsdPhysics.MeshCollisionAPI.Apply(cylinder.GetPrim())
    mesh_collision.CreateApproximationAttr().Set(UsdPhysics.Tokens.convexHull)
    PhysxSchema.PhysxCollisionAPI.Apply(cylinder.GetPrim())
    return cylinder


def _surface_material(stage, root_path, name, color, *, roughness, metallic):
    from pxr import Gf, Sdf, UsdGeom, UsdShade

    looks_path = root_path.AppendChild("Looks")
    UsdGeom.Scope.Define(stage, looks_path)
    material = UsdShade.Material.Define(stage, looks_path.AppendChild(name))
    surface = UsdShade.Shader.Define(stage, material.GetPath().AppendChild("PreviewSurface"))
    surface.CreateIdAttr("UsdPreviewSurface")
    surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    surface.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    surface.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    material.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), "surface")
    return material


def _walnut_material(stage, root_path):
    """Create the same portable walnut material as ``walnut_table.usd``."""

    from pxr import Sdf, UsdShade

    material = UsdShade.Material.Define(
        stage, root_path.AppendChild("Looks").AppendChild("WalnutTableMaterial")
    )
    surface = UsdShade.Shader.Define(
        stage, material.GetPath().AppendChild("PreviewSurface")
    )
    surface.CreateIdAttr("UsdPreviewSurface")
    surface.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.34)
    surface.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)

    texture = UsdShade.Shader.Define(
        stage, material.GetPath().AppendChild("WalnutAlbedo")
    )
    texture.CreateIdAttr("UsdUVTexture")
    texture.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(TEXTURE_ASSET_PATH)
    texture.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    texture.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
    texture.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
    texture.CreateOutput("rgb", Sdf.ValueTypeNames.Color3f)

    reader = UsdShade.Shader.Define(
        stage, material.GetPath().AppendChild("TexcoordReader")
    )
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)
    texture.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
        reader.ConnectableAPI(), "result"
    )
    surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
        texture.ConnectableAPI(), "rgb"
    )
    material.CreateSurfaceOutput().ConnectToSource(
        surface.ConnectableAPI(), "surface"
    )
    return material


def _physics_material(stage, root_path):
    from pxr import UsdPhysics, UsdShade

    material = UsdShade.Material.Define(
        stage, root_path.AppendChild("Looks").AppendChild("TablePhysicsMaterial")
    )
    physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics.CreateStaticFrictionAttr(0.8)
    physics.CreateDynamicFrictionAttr(0.6)
    physics.CreateRestitutionAttr(0.0)
    return material


def build_asset(
    size_x: float = TABLE_SIZE_X,
    size_y: float = TABLE_SIZE_Y,
    output_path: Path = OUTPUT_PATH,
    floor_z: float = FLOOR_Z,
    top_thickness: float = TOP_THICKNESS,
    leg_diameter: float = LEG_DIAMETER,
):
    from pxr import Kind, Usd, UsdGeom, UsdShade

    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/LabBenchTable").GetPrim()
    stage.SetDefaultPrim(root)
    Usd.ModelAPI(root).SetKind(Kind.Tokens.component)

    top_material = _walnut_material(stage, root.GetPath())
    leg_material = _surface_material(
        stage, root.GetPath(), "TableLegMaterial", LEG_COLOR, roughness=0.30, metallic=0.9
    )
    physics_material = _physics_material(stage, root.GetPath())

    top = _box_mesh(
        stage,
        "/LabBenchTable/Top",
        center=(0.0, 0.0, -0.5 * top_thickness),
        size=(size_x, size_y, top_thickness),
        uv_scale=(3.0 * size_x, 3.0 * size_y),
    )

    leg_radius = 0.5 * leg_diameter
    leg_height = -top_thickness - floor_z
    leg_center_z = floor_z + 0.5 * leg_height
    leg_offset_x = 0.5 * size_x - LEG_INSET
    leg_offset_y = 0.5 * size_y - LEG_INSET
    legs = []
    for name, x_sign, y_sign in (
        ("FrontLeft", -1.0, 1.0),
        ("FrontRight", -1.0, -1.0),
        ("BackLeft", 1.0, 1.0),
        ("BackRight", 1.0, -1.0),
    ):
        legs.append(
            _leg_cylinder(
                stage,
                f"/LabBenchTable/Leg{name}",
                center=(x_sign * leg_offset_x, y_sign * leg_offset_y, leg_center_z),
                radius=leg_radius,
                height=leg_height,
            )
        )

    for prim, visual_material in ((top, top_material), *((leg, leg_material) for leg in legs)):
        binding = UsdShade.MaterialBindingAPI.Apply(prim.GetPrim())
        binding.Bind(visual_material)
        binding.Bind(physics_material, UsdShade.Tokens.weakerThanDescendants, "physics")

    stage.GetRootLayer().Export(str(output_path))
    return 1 + len(legs)


def main():
    parser = argparse.ArgumentParser(description="Author the lab bench table USD asset.")
    parser.add_argument("--size-x", type=float, default=TABLE_SIZE_X, help="Top extent along x, metres.")
    parser.add_argument("--size-y", type=float, default=TABLE_SIZE_Y, help="Top extent along y, metres.")
    parser.add_argument("--top-thickness", type=float, default=TOP_THICKNESS, help="Top slab thickness, metres.")
    parser.add_argument("--leg-diameter", type=float, default=LEG_DIAMETER, help="Round leg diameter, metres.")
    parser.add_argument(
        "--floor-z",
        type=float,
        default=FLOOR_Z,
        help="Leg-bottom z in table-local coords (negative table height, top surface at 0).",
    )
    parser.add_argument("--output", type=str, default=OUTPUT_PATH.name, help="Output USD name inside assets/table/.")
    args = parser.parse_args()
    output_path = ASSET_DIR / args.output

    app = AppLauncher(headless=True).app
    try:
        prim_count = build_asset(
            args.size_x,
            args.size_y,
            output_path,
            args.floor_z,
            args.top_thickness,
            args.leg_diameter,
        )
        print(f"authored {output_path} ({prim_count} collision prims)")
    finally:
        app.close()


if __name__ == "__main__":
    main()
