"""Build the portable, USD-level standard walnut table asset.

Defaults reproduce the shared 1 m square table (``walnut_table.usd``); pass
``--size-x/--size-y/--output`` for variants, e.g. the franka workcell's
0.8 x 0.6 m top:

    python -u assets/table/author_walnut_table.py \
        --size-x 0.8 --size-y 0.6 --output walnut_table_60x80.usd
"""

from __future__ import annotations

import argparse
from pathlib import Path

from isaaclab.app import AppLauncher


ASSET_DIR = Path(__file__).resolve().parent
OUTPUT_PATH = ASSET_DIR / "walnut_table.usd"
TEXTURE_ASSET_PATH = "./textures/walnut_albedo.png"

TABLE_SIZE = 1.0
TOP_THICKNESS = 0.08
FLOOR_Z = -1.05
LEG_SIZE = 0.08
LEG_INSET = 0.09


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
    mesh.CreateDisplayColorAttr().Set([Gf.Vec3f(0.22, 0.09, 0.035)])
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    return mesh


def _walnut_material(stage, root_path):
    from pxr import Sdf, UsdGeom, UsdShade

    looks_path = root_path.AppendChild("Looks")
    UsdGeom.Scope.Define(stage, looks_path)
    material = UsdShade.Material.Define(
        stage, looks_path.AppendChild("WalnutTableMaterial")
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
    size_x: float = TABLE_SIZE,
    size_y: float = TABLE_SIZE,
    output_path: Path = OUTPUT_PATH,
    floor_z: float = FLOOR_Z,
):
    from pxr import Kind, Usd, UsdGeom, UsdShade

    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/WalnutTable").GetPrim()
    stage.SetDefaultPrim(root)
    Usd.ModelAPI(root).SetKind(Kind.Tokens.component)
    visual_material = _walnut_material(stage, root.GetPath())
    physics_material = _physics_material(stage, root.GetPath())

    meshes = [
        _box_mesh(
            stage,
            "/WalnutTable/Top",
            center=(0.0, 0.0, -0.5 * TOP_THICKNESS),
            size=(size_x, size_y, TOP_THICKNESS),
            uv_scale=(3.0 * size_x, 3.0 * size_y),
        )
    ]
    leg_height = -TOP_THICKNESS - floor_z
    leg_center_z = floor_z + 0.5 * leg_height
    leg_offset_x = 0.5 * size_x - LEG_INSET
    leg_offset_y = 0.5 * size_y - LEG_INSET
    for name, x_sign, y_sign in (
        ("FrontLeft", -1.0, 1.0),
        ("FrontRight", -1.0, -1.0),
        ("BackLeft", 1.0, 1.0),
        ("BackRight", 1.0, -1.0),
    ):
        meshes.append(
            _box_mesh(
                stage,
                f"/WalnutTable/Leg{name}",
                center=(x_sign * leg_offset_x, y_sign * leg_offset_y, leg_center_z),
                size=(LEG_SIZE, LEG_SIZE, leg_height),
                uv_scale=(1.0, 3.0),
            )
        )

    for mesh in meshes:
        binding = UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim())
        binding.Bind(visual_material)
        binding.Bind(
            physics_material,
            UsdShade.Tokens.weakerThanDescendants,
            "physics",
        )
    stage.GetRootLayer().Export(str(output_path))
    return len(meshes)


def main():
    parser = argparse.ArgumentParser(description="Author the walnut table USD asset.")
    parser.add_argument("--size-x", type=float, default=TABLE_SIZE, help="Table top extent along x, metres.")
    parser.add_argument("--size-y", type=float, default=TABLE_SIZE, help="Table top extent along y, metres.")
    parser.add_argument(
        "--output", type=str, default=OUTPUT_PATH.name, help="Output USD file name inside assets/table/."
    )
    parser.add_argument(
        "--floor-z",
        type=float,
        default=FLOOR_Z,
        help="Leg-bottom z in table-local coords (negative table height, top surface at 0).",
    )
    args = parser.parse_args()
    output_path = ASSET_DIR / args.output

    app = AppLauncher(headless=True).app
    try:
        mesh_count = build_asset(args.size_x, args.size_y, output_path, args.floor_z)
        print(f"authored {output_path} ({mesh_count} collision meshes)")
    finally:
        app.close()


if __name__ == "__main__":
    main()
