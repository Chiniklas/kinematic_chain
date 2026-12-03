"""Author the canonical black-bolt and pearl-white-nut USD materials.

Run this after regenerating any retained nut/bolt USD. The script needs Isaac
Kit's USD Python bindings, so invoke it from the Isaac Lab environment.
"""

from __future__ import annotations

from pathlib import Path

from isaaclab.app import AppLauncher


ASSET_ROOT = Path(__file__).resolve().parent
APPEARANCES = {
    "bolt": {
        "material_name": "BoltBlack",
        "diffuse_color": (0.008, 0.008, 0.012),
        "metallic": 0.35,
        "roughness": 0.28,
        "clearcoat": 0.05,
        "clearcoatRoughness": 0.2,
    },
    "nut": {
        "material_name": "NutPearlWhite",
        "diffuse_color": (0.92, 0.91, 0.86),
        "metallic": 0.08,
        "roughness": 0.2,
        "clearcoat": 0.35,
        "clearcoatRoughness": 0.12,
    },
}


def _asset_kind(path: Path) -> str:
    return "nut" if "nut" in path.stem.lower() else "bolt"


def _author_material(path: Path) -> int:
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

    stage = Usd.Stage.Open(str(path))
    if stage is None:
        raise RuntimeError(f"Could not open USD stage: {path}")
    root = stage.GetDefaultPrim()
    if not root:
        roots = list(stage.GetPseudoRoot().GetChildren())
        if len(roots) != 1:
            raise RuntimeError(f"Expected one root prim in {path}, got {len(roots)}")
        root = roots[0]

    appearance = APPEARANCES[_asset_kind(path)]
    looks_path = root.GetPath().AppendChild("Looks")
    material_path = looks_path.AppendChild(appearance["material_name"])
    shader_path = material_path.AppendChild("PreviewSurface")
    UsdGeom.Scope.Define(stage, looks_path)
    material = UsdShade.Material.Define(stage, material_path)
    shader = UsdShade.Shader.Define(stage, shader_path)
    shader.CreateIdAttr("UsdPreviewSurface")
    # Remove the obsolete spelling if this script was run with an older
    # version; UsdPreviewSurface uses camelCase for this input.
    shader.GetPrim().RemoveProperty("inputs:clearcoat_roughness")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
        Gf.Vec3f(*appearance["diffuse_color"])
    )
    for name in (
        "metallic",
        "roughness",
        "clearcoat",
        "clearcoatRoughness",
    ):
        shader.CreateInput(name, Sdf.ValueTypeNames.Float).Set(appearance[name])
    material.CreateSurfaceOutput().ConnectToSource(
        shader.ConnectableAPI(), "surface"
    )

    meshes = [prim for prim in stage.Traverse() if prim.IsA(UsdGeom.Mesh)]
    if not meshes:
        raise RuntimeError(f"No mesh prim found in {path}")
    color = Gf.Vec3f(*appearance["diffuse_color"])
    for prim in meshes:
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)
        gprim = UsdGeom.Gprim(prim)
        gprim.CreateDisplayColorAttr().Set([color])
        gprim.CreateDisplayOpacityAttr().Set([1.0])
    stage.GetRootLayer().Save()
    return len(meshes)


def main() -> None:
    app = AppLauncher(headless=True).app
    try:
        paths = sorted(ASSET_ROOT.glob("m*/*.usd"))
        if not paths:
            raise RuntimeError(f"No retained USD assets found under {ASSET_ROOT}")
        for path in paths:
            mesh_count = _author_material(path)
            print(f"authored {path.relative_to(ASSET_ROOT)} ({mesh_count} mesh)")
    finally:
        app.close()


if __name__ == "__main__":
    main()
