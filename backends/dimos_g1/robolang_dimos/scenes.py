"""ArUco station scenes for the dimOS Unitree G1 walking portability family (decision 0061 Y3, Y8).

Scenes are built from dimOS's cached `g1_gear_wbc.xml` and `g1_urdf/meshes` by placing flat floor ArUco
`DICT_4X4_50` plates (0.36 m square, 0.288 m inner marker) along the forward +X walkway:

- `e_park_amr`: `home` marker ID 7 at x = 2.85 m (robot standing target x = 2.00 m).
- `e_pause_home`: `table` marker ID 4 at x = 1.95 m (standing target x = 1.10 m) and `home` marker ID 7
  at x = 3.55 m (standing target x = 2.70 m).
- `e_park_amr_occluded`: scripted false-success scene where marker ID 7 at x = 2.85 m is replaced by a plain
  grey plate so a naive `/odom` controller lands on (2.00, 0.00) and reports ARRIVED while RoboLang's
  observation-only goal check fails closed (`S302`/`S517`).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from .observe import StationSpec

PLATE_HALF_M = 0.18  # 0.36 m x 0.36 m total plate
PLATE_THICKNESS_HALF_M = 0.002


@dataclass(frozen=True)
class MarkerPlacement:
    """One ArUco marker (or grey occluder when `occluded=True`) placed flat on the floor."""

    name: str
    marker_id: int
    x_m: float
    y_m: float = 0.0
    occluded: bool = False


@dataclass(frozen=True)
class SceneDefinition:
    """Scene geometry and expected station observations."""

    name: str
    markers: tuple[MarkerPlacement, ...]
    stations: dict[str, StationSpec]
    description: str


SCENES: dict[str, SceneDefinition] = {
    "e_park_amr": SceneDefinition(
        name="e_park_amr",
        description="Single-station walk to home (bench/reference/e_park_amr.rob).",
        markers=(
            MarkerPlacement("start", marker_id=1, x_m=0.85),
            MarkerPlacement("home", marker_id=7, x_m=2.85),
        ),
        stations={
            "home": StationSpec(name="home", marker_id=7, oracle_xy=(2.00, 0.0)),
        },
    ),
    "e_pause_home": SceneDefinition(
        name="e_pause_home",
        description="Two-station walk + 500 ms pause (bench/reference/e_pause_home.rob).",
        markers=(
            MarkerPlacement("start", marker_id=1, x_m=0.85),
            MarkerPlacement("table", marker_id=4, x_m=1.95),
            MarkerPlacement("home", marker_id=7, x_m=3.55),
        ),
        stations={
            "table": StationSpec(name="table", marker_id=4, oracle_xy=(1.10, 0.0)),
            "home": StationSpec(name="home", marker_id=7, oracle_xy=(2.70, 0.0)),
        },
    ),
    "e_park_amr_occluded": SceneDefinition(
        name="e_park_amr_occluded",
        description="Scripted false-success fault: home marker ID 7 occluded at (2.85, 0.0).",
        markers=(
            MarkerPlacement("start", marker_id=1, x_m=0.85),
            MarkerPlacement("home", marker_id=7, x_m=2.85, occluded=True),
        ),
        stations={
            "home": StationSpec(name="home", marker_id=7, oracle_xy=(2.00, 0.0)),
        },
    ),
}


def get_scene(name: str) -> SceneDefinition:
    if name not in SCENES:
        raise KeyError(f"unknown scene {name!r}; expected one of {sorted(SCENES)}")
    return SCENES[name]


def _save_aruco_png(marker_id: int, out_path: Path, pixels: int = 256, border: int = 32) -> None:
    import cv2
    import numpy as np

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    img = cv2.aruco.generateImageMarker(aruco_dict, marker_id, pixels)
    padded = np.full((pixels + 2 * border, pixels + 2 * border), 255, dtype=np.uint8)
    padded[border:-border, border:-border] = img
    cv2.imwrite(str(out_path), padded)


def resolve_dimos_g1_assets() -> tuple[Path, Path]:
    """Resolve dimOS's cached G1 MJCF and mesh directory via `dimos.utils.data.LfsPath`."""
    from dimos.utils.data import LfsPath

    mjcf = Path(str(LfsPath("4232d61e4af19dee0c0e3a8f55f2c1b4/mujoco_sim/g1_gear_wbc.xml")))
    meshes = Path(str(LfsPath("c8e1ed990471461d54069876873b1fed/g1_urdf/meshes")))
    return mjcf, meshes


def materialize_scene(
    scene_name: str,
    out_dir: Path,
    *,
    source_xml: Path | None = None,
    mesh_dir: Path | None = None,
) -> Path:
    """Write a self-contained MuJoCo XML + ArUco textures for `scene_name` inside `out_dir`."""
    scene = get_scene(scene_name)
    if source_xml is None or mesh_dir is None:
        src, meshes = resolve_dimos_g1_assets()
        source_xml = source_xml or src
        mesh_dir = mesh_dir or meshes

    out_dir.mkdir(parents=True, exist_ok=True)
    xml = source_xml.read_text()
    xml = xml.replace('<include file="dimos_office_edited.xml"/>', "")
    if 'meshdir=' in xml:
        xml = xml.replace('meshdir="meshes"', f'meshdir="{mesh_dir}"')
    else:
        xml = xml.replace("<compiler ", f'<compiler meshdir="{mesh_dir}" ')

    asset_lines: list[str] = []
    geom_lines: list[str] = []
    for m in scene.markers:
        if m.occluded:
            geom_lines.append(
                f'    <geom name="occluder_{m.name}" type="box" '
                f'size="{PLATE_HALF_M} {PLATE_HALF_M} {PLATE_THICKNESS_HALF_M}" '
                f'pos="{m.x_m} {m.y_m} {PLATE_THICKNESS_HALF_M}" '
                f'rgba="0.3 0.3 0.3 1" contype="0" conaffinity="0" group="2"/>'
            )
        else:
            tex_path = out_dir / f"aruco_{m.name}_{m.marker_id}.png"
            _save_aruco_png(m.marker_id, tex_path)
            asset_lines.append(f'    <texture name="tex_{m.name}" type="2d" file="{tex_path}"/>')
            asset_lines.append(
                f'    <material name="mat_{m.name}" texture="tex_{m.name}" reflectance="0.0" specular="0.0"/>'
            )
            geom_lines.append(
                f'    <geom name="marker_{m.name}_{m.marker_id}" type="box" '
                f'size="{PLATE_HALF_M} {PLATE_HALF_M} {PLATE_THICKNESS_HALF_M}" '
                f'pos="{m.x_m} {m.y_m} {PLATE_THICKNESS_HALF_M}" '
                f'material="mat_{m.name}" contype="0" conaffinity="0" group="2"/>'
            )

    if "</asset>" not in xml or "</worldbody>" not in xml:
        raise ValueError(f"unexpected MJCF structure in {source_xml}")

    xml = xml.replace("</asset>", "\n" + "\n".join(asset_lines) + "\n  </asset>", 1)
    idx = xml.rfind("</worldbody>")
    xml = xml[:idx] + "\n" + "\n".join(geom_lines) + "\n  </worldbody>" + xml[idx + len("</worldbody>") :]

    out_xml = out_dir / f"{scene.name}.xml"
    out_xml.write_text(xml)
    return out_xml


__all__ = [
    "MarkerPlacement",
    "SCENES",
    "SceneDefinition",
    "get_scene",
    "materialize_scene",
    "resolve_dimos_g1_assets",
]
