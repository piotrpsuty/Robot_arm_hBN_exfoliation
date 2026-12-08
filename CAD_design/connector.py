from pathlib import Path
from build123d import *

# Optional: import show only if running interactively in VS Code
try:
    from ocp_vscode import show
except ImportError:
    show = None


def build_part(
    base_width: float = 15,
    base_length: float | None = None,
    base_height: float = 3.0,
    rad_in: float = 1.0,
    rad_out: float = 4.0,
    rad_mid: float = 2.0,
    step_height: float = 3.0,
    num_steps: int = 6,
) -> Part:
    if base_length is None:
        base_length = base_width

    base_plane = Plane.XY
    base_sec = base_plane * RectangleRounded(
        width=base_width, height=base_length, radius=3
    )

    def connector_section(plane=Plane.XY, offset=0.0, radius=10.0):
        return plane.offset(offset) * Circle(radius=radius)

    sections_params = [
        (i * step_height, rad_out if i % 2 == 0 else rad_mid)
        for i in range(num_steps)
    ]

    sections = [
        connector_section(base_plane, offset=z, radius=r)
        for z, r in sections_params
    ]

    connector = loft(sections, ruled=True)
    base = extrude(base_sec, base_height)

    top_face = base.faces().sort_by(Axis.Z)[-1]
    face_plane = Plane(top_face)

    connector = face_plane * connector
    part = base + connector

    # Cut cleanly from below the bottom face to above the top face
    bbox = part.bounding_box()
    bore = Plane.XY.offset(bbox.min.Z - 1) * extrude(
        Circle(radius=rad_in),
        (bbox.max.Z - bbox.min.Z) + 2,
    )
    part -= bore

    return part


variations = {
    "default": {},
    "wide": {"rad_out": 4.5, "rad_mid": 2.5},
    "very_wide": {"rad_out": 5.0, "rad_mid": 3},
    "thin": {"rad_out": 3.5, "rad_mid": 1.8},
}

out_dir = Path("CAD_design/connector_exports")
out_dir.mkdir(exist_ok=True)

for name, params in variations.items():
    model = build_part(**params)

    # Export STL (for 3D printing / slicers)
    export_stl(model, str(out_dir / f"{name}.stl"))

    # Export STEP (for CAD interchange / assemblies)
    export_step(model, str(out_dir / f"{name}.step"))

if show is not None:
    show(build_part())