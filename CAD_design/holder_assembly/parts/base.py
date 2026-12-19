from build123d import (
    BuildLine,
    BuildPart,
    BuildSketch,
    Circle,
    JernArc,
    Line,
    Mode,
    Part,
    Plane,
    RectangleRounded,
    RigidJoint,
    sweep,
    extrude,
)

from params import HolderParams


def build_base(params: HolderParams = HolderParams()) -> Part:
    arc_2_radius = params.base_width / 2.0

    with BuildPart() as base:
        with BuildLine() as main_line:
            l1 = Line((0, 0), (0, -params.line_1_length))
            l2 = Line(l1 @ 1, (l1 @ 1) + (0, -params.line_1_length))
            a1 = JernArc(
                start=l2 @ 1,
                tangent=l2 % 1,
                radius=params.arc_1_radius,
                arc_size=90,
            )
            l3 = Line(a1 @ 1, (a1 @ 1) + (params.line_2_length, 0))
            JernArc(
                start=l3 @ 1,
                tangent=l3 % 1,
                radius=arc_2_radius,
                arc_size=90,
            )
        path = main_line.wire()

        # Bulk sweep
        with BuildSketch(Plane.XZ):
            RectangleRounded(
                width=params.base_width,
                height=params.base_height,
                radius=params.corner_radius,
            )
        sweep(path=path, mode=Mode.ADD)

        # Sample plate at end of path
        end_plane = Plane(origin=path @ 1, x_dir=(1, 0, 0), z_dir=path % 1)
        with BuildSketch(end_plane):
            RectangleRounded(
                width=params.plate_width,
                height=params.plate_height,
                radius=params.corner_radius,
            )
        extrude(amount=-params.plate_thickness)

        # Inner channel cutout
        with BuildSketch(Plane.XZ):
            Circle(radius=params.channel_radius)
        sweep(path=path, mode=Mode.SUBTRACT)

    part = base.part
    part.label = "base"

    # Orient joint Z outward from the opening at path @ 0 (+Y direction)
    joint_plane = Plane(origin=path @ 0, x_dir=(1, 0, 0), z_dir=-(path % 0))
    RigidJoint(
        label="to_connector",
        to_part=part,
        joint_location=joint_plane.location,
    )
    return part