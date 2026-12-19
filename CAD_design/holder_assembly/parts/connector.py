from build123d import (
    Align,
    Axis,
    BuildPart,
    BuildSketch,
    Circle,
    Location,
    Mode,
    Part,
    Plane,
    Rectangle,
    RectangleRounded,
    RigidJoint,
    extrude,
)

from params import HolderParams


def build_connector(params: HolderParams = HolderParams()) -> Part:
    with BuildPart() as connector:
        # Bottom face at Z=0 sits flush against the mating joint
        with BuildSketch(Plane.XY):
            RectangleRounded(
                width=params.connector_width,
                height=params.connector_width,
                radius=params.corner_radius,
                mode=Mode.ADD,
            )
            Circle(
                radius=params.channel_radius,
                align=(Align.CENTER, Align.CENTER),
                mode=Mode.SUBTRACT,
            )
        extrude(amount=params.connector_height, mode=Mode.ADD)

        # Subtract a combined rectangular relief and cylindrical bore from the top face
        top_face = connector.faces().sort_by(Axis.Z)[-1]
        with BuildSketch(top_face) as cutout_sketch:
            Rectangle(
                width=params.pocket_width,
                height=params.pocket_height,
                align=(Align.MIN, Align.CENTER),
                mode=Mode.ADD,
            )
            Circle(
                radius=params.hose_bore_radius,
                align=(Align.CENTER, Align.CENTER),
                mode=Mode.ADD,
            )
        extrude(
            amount=-max(params.pocket_depth, params.hose_bore_depth),
            mode=Mode.SUBTRACT,
        )

    part = connector.part
    part.label = "connector"
    RigidJoint(
        label="to_base",
        to_part=part,
        joint_location=Location((0, 0, 0)),
    )
    return part