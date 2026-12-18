from dataclasses import dataclass


@dataclass(frozen=True)
class HolderParams:
    # Shared interface
    channel_radius: float = 0.3
    corner_radius: float = 0.5

    # Base dimensions
    base_width: float = 5.0
    base_height: float = 5.0
    plate_width: float = 7.0
    plate_height: float = 7.0
    plate_thickness: float = 1.0
    line_1_length: float = 2.0
    arc_1_radius: float = 3.0
    line_2_length: float = 5.0

    # Connector dimensions
    connector_width: float = 7.0
    connector_height: float = 5.0
    hose_bore_radius: float = 2.0
    hose_bore_depth: float = 3.0
    pocket_width: float = 7.0
    pocket_height: float = 7.0
    pocket_depth: float = 3.0