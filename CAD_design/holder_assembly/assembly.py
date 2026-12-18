from build123d import Compound

from params import HolderParams
from parts import build_base, build_connector


def build_assembly(params: HolderParams = HolderParams()) -> Compound:
    base = build_base(params)
    connector = build_connector(params)

    base.joints["to_connector"].attach(connector.joints["to_base"])

    return Compound(label="assembly", children=[base, connector])