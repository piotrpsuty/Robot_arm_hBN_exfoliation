from assembly import build_assembly

try:
    from ocp_vscode import show
except ImportError:
    show = None

if __name__ == "__main__":
    assembly = build_assembly()
    if show is not None:
        show(assembly, render_joints=True)