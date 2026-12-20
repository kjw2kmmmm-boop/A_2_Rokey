"""Pure command construction and startup checks for the patrol capture launcher."""
import math

PHYSICAL_CMD_TOPIC = "/patrol_fourwheel/cmd_vel"

def resolve_domain(four_wheel, override=None):
    if override is not None and not 0 <= override <= 101:
        raise ValueError("Choose domain 0–101")
    return override if override is not None else (93 if four_wheel else 108)

VIEWS = ("auto", "patrol", "amcl", "planner", "costmap", "slam")


def resolve_view(mode, view):
    if mode not in ("navigation", "slam") or view not in VIEWS:
        raise ValueError("Invalid mode/view")
    if view == "auto":
        return "slam" if mode == "slam" else "patrol"
    if (mode == "navigation" and view == "slam") or (mode == "slam" and view == "amcl"):
        raise ValueError("SLAM and AMCL require separate modes")
    return view


def patrol_command(root, mode, *, four_wheel=False):
    """Use the existing six-point action client, never old map goals during SLAM."""
    if mode == "slam":
        return None
    if mode != "navigation":
        raise ValueError("Invalid mode")
    cmd = ["ros2", "run", "solvent", "ridgeback_patrol", "--mode", "navigation",
            "--points", str(root / "src/solvent/config/patrol_points.yaml"),
            "--limit", "6", "--timeout", "600" if four_wheel else "120", "--capture-status", "--execute"]
    if four_wheel:cmd += ["--spin-timeout", "180"]
    return cmd


def initial_pose_ok(x, y, yaw):
    """Check consistency with the default saved-map initial pose, not localization accuracy."""
    return (math.hypot(x - 1.0, y - 6.0) <= 0.75
            and abs(math.atan2(math.sin(yaw), math.cos(yaw))) <= math.pi / 6)

