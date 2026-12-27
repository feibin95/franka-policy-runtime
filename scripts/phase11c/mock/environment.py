"""Check host, Python environments, and the installed ROS package index."""
from importlib.metadata import version
from pathlib import Path
import os
import subprocess
import sys
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_packages_with_prefixes


ROOT = Path(__file__).resolve().parents[3]
PACKAGES = (
    "controller_manager", "hardware_interface", "joint_state_broadcaster",
    "joint_trajectory_controller", "kdl_parser", "orocos_kdl_vendor",
    "kinematics_interface_kdl", "cartesian_trajectory_controller", "mujoco_ros2_control",
)


def check(*args):
    print("$", " ".join(map(str, args)), flush=True)
    subprocess.run(args, cwd=ROOT, check=True)


check("uname", "-m")
check("printenv", "ROS_DISTRO")
check("sh", "-c", "command -v ros2")
check("git", "branch", "--show-current")
check("git", "status", "--short")
print("Pixi Python", sys.version.split()[0], sys.executable)
print("rclpy", version("rclpy"), flush=True)
probe = (
    "import sys; from importlib.metadata import version; "
    "print(sys.version.split()[0], sys.executable); "
)
print("Single-axis policy Python", flush=True)
check(ROOT / "scripts/policy_python.sh", "-c", probe + "print('lerobot',version('lerobot'))")
print("Phase 11 SmolWAM + LIBERO Python (docs/phase11.md)", flush=True)
os.environ["PYTHONPATH"] = str(ROOT / "artifacts/phase06/sim-deps")
check(
    Path.home() / "Documents/Codex/expert-rl-cpu-walkthrough/.venv/bin/python", "-c",
    probe + "print({name:version(name) for name in ('lerobot','hf-libero','robosuite','mujoco','torch')})",
)
packages = get_packages_with_prefixes()
for name in PACKAGES:
    root = packages.get(name)
    if root:
        manifest = Path(root) / "share" / name / "package.xml"
        version = ET.parse(manifest).findtext("version") if manifest.is_file() else "unknown"
        print(name, version, root)
    else:
        print(name, "not indexed")
