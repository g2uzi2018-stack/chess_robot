"""Read the model, guard and inference artifacts selected for the Jetson row deployment."""
import hashlib
import json
import os
from pathlib import Path
from xml.etree import ElementTree

import yaml


RELEASE = "runs/project_release_20261102_01/install"
LEGACY_URDF = RELEASE + "/chess_robot_description/share/chess_robot_description/urdf/nova5_with_ag95.urdf"
SOURCE_URDF = "src/chess_robot_description/urdf/nova5_with_ag95.urdf"
OLD_MESH_URI = "package://dh_ag95_description/meshes/"
NEW_MESH_URI = "package://chess_robot_description/meshes/ag95/"


def digest(path):
    with path.open("rb") as stream:
        h = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def checked(path, expected):
    if digest(path) != expected:
        raise ValueError(f"SHA-256 mismatch: {path}")


def verify(root):
    """Return inference process variables after checking the selected physical inputs."""
    site = yaml.safe_load((root / "config/pick/dev_site.yaml").read_text())
    legacy = root / LEGACY_URDF
    checked(legacy, site["arm_urdf_sha256"])
    current = (root / SOURCE_URDF).read_bytes()
    old = legacy.read_bytes()
    if old.replace(OLD_MESH_URI.encode(), NEW_MESH_URI.encode()) != current:
        raise ValueError("Development and checkpoint URDF differ beyond the approved mesh URI relocation")
    for uri in sorted({m.attrib["filename"] for m in ElementTree.fromstring(old).iter("mesh")}):
        if not uri.startswith("package://"):
            raise ValueError(f"Unsupported mesh reference: {uri}")
        package, suffix = uri.removeprefix("package://").split("/", 1)
        old_mesh = root / RELEASE / package / "share" / package / suffix
        current_uri = uri.replace(OLD_MESH_URI, NEW_MESH_URI)
        package, suffix = current_uri.removeprefix("package://").split("/", 1)
        new_mesh = root / "src" / package / suffix
        installed = root / "install/dev" / package / "share" / package / suffix
        expected = digest(old_mesh)
        checked(new_mesh, expected)
        if not installed.samefile(new_mesh):
            checked(installed, expected)
    arm_share = root / "install/dev/chess_robot_description/share/chess_robot_description"
    if (arm_share / "urdf/nova5_with_ag95.urdf").read_bytes() != current:
        raise ValueError("Installed development arm model differs from the source used by the scene")
    demo = json.loads((root / "config/pick/demo.row.live.json").read_text())
    scan = json.loads((root / demo["scan_config"]).read_text())
    for path, expected in scan["source_sha256"].items():
        checked(root / path, expected)

    inference = site["inference"]
    env = {key: str(value) for key, value in inference["settings"].items()}
    for variable, model in inference["artifacts"].items():
        path = (root / model["path"]).resolve(strict=True)
        checked(path, model["sha256"])
        env[variable] = str(path)
        env[variable + "_SHA256"] = model["sha256"]
    weights = inference["source_weights"]
    checked(root / weights["path"], weights["sha256"])
    env["XIANGQI_SOURCE_WEIGHTS_SHA256"] = weights["sha256"]
    for variable, paths in inference["library_paths"].items():
        entries = [str((root / path).resolve(strict=True)) for path in paths]
        if os.environ.get(variable):
            entries.append(os.environ[variable])
        env[variable] = os.pathsep.join(entries)
    return env
