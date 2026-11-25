#!/usr/bin/env python3
"""Run a picknik_nyx_renderer tool with MuJoCo's package:// resource provider loaded.

Usage:
  nyx_with_package_uri.py export --mjcf <scene.xml> --out-dir <dir> [nyx_export_scene args]
  nyx_with_package_uri.py camera --mjcf <scene.xml> --scene-dir <dir> --camera <name> [...]
  nyx_with_package_uri.py export-if-stale --mjcf <scene.xml> --out-dir <dir> [nyx_export_scene args]

The Nyx exporter and camera node load the MJCF with Python MuJoCo, which resolves only plain file
paths. MoveIt Pro's C++ MuJoCo loads the mujoco_package_uri resource provider, and this config's
MJCF names the EPick sim's textures and meshes by package:// (as the EPick sim names the
description packages' meshes), so without the provider neither tool can open the scene. This
loads the same provider, then hands the arguments to the tool's own main().

export-if-stale exports only when the MJCF tree or the export arguments changed since the last
export, because an export is slow and its output is deterministic. See design_docs/sim_2f85.md.
"""

import glob
import hashlib
import json
import os
import sys
from pathlib import Path


def load_package_uri_provider():
    import mujoco
    from ament_index_python.packages import get_package_prefix

    prefix = get_package_prefix("mujoco_package_uri")
    libraries = glob.glob(os.path.join(prefix, "bin", "mujoco_plugin", "*package_uri*.so"))
    if not libraries:
        sys.exit(f"nyx_with_package_uri: no package_uri resource provider under {prefix}")
    for library in libraries:
        mujoco.mj_loadPluginLibrary(library)


def option(argv, name):
    for i, arg in enumerate(argv):
        if arg == name and i + 1 < len(argv):
            return argv[i + 1]
        if arg.startswith(name + "="):
            return arg.split("=", 1)[1]
    sys.exit(f"nyx_with_package_uri: {name} is required")


def tree_digest(mjcf_path, argv):
    """Every XML file of the MJCF's package tree, plus the export arguments."""
    digest = hashlib.sha256(json.dumps(argv).encode())
    root = Path(mjcf_path).resolve().parent
    for path in sorted(root.rglob("*.xml")):
        digest.update(str(path.relative_to(root)).encode())
        digest.update(path.resolve().read_bytes())
    return digest.hexdigest()


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ("export", "camera", "export-if-stale"):
        sys.exit(__doc__)
    tool, argv = sys.argv[1], sys.argv[2:]
    if tool == "export-if-stale":
        out_dir = Path(option(argv, "--out-dir"))
        stamp = out_dir / "source.sha256"
        digest = tree_digest(option(argv, "--mjcf"), argv)
        if (out_dir / "nyx_scene.json").exists() and stamp.exists() and stamp.read_text().strip() == digest:
            print(f"nyx_with_package_uri: {out_dir} is current, not re-exporting", flush=True)
            return 0
        tool = "export"
    load_package_uri_provider()
    if tool == "export":
        from picknik_nyx_renderer.mjcf_scene_export import main as export_main

        result = export_main(argv)
        if result in (0, None) and sys.argv[1] == "export-if-stale":
            stamp.write_text(digest + "\n")
        return result
    from picknik_nyx_renderer.camera_node import main as camera_main

    return camera_main(argv)


if __name__ == "__main__":
    sys.exit(main())
