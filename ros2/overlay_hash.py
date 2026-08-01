"""Identify the avoidance source, so a run can say which code flew.

    python3 ros2/overlay_hash.py                 # hash the three packages as imported
    python3 ros2/overlay_hash.py --list          # ... and print where they were found

The same command is run on the host and inside each aircraft container, and the
two hashes must agree before a SITL run counts for anything -- check V1 of
`results/aas/SITL_CRITERION.md`.

This is not pedantry. The AAS images carry a copy of the overlay baked in at
build time, `install_overlay.sh` writes the *host* tree only, and on
2026-07-31 the first SITL attempt therefore flew a node predating `cruise_ned`.
The symptom was an ownship that hovered while the intruder went past -- which
reads as a bug in the law, not as stale code. A harness that silently tests a
different tree than the one on disk is worse than no harness.

The packages are hashed **as imported**, not at a guessed path, because what
matters is the bytes Python would execute. `i3dvo_avoidance/__init__.py` is
empty and its submodules import `rclpy`, so importing the package is safe
outside a ROS environment.
"""

import argparse
import hashlib
import importlib
import os
import sys

PACKAGES = ("i3dvo", "aas", "i3dvo_avoidance")


def package_directory(name):
    """Where `name` would be imported from, or None."""
    module = importlib.import_module(name)
    if getattr(module, "__file__", None) is None:
        return None

    return os.path.dirname(os.path.abspath(module.__file__))


def directory_digest(root):
    """sha256 over every `*.py` under `root`, path and content, in sorted order."""
    digest = hashlib.sha256()

    for base, dirs, files in os.walk(root):
        dirs[:] = sorted(d for d in dirs if d != "__pycache__")
        for name in sorted(f for f in files if f.endswith(".py")):
            path = os.path.join(base, name)
            digest.update(os.path.relpath(path, root).encode())
            digest.update(open(path, "rb").read())

    return digest.hexdigest()


def overlay_digest(names=PACKAGES):
    """(hash, {package: directory}) for the packages as they would be imported."""
    digest = hashlib.sha256()
    found = {}

    for name in names:
        directory = package_directory(name)
        found[name] = directory
        if directory is None:
            return None, found
        digest.update(name.encode())
        digest.update(directory_digest(directory).encode())

    return digest.hexdigest(), found


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list", action="store_true",
                        help="also print where each package was imported from")
    args = parser.parse_args()

    digest, found = overlay_digest()

    if digest is None:
        missing = [name for name, path in found.items() if path is None]
        print(f"could not locate {missing}", file=sys.stderr)
        return 1

    print(digest)
    if args.list:
        for name, path in found.items():
            print(f"{name:18s} {path}", file=sys.stderr)

    return 0


if __name__ == "__main__":
    sys.exit(main())
