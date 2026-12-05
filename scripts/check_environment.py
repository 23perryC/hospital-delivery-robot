#!/usr/bin/env python3
"""Check repository consistency, and optionally the lab runtime and Fuel cache.

This does not test Gazebo rendering, LiDAR detection, or robot navigation.
"""
import argparse
import ast
import importlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
from urllib.parse import unquote, urlparse
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent.parent
WORLD = ROOT / "worlds/emergency_two_nurses.sdf"


def fuel_cache_roots():
    override = os.environ.get("GZ_FUEL_CACHE_PATH")
    if override:
        return [Path(override).expanduser()]
    return [Path.home() / ".gz/fuel", Path.home() / ".ignition/fuel"]


def fuel_parts(uri):
    parsed = urlparse(uri)
    if parsed.scheme not in ("http", "https") or parsed.netloc != "fuel.gazebosim.org":
        raise ValueError(f"Unsupported Fuel URI: {uri}")
    parts = unquote(parsed.path).strip("/").split("/")
    if len(parts) < 4 or parts[0] != "1.0" or parts[2] != "models":
        raise ValueError(f"Unsupported model URI: {uri}")
    version = parts[4] if len(parts) > 4 else None
    tail = []
    if len(parts) > 5:
        if parts[5] != "files":
            raise ValueError(f"Unsupported model-file URI: {uri}")
        tail = parts[6:]
    return parsed.netloc, parts[1].lower(), parts[3].lower(), version, tail


def cached_fuel_file(uri):
    server, owner, name, version, tail = fuel_parts(uri)
    for cache in fuel_cache_roots():
        model = cache / server / owner / "models" / name
        if version and version != "tip":
            candidates = [model / version]
        elif model.is_dir():
            candidates = sorted(
                (p for p in model.iterdir() if p.is_dir() and p.name.isdigit()),
                key=lambda p: int(p.name), reverse=True,
            )
        else:
            candidates = []
        for candidate in candidates:
            target = candidate.joinpath(*tail) if tail else candidate / "model.sdf"
            if target.is_file():
                return target
    return None


def check_project(runtime=False, assets=False):
    errors = []
    notes = []

    def require(condition, message):
        if not condition:
            errors.append(message)

    try:
        world = ET.parse(WORLD).getroot().find("world")
        if world is None:
            raise ValueError("Missing <world> element")
        routes = [json.loads((ROOT / "config" / name).read_text())
                  for name in ("nurse_route.json", "nurse_rounds.json")]
        locations = json.loads(
            (ROOT / "config/emergency_spacious_locations.json").read_text()
        )
        manifest = json.loads((ROOT / "config/fuel_assets.json").read_text())
    except (OSError, ET.ParseError, ValueError) as error:
        return [str(error)], notes

    models = world.findall("model")
    includes = world.findall("include")
    names = [m.get("name") for m in models] + [m.findtext("name") for m in includes]
    require(all(names) and len(names) == len(set(names)), "Missing or duplicate world model names")

    for pose in world.iter("pose"):
        try:
            numbers = [float(v) for v in (pose.text or "").split()]
            count = 7 if pose.get("rotation_format") == "quat_xyzw" else 6
            require(len(numbers) == count and all(math.isfinite(v) for v in numbers),
                    f"Invalid pose: {pose.text}")
        except ValueError:
            errors.append(f"Non-numeric pose: {pose.text}")

    plugin_names = {p.get("name") for p in world.findall("plugin")}
    for name in ("UserCommands", "Physics", "SceneBroadcaster", "Sensors"):
        require(f"gz::sim::systems::{name}" in plugin_names, f"Missing world plugin: {name}")

    markers = {}
    for model in models:
        match = re.fullmatch(r"(.+)_goal_\d+", model.get("name", ""))
        if match:
            markers[match[1]] = list(map(float, model.findtext("pose").split()))[:2]
    for name, position in locations.items():
        try:
            require(all(math.isfinite(float(position[k])) for k in ("x", "y", "yaw")),
                    f"Invalid destination: {name}")
            if name in markers:
                require(math.hypot(position["x"] - markers[name][0],
                                   position["y"] - markers[name][1]) < 0.001,
                        f"Destination differs from visible goal pad: {name}")
        except (KeyError, TypeError, ValueError):
            errors.append(f"Malformed destination: {name}")
    require(set(markers) <= set(locations), "A visible goal pad has no destination entry")
    notes.append(f"Checked {len(markers)} destination positions against visible goal pads.")
    notes.append("Start, reception, and charging entries are reference poses; robot clearance is untested.")

    for route in routes:
        require(route.get("world") == world.get("name"), "Route/world name mismatch")
        require(route.get("model") in names, f"Route model absent: {route.get('model')}")
        speed = route.get("speed")
        require(isinstance(speed, (int, float)) and math.isfinite(speed) and speed > 0,
                f"Invalid speed for {route.get('model')}")
        points = route.get("waypoints", [])
        require(len(points) >= 2, f"Too few waypoints for {route.get('model')}")
        try:
            require(math.isfinite(float(route.get("yaw_offset", 0))), "Invalid yaw offset")
            for point in points:
                require(all(math.isfinite(float(point[k])) for k in ("x", "y")), "Invalid waypoint")
                pause = point.get("pause", 0)
                require(math.isfinite(float(pause)) and pause >= 0, "Invalid pause duration")
        except (KeyError, TypeError, ValueError):
            errors.append(f"Malformed route for {route.get('model')}")

    uris = sorted({item.text.strip() for item in world.iter("uri") if item.text})
    for uri in uris:
        if uri.startswith("model://"):
            relative = uri[len("model://"):]
            require((ROOT / "models" / relative).is_file(), f"Missing local asset: {relative}")
        elif uri.startswith(("https://", "http://")):
            try:
                _, owner, name, version, tail = fuel_parts(uri)
                recorded = {(a["owner"].lower(), a["name"].lower()) for a in manifest["models"]}
                require((owner, name) in recorded, f"Fuel asset missing from manifest: {uri}")
                if version and version != "tip":
                    entry = next((a for a in manifest["models"]
                                  if (a["owner"].lower(), a["name"].lower()) == (owner, name)), {})
                    require(version in entry.get("required_versions", []),
                            f"Pinned mesh version missing from manifest: {uri}")
                if assets:
                    require(cached_fuel_file(uri) is not None, f"Fuel asset not cached: {uri}")
            except ValueError as error:
                errors.append(str(error))
        else:
            errors.append(f"Nonportable or unsupported asset URI: {uri}")

    for dae in (ROOT / "models").rglob("*.dae"):
        try:
            ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
            document = ET.parse(dae)
            for texture in document.findall(".//c:library_images//c:init_from", ns):
                if texture.text:
                    require((dae.parent / texture.text).is_file(),
                            f"Missing local texture: {texture.text}")
        except ET.ParseError as error:
            errors.append(f"Invalid COLLADA file {dae.name}: {error}")

    for script in (ROOT / "scripts").glob("*.py"):
        try:
            ast.parse(script.read_text(), filename=str(script))
        except SyntaxError as error:
            errors.append(str(error))
    require("/home/" not in WORLD.read_text(), "World contains a user-specific home path")

    for filename in ("LICENSE", "NOTICE", "SOURCE.txt"):
        require((ROOT / "third_party/hospital_pack" / filename).is_file(),
                f"Missing upstream attribution: {filename}")

    if runtime:
        require(os.environ.get("ROS_DISTRO") == "jazzy", "Source ROS 2 Jazzy before checking runtime")
        require(sys.version_info >= (3, 10), "Python 3.10 or newer is required")
        if shutil.which("gz"):
            try:
                result = subprocess.run(["gz", "sim", "--versions"], text=True,
                                        capture_output=True, timeout=15)
                versions = result.stdout + result.stderr
                require(result.returncode == 0 and bool(re.search(r"\b8\.\d+\.\d+\b", versions)),
                        f"Expected Gazebo Sim 8; received: {versions.strip()}")
            except (OSError, subprocess.TimeoutExpired) as error:
                errors.append(str(error))
        else:
            errors.append("Gazebo command 'gz' was not found")
        for module in ("gz.transport13", "gz.msgs10.pose_v_pb2", "gz.msgs10.boolean_pb2",
                       "gz.msgs10.clock_pb2"):
            try:
                importlib.import_module(module)
            except ImportError as error:
                errors.append(f"Missing Gazebo Python dependency {module}: {error}")

    if not assets:
        notes.append("Fuel downloads were not checked; use --assets on the lab computer.")
    notes.append("No rendering, sensor, or robot-navigation test was performed by this checker.")
    return errors, notes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime", action="store_true", help="Check ROS/Gazebo/Python dependencies")
    parser.add_argument("--assets", action="store_true", help="Check required Fuel files in this user's cache")
    args = parser.parse_args()
    errors, notes = check_project(args.runtime, args.assets)
    for note in notes:
        print("NOTE:", note)
    for error in errors:
        print("ERROR:", error, file=sys.stderr)
    if errors:
        print(f"FAILED: {len(errors)} issue(s).", file=sys.stderr)
        return 1
    print("PASS: requested checks completed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
