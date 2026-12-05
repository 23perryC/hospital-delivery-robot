#!/usr/bin/env python3
"""Download the environment's Fuel dependencies to the current user's cache."""
import json
from pathlib import Path
import subprocess
import sys

from check_environment import cached_fuel_file

ROOT = Path(__file__).resolve().parent.parent


def main():
    manifest = json.loads((ROOT / "config/fuel_assets.json").read_text())
    for asset in manifest["models"]:
        urls = [asset["url"]]
        urls.extend(asset["url"].rstrip("/") + "/" + version
                    for version in asset.get("required_versions", []))
        for url in urls:
            print("Downloading:", url, flush=True)
            result = subprocess.run(["gz", "fuel", "download", "-u", url])
            if result.returncode != 0 or cached_fuel_file(url) is None:
                print("Download failed or was not found in the Fuel cache:", url, file=sys.stderr)
                print("Check the network and Fuel cache settings, then rerun setup_assets.sh.", file=sys.stderr)
                return 1
    print("All required model downloads are present.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
