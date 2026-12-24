"""Puts a release's vendordep on the GitHub Pages site, into the files robot projects install from and check for updates.

The site keeps, for each FRC year (a version's first number: 26 for 2026):
- vendordeps/<year>/GTSAMLocalizer.json: the year's newest full release, which full releases name as their jsonUrl;
- vendordeps/<year>/GTSAMLocalizer-prerelease.json: the year's newest version of any kind, which pre-releases name as their jsonUrl, so a
  team on a beta is offered the next beta, and then the full release;
and every version's own file, vendordeps/GTSAMLocalizer-<version>.json, and GTSAMLocalizer.json at the top: the newest full release of the
newest year, the address to install from. A file only moves forward: a 26.x fix released after 27.0.0 leaves the top file at 27.0.0.

Usage: publish-vendordep.py <site folder> <vendordep file>
Prints whether the release is the newest full release (latest=true or latest=false), for the GitHub release.
"""
import json
import re
import shutil
import sys
from pathlib import Path

VERSION_PATTERN = re.compile(r"^(\d+)\.(\d+)\.(\d+)(?:-(alpha|beta|rc)-(\d+))?$")
STAGE_RANKS = {"alpha": 0, "beta": 1, "rc": 2, None: 3}


def parse_version(version):
    match = VERSION_PATTERN.match(version)
    if match is None:
        raise SystemExit(f"{version} is not a version: <year>.<minor>.<patch>, or with -alpha-<n>, -beta-<n> or -rc-<n>")
    major, minor, patch, stage, number = match.groups()
    return int(major), int(minor), int(patch), STAGE_RANKS[stage], int(number or 0)


def is_prerelease(version):
    return parse_version(version)[3] != STAGE_RANKS[None]


def read_version(path):
    if not path.exists():
        return None
    return json.loads(path.read_text(encoding="utf-8"))["version"]


def put_if_newer(vendordep, version, target):
    """Copies the vendordep to the target if the target holds no version or an older one, and returns whether it did."""
    current = read_version(target)
    if current is not None and parse_version(current) >= parse_version(version):
        return False
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(vendordep, target)
    return True


def main():
    site, vendordep = Path(sys.argv[1]), Path(sys.argv[2])
    version = json.loads(vendordep.read_text(encoding="utf-8"))["version"]
    year = parse_version(version)[0]
    versions = site / "vendordeps"
    versions.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(vendordep, versions / f"GTSAMLocalizer-{version}.json")
    put_if_newer(vendordep, version, versions / str(year) / "GTSAMLocalizer-prerelease.json")
    is_latest = False
    if not is_prerelease(version):
        put_if_newer(vendordep, version, versions / str(year) / "GTSAMLocalizer.json")
        is_latest = put_if_newer(vendordep, version, site / "GTSAMLocalizer.json")
    (site / ".nojekyll").touch()
    print(f"latest={'true' if is_latest else 'false'}")


if __name__ == "__main__":
    main()
