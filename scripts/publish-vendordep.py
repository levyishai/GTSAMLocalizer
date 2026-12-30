"""Puts a release's vendordep on the GitHub Pages site, into the files robot projects install from and check for updates.

The site keeps, for each FRC year (a version's first number):
- vendordeps/<year>/GTSAMLocalizer.json: the year's newest full release, which full releases name as their jsonUrl;
- vendordeps/<year>/GTSAMLocalizer-prerelease.json: the year's newest version of any kind, which pre-releases name as their jsonUrl, so a
  team on a beta is offered the next beta, and then the full release;
and every version's own file, vendordeps/GTSAMLocalizer-<version>.json, and GTSAMLocalizer.json at the top: the newest full release of the
newest year, the address to install from. A file only moves forward: a 2026 fix released after 2027.0.0 leaves the top
file at 2027.0.0.
Until the first full release, the top file holds the newest pre-release of the earliest year instead, so the address works from the first
version on, and preparing the next season does not take it from robots of this one. The first full release takes it, and from then on no pre-release replaces it, whatever its year: 2027.0.0-alpha-1 after 2026.0.0 leaves it
at 2026.0.0. A site without the top file gets it on any run, a development build's too, from the versions' own files by the same rules, so a
site published before the top file held pre-releases has it from its next push on.

The first pre-releases, 26.0.0-alpha-1 to 26.0.0-alpha-4, named the year by two digits, and look for updates in vendordeps/26/. The year's
newest version is put there too, so they are offered it.

A development build (a version with -dev-<commits>-g<hash>, see scripts/build-version.py) goes to one file instead,
vendordeps/GTSAMLocalizer-dev.json, which development builds name as their jsonUrl, and touches none of the files above. The site keeps
one development build: the others are removed from the site's Maven repository (repository/), from each artifact's folder and from its
maven-metadata.xml, whose <release> goes back to the newest release. A release's files are never removed.

Usage: publish-vendordep.py <site folder> <vendordep file>
Prints the version a missing top file was restored to (top=<version>), each development version it removed (removed=<version>), then
whether the version is the newest full release (latest=true or latest=false), for the GitHub release: a pre-release is never the
latest, even when the top file takes it.
"""
import hashlib
import json
import re
import shutil
import sys
from pathlib import Path

VERSION_PATTERN = re.compile(r"^(\d+)\.(\d+)\.(\d+)(?:-(alpha|beta|rc)-(\d+))?$")
DEV_VERSION_PATTERN = re.compile(r"^(\d+\.\d+\.\d+(?:-(?:alpha|beta|rc)-\d+)?)-dev-(\d+)-g([0-9a-f]{7,40})$")
STAGE_RANKS = {"alpha": 0, "beta": 1, "rc": 2, None: 3}
METADATA_CHECKSUMS = ["md5", "sha1", "sha256", "sha512"]


def parse_version(version):
    match = VERSION_PATTERN.match(version)
    if match is None:
        raise SystemExit(f"{version} is not a version: <year>.<minor>.<patch>, or with -alpha-<n>, -beta-<n> or -rc-<n>")
    major, minor, patch, stage, number = match.groups()
    return int(major), int(minor), int(patch), STAGE_RANKS[stage], int(number or 0)


def read_season(version):
    """A version's year, in four digits for the first pre-releases too."""
    year = parse_version(version)[0]
    return year if year >= 100 else 2000 + year


def is_prerelease(version):
    return parse_version(version)[3] != STAGE_RANKS[None]


def is_dev_version(version):
    return DEV_VERSION_PATTERN.match(version) is not None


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


def remove_other_dev_versions(repository, kept_version):
    """Removes every development version but one from a Maven repository's folder, and returns the versions it removed."""
    removed = set()
    for metadata in sorted(repository.rglob("maven-metadata.xml")):
        artifact = metadata.parent
        listed = re.findall(r"<version>([^<]+)</version>", metadata.read_bytes().decode("utf-8"))
        folders = [folder.name for folder in artifact.iterdir() if folder.is_dir()]
        stale = {version for version in [*listed, *folders] if is_dev_version(version) and version != kept_version}
        for version in stale:
            shutil.rmtree(artifact / version, ignore_errors=True)
        rewrite_metadata(metadata, stale)
        removed |= stale
    return sorted(removed)


def rewrite_metadata(metadata, removed_versions):
    """Takes versions out of a maven-metadata.xml, names the newest release as its <release>, and rewrites its checksum files."""
    original = metadata.read_bytes()
    text = original.decode("utf-8")
    for version in removed_versions:
        text = re.sub(rf"[ \t]*<version>{re.escape(version)}</version>\r?\n?", "", text)
    releases = [version for version in re.findall(r"<version>([^<]+)</version>", text) if VERSION_PATTERN.match(version)]
    if releases:
        text = re.sub(r"<release>[^<]*</release>", f"<release>{max(releases, key=parse_version)}</release>", text)
    data = text.encode("utf-8")
    if data == original:
        return
    metadata.write_bytes(data)
    for algorithm in METADATA_CHECKSUMS:
        checksum = metadata.with_name(f"{metadata.name}.{algorithm}")
        if checksum.exists():
            checksum.write_text(hashlib.new(algorithm, data).hexdigest(), encoding="ascii")


def restore_top_file(versions, top):
    """Writes the top file, if the site has none, from the versions' own files, and returns the version it took, or None.

    By the top file's rules: the newest full release, or with none the earliest year's newest pre-release; a development build never.
    """
    if top.exists():
        return None
    published = {}
    for file in versions.glob("GTSAMLocalizer-*.json"):
        version = read_version(file)
        if VERSION_PATTERN.match(version) and file.name == f"GTSAMLocalizer-{version}.json":
            published[version] = file
    full_releases = [version for version in published if not is_prerelease(version)]
    if not published:
        return None
    first_season = min(map(read_season, published))
    candidates = full_releases or [version for version in published if read_season(version) == first_season]
    newest = max(candidates, key=parse_version)
    shutil.copyfile(published[newest], top)
    return newest


def main():
    site, vendordep = Path(sys.argv[1]), Path(sys.argv[2])
    version = json.loads(vendordep.read_text(encoding="utf-8"))["version"]
    versions = site / "vendordeps"
    versions.mkdir(parents=True, exist_ok=True)
    top = site / "GTSAMLocalizer.json"
    restored = restore_top_file(versions, top)
    if restored:
        print(f"top={restored}")
    if is_dev_version(version):
        shutil.copyfile(vendordep, versions / "GTSAMLocalizer-dev.json")
        for removed in remove_other_dev_versions(site / "repository", version):
            print(f"removed={removed}")
        (site / ".nojekyll").touch()
        print("latest=false")
        return
    year = parse_version(version)[0]
    shutil.copyfile(vendordep, versions / f"GTSAMLocalizer-{version}.json")
    put_if_newer(vendordep, version, versions / str(year) / "GTSAMLocalizer-prerelease.json")
    two_digit_year_file = versions / str(year)[-2:] / "GTSAMLocalizer-prerelease.json"
    if two_digit_year_file.exists():
        put_if_newer(vendordep, version, two_digit_year_file)
    top_version = read_version(top)
    top_is_full_release = top_version is not None and not is_prerelease(top_version)
    is_latest = False
    if not is_prerelease(version):
        put_if_newer(vendordep, version, versions / str(year) / "GTSAMLocalizer.json")
        if top_is_full_release:
            is_latest = put_if_newer(vendordep, version, top)
        else:
            # The first full release takes the top file from any pre-release, a later year's too.
            shutil.copyfile(vendordep, top)
            is_latest = True
    elif top_version is None or (not top_is_full_release and read_season(top_version) >= read_season(version)):
        put_if_newer(vendordep, version, top)
    (site / ".nojekyll").touch()
    print(f"latest={'true' if is_latest else 'false'}")


if __name__ == "__main__":
    main()
