# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Writes a GitHub release's notes: how to install the version, then the pull requests merged since the previous version, with their
authors, and the link to the full changelog. The pull requests and the link come from GitHub's generated notes (the body of
POST repos/<owner>/<repo>/releases/generate-notes), without their "New Contributors" section.

python3 scripts/release-notes.py previous-tag <version>
    Reads tag names, bare or as git ls-remote --tags prints them, from standard input, and prints the newest tag v<v> with <v> before
    <version>, in the order of scripts/publish-vendordep.py (a pre-release comes before its release), or nothing if there is none.
python3 scripts/release-notes.py notes <vendordep> <generated notes>
    Prints the notes of the release of a vendordep file. The install address comes from its version and its Maven repository, which is
    <site>/repository/, so a fork's notes name its own site.
python3 scripts/release-notes.py dev-notes <vendordep> <generated notes> --commit <hash> --repository-url <url> [--previous-tag <tag>]
    Prints the notes of the development build (see scripts/build-version.py) of a vendordep file: the commit it is, that nothing but CI
    tested it, how to install it, and the changes since the newest release. The generated notes are asked from GitHub for the tag
    v<the build's version>, which never exists, and that name is replaced with the commit, so the changelog link stays right when the
    development build's tag moves on.
"""
import argparse
import importlib.util
import json
import re
import sys
from pathlib import Path


def load_version_order():
    # The release order is publish-vendordep.py's, whose file name is not a module name, so it is loaded by its path.
    spec = importlib.util.spec_from_file_location("publish_vendordep", Path(__file__).with_name("publish-vendordep.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def previous_tag(version, tag_lines):
    order = load_version_order()
    current = order.parse_version(version)
    older = []
    for line in tag_lines:
        tag = line.strip().rsplit("refs/tags/", 1)[-1]
        if tag.startswith("v") and order.VERSION_PATTERN.match(tag[1:]):
            key = order.parse_version(tag[1:])
            if key < current:
                older.append((key, tag))
    return max(older)[1] if older else None


def read_vendordep(vendordep_path):
    """A vendordep file's version and the site it installs from."""
    vendordep = json.loads(Path(vendordep_path).read_text(encoding="utf-8"))
    version, repository = vendordep["version"], vendordep["mavenUrls"][0]
    if not repository.endswith("/repository/"):
        raise SystemExit(f"{vendordep_path}: its Maven repository, {repository}, is not <site>/repository/")
    return version, repository.removesuffix("repository/")


def read_generated_notes(generated_path):
    """GitHub's generated notes without their "New Contributors" section."""
    generated = Path(generated_path).read_text(encoding="utf-8").strip()
    generated = re.sub(r"\n*## New Contributors\n.*?(?=\n\*\*Full Changelog\*\*|\Z)", "\n", generated, flags=re.DOTALL)
    return re.sub(r"\n{3,}", "\n\n", generated).strip()


def dev_notes(vendordep_path, generated_path, commit, repository_url, previous_tag):
    version, site = read_vendordep(vendordep_path)
    if not load_version_order().is_dev_version(version):
        raise SystemExit(f"{vendordep_path}: {version} is not a development build's version")
    repository_url = repository_url.rstrip("/")
    generated = read_generated_notes(generated_path).replace(f"v{version}", commit)
    about = (
        f"The development build of commit [`{commit[:7]}`]({repository_url}/commit/{commit}) of `main`, version `{version}`, built "
        "automatically. **Nothing but CI has tested it, and it may break or change at any time: for a robot at an event, use a "
        f"[release]({repository_url}/releases).** Every push to `main` replaces this build and its files."
    )
    install = (
        f"Install it from {site}vendordeps/GTSAMLocalizer-dev.json (WPILib: Manage Vendor Libraries, Install new library (online)), "
        "which always holds the newest development build, or copy the attached GTSAMLocalizer.json into the robot project's "
        "vendordeps folder. The site keeps the newest development build only, so update the vendordep when a newer one is out. The "
        "calibrator, the coprocessor program and the examples attached are this build's, and the coprocessor program must be the "
        "same build as the vendordep. The licenses are attached: LICENSE and THIRD-PARTY-NOTICES.md."
    )
    since = f"Changes since {previous_tag}:\n\n" if previous_tag else ""
    return f"{about}\n\n{install}\n\n{since}{generated}\n"


def release_notes(vendordep_path, generated_path):
    version, site = read_vendordep(vendordep_path)
    generated = read_generated_notes(generated_path)
    install = (
        f"Install this version's vendordep from {site}vendordeps/GTSAMLocalizer-{version}.json (WPILib: Manage Vendor Libraries, "
        "Install new library (online)), or copy the attached GTSAMLocalizer.json into the robot project's vendordeps folder. The "
        "licenses are attached: LICENSE and THIRD-PARTY-NOTICES.md."
    )
    return install + "\n\n" + generated + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    previous = commands.add_parser("previous-tag", help="print the tag of the version before this one")
    previous.add_argument("version")
    notes = commands.add_parser("notes", help="print a release's notes")
    notes.add_argument("vendordep")
    notes.add_argument("generated_notes")
    development = commands.add_parser("dev-notes", help="print a development build's notes")
    development.add_argument("vendordep")
    development.add_argument("generated_notes")
    development.add_argument("--commit", required=True)
    development.add_argument("--repository-url", required=True)
    development.add_argument("--previous-tag", default="")
    arguments = parser.parse_args()

    # Pull request titles can hold any character, and the notes are the same file on every platform.
    sys.stdout.reconfigure(encoding="utf-8", newline="\n")
    if arguments.command == "previous-tag":
        tag = previous_tag(arguments.version, sys.stdin)
        if tag:
            print(tag)
    elif arguments.command == "dev-notes":
        sys.stdout.write(dev_notes(arguments.vendordep, arguments.generated_notes, arguments.commit, arguments.repository_url,
                                   arguments.previous_tag))
    else:
        sys.stdout.write(release_notes(arguments.vendordep, arguments.generated_notes))


if __name__ == "__main__":
    main()
