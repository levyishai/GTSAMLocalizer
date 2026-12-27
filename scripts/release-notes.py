"""Writes a GitHub release's notes: how to install the version, then the pull requests merged since the previous version, with their
authors, and the link to the full changelog. The pull requests and the link come from GitHub's generated notes (the body of
POST repos/<owner>/<repo>/releases/generate-notes), without their "New Contributors" section.

python3 scripts/release-notes.py previous-tag <version>
    Reads tag names, bare or as git ls-remote --tags prints them, from standard input, and prints the newest tag v<v> with <v> before
    <version>, in the order of scripts/publish-vendordep.py (a pre-release comes before its release), or nothing if there is none.
python3 scripts/release-notes.py notes <vendordep> <generated notes>
    Prints the notes of the release of a vendordep file. The install address comes from its version and its Maven repository, which is
    <site>/repository/, so a fork's notes name its own site.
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


def release_notes(vendordep_path, generated_path):
    vendordep = json.loads(Path(vendordep_path).read_text(encoding="utf-8"))
    version, repository = vendordep["version"], vendordep["mavenUrls"][0]
    if not repository.endswith("/repository/"):
        raise SystemExit(f"{vendordep_path}: its Maven repository, {repository}, is not <site>/repository/")
    site = repository.removesuffix("repository/")
    generated = Path(generated_path).read_text(encoding="utf-8").strip()
    generated = re.sub(r"\n*## New Contributors\n.*?(?=\n\*\*Full Changelog\*\*|\Z)", "\n", generated, flags=re.DOTALL)
    generated = re.sub(r"\n{3,}", "\n\n", generated).strip()
    install = (
        f"Install this version's vendordep from {site}vendordeps/GTSAMLocalizer-{version}.json (WPILib: Manage Vendor Libraries, "
        "Install new library (online)), or copy the attached GTSAMLocalizer.json into the robot project's vendordeps folder. Licenses: "
        "LICENSE and THIRD-PARTY-NOTICES.md."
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
    arguments = parser.parse_args()

    # Pull request titles can hold any character, and the notes are the same file on every platform.
    sys.stdout.reconfigure(encoding="utf-8", newline="\n")
    if arguments.command == "previous-tag":
        tag = previous_tag(arguments.version, sys.stdin)
        if tag:
            print(tag)
    else:
        sys.stdout.write(release_notes(arguments.vendordep, arguments.generated_notes))


if __name__ == "__main__":
    main()
