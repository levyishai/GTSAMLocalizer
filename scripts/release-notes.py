"""Writes a GitHub release's notes: how to install the version, then the pull requests merged since the previous release, with their
authors, and the link to the full changelog. The pull requests and the link come from GitHub's generated notes, without their "New
Contributors" section.

Usage: python3 scripts/release-notes.py <version> <generated notes file>
The generated notes are the body of POST repos/<owner>/<repo>/releases/generate-notes (gh api ... --jq .body).
"""

import re
import sys


def main():
    version, generated_path = sys.argv[1], sys.argv[2]
    with open(generated_path, encoding="utf-8") as file:
        generated = file.read().strip()
    generated = re.sub(r"\n*## New Contributors\n.*?(?=\n\*\*Full Changelog\*\*|\Z)", "\n", generated, flags=re.DOTALL)
    generated = re.sub(r"\n{3,}", "\n\n", generated).strip()
    install = (
        f"Install this version's vendordep from https://levyishai.github.io/GTSAMLocalizer/vendordeps/GTSAMLocalizer-{version}.json "
        "(WPILib: Manage Vendor Libraries, Install new library (online)), or copy the attached GTSAMLocalizer.json into the robot "
        "project's vendordeps folder. Licenses: LICENSE and THIRD-PARTY-NOTICES.md."
    )
    sys.stdout.write(install + "\n\n" + generated + "\n")


if __name__ == "__main__":
    main()
