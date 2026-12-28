# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Sets every example's vendordeps/GTSAMLocalizer.json to a vendordep file, such as a release's or the one the build makes.

python scripts/update-example-vendordeps.py <GTSAMLocalizer.json> [--maven-url <url> | --maven-directory <folder>]

--maven-url replaces the file's Maven repositories with one; --maven-directory does so with a local repository's folder, so the examples
build against a version that is not published yet (CI does this with each pull request's own repository).
"""
import argparse
import json
from pathlib import Path

EXAMPLES = Path(__file__).resolve().parent.parent / "examples"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("vendordep")
    repository = parser.add_mutually_exclusive_group()
    repository.add_argument("--maven-url")
    repository.add_argument("--maven-directory")
    arguments = parser.parse_args()

    vendordep = json.loads(Path(arguments.vendordep).read_text(encoding="utf-8"))
    if arguments.maven_url:
        vendordep["mavenUrls"] = [arguments.maven_url]
    if arguments.maven_directory:
        vendordep["mavenUrls"] = [Path(arguments.maven_directory).resolve().as_uri() + "/"]
    text = json.dumps(vendordep, indent=4) + "\n"
    targets = sorted(EXAMPLES.glob("*/vendordeps/GTSAMLocalizer.json"))
    if not targets:
        raise SystemExit(f"no examples with a GTSAMLocalizer vendordep under {EXAMPLES}")
    for target in targets:
        target.write_text(text, encoding="utf-8", newline="\n")
        print(f"{target.relative_to(EXAMPLES.parent)}: {vendordep['version']}")


if __name__ == "__main__":
    main()
