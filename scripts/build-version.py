# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Prints the version a build carries, for CI: a release's, which is version.txt's, or a development build's.

A development build is a build of a commit of the main branch that is not a release. Its version is version.txt's with a suffix that
names the commit:

    <version.txt>-dev-<commits since the newest release tag>-g<the commit's short hash>     2026.0.1-dev-0012-g1a2b3c4

so it is never a release's version, and no two commits share one. The commits are written with four digits, because WPILib's check for
updates compares what follows the version as text: "0012" comes after "0009", and "12" would come before "9". The newest release tag is
the highest version among the tags v<version> that the commit descends from; with none, the commits are counted from the first.

python3 scripts/build-version.py release|dev [--repository <folder>]
    Prints, one per line, as GitHub Actions reads a job's outputs:
        base=<version.txt>
        suffix=<the suffix after "<base>-", or nothing for a release>
        version=<the build's version>
        previous_tag=<the newest release tag, or nothing>
    The build takes the suffix from the environment variable GTSAMLOCALIZER_DEV_SUFFIX (CMakeLists.txt and java/build.gradle), which
    check its form again.
"""
import argparse
import importlib.util
import subprocess
import sys
from pathlib import Path


def load_version_order():
    # The versions' form and order are publish-vendordep.py's, whose file name is not a module name, so it is loaded by its path.
    spec = importlib.util.spec_from_file_location("publish_vendordep", Path(__file__).with_name("publish-vendordep.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def git(repository, *arguments):
    result = subprocess.run(["git", "-C", str(repository), *arguments], capture_output=True, text=True, encoding="utf-8")
    if result.returncode != 0:
        raise SystemExit(f"git {' '.join(arguments)} failed: {result.stderr.strip()}")
    return result.stdout.strip()


def newest_release_tag(repository, order):
    """The tag v<version> with the highest version among those the checked-out commit descends from, or None."""
    tags = [tag for tag in git(repository, "tag", "--merged", "HEAD", "--list", "v*").split() if order.VERSION_PATTERN.match(tag[1:])]
    return max(tags, key=lambda tag: order.parse_version(tag[1:]), default=None)


def build_version(repository, kind):
    order = load_version_order()
    base = (repository / "version.txt").read_text(encoding="utf-8").strip()
    if order.parse_version(base)[0] < 2000:
        raise SystemExit(f"version.txt holds {base}, but a version begins with the whole year, as in 2026.0.2")
    previous_tag = newest_release_tag(repository, order)
    suffix = ""
    if kind == "dev":
        # A shallow clone holds neither the tags nor the commits to count, and would give a wrong version without a word.
        if git(repository, "rev-parse", "--is-shallow-repository") == "true":
            raise SystemExit("A development build's version counts the commits since the newest release tag, which a shallow clone "
                             "does not hold: fetch the whole history and the tags (git fetch --unshallow --tags)")
        commits = git(repository, "rev-list", "--count", f"{previous_tag}..HEAD" if previous_tag else "HEAD")
        suffix = f"dev-{int(commits):04d}-g{git(repository, 'rev-parse', '--short=7', 'HEAD')}"
    version = f"{base}-{suffix}" if suffix else base
    if suffix and not order.is_dev_version(version):
        raise SystemExit(f"{version} is not a development build's version")
    return {"base": base, "suffix": suffix, "version": version, "previous_tag": previous_tag or ""}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("kind", choices=["release", "dev"])
    parser.add_argument("--repository", default=Path(__file__).resolve().parent.parent, type=Path)
    arguments = parser.parse_args()
    sys.stdout.reconfigure(newline="\n")
    for name, value in build_version(arguments.repository, arguments.kind).items():
        print(f"{name}={value}")


if __name__ == "__main__":
    main()
