# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Commits what a CI run changed in its checkout of the GitHub Pages site and pushes it, for the publish job.

python3 scripts/push-site.py <site folder> release|main --message <the commit's message> [--branch gh-pages]

A release adds a commit, always. A push to main replaces the branch's newest commit when that commit is a push to main's too, so the
Maven artifacts of a development build that was replaced do not stay in the branch's history, which every clone downloads. The newest
commit is replaced only when all of these hold; otherwise a commit is added:
- the run is a push to main's;
- the commit's message is one a push to main writes (MAIN_PUSH_MESSAGES), which a release's never is;
- the workflow's own identity committed it (COMMITTER_EMAIL), so a commit a person made is never replaced, whatever its message;
- the checkout holds the commit's parent: replacing a commit whose parent a shallow checkout cut off would drop the history below it, so
  the site is checked out with the two newest commits (fetch-depth: 2).
The replacing commit carries the run's own author and dates. It is pushed only if the branch is still at the commit that was checked
out (--force-with-lease on that commit), and an added commit only if it is a fast-forward, so a commit that landed since is never lost:
the push fails, and the run is started again.

Prints what it did: unchanged, added or replaced.
"""
import argparse
import subprocess
import sys
from pathlib import Path

# To keep every push to main as a commit of its own, and never force-push the branch, set this to False: nothing else changes.
REPLACES_MAIN_PUSH_COMMITS = True

COMMITTER_NAME = "github-actions[bot]"
COMMITTER_EMAIL = "41898282+github-actions[bot]@users.noreply.github.com"
MAIN_PUSH_MESSAGES = ("Development build ", "The documentation of ")


def git(site, *arguments, check=True):
    result = subprocess.run(["git", "-C", str(site), *arguments], capture_output=True, text=True, encoding="utf-8")
    if check and result.returncode != 0:
        raise SystemExit(f"git {' '.join(arguments)} failed: {(result.stderr or result.stdout).strip()}")
    return result


def replaces_newest_commit(site, kind):
    """Whether this run's commit takes the place of the branch's newest commit (see the top of the file)."""
    if not REPLACES_MAIN_PUSH_COMMITS or kind != "main":
        return False
    if not git(site, "log", "-1", "--format=%s").stdout.startswith(MAIN_PUSH_MESSAGES):
        return False
    if git(site, "log", "-1", "--format=%ce").stdout.strip() != COMMITTER_EMAIL:
        return False
    if git(site, "rev-parse", "--verify", "--quiet", "HEAD^", check=False).returncode != 0:
        return False
    newest = git(site, "rev-parse", "HEAD").stdout.strip()
    shallow = Path(git(site, "rev-parse", "--absolute-git-dir").stdout.strip()) / "shallow"
    return not (shallow.exists() and newest in shallow.read_text(encoding="ascii").split())


def push_site(site, kind, message, branch):
    git(site, "config", "user.name", COMMITTER_NAME)
    git(site, "config", "user.email", COMMITTER_EMAIL)
    git(site, "add", "-A")
    if git(site, "diff", "--cached", "--quiet", check=False).returncode == 0:
        return "unchanged"
    newest = git(site, "rev-parse", "HEAD").stdout.strip()
    if replaces_newest_commit(site, kind):
        parent = git(site, "rev-parse", "HEAD^").stdout.strip()
        git(site, "commit", "--quiet", "--amend", "--reset-author", "-m", message)
        if git(site, "rev-parse", "HEAD^").stdout.strip() != parent:
            raise SystemExit("The replacing commit lost its parent; nothing was pushed")
        git(site, "push", f"--force-with-lease={branch}:{newest}", "origin", f"HEAD:{branch}")
        return "replaced"
    git(site, "commit", "--quiet", "-m", message)
    git(site, "push", "origin", f"HEAD:{branch}")
    return "added"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("site", type=Path)
    parser.add_argument("kind", choices=["release", "main"])
    parser.add_argument("--message", required=True)
    parser.add_argument("--branch", default="gh-pages")
    arguments = parser.parse_args()
    print(push_site(arguments.site, arguments.kind, arguments.message, arguments.branch))


if __name__ == "__main__":
    sys.exit(main())
