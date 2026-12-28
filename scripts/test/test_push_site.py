# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Tests scripts/push-site.py through its command line, against a bare repository in a temporary folder as the remote.

python -m unittest discover -s scripts/test
"""
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parent.parent / "push-site.py"
BOT = ["-c", "user.name=github-actions[bot]", "-c", "user.email=41898282+github-actions[bot]@users.noreply.github.com"]
PERSON = ["-c", "user.name=A Person", "-c", "user.email=person@example.com"]
OLD_DATE = "2020-01-01T00:00:00+00:00"
RELEASE = "Publish GTSAMLocalizer 2026.0.0-alpha-3"
DOCUMENTATION = "The documentation of 1234567"
DEV_BUILD = "Development build 2026.0.0-alpha-3-dev-1-g1234567 and its documentation"
NEW_DEV_BUILD = "Development build 2026.0.0-alpha-3-dev-2-g89abcde and its documentation"


def git(folder, *arguments, identity=(), environment=None):
    result = subprocess.run(["git", "-C", str(folder), "-c", "commit.gpgsign=false", *identity, *arguments], capture_output=True,
                            text=True, encoding="utf-8", env=environment)
    if result.returncode != 0:
        raise AssertionError(result.stderr)
    return result.stdout.strip()


class PushSiteTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.remote = self.folder / "remote.git"
        subprocess.run(["git", "init", "--quiet", "--bare", "--initial-branch=gh-pages", str(self.remote)], check=True)
        self.seed = self.folder / "seed"
        subprocess.run(["git", "clone", "--quiet", str(self.remote), str(self.seed)], check=True, capture_output=True)
        self.clones = 0

    def commit(self, message, identity=BOT):
        """Adds a commit to the remote, dated long ago, with a file named after it, and returns its hash."""
        (self.seed / f"{self.commit_count()}.txt").write_text(message, encoding="utf-8")
        git(self.seed, "add", "-A")
        dates = dict(os.environ, GIT_AUTHOR_DATE=OLD_DATE, GIT_COMMITTER_DATE=OLD_DATE)
        git(self.seed, "commit", "--quiet", "-m", message, identity=identity, environment=dates)
        git(self.seed, "push", "--quiet", "origin", "HEAD:gh-pages")
        return git(self.seed, "rev-parse", "HEAD")

    def commit_count(self):
        return len(list(self.seed.glob("*.txt")))

    def check_out(self, depth=2):
        """Checks the site out as the publish job does, with the newest commits only, and changes a file in it."""
        self.clones += 1
        site = self.folder / f"site-{self.clones}"
        subprocess.run(["git", "clone", "--quiet", "--depth", str(depth), "--branch", "gh-pages", self.remote.as_uri(), str(site)],
                       check=True, capture_output=True)
        (site / "new.txt").write_text(f"run {self.clones}", encoding="utf-8")
        return site

    def push(self, site, kind, message=NEW_DEV_BUILD):
        return subprocess.run([sys.executable, str(SCRIPT), str(site), kind, "--message", message], capture_output=True, text=True)

    def pushed(self, site, kind, message=NEW_DEV_BUILD):
        result = self.push(site, kind, message)
        if result.returncode != 0:
            raise AssertionError(result.stderr)
        return result.stdout.strip()

    def history(self):
        return git(self.remote, "log", "--format=%s", "gh-pages").splitlines()

    def test_a_push_to_main_replaces_the_commit_of_the_push_before_it(self):
        release = self.commit(RELEASE)
        self.commit(DEV_BUILD)
        self.assertEqual(self.pushed(self.check_out(), "main"), "replaced")
        self.assertEqual(self.history(), [NEW_DEV_BUILD, RELEASE])
        self.assertEqual(git(self.remote, "rev-parse", "gh-pages^"), release)
        self.assertEqual(git(self.remote, "ls-tree", "--name-only", "gh-pages").splitlines(), ["0.txt", "1.txt", "new.txt"])

    def test_a_documentation_commit_is_replaced_too(self):
        self.commit(RELEASE)
        self.commit(DOCUMENTATION)
        self.assertEqual(self.pushed(self.check_out(), "main"), "replaced")
        self.assertEqual(self.history(), [NEW_DEV_BUILD, RELEASE])

    def test_the_replacing_commit_carries_the_runs_author_and_dates(self):
        self.commit(RELEASE)
        self.commit(DEV_BUILD)
        self.pushed(self.check_out(), "main")
        author, author_date, committer_date = git(self.remote, "log", "-1", "--format=%ae|%aI|%cI", "gh-pages").split("|")
        self.assertEqual(author, "41898282+github-actions[bot]@users.noreply.github.com")
        self.assertFalse(author_date.startswith("2020-"), author_date)
        self.assertFalse(committer_date.startswith("2020-"), committer_date)

    def test_a_releases_commit_is_never_replaced(self):
        self.commit(DOCUMENTATION)
        self.commit(RELEASE)
        self.assertEqual(self.pushed(self.check_out(), "main"), "added")
        self.assertEqual(self.history(), [NEW_DEV_BUILD, RELEASE, DOCUMENTATION])

    def test_a_release_adds_a_commit_over_a_push_to_mains(self):
        self.commit(RELEASE)
        self.commit(DEV_BUILD)
        self.assertEqual(self.pushed(self.check_out(), "release", "Publish GTSAMLocalizer 2026.0.0-alpha-4"), "added")
        self.assertEqual(self.history(), ["Publish GTSAMLocalizer 2026.0.0-alpha-4", DEV_BUILD, RELEASE])

    def test_a_persons_commit_is_never_replaced_whatever_its_message(self):
        self.commit(RELEASE)
        self.commit(DEV_BUILD, identity=PERSON)
        self.assertEqual(self.pushed(self.check_out(), "main"), "added")
        self.assertEqual(self.history(), [NEW_DEV_BUILD, DEV_BUILD, RELEASE])

    def test_a_commit_whose_parent_was_not_checked_out_is_not_replaced(self):
        self.commit(RELEASE)
        self.commit(DEV_BUILD)
        self.assertEqual(self.pushed(self.check_out(depth=1), "main"), "added")
        self.assertEqual(self.history(), [NEW_DEV_BUILD, DEV_BUILD, RELEASE])

    def test_the_first_commit_of_the_branch_is_not_replaced(self):
        self.commit(DEV_BUILD)
        self.assertEqual(self.pushed(self.check_out(), "main"), "added")
        self.assertEqual(self.history(), [NEW_DEV_BUILD, DEV_BUILD])

    def test_a_site_that_has_not_changed_is_not_pushed(self):
        self.commit(RELEASE)
        newest = self.commit(DEV_BUILD)
        site = self.check_out()
        (site / "new.txt").unlink()
        self.assertEqual(self.pushed(site, "main"), "unchanged")
        self.assertEqual(git(self.remote, "rev-parse", "gh-pages"), newest)

    def test_a_replacing_push_is_refused_when_a_commit_landed_since_the_checkout(self):
        self.commit(RELEASE)
        self.commit(DEV_BUILD)
        site = self.check_out()
        landed = self.commit("Publish GTSAMLocalizer 2026.0.0-alpha-4")
        self.assertNotEqual(self.push(site, "main").returncode, 0)
        self.assertEqual(git(self.remote, "rev-parse", "gh-pages"), landed)
        self.assertEqual(self.history(), ["Publish GTSAMLocalizer 2026.0.0-alpha-4", DEV_BUILD, RELEASE])

    def test_an_adding_push_is_refused_when_a_commit_landed_since_the_checkout(self):
        self.commit(RELEASE)
        site = self.check_out()
        landed = self.commit(DEV_BUILD)
        self.assertNotEqual(self.push(site, "release", "Publish GTSAMLocalizer 2026.0.0-alpha-4").returncode, 0)
        self.assertEqual(git(self.remote, "rev-parse", "gh-pages"), landed)


if __name__ == "__main__":
    unittest.main()
