# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Tests scripts/build-version.py through its command line, on small git repositories it makes.

python -m unittest discover -s scripts/test
"""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parent.parent / "build-version.py"


class BuildVersionTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.repository = Path(folder.name)
        self.git("init", "--quiet", "--initial-branch=main")

    def git(self, *arguments):
        identity = ["-c", "user.name=Test", "-c", "user.email=test@example.com", "-c", "commit.gpgsign=false", "-c", "tag.gpgsign=false"]
        result = subprocess.run(["git", "-C", str(self.repository), *identity, *arguments], capture_output=True, text=True)
        if result.returncode != 0:
            raise AssertionError(result.stderr)
        return result.stdout.strip()

    def commit(self, version, tag=None):
        """Commits version.txt with a version, tags the commit if asked, and returns the commit's short hash."""
        (self.repository / "version.txt").write_text(version + "\n", encoding="utf-8")
        self.git("add", "version.txt")
        self.git("commit", "--quiet", "--allow-empty", "-m", f"Version {version}")
        if tag:
            self.git("tag", tag)
        return self.git("rev-parse", "--short=7", "HEAD")

    def run_script(self, kind):
        return subprocess.run([sys.executable, str(SCRIPT), kind, "--repository", str(self.repository)], capture_output=True, text=True)

    def build_version(self, kind):
        result = self.run_script(kind)
        if result.returncode != 0:
            raise AssertionError(result.stderr)
        return dict(line.split("=", 1) for line in result.stdout.splitlines())

    def test_a_release_carries_the_version_of_the_file(self):
        self.commit("2026.0.0-alpha-3", tag="v2026.0.0-alpha-3")
        self.commit("2026.0.0-alpha-3")
        self.assertEqual(self.build_version("release"),
                         {"base": "2026.0.0-alpha-3", "suffix": "", "version": "2026.0.0-alpha-3", "previous_tag": "v2026.0.0-alpha-3"})

    def test_a_development_build_counts_the_commits_since_the_newest_release_tag(self):
        self.commit("2026.0.0-alpha-2", tag="v2026.0.0-alpha-2")
        self.commit("2026.0.0-alpha-10", tag="v2026.0.0-alpha-10")
        self.commit("2026.0.0-alpha-10")
        commit = self.commit("2026.0.0")
        self.assertEqual(self.build_version("dev"), {
            "base": "2026.0.0", "suffix": f"dev-0002-g{commit}", "version": f"2026.0.0-dev-0002-g{commit}", "previous_tag": "v2026.0.0-alpha-10"})

    def test_the_tagged_commit_itself_is_zero_commits_after_it(self):
        commit = self.commit("2026.1.0", tag="v2026.1.0")
        self.assertEqual(self.build_version("dev")["version"], f"2026.1.0-dev-0000-g{commit}")

    def test_other_tags_and_tags_of_other_branches_are_not_counted_from(self):
        self.commit("2026.0.0", tag="v2026.0.0")
        self.git("checkout", "--quiet", "-b", "other")
        self.commit("2026.0.1", tag="v2026.0.1")
        self.git("checkout", "--quiet", "main")
        commit = self.commit("2026.1.0-beta-1", tag="v-test")
        self.git("tag", "dev")
        self.assertEqual(self.build_version("dev"), {
            "base": "2026.1.0-beta-1", "suffix": f"dev-0001-g{commit}", "version": f"2026.1.0-beta-1-dev-0001-g{commit}", "previous_tag": "v2026.0.0"})

    def test_without_a_release_tag_every_commit_is_counted(self):
        self.commit("2026.0.0-alpha-1")
        commit = self.commit("2026.0.0-alpha-1")
        self.assertEqual(self.build_version("dev"), {
            "base": "2026.0.0-alpha-1", "suffix": f"dev-0002-g{commit}", "version": f"2026.0.0-alpha-1-dev-0002-g{commit}", "previous_tag": ""})

    def test_a_malformed_version_file_is_refused(self):
        self.commit("2026.0.0-dev-1-g1234567")
        self.assertNotEqual(self.run_script("dev").returncode, 0)
        self.assertNotEqual(self.run_script("release").returncode, 0)

    def test_a_year_of_two_digits_is_refused(self):
        self.commit("26.0.1")
        self.assertNotEqual(self.run_script("dev").returncode, 0)
        self.assertNotEqual(self.run_script("release").returncode, 0)

    def test_commits_are_counted_from_a_tag_whose_year_has_two_digits(self):
        self.commit("2026.0.0-alpha-4", tag="v26.0.0-alpha-4")
        commit = self.commit("2026.0.0-alpha-4")
        self.assertEqual(self.build_version("dev"), {
            "base": "2026.0.0-alpha-4", "suffix": f"dev-0001-g{commit}", "version": f"2026.0.0-alpha-4-dev-0001-g{commit}",
            "previous_tag": "v26.0.0-alpha-4"})

    def test_a_shallow_clone_is_refused_for_a_development_build(self):
        self.commit("2026.0.0", tag="v2026.0.0")
        self.commit("2026.0.0")
        self.commit("2026.0.0")
        with tempfile.TemporaryDirectory() as folder:
            clone = Path(folder) / "clone"
            subprocess.run(["git", "clone", "--quiet", "--depth", "1", self.repository.as_uri(), str(clone)], check=True,
                           capture_output=True)
            arguments = [sys.executable, str(SCRIPT), "--repository", str(clone)]
            development = subprocess.run([*arguments, "dev"], capture_output=True, text=True)
            self.assertNotEqual(development.returncode, 0)
            self.assertIn("shallow clone", development.stderr)
            self.assertEqual(subprocess.run([*arguments, "release"], capture_output=True, text=True).returncode, 0)


if __name__ == "__main__":
    unittest.main()
