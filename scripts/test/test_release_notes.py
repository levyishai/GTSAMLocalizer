# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Tests scripts/release-notes.py through its command line, on notes in the form GitHub generates them.

python -m unittest discover -s scripts/test
"""
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parent.parent / "release-notes.py"

WHATS_CHANGED = "## What's Changed\n* A Change by @author in https://github.com/owner/GTSAMLocalizer/pull/8"
NEW_CONTRIBUTORS = "## New Contributors\n* @newcomer made their first contribution in https://github.com/owner/GTSAMLocalizer/pull/9"
FULL_CHANGELOG = "**Full Changelog**: https://github.com/owner/GTSAMLocalizer/compare/v2026.1.0...v2026.1.1"
INSTALL = (
    "Install this version's vendordep from https://owner.github.io/GTSAMLocalizer/vendordeps/GTSAMLocalizer-2026.1.1.json (WPILib: "
    "Manage Vendor Libraries, Install new library (online)), or copy the attached GTSAMLocalizer.json into the robot project's "
    "vendordeps folder. The licenses are attached: LICENSE and THIRD-PARTY-NOTICES.md."
)
TAGS = "".join(
    f"0123456789abcdef0123456789abcdef01234567\trefs/tags/{tag}\n"
    for tag in ["v2026.0.0", "v2026.0.0-alpha-1", "v2026.0.0-alpha-10", "v2026.0.0-alpha-2", "v2026.1.0", "v2027.0.0-beta-1", "v-test"]
)


def run(*arguments, stdin=""):
    result = subprocess.run([sys.executable, str(SCRIPT), *arguments], input=stdin, capture_output=True, text=True, encoding="utf-8")
    if result.returncode != 0:
        raise AssertionError(result.stderr)
    return result.stdout


class NotesTest(unittest.TestCase):
    def notes(self, generated):
        with tempfile.TemporaryDirectory() as folder:
            vendordep = Path(folder) / "GTSAMLocalizer.json"
            vendordep.write_text(json.dumps({"version": "2026.1.1", "mavenUrls": ["https://owner.github.io/GTSAMLocalizer/repository/"]}))
            notes = Path(folder) / "generated.md"
            notes.write_text(generated, encoding="utf-8")
            return run("notes", str(vendordep), str(notes))

    def test_new_contributors_are_left_out(self):
        generated = f"{WHATS_CHANGED}\n\n{NEW_CONTRIBUTORS}\n\n{FULL_CHANGELOG}\n"
        self.assertEqual(self.notes(generated), f"{INSTALL}\n\n{WHATS_CHANGED}\n\n{FULL_CHANGELOG}\n")

    def test_notes_without_new_contributors_are_kept(self):
        generated = f"{WHATS_CHANGED}\n\n\n{FULL_CHANGELOG}\n"
        self.assertEqual(self.notes(generated), f"{INSTALL}\n\n{WHATS_CHANGED}\n\n{FULL_CHANGELOG}\n")

    def test_new_contributors_at_the_end_are_left_out(self):
        self.assertEqual(self.notes(f"{WHATS_CHANGED}\n\n{NEW_CONTRIBUTORS}\n"), f"{INSTALL}\n\n{WHATS_CHANGED}\n")

    def test_no_pull_requests_keeps_the_changelog(self):
        self.assertEqual(self.notes(f"{FULL_CHANGELOG}\n"), f"{INSTALL}\n\n{FULL_CHANGELOG}\n")


class DevNotesTest(unittest.TestCase):
    VERSION = "2026.1.1-dev-4-g0123456"
    COMMIT = "0123456789abcdef0123456789abcdef01234567"
    ABOUT = (
        "The development build of commit [`0123456`](https://github.com/owner/GTSAMLocalizer/commit/" + COMMIT + ") of `main`, version "
        "`2026.1.1-dev-4-g0123456`, built automatically. **Nothing but CI has tested it, and it may break or change at any time: for a "
        "robot at an event, use a [release](https://github.com/owner/GTSAMLocalizer/releases).** Every push to `main` replaces this "
        "build and its files."
    )
    INSTALL = (
        "Install it from https://owner.github.io/GTSAMLocalizer/vendordeps/GTSAMLocalizer-dev.json (WPILib: Manage Vendor Libraries, "
        "Install new library (online)), which always holds the newest development build, or copy the attached GTSAMLocalizer.json "
        "into the robot project's vendordeps folder. The site keeps the newest development build only, so update the vendordep when a "
        "newer one is out. The calibrator, the coprocessor program and the examples attached are this build's, and the coprocessor "
        "program must be the same build as the vendordep. The licenses are attached: LICENSE and THIRD-PARTY-NOTICES.md."
    )

    def notes(self, generated, *options, version=VERSION):
        with tempfile.TemporaryDirectory() as folder:
            vendordep = Path(folder) / "GTSAMLocalizer.json"
            vendordep.write_text(json.dumps({"version": version, "mavenUrls": ["https://owner.github.io/GTSAMLocalizer/repository/"]}))
            notes = Path(folder) / "generated.md"
            notes.write_text(generated, encoding="utf-8")
            return subprocess.run(
                [sys.executable, str(SCRIPT), "dev-notes", str(vendordep), str(notes), "--commit", self.COMMIT, "--repository-url",
                 "https://github.com/owner/GTSAMLocalizer", *options], capture_output=True, text=True, encoding="utf-8")

    def test_the_changes_since_the_release_end_at_the_commit(self):
        compare = "**Full Changelog**: https://github.com/owner/GTSAMLocalizer/compare/v2026.1.0..."
        generated = f"{WHATS_CHANGED}\n\n{NEW_CONTRIBUTORS}\n\n{compare}v{self.VERSION}\n"
        result = self.notes(generated, "--previous-tag", "v2026.1.0")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout,
                         f"{self.ABOUT}\n\n{self.INSTALL}\n\nChanges since v2026.1.0:\n\n{WHATS_CHANGED}\n\n{compare}{self.COMMIT}\n")

    def test_without_a_release_the_changelog_is_the_commits(self):
        commits = "**Full Changelog**: https://github.com/owner/GTSAMLocalizer/commits/"
        result = self.notes(f"{commits}v{self.VERSION}\n")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout, f"{self.ABOUT}\n\n{self.INSTALL}\n\n{commits}{self.COMMIT}\n")

    def test_a_release_has_no_development_notes(self):
        self.assertNotEqual(self.notes(f"{FULL_CHANGELOG}\n", version="2026.1.1").returncode, 0)


class PreviousTagTest(unittest.TestCase):
    def test_pre_releases_come_before_their_release_in_number_order(self):
        self.assertEqual(run("previous-tag", "2026.0.0-alpha-10", stdin=TAGS), "v2026.0.0-alpha-2\n")
        self.assertEqual(run("previous-tag", "2026.0.0", stdin=TAGS), "v2026.0.0-alpha-10\n")

    def test_a_version_not_tagged_yet_follows_the_newest_older_tag(self):
        self.assertEqual(run("previous-tag", "2026.1.1", stdin=TAGS), "v2026.1.0\n")

    def test_a_tagged_version_is_not_its_own_previous(self):
        self.assertEqual(run("previous-tag", "2026.1.0", stdin=TAGS), "v2026.0.0\n")

    def test_the_first_version_has_none(self):
        self.assertEqual(run("previous-tag", "2026.0.0-alpha-1", stdin=TAGS), "")

    def test_the_development_builds_tag_is_not_a_version(self):
        tags = TAGS + "0123456789abcdef0123456789abcdef01234567\trefs/tags/dev\n"
        self.assertEqual(run("previous-tag", "2026.1.1", stdin=tags), "v2026.1.0\n")


if __name__ == "__main__":
    unittest.main()
