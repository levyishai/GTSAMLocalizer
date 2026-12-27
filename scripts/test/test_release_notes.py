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
FULL_CHANGELOG = "**Full Changelog**: https://github.com/owner/GTSAMLocalizer/compare/v26.1.0...v26.1.1"
INSTALL = (
    "Install this version's vendordep from https://owner.github.io/GTSAMLocalizer/vendordeps/GTSAMLocalizer-26.1.1.json (WPILib: "
    "Manage Vendor Libraries, Install new library (online)), or copy the attached GTSAMLocalizer.json into the robot project's "
    "vendordeps folder. Licenses: LICENSE and THIRD-PARTY-NOTICES.md."
)
TAGS = "".join(
    f"0123456789abcdef0123456789abcdef01234567\trefs/tags/{tag}\n"
    for tag in ["v26.0.0", "v26.0.0-alpha-1", "v26.0.0-alpha-10", "v26.0.0-alpha-2", "v26.1.0", "v27.0.0-beta-1", "v-test"]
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
            vendordep.write_text(json.dumps({"version": "26.1.1", "mavenUrls": ["https://owner.github.io/GTSAMLocalizer/repository/"]}))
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


class PreviousTagTest(unittest.TestCase):
    def test_pre_releases_come_before_their_release_in_number_order(self):
        self.assertEqual(run("previous-tag", "26.0.0-alpha-10", stdin=TAGS), "v26.0.0-alpha-2\n")
        self.assertEqual(run("previous-tag", "26.0.0", stdin=TAGS), "v26.0.0-alpha-10\n")

    def test_a_version_not_tagged_yet_follows_the_newest_older_tag(self):
        self.assertEqual(run("previous-tag", "26.1.1", stdin=TAGS), "v26.1.0\n")

    def test_a_tagged_version_is_not_its_own_previous(self):
        self.assertEqual(run("previous-tag", "26.1.0", stdin=TAGS), "v26.0.0\n")

    def test_the_first_version_has_none(self):
        self.assertEqual(run("previous-tag", "26.0.0-alpha-1", stdin=TAGS), "")


if __name__ == "__main__":
    unittest.main()
