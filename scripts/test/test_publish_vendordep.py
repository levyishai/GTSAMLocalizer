"""Tests scripts/publish-vendordep.py through its command line, on a site folder laid out as the GitHub Pages site is.

python -m unittest discover -s scripts/test
"""
import hashlib
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parent.parent / "publish-vendordep.py"
ARTIFACTS = ["gtsamlocalizer-java", "gtsamlocalizer-jni"]
OLD_DEV = "2026.0.0-alpha-3-dev-1-g1111111"
NEW_DEV = "2026.0.0-alpha-3-dev-2-g2222222"


class SiteTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.site = Path(folder.name) / "site"
        self.site.mkdir()
        self.vendordep = Path(folder.name) / "GTSAMLocalizer.json"

    def publish(self, version):
        """Publishes a version's vendordep to the site, and returns the lines the script printed."""
        self.vendordep.write_text(json.dumps({"version": version}), encoding="utf-8")
        result = subprocess.run([sys.executable, str(SCRIPT), str(self.site), str(self.vendordep)], capture_output=True, text=True)
        if result.returncode != 0:
            raise AssertionError(result.stderr)
        return result.stdout.splitlines()

    def version_at(self, path):
        file = self.site / path
        return json.loads(file.read_text(encoding="utf-8"))["version"] if file.exists() else None

    def files(self):
        return {path.relative_to(self.site).as_posix(): path.read_bytes() for path in self.site.rglob("*") if path.is_file()}


class TopFileTest(SiteTest):
    def test_the_first_pre_release_is_written_to_the_top(self):
        self.assertEqual(self.publish("2026.0.0-alpha-1"), ["latest=false"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2026.0.0-alpha-1")

    def test_pre_releases_whose_year_has_two_digits_are_offered_the_years_newest_version(self):
        # As the site holds them: their own folder, and the top file.
        self.publish("26.0.0-alpha-4")
        self.assertEqual(self.publish("2026.0.0"), ["latest=true"])
        self.assertEqual(self.version_at("vendordeps/26/GTSAMLocalizer-prerelease.json"), "2026.0.0")
        self.assertEqual(self.version_at("vendordeps/2026/GTSAMLocalizer.json"), "2026.0.0")
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2026.0.0")
        self.publish("2027.0.0")
        self.assertEqual(self.version_at("vendordeps/26/GTSAMLocalizer-prerelease.json"), "2026.0.0")
        self.assertFalse((self.site / "vendordeps/27").exists())

    def test_a_newer_pre_release_moves_the_top_forward(self):
        self.publish("2026.0.0-alpha-2")
        self.assertEqual(self.publish("2026.0.0-alpha-10"), ["latest=false"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2026.0.0-alpha-10")

    def test_the_next_seasons_pre_release_leaves_the_top(self):
        for current in ["26.0.0-alpha-4", "2026.0.0-beta-1"]:
            with self.subTest(current=current):
                (self.site / "GTSAMLocalizer.json").unlink(missing_ok=True)
                self.publish(current)
                self.assertEqual(self.publish("2027.0.0-alpha-1"), ["latest=false"])
                self.assertEqual(self.version_at("GTSAMLocalizer.json"), current)
                self.assertEqual(self.version_at("vendordeps/2027/GTSAMLocalizer-prerelease.json"), "2027.0.0-alpha-1")

    def test_pre_releases_whose_year_has_two_digits_are_of_the_same_season(self):
        self.publish("26.0.0-alpha-4")
        self.publish("2026.0.0-beta-1")
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2026.0.0-beta-1")

    def test_an_older_pre_release_leaves_the_top(self):
        self.publish("2026.0.0-beta-1")
        self.assertEqual(self.publish("2026.0.0-alpha-5"), ["latest=false"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2026.0.0-beta-1")

    def test_a_full_release_takes_the_top_from_a_pre_release(self):
        self.publish("2026.0.0-rc-1")
        self.assertEqual(self.publish("2026.0.0"), ["latest=true"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2026.0.0")

    def test_the_first_full_release_takes_the_top_from_a_later_pre_release(self):
        self.publish("2027.0.0-alpha-1")
        self.assertEqual(self.publish("2026.0.0"), ["latest=true"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2026.0.0")

    def test_a_pre_release_never_replaces_a_full_release_at_the_top(self):
        self.publish("2026.0.0")
        self.assertEqual(self.publish("2027.0.0-alpha-1"), ["latest=false"])
        self.assertEqual(self.publish("2026.1.0-beta-1"), ["latest=false"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2026.0.0")

    def test_a_full_release_moves_the_top_forward_only(self):
        self.publish("2027.0.0")
        self.assertEqual(self.publish("2026.0.1"), ["latest=false"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2027.0.0")
        self.assertEqual(self.publish("2027.0.1"), ["latest=true"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2027.0.1")

    def test_a_development_build_leaves_the_top(self):
        self.publish("2026.0.0-alpha-3")
        self.assertEqual(self.publish(NEW_DEV), ["latest=false"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2026.0.0-alpha-3")


class MissingTopFileTest(SiteTest):
    """A site published before the top file held pre-releases, or one that lost it, gets it back from the versions' own files."""

    def publish_without_top(self, *versions):
        for version in versions:
            self.publish(version)
        (self.site / "GTSAMLocalizer.json").unlink()

    def test_with_pre_releases_only_it_is_the_newest_pre_release(self):
        self.publish_without_top("2026.0.0-alpha-2", "2026.0.0-alpha-10", "2026.0.0-alpha-3")
        self.assertEqual(self.publish(NEW_DEV), ["top=2026.0.0-alpha-10", "latest=false"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2026.0.0-alpha-10")

    def test_with_two_seasons_pre_releases_it_is_of_the_earlier_season(self):
        self.publish_without_top("26.0.0-alpha-4", "2026.0.0-beta-1", "2027.0.0-alpha-1")
        self.assertEqual(self.publish("2027.0.0-alpha-2"), ["top=2026.0.0-beta-1", "latest=false"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2026.0.0-beta-1")

    def test_with_a_full_release_it_is_the_newest_full_release(self):
        self.publish_without_top("2026.0.0", "2026.0.1", "2027.0.0-beta-1")
        self.assertEqual(self.publish(NEW_DEV), ["top=2026.0.1", "latest=false"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2026.0.1")

    def test_a_development_build_is_never_taken(self):
        self.publish(OLD_DEV)
        self.assertEqual(self.publish(NEW_DEV), ["latest=false"])
        self.assertIsNone(self.version_at("GTSAMLocalizer.json"))

    def test_a_release_restores_it_before_its_own_rules(self):
        self.publish_without_top("2027.0.0", "2026.0.0")
        self.assertEqual(self.publish("2026.0.1"), ["top=2027.0.0", "latest=false"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2027.0.0")
        (self.site / "GTSAMLocalizer.json").unlink()
        self.assertEqual(self.publish("2027.0.0-rc-1"), ["top=2027.0.0", "latest=false"])
        (self.site / "GTSAMLocalizer.json").unlink()
        self.assertEqual(self.publish("2027.0.1"), ["top=2027.0.0", "latest=true"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2027.0.1")

    def test_a_top_file_that_is_there_is_left_alone(self):
        self.publish("2026.0.0-alpha-2")
        self.publish("2026.0.0-alpha-3")
        (self.site / "GTSAMLocalizer.json").write_text(json.dumps({"version": "2026.0.0-alpha-2"}), encoding="utf-8")
        self.assertEqual(self.publish(NEW_DEV), ["latest=false"])
        self.assertEqual(self.version_at("GTSAMLocalizer.json"), "2026.0.0-alpha-2")


class ChannelTest(SiteTest):
    def test_a_release_goes_to_its_own_file_and_its_years_channels(self):
        self.publish("2026.0.0-beta-1")
        self.publish("2026.0.0")
        self.publish("2026.1.0-alpha-1")
        self.assertEqual(self.version_at("vendordeps/GTSAMLocalizer-2026.0.0-beta-1.json"), "2026.0.0-beta-1")
        self.assertEqual(self.version_at("vendordeps/GTSAMLocalizer-2026.0.0.json"), "2026.0.0")
        self.assertEqual(self.version_at("vendordeps/2026/GTSAMLocalizer.json"), "2026.0.0")
        self.assertEqual(self.version_at("vendordeps/2026/GTSAMLocalizer-prerelease.json"), "2026.1.0-alpha-1")

    def test_a_development_build_goes_to_the_dev_file_only(self):
        self.publish("2026.0.0-alpha-3")
        before = self.files()
        self.assertEqual(self.publish(NEW_DEV), ["latest=false"])
        after = self.files()
        self.assertEqual(self.version_at("vendordeps/GTSAMLocalizer-dev.json"), NEW_DEV)
        self.assertEqual(set(after) - set(before), {"vendordeps/GTSAMLocalizer-dev.json"})
        self.assertEqual({path: data for path, data in after.items() if path in before}, before)

    def test_a_malformed_development_version_is_refused(self):
        for version in ["2026.0.0-dev", "2026.0.0-dev-3", "2026.0.0-dev-3-gXYZ1234", "2026.0.0-dev-3-g12345", "2026.0.0-alpha-dev-3-g1234567"]:
            self.vendordep.write_text(json.dumps({"version": version}), encoding="utf-8")
            result = subprocess.run([sys.executable, str(SCRIPT), str(self.site), str(self.vendordep)], capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0, version)


class DevCleanupTest(SiteTest):
    def add_to_repository(self, versions, release):
        """Lays a Maven repository out as Gradle publishes it: each artifact's versions, its metadata and the metadata's checksums."""
        for artifact in ARTIFACTS:
            folder = self.site / "repository" / "com" / "levyishai" / artifact
            for version in versions:
                (folder / version).mkdir(parents=True, exist_ok=True)
                (folder / version / f"{artifact}-{version}.pom").write_text(version, encoding="utf-8")
            listed = "".join(f"      <version>{version}</version>\n" for version in versions)
            metadata = (
                '<?xml version="1.0" encoding="UTF-8"?>\n<metadata>\n  <groupId>com.levyishai</groupId>\n'
                f"  <artifactId>{artifact}</artifactId>\n  <versioning>\n    <latest>{release}</latest>\n    <release>{release}</release>\n"
                f"    <versions>\n{listed}    </versions>\n    <lastUpdated>20261227115913</lastUpdated>\n  </versioning>\n</metadata>\n"
            ).encode("utf-8")
            (folder / "maven-metadata.xml").write_bytes(metadata)
            for algorithm in ["md5", "sha1", "sha256", "sha512"]:
                (folder / f"maven-metadata.xml.{algorithm}").write_text(hashlib.new(algorithm, metadata).hexdigest(), encoding="ascii")

    def test_the_older_development_builds_are_removed_and_the_releases_kept(self):
        releases = ["2026.0.0-alpha-2", "2026.0.0-alpha-3"]
        self.add_to_repository([*releases, "2026.0.0-alpha-2-dev-9-g0000000", OLD_DEV, NEW_DEV], NEW_DEV)
        self.assertEqual(self.publish(NEW_DEV), ["removed=2026.0.0-alpha-2-dev-9-g0000000", f"removed={OLD_DEV}", "latest=false"])
        for artifact in ARTIFACTS:
            folder = self.site / "repository" / "com" / "levyishai" / artifact
            self.assertEqual(sorted(path.name for path in folder.iterdir() if path.is_dir()), sorted([*releases, NEW_DEV]))
            for release in releases:
                self.assertEqual((folder / release / f"{artifact}-{release}.pom").read_text(encoding="utf-8"), release)
            metadata = (folder / "maven-metadata.xml").read_bytes()
            text = metadata.decode("utf-8")
            self.assertEqual([line.strip() for line in text.splitlines() if "<version>" in line],
                             [f"<version>{version}</version>" for version in [*releases, NEW_DEV]])
            self.assertIn("<release>2026.0.0-alpha-3</release>", text)
            self.assertIn(f"<latest>{NEW_DEV}</latest>", text)
            for algorithm in ["md5", "sha1", "sha256", "sha512"]:
                self.assertEqual((folder / f"maven-metadata.xml.{algorithm}").read_text(encoding="ascii"),
                                 hashlib.new(algorithm, metadata).hexdigest())

    def test_publishing_the_same_development_build_again_removes_nothing(self):
        self.add_to_repository(["2026.0.0-alpha-3", NEW_DEV], NEW_DEV)
        self.publish(NEW_DEV)
        before = self.files()
        self.assertEqual(self.publish(NEW_DEV), ["latest=false"])
        self.assertEqual(self.files(), before)

    def test_a_release_removes_no_development_build(self):
        self.add_to_repository(["2026.0.0-alpha-3", OLD_DEV, "2026.0.0-alpha-4"], "2026.0.0-alpha-4")
        before = self.files()
        self.assertEqual(self.publish("2026.0.0-alpha-4"), ["latest=false"])
        after = self.files()
        self.assertEqual({path: data for path, data in after.items() if path.startswith("repository/")},
                         {path: data for path, data in before.items() if path.startswith("repository/")})


if __name__ == "__main__":
    unittest.main()
