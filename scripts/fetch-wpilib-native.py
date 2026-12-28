# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

"""Fetches WPILib's NetworkTables C++ libraries (ntcore, wpinet, wpiutil) for one platform into a folder: their headers in include/, the
shared libraries in lib/, and their licenses, as the coprocessor program's build takes them (GTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY). It
reads them from WPILib's local Maven repository when WPILib is installed, and otherwise downloads them from WPILib's Maven server.

python scripts/fetch-wpilib-native.py <platform> <folder>

The platform is WPILib's name for it: windowsx86-64, linuxx86-64, linuxarm64 or osxuniversal. The WPILib version is the one the Java side
builds against (java/build.gradle). Every archive is checked against the SHA-256 pinned here, wherever it came from, because these
libraries go into the released coprocessor program: after raising the version in java/build.gradle, add the new archives' sums to
CHECKSUMS (--print-checksums prints them, to compare with the .sha256 files on WPILib's Maven server).
"""
import argparse
import hashlib
import io
import re
import sys
import time
import urllib.error
import urllib.request
import zipfile
from pathlib import Path, PurePosixPath

REPOSITORY_FOLDER = Path(__file__).resolve().parent.parent
LIBRARIES = [("ntcore", "ntcore-cpp"), ("wpinet", "wpinet-cpp"), ("wpiutil", "wpiutil-cpp")]
PLATFORMS = ("windowsx86-64", "linuxx86-64", "linuxarm64", "osxuniversal")
REMOTE_MAVEN = "https://frcmaven.wpi.edu/artifactory/release"
LICENSE_FILES = ("LICENSE.md", "ThirdPartyNotices.txt")
DOWNLOAD_ATTEMPTS = 4
# The SHA-256 of every archive, by its file name, for each WPILib version the library has built against.
CHECKSUMS = {
    "ntcore-cpp-2026.2.1-headers.zip": "842552c7d7e9c757c28d4d2a58af29aa0e454106f5e07d997085196edda1b03a",
    "ntcore-cpp-2026.2.1-windowsx86-64.zip": "b86c645ae8d81863ac63445543a033e5e010e3ca8ce6abc2e07299e9e86b90b3",
    "ntcore-cpp-2026.2.1-linuxx86-64.zip": "e08fb2d1d161ae2d51780452f4be89ddb4875b44401562db409b8cbbebe508f9",
    "ntcore-cpp-2026.2.1-linuxarm64.zip": "a584335874a8dd60328ffe5cdf355aba8c30c580e47cf29e468b3f746dd9b599",
    "ntcore-cpp-2026.2.1-osxuniversal.zip": "1d6833f340401b756b777b7a247f04bc714b02a448a631f44b5a780b421a98d2",
    "wpinet-cpp-2026.2.1-headers.zip": "30f5a6f0e0bf95437d498175669c4ef5e976d930b68031370b33f9bb8fa9458e",
    "wpinet-cpp-2026.2.1-windowsx86-64.zip": "cf244c8fcdeee2fdaf965a8d3009353ef394362be7bb83fea72ab39f2211edac",
    "wpinet-cpp-2026.2.1-linuxx86-64.zip": "6f77c03b8528a9c82a1e2df4141cfd65af8f6b7d3a2f92f250291f6546f388d9",
    "wpinet-cpp-2026.2.1-linuxarm64.zip": "ba2545fc5a348733a2dee66350aec60dfdf51ccdb6520326c767a6d8b03eb0fc",
    "wpinet-cpp-2026.2.1-osxuniversal.zip": "bc1253205b7657607ea282f0b7dc3bad53c633576819698bc7b657423190f2c7",
    "wpiutil-cpp-2026.2.1-headers.zip": "edadccd3703e643ddbf06450cac82ce7ed9618527fb05c1bc972ddc4a89bff2b",
    "wpiutil-cpp-2026.2.1-windowsx86-64.zip": "198c285998ea9aed21780761b184f58d4f831388739a51ed9134cf9e5a0df0ff",
    "wpiutil-cpp-2026.2.1-linuxx86-64.zip": "49e325a290306a6a53a047312c38ff336056daaa1300eeaab6d2678a922efd18",
    "wpiutil-cpp-2026.2.1-linuxarm64.zip": "6fd1e8199c6aa1065f2308ee8423bbc5d8b0deb2995f80a1e5e5e012781cd074",
    "wpiutil-cpp-2026.2.1-osxuniversal.zip": "ac8992940ae5e1bc7ccd2816d27874cf6810f282ce5138de818e535a20373203",
}


def read_wpilib_version():
    """The WPILib version the Java side builds against, which is the one place that names it."""
    build_file = REPOSITORY_FOLDER / "java" / "build.gradle"
    match = re.search(r"^def wpilibVersion = '([^']+)'", build_file.read_text(encoding="utf-8"), re.MULTILINE)
    if match is None:
        sys.exit(f"{build_file} does not name the WPILib version (def wpilibVersion = '<version>')")
    return match.group(1)


def find_local_maven(version):
    """WPILib's local Maven repository of the version's year, where its installer puts it on this kind of computer."""
    wpilib_home = Path("C:/Users/Public/wpilib") if sys.platform == "win32" else Path.home() / "wpilib"
    return wpilib_home / version.split(".")[0] / "maven"


def download(url):
    """Downloads a file, trying again after a failure that may pass, such as the server being busy."""
    for attempt in range(1, DOWNLOAD_ATTEMPTS + 1):
        try:
            with urllib.request.urlopen(url, timeout=120) as response:
                return response.read()
        except urllib.error.HTTPError as error:
            if error.code < 500 or attempt == DOWNLOAD_ATTEMPTS:
                raise
        except (urllib.error.URLError, TimeoutError):
            if attempt == DOWNLOAD_ATTEMPTS:
                raise
        time.sleep(5 * attempt)


def read_archive(group, artifact, version, classifier):
    """An archive's file name and bytes, from the local Maven repository if it is there, and from WPILib's server if not."""
    name = f"{artifact}-{version}-{classifier}.zip"
    path = f"edu/wpi/first/{group}/{artifact}/{version}/{name}"
    local = find_local_maven(version) / path
    return name, local.read_bytes() if local.exists() else download(f"{REMOTE_MAVEN}/{path}")


def open_checked_archive(group, artifact, version, classifier):
    name, data = read_archive(group, artifact, version, classifier)
    digest = hashlib.sha256(data).hexdigest()
    if name not in CHECKSUMS:
        sys.exit(f"No SHA-256 is pinned for {name}: add it to CHECKSUMS in {Path(__file__).name} (see --print-checksums)")
    if digest != CHECKSUMS[name]:
        sys.exit(f"{name} has SHA-256 {digest}, not the pinned {CHECKSUMS[name]}: it is not the archive this library was built with")
    return zipfile.ZipFile(io.BytesIO(data))


def write_entry(archive, entry, target_folder, relative_path):
    """Writes an archive's entry under a folder, and refuses a path that would leave the folder."""
    path = PurePosixPath(relative_path)
    if path.is_absolute() or ".." in path.parts or ":" in relative_path or "\\" in relative_path:
        sys.exit(f"{archive.filename or 'An archive'} holds an entry that leaves its folder: {entry.filename}")
    target = target_folder / path
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(archive.read(entry))


def is_shared_library(entry):
    """Whether an entry is one of the libraries the program links or loads: those in <os>/<arch>/shared/, without the JNI ones and the
    debug symbols."""
    parts = entry.filename.split("/")
    return (not entry.is_dir() and len(parts) >= 2 and parts[-2] == "shared" and "jni" not in parts[-1]
            and not parts[-1].endswith((".pdb", ".debug")))


def fetch(platform, folder, version):
    include, lib = folder / "include", folder / "lib"
    for group, artifact in LIBRARIES:
        with open_checked_archive(group, artifact, version, "headers") as headers:
            for entry in headers.infolist():
                if not entry.is_dir() and not entry.filename.startswith("META-INF"):
                    write_entry(headers, entry, include, entry.filename)
        with open_checked_archive(group, artifact, version, platform) as binaries:
            for entry in binaries.infolist():
                if entry.filename in LICENSE_FILES:
                    write_entry(binaries, entry, folder, f"{artifact}-{entry.filename}")
                elif is_shared_library(entry):
                    write_entry(binaries, entry, lib, entry.filename.split("/")[-1])
    print(f"WPILib {version} ntcore, wpinet and wpiutil for {platform} in {folder}: {sorted(path.name for path in lib.iterdir())}")


def print_checksums(version):
    for group, artifact in LIBRARIES:
        for classifier in ("headers",) + PLATFORMS:
            name, data = read_archive(group, artifact, version, classifier)
            print(f'    "{name}": "{hashlib.sha256(data).hexdigest()}",')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("platform", nargs="?", choices=PLATFORMS)
    parser.add_argument("folder", nargs="?")
    parser.add_argument("--print-checksums", action="store_true",
                        help="print the SHA-256 of every archive of the WPILib version, as CHECKSUMS lists them, and fetch nothing")
    arguments = parser.parse_args()
    version = read_wpilib_version()
    if arguments.print_checksums:
        print_checksums(version)
    elif arguments.platform is None or arguments.folder is None:
        parser.error("the platform and the folder are needed")
    else:
        fetch(arguments.platform, Path(arguments.folder), version)


if __name__ == "__main__":
    main()
