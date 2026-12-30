"""Fetches WPILib's NetworkTables C++ libraries (ntcore, datalog, wpinet, wpiutil) for one platform into a folder: their headers in
include/, the shared libraries in lib/, and their licenses, as the coprocessor program's build takes them (GTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY). It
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
import os
import re
import sys
import time
import urllib.error
import urllib.request
import zipfile
from pathlib import Path, PurePosixPath

REPOSITORY_FOLDER = Path(__file__).resolve().parent.parent
LIBRARIES = [("ntcore", "ntcore-cpp"), ("datalog", "datalog-cpp"), ("wpinet", "wpinet-cpp"), ("wpiutil", "wpiutil-cpp")]
PLATFORMS = ("windowsx86-64", "linuxx86-64", "linuxarm64", "osxuniversal")
REMOTE_MAVEN = "https://frcmaven.wpi.edu/artifactory/release"
LICENSE_FILES = ("LICENSE.md", "ThirdPartyNotices.txt")
DOWNLOAD_ATTEMPTS = 4
# The SHA-256 of every archive, by its file name, for each WPILib version the library has built against.
CHECKSUMS = {
    "ntcore-cpp-2027.1-1.0-beta-headers.zip": "b2195b46b24f992e46664b6accb7c0905cdfcecd0d6a3f17c88eb6fb3cd56ab1",
    "ntcore-cpp-2027.1-1.0-beta-windowsx86-64.zip": "aa2e8eb631a03066f0a4029df9a0ad0f8c3385c386ee40569cc2801c5c17f46e",
    "ntcore-cpp-2027.1-1.0-beta-linuxx86-64.zip": "0bf6e2704b6209bb13a9cb801a3a86d224b382b776c4c90edc9a9323c6e1cff4",
    "ntcore-cpp-2027.1-1.0-beta-linuxarm64.zip": "b82d35ebf0a31328fab9d613395fa6abfd2ccfd9a35864c01821bc46ed321f7d",
    "ntcore-cpp-2027.1-1.0-beta-osxuniversal.zip": "0164daf7df70ef9f15b90aa5d8c9ba98d277714db803538b56c9b4d70bf00a4c",
    "datalog-cpp-2027.1-1.0-beta-headers.zip": "4324b31673f09079b69706e7e3c90daa63f31c87a046f512a119adc965dbe4e0",
    "datalog-cpp-2027.1-1.0-beta-windowsx86-64.zip": "138f4ac876fd987052ed558a0f37b4a687b0d4fe2e4ee2bc3d9b810804a339b3",
    "datalog-cpp-2027.1-1.0-beta-linuxx86-64.zip": "27008050c787dacefc11de95be62722d234431cd4c4ab218f011e5c2f56fb395",
    "datalog-cpp-2027.1-1.0-beta-linuxarm64.zip": "80ce076ef1153b202bfe43583f7ca1c502a0e1d1ce151c52f5d6f59486232eed",
    "datalog-cpp-2027.1-1.0-beta-osxuniversal.zip": "37b142f1f14e94bf0b53c8644e6cc5b23e8bf7cfba993fef360e0871a1af6f59",
    "wpinet-cpp-2027.1-1.0-beta-headers.zip": "7fa526447950364959772a5c88f39024e5a51c6c5cf51fdc44199e944ec7e4bb",
    "wpinet-cpp-2027.1-1.0-beta-windowsx86-64.zip": "c5a6eca5d1423b544d29e7c1eff35c09b398d6dfb201f0a00449805a476fe1b3",
    "wpinet-cpp-2027.1-1.0-beta-linuxx86-64.zip": "351723be7e9d55d9a86948a9a227b9963da64c7765acbce5c5b83274a4669c9f",
    "wpinet-cpp-2027.1-1.0-beta-linuxarm64.zip": "4ebe615d870b8e73767390be61600e09fcf94652adff2bc950074efed6bdf0fe",
    "wpinet-cpp-2027.1-1.0-beta-osxuniversal.zip": "0aa0be0db1a218dcf2b2df0fe119cd032f2564bdba7f9bc043bff8a1ae94efc7",
    "wpiutil-cpp-2027.1-1.0-beta-headers.zip": "313a9ba2cb39b33fd35c5cbd11fa31c803247460a0174a651aa7ce1193b7b967",
    "wpiutil-cpp-2027.1-1.0-beta-windowsx86-64.zip": "8d2974232977fb173fe944ec521c624bec1e8fc746bedf1b2f1537450666389d",
    "wpiutil-cpp-2027.1-1.0-beta-linuxx86-64.zip": "5885546ebea5c7c91356abad38fa1a9bdf736c210a071ed0ca51a5a53c225751",
    "wpiutil-cpp-2027.1-1.0-beta-linuxarm64.zip": "fb12fb1c1a1d665cadd974765d12eb3380ffbf715c0a6a4465fb3843a0b47af4",
    "wpiutil-cpp-2027.1-1.0-beta-osxuniversal.zip": "b9a73004170ef49f43dafbcfe19b615198058a6a4c36a152b405347417361eb7",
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
    if sys.platform == "win32":
        wpilib_home = Path(os.environ.get("PUBLIC", "C:/Users/Public")) / "wpilib"
    elif sys.platform == "darwin":
        wpilib_home = Path.home() / "wpilib"
    else:
        wpilib_home = Path(os.environ.get("XDG_DATA_HOME") or Path.home() / ".local" / "share") / "wpilib"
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
    path = f"org/wpilib/{group}/{artifact}/{version}/{name}"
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
    print(f"WPILib {version} ntcore, datalog, wpinet and wpiutil for {platform} in {folder}: {sorted(path.name for path in lib.iterdir())}")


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
