"""Fetches WPILib's NetworkTables C++ libraries (ntcore, wpinet, wpiutil) for one platform into a folder: their headers in include/, the
shared libraries in lib/, and their licenses, as the coprocessor program's build takes them (GTSAMLOCALIZER_WPILIB_NATIVE_DIRECTORY). It
reads them from WPILib's local Maven repository when WPILib is installed, and otherwise downloads them from WPILib's Maven server.

python scripts/fetch-wpilib-native.py <platform> <folder> [--version 2026.2.1]

The platform is WPILib's name for it: windowsx86-64, linuxx86-64, linuxarm64 or osxuniversal.
"""
import argparse
import io
import urllib.request
import zipfile
from pathlib import Path

LIBRARIES = [("ntcore", "ntcore-cpp"), ("wpinet", "wpinet-cpp"), ("wpiutil", "wpiutil-cpp")]
LOCAL_MAVEN = Path("C:/Users/Public/wpilib/2026/maven")
REMOTE_MAVEN = "https://frcmaven.wpi.edu/artifactory/release"
LICENSE_FILES = ("LICENSE.md", "ThirdPartyNotices.txt")


def open_artifact(group, artifact, version, classifier):
    path = f"edu/wpi/first/{group}/{artifact}/{version}/{artifact}-{version}-{classifier}.zip"
    local = LOCAL_MAVEN / path
    if local.exists():
        data = local.read_bytes()
    else:
        with urllib.request.urlopen(f"{REMOTE_MAVEN}/{path}", timeout=120) as response:
            data = response.read()
    return zipfile.ZipFile(io.BytesIO(data))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("platform")
    parser.add_argument("folder")
    parser.add_argument("--version", default="2026.2.1")
    arguments = parser.parse_args()

    folder = Path(arguments.folder)
    include, lib = folder / "include", folder / "lib"
    include.mkdir(parents=True, exist_ok=True)
    lib.mkdir(parents=True, exist_ok=True)
    for group, artifact in LIBRARIES:
        with open_artifact(group, artifact, arguments.version, "headers") as headers:
            for entry in headers.infolist():
                if not entry.is_dir() and not entry.filename.startswith("META-INF"):
                    target = include / entry.filename
                    target.parent.mkdir(parents=True, exist_ok=True)
                    target.write_bytes(headers.read(entry))
        with open_artifact(group, artifact, arguments.version, arguments.platform) as binaries:
            for entry in binaries.infolist():
                parts = entry.filename.split("/")
                if entry.filename in LICENSE_FILES:
                    (folder / f"{artifact}-{entry.filename}").write_bytes(binaries.read(entry))
                # The shared libraries (and their import libraries) sit in <os>/<arch>/shared/; the JNI ones and the symbols are left out.
                elif not entry.is_dir() and len(parts) >= 2 and parts[-2] == "shared" and "jni" not in parts[-1] and not parts[-1].endswith(".pdb"):
                    (lib / parts[-1]).write_bytes(binaries.read(entry))
    print(f"WPILib {arguments.version} ntcore, wpinet and wpiutil for {arguments.platform} in {folder}: "
          f"{sorted(path.name for path in lib.iterdir())}")


if __name__ == "__main__":
    main()
