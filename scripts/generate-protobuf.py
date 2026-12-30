"""Generates the Java protobuf classes (java/src/generated/main/java) from java/src/main/proto, with protoc and the QuickBuffers plugin,
as WPILib generates its own. The classes are committed, so building the library needs neither tool: run this after changing a .proto
file, and commit what it writes.

python scripts/generate-protobuf.py [--check] [--tools-directory <folder>]

--check writes nothing, and fails when the committed classes are not what the .proto files generate (CI runs it).

The tools are downloaded once into the tools folder (build/protobuf-tools by default), each into a folder of its own: protoc and the
QuickBuffers plugin from Maven Central, where both projects publish them for Windows, Linux and macOS, and checked against the SHA-1
Maven Central publishes with them, pinned here. The plugin's version is the QuickBuffers runtime's that WPILib ships
(us.hebi.quickbuf:quickbuf-runtime in java/build.gradle). WPILib's own .proto files, which the library's import for the geometry types,
come from the wpimath jar of the WPILib version the Java side builds against: from WPILib's local Maven repository when WPILib is
installed, and otherwise from WPILib's Maven server.
"""
import argparse
import hashlib
import io
import os
import platform
import re
import stat
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
import zipfile
from pathlib import Path

REPOSITORY_FOLDER = Path(__file__).resolve().parent.parent
PROTO_FOLDER = REPOSITORY_FOLDER / "java" / "src" / "main" / "proto"
GENERATED_FOLDER = REPOSITORY_FOLDER / "java" / "src" / "generated" / "main" / "java"
MAVEN_CENTRAL = "https://repo1.maven.org/maven2"
WPILIB_MAVEN = "https://frcmaven.wpi.edu/artifactory/release"
PROTOC_VERSION = "3.21.12"
QUICKBUF_VERSION = "1.4"
DOWNLOAD_ATTEMPTS = 4
# The SHA-1 of each tool's program, by its file name on Maven Central.
CHECKSUMS = {
    "protoc-3.21.12-windows-x86_64.exe": "dd50f34bc5441b5a59c8ccc46197270c00377d4e",
    "protoc-3.21.12-linux-x86_64.exe": "62e794ebd383cad86347240f1c9b419c8d8fce10",
    "protoc-3.21.12-linux-aarch_64.exe": "5c040e609f94d5d2fb2e8b0a77eb7adaa9e9148a",
    "protoc-3.21.12-osx-x86_64.exe": "9e21f90e0306ad3992867f90e42cc85276d0f47b",
    "protoc-3.21.12-osx-aarch_64.exe": "0384c9e932b93f4ed80698ec78b0ce6d6bb16a76",
    "protoc-gen-quickbuf-1.4-windows-x86_64.exe": "46ebc861824a0c4ca78f6ed9cfb9bb58c5e883c0",
    "protoc-gen-quickbuf-1.4-linux-x86_64.exe": "b080a70b41c588a8b3ed86c3c55e0a779e513c0c",
    "protoc-gen-quickbuf-1.4-linux-aarch_64.exe": "66b53bdd465fd37f5317c958bf12f5ea715e804a",
    "protoc-gen-quickbuf-1.4-osx-x86_64.exe": "467ed5ebba4349f5e01f02dbcc662b4ad03d90a2",
    "protoc-gen-quickbuf-1.4-osx-aarch_64.exe": "1df7bd2065b2013d62558368cd84d073c858336f",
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


def find_platform():
    """This computer's name in the tools' file names on Maven Central."""
    system = {"Windows": "windows", "Linux": "linux", "Darwin": "osx"}.get(platform.system())
    machine = {"amd64": "x86_64", "x86_64": "x86_64", "arm64": "aarch_64", "aarch64": "aarch_64"}.get(platform.machine().lower())
    name = f"{system}-{machine}"
    if f"protoc-{PROTOC_VERSION}-{name}.exe" not in CHECKSUMS:
        sys.exit(f"The tools are not published for this computer ({platform.system()} {platform.machine()})")
    return name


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


def fetch_tool(tools_folder, group_path, artifact, version, platform_name):
    """A tool's program, in a folder of its own under the tools folder: downloaded when it is not there, and checked either way."""
    name = f"{artifact}-{version}-{platform_name}.exe"
    path = tools_folder / f"{artifact}-{version}" / name
    if not path.exists():
        print(f"Downloading {name}")
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(download(f"{MAVEN_CENTRAL}/{group_path}/{artifact}/{version}/{name}"))
    digest = hashlib.sha1(path.read_bytes()).hexdigest()
    if digest != CHECKSUMS[name]:
        sys.exit(f"{path} has SHA-1 {digest}, not the pinned {CHECKSUMS[name]}: delete it to download it again")
    path.chmod(path.stat().st_mode | stat.S_IXUSR)
    return path


def fetch_wpilib_proto_files(tools_folder, version):
    """The folder with WPILib's .proto files, taken from its wpimath jar, which carries them."""
    folder = tools_folder / f"wpimath-proto-{version}"
    if folder.exists() and any(folder.rglob("*.proto")):
        return folder
    jar_path = f"org/wpilib/wpimath/wpimath-java/{version}/wpimath-java-{version}.jar"
    local_jar = find_local_maven(version) / jar_path
    data = local_jar.read_bytes() if local_jar.exists() else download(f"{WPILIB_MAVEN}/{jar_path}")
    with zipfile.ZipFile(io.BytesIO(data)) as jar:
        for entry in jar.infolist():
            if re.fullmatch(r"([A-Za-z0-9_]+/)*[A-Za-z0-9_]+\.proto", entry.filename):
                path = folder / entry.filename
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(jar.read(entry))
    if not any(folder.rglob("*.proto")):
        sys.exit(f"wpimath-java-{version}.jar holds no .proto files")
    return folder


def generate(tools_folder, output_folder):
    """Generates every .proto file's classes into a folder, with their descriptors, which logs carry as the messages' schema."""
    platform_name = find_platform()
    protoc = fetch_tool(tools_folder, "com/google/protobuf", "protoc", PROTOC_VERSION, platform_name)
    plugin = fetch_tool(tools_folder, "us/hebi/quickbuf", "protoc-gen-quickbuf", QUICKBUF_VERSION, platform_name)
    wpilib_proto_folder = fetch_wpilib_proto_files(tools_folder, read_wpilib_version())
    proto_files = sorted(path.name for path in PROTO_FOLDER.glob("*.proto"))
    subprocess.run([str(protoc), f"--plugin=protoc-gen-quickbuf={plugin}", f"--quickbuf_out=gen_descriptors=true:{output_folder}",
                    f"-I{PROTO_FOLDER}", f"-I{wpilib_proto_folder}", *proto_files], check=True)


def read_classes(folder):
    """Every generated class under a folder, by its path in it, with Unix line ends."""
    return {path.relative_to(folder).as_posix(): path.read_text(encoding="utf-8").replace("\r\n", "\n")
            for path in sorted(folder.rglob("*.java"))}


def write_classes(classes):
    """Replaces the committed classes with the generated ones."""
    for path in GENERATED_FOLDER.rglob("*.java"):
        path.unlink()
    for relative_path, text in classes.items():
        path = GENERATED_FOLDER / relative_path
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8", newline="\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--tools-directory", default=str(REPOSITORY_FOLDER / "build" / "protobuf-tools"))
    arguments = parser.parse_args()

    with tempfile.TemporaryDirectory() as output_folder:
        generate(Path(arguments.tools_directory).resolve(), Path(output_folder))
        generated = read_classes(Path(output_folder))
    if not generated:
        sys.exit("Nothing was generated")
    if not arguments.check:
        write_classes(generated)
        print(f"Wrote {sorted(generated)} under {GENERATED_FOLDER}")
    elif generated != read_classes(GENERATED_FOLDER):
        sys.exit(f"The classes under {GENERATED_FOLDER} are not what the .proto files generate: run python scripts/generate-protobuf.py "
                 "and commit what it writes")
    else:
        print("The generated protobuf classes are current")


if __name__ == "__main__":
    main()
