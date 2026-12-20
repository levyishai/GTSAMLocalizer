#!/usr/bin/env bash
# Checks a Linux JNI library before it ships: it exports only its JNI functions, so its GTSAM and Eigen never clash with WPILib's, and it
# needs no newer glibc or libstdc++ than the target has. readelf reads an ELF file of any processor; set READELF to use another one, such as
# the RoboRIO toolchain's on Windows.
# Usage: check-jni-library.sh <library> <newest glibc version allowed> <newest libstdc++ (GLIBCXX) version allowed>
set -euo pipefail
library="$1"
maximum_glibc="$2"
maximum_glibcxx="$3"
readelf() {
    if [ -n "${READELF:-}" ]; then
        "$READELF" "$@"
    else
        command readelf "$@"
    fi
}

echo "Size: $(stat -c %s "$library") bytes"

exports=$(readelf --dyn-syms -W "$library" | awk '$7 != "UND" && ($5 == "GLOBAL" || $5 == "WEAK") {print $8}' | sed 's/@.*//' | sort -u)
echo "Exported: $(echo "$exports" | wc -l) symbols"
unexpected=$(echo "$exports" | grep -v -E '^(Java_|JNI_OnLoad$)' || true)
if [ -n "$unexpected" ]; then
    echo "Exports other than the JNI functions:"
    echo "$unexpected"
    exit 1
fi

newest() {
    readelf -V -W "$library" | grep -oE "$1_[0-9]+(\.[0-9]+)*" | sed "s/$1_//" | sort -uV | tail -n 1
}
for check in "GLIBC $maximum_glibc" "GLIBCXX $maximum_glibcxx"; do
    read -r name maximum <<< "$check"
    needed=$(newest "$name")
    echo "Newest $name needed: ${needed:-none} (allowed: $maximum)"
    if [ -n "$needed" ] && [ "$(printf '%s\n%s\n' "$needed" "$maximum" | sort -V | tail -n 1)" != "$maximum" ]; then
        echo "The library needs a newer $name than the target has"
        exit 1
    fi
done
