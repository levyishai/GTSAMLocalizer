#!/usr/bin/env bash
# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

# Checks a Linux JNI library before it ships:
# - it exports exactly the JNI functions its source defines, so its GTSAM and Eigen never clash with WPILib's, and no function is missing;
# - it needs only the system libraries every target has;
# - it needs no newer glibc or libstdc++ than the target has.
# readelf reads an ELF file of any processor; set READELF to use another one, such as the RoboRIO toolchain's on Windows.
# Usage: check-jni-library.sh <library> <JNI source file> <newest glibc version allowed> <newest libstdc++ (GLIBCXX) version allowed>
set -euo pipefail
library="$1"
source_file="$2"
maximum_glibc="$3"
maximum_glibcxx="$4"
readelf() {
    if [ -n "${READELF:-}" ]; then
        "$READELF" "$@"
    else
        command readelf "$@"
    fi
}

echo "Size: $(stat -c %s "$library") bytes"

exports=$(readelf --dyn-syms -W "$library" | awk '$7 != "UND" && ($5 == "GLOBAL" || $5 == "WEAK") {print $8}' | sed 's/@.*//' | sort -u)
expected=$(grep -oE 'Java_[A-Za-z0-9_]+' "$source_file" | sort -u)
echo "Exported: $(echo "$exports" | grep -c . || true) symbols, expected: $(echo "$expected" | grep -c . || true) JNI functions"
if [ "$exports" != "$expected" ]; then
    echo "The exports differ from the JNI functions in $source_file:"
    diff <(echo "$expected") <(echo "$exports") || true
    exit 1
fi

needed=$(readelf -d -W "$library" | sed -n 's/.*(NEEDED).*\[\(.*\)\]/\1/p' | sort -u)
echo "Needs: $(echo "$needed" | tr '\n' ' ')"
unexpected=$(echo "$needed" | grep -v -E '^(libatomic\.so\.1|libm\.so\.6|libstdc\+\+\.so\.6|libgcc_s\.so\.1|libc\.so\.6|ld-linux.*\.so\.[0-9])$' || true)
if [ -n "$unexpected" ]; then
    echo "It needs libraries the target may not have: $unexpected"
    exit 1
fi

newest() {
    readelf -V -W "$library" | { grep -oE "$1_[0-9]+(\.[0-9]+)*" || true; } | sed "s/$1_//" | sort -uV | tail -n 1
}
for check in "GLIBC $maximum_glibc" "GLIBCXX $maximum_glibcxx"; do
    read -r name maximum <<< "$check"
    needed_version=$(newest "$name")
    echo "Newest $name needed: ${needed_version:-none} (allowed: $maximum)"
    if [ -n "$needed_version" ] && [ "$(printf '%s\n%s\n' "$needed_version" "$maximum" | sort -V | tail -n 1)" != "$maximum" ]; then
        echo "The library needs a newer $name than the target has"
        exit 1
    fi
done
