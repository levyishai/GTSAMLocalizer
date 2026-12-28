#!/usr/bin/env bash
# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

# Checks that Linux programs and libraries need no newer glibc or libstdc++ than the systems they are released for have.
# readelf reads an ELF file of any processor; set READELF to use another one.
# Usage: check-linux-requirements.sh <newest glibc version allowed> <newest libstdc++ (GLIBCXX) version allowed> <file>...
set -euo pipefail
maximum_glibc="$1"
maximum_glibcxx="$2"
shift 2
readelf="${READELF:-readelf}"

newest() {
    "$readelf" -V -W "$2" | { grep -oE "$1_[0-9]+(\.[0-9]+)*" || true; } | sed "s/$1_//" | sort -uV | tail -n 1
}

for file in "$@"; do
    for check in "GLIBC $maximum_glibc" "GLIBCXX $maximum_glibcxx"; do
        read -r name maximum <<< "$check"
        needed_version=$(newest "$name" "$file")
        echo "$file: newest $name needed: ${needed_version:-none} (allowed: $maximum)"
        if [ -n "$needed_version" ] && [ "$(printf '%s\n%s\n' "$needed_version" "$maximum" | sort -V | tail -n 1)" != "$maximum" ]; then
            echo "$file needs a newer $name than the systems it is released for have"
            exit 1
        fi
    done
done
