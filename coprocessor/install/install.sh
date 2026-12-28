#!/bin/sh
# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

# Installs the coprocessor program as a service that starts with the coprocessor and restarts after a failure. Run again, it installs
# another version over the one there, or changes the team number or the name, and restarts the service with them.
# Run it from the unpacked release folder, as root: sudo ./install.sh <team number> [<name>]
set -eu

if [ "$#" -lt 1 ] || [ "$#" -gt 2 ]; then
    echo "usage: sudo ./install.sh <team number> [<name, default localizer>]" >&2
    exit 2
fi
team="$1"
name="${2:-localizer}"
case "$team" in
    ''|*[!0-9]*) echo "the team number must be a number, not $team" >&2; exit 2 ;;
esac
# The name goes into the service's environment file and a NetworkTables topic, so it holds nothing a shell or systemd could read as more.
case "$name" in
    ''|*[!A-Za-z0-9_-]*) echo "the name may hold letters, digits, - and _ only, not $name" >&2; exit 2 ;;
esac
here="$(cd "$(dirname "$0")" && pwd)"
program_folder=/opt/gtsamlocalizer-coprocessor
service=gtsamlocalizer-coprocessor

# A system without a library the program needs fails here, with nothing installed, and not in a service that restarts forever.
if ! "$here/gtsamlocalizer-coprocessor" --version > /dev/null; then
    echo "The program does not start on this system, so nothing was installed. If the message above names libatomic.so.1, install it" \
        "with: sudo apt-get install libatomic1. If it names a GLIBC or GLIBCXX version, the system is too old: it needs Debian 12 or" \
        "Ubuntu 24.04, or newer." >&2
    exit 1
fi

# The service runs as a user of its own, which must be able to read everything here whatever root's umask is.
umask 022
# install puts a new file in the old one's place instead of writing into it, which a program that is running does not allow.
install -d -m 755 "$program_folder"
install -m 755 "$here/gtsamlocalizer-coprocessor" "$program_folder/"
install -m 644 "$here"/*.so "$program_folder/"
printf 'TEAM=%s\nNAME=%s\n' "$team" "$name" > "/etc/$service.conf"
install -m 644 "$here/$service.service" /etc/systemd/system/
systemctl daemon-reload
systemctl enable "$service"
# A restart, not only a start: a service that is already running takes the new program and settings now.
systemctl restart "$service"
echo "Installed for team $team, localizer \"$name\". Its log: journalctl -u $service -f"
