#!/bin/sh
# Installs the coprocessor program as a service that starts with the coprocessor and restarts after a failure.
# Run it from the unpacked release folder, as root: sudo ./install.sh <team number> [<name>]
set -eu

if [ "$#" -lt 1 ] || [ "$#" -gt 2 ]; then
    echo "usage: sudo ./install.sh <team number> [<name, default localizer>]" >&2
    exit 2
fi
case "$1" in
    ''|*[!0-9]*) echo "the team number must be a number, not $1" >&2; exit 2 ;;
esac
team="$1"
name="${2:-localizer}"
here="$(cd "$(dirname "$0")" && pwd)"

mkdir -p /opt/gtsamlocalizer-coprocessor
cp "$here"/gtsamlocalizer-coprocessor "$here"/*.so /opt/gtsamlocalizer-coprocessor/
chmod 755 /opt/gtsamlocalizer-coprocessor/gtsamlocalizer-coprocessor
printf 'TEAM=%s\nNAME=%s\n' "$team" "$name" > /etc/gtsamlocalizer-coprocessor.conf
cp "$here"/gtsamlocalizer-coprocessor.service /etc/systemd/system/
systemctl daemon-reload
systemctl enable --now gtsamlocalizer-coprocessor
echo "Installed for team $team, localizer \"$name\". Its log: journalctl -u gtsamlocalizer-coprocessor -f"
