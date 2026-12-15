#!/usr/bin/env bash
set -euo pipefail
umask 022
ROOT="$HOME/AMR"
if [ -e "$ROOT" ]; then echo "Refusing to overwrite existing $ROOT" >&2; exit 1; fi
mkdir -p "$HOME/.local/bin" "$ROOT"/{firmware,arduino/libraries,ros2_ws/src,micro_ros_ws/src,results/setup,results/laptop-history,backups}
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cd "$work"
base=https://github.com/arduino/arduino-cli/releases/download/v1.6.0
curl -fL --retry 3 "$base/arduino-cli_1.6.0_Linux_ARM64.tar.gz" -o arduino-cli_1.6.0_Linux_ARM64.tar.gz
curl -fL --retry 3 "$base/1.6.0-checksums.txt" -o checksums.txt
grep ' arduino-cli_1.6.0_Linux_ARM64.tar.gz$' checksums.txt | sha256sum -c -
cp checksums.txt "$ROOT/results/setup/arduino-cli-1.6.0-checksums.txt"
tar -xzf arduino-cli_1.6.0_Linux_ARM64.tar.gz arduino-cli
install -m 755 arduino-cli "$HOME/.local/bin/arduino-cli"
printf 'directories:\n  data: %s/.arduino15\n  downloads: %s/.arduino15/staging\n  user: %s/arduino\n' "$HOME" "$HOME" "$ROOT" > "$ROOT/arduino/arduino-cli.yaml"
CLI="$HOME/.local/bin/arduino-cli"
CFG="$ROOT/arduino/arduino-cli.yaml"
"$CLI" version | tee "$ROOT/results/setup/arduino-cli-version.txt"
"$CLI" --config-file "$CFG" core update-index 2>&1 | tee "$ROOT/results/setup/arduino-index.log"
"$CLI" --config-file "$CFG" core install arduino:renesas_uno@1.6.0 2>&1 | tee "$ROOT/results/setup/arduino-core-install.log"
"$CLI" --config-file "$CFG" core list | tee "$ROOT/results/setup/arduino-core-list.txt"
