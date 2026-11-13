#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
distro="${1:-harmonic}"
if (( $# > 1 )) || [[ "$distro" != harmonic && "$distro" != jetty ]]; then
  echo "Usage: $0 [harmonic|jetty]" >&2
  exit 2
fi
build="$root/build-$distro"
cmake -S "$root" -B "$build" -DGZ_DISTRO="$distro" \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING="${BUILD_TESTING:-OFF}"
cmake --build "$build" --parallel "${JOBS:-2}"

# Generate a sourceable environment for this build only. When the two
# releases share Ubuntu's descriptor directory, isolate the matching schema.
# shellcheck disable=SC2016  # Expand the inherited path when setup.bash is sourced.
printf 'export GZ_SIM_SYSTEM_PLUGIN_PATH=%q"${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"\n' \
  "$build" > "$build/setup.bash"
protos=/usr/share/gz/protos
if [[ -f "$protos/gz-msgs10.gz_desc" && -f "$protos/gz-msgs12.gz_desc" ]]; then
  major=10
  if [[ "$distro" == jetty ]]; then major=12; fi
  mkdir -p "$build/share/gz/protos"
  ln -sfn "$protos/gz-msgs$major.gz_desc" "$build/share/gz/protos/"
  printf 'export GZ_MSGS_INSTALL_PREFIX=%q\n' "$build" >> "$build/setup.bash"
  export GZ_MSGS_INSTALL_PREFIX="$build"
fi
if grep -Eq '^BUILD_TESTING:BOOL=(ON|YES|TRUE|1)$' "$build/CMakeCache.txt"; then
  (cd "$build" && ctest --output-on-failure)
fi
printf '\nBuilt %s/libDroneBatterySystem.so\nsource %q\n' "$build" "$build/setup.bash"
