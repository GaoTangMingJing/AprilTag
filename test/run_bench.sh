#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"/..
sdk_pkgconfig="/opt/ros/humble/lib/$(gcc -dumpmachine)/pkgconfig"
export PKG_CONFIG_PATH="${PKG_CONFIG_PATH:+$PKG_CONFIG_PATH:}$sdk_pkgconfig"
capture=build/d435i_rgb

if [[ ! -x "$capture" || test/d435i_rgb.cpp -nt "$capture" ]]; then
    if ! pkg-config --exists realsense2; then
        echo "Cannot find the installed librealsense2 SDK (realsense2.pc)." >&2
        exit 1
    fi
    mkdir -p build
    sdk_libdir=$(pkg-config --variable=libdir realsense2)
    sdk_includedir=$(pkg-config --variable=includedir realsense2)
    read -ra sdk_libraries <<< "$(pkg-config --libs realsense2)"
    g++ -std=c++17 -O2 -Wall -Wextra -isystem "$sdk_includedir" test/d435i_rgb.cpp \
        "-Wl,-rpath,$sdk_libdir" "${sdk_libraries[@]}" -o "$capture"
fi

exec /usr/bin/python3 test/bench_localize.py "$capture" "$@"
