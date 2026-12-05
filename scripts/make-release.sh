#!/bin/sh
# Build a test release for other Macs: dist/Membrane-<version>-macOS-arm64.zip,
# holding Membrane.clap, Manual.html and "Install and testing.html".
#
# The release build has its own build directory and runs on macOS 13 or later
# (the everyday build targets the macOS it is built on). It must pass every
# test, and clap-validator if it is installed, before anything is packaged.
set -eu
cd "$(dirname "$0")/.."

version=$(sed -n 's/^project(membrane_lab VERSION \([0-9.]*\).*/\1/p' CMakeLists.txt)
name="Membrane-$version"
out="dist/$name"

cmake -S . -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_OSX_DEPLOYMENT_TARGET=13.0 > /dev/null
cmake --build build-release
ctest --test-dir build-release --output-on-failure

bundle=build-release/plugin/Membrane.clap
codesign --verify --strict "$bundle"
validator=${CLAP_VALIDATOR:-$HOME/bin/clap-validator}
if [ -x "$validator" ]; then
    "$validator" validate "$bundle" 2>&1 | tail -1
    "$validator" validate "$bundle" > /dev/null 2>&1 || { echo "clap-validator failed" >&2; exit 1; }
else
    echo "clap-validator not found, skipped (set CLAP_VALIDATOR)"
fi

rm -rf "$out" "dist/$name-macOS-arm64.zip"
mkdir -p "$out"
ditto "$bundle" "$out/Membrane.clap"
python3 scripts/md2html.py "Membrane manual" "$out/Manual.html" docs/manual/manual.md \
    docs/manual/appendix-stretch.md docs/manual/appendix-pitch.md docs/manual/appendix-body.md \
    docs/manual/appendix-marble.md docs/manual/appendix-actuator.md
python3 scripts/md2html.py "Membrane: installing and testing" "$out/Install and testing.html" docs/release/INSTALL.md
(cd dist && ditto -c -k --norsrc --noextattr --keepParent "$name" "$name-macOS-arm64.zip")
echo "dist/$name-macOS-arm64.zip"
