#!/bin/sh
# Build a test release for other Macs: dist/Membrane-<version>-macOS13-arm64.zip,
# holding Membrane.clap, Membrane.component (the Audio Unit, for Logic),
# Manual.html and "Install and testing.html".
#
# The release build has its own build directory and runs on macOS 13 or later
# (the everyday build targets the macOS it is built on). It must pass every
# test, and clap-validator if it is installed, before anything is packaged.
# The bundle is signed ad hoc (no Developer ID): the tester removes the
# quarantine flag once, as the install guide explains.
set -eu
cd "$(dirname "$0")/.."

minimum=13.0
version=$(sed -n 's/^project(membrane_lab VERSION \([0-9.]*\).*/\1/p' CMakeLists.txt)
name="Membrane-$version-macOS${minimum%.0}-arm64"
out="dist/$name"

cmake -S . -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_OSX_DEPLOYMENT_TARGET=$minimum > /dev/null
cmake --build build-release
ctest --test-dir build-release --output-on-failure

bundle=build-release/plugin/Membrane.clap
component=build-release/plugin/Membrane.component
validator=${CLAP_VALIDATOR:-$HOME/bin/clap-validator}
if [ -x "$validator" ]; then
    "$validator" validate "$bundle" > /dev/null 2>&1 || { echo "error: clap-validator failed on $bundle" >&2; exit 1; }
    "$validator" validate "$bundle" 2>&1 | tail -1
else
    echo "clap-validator not found, skipped (set CLAP_VALIDATOR)"
fi

rm -rf "$out" "dist/$name.zip"
mkdir -p "$out"
ditto "$bundle" "$out/Membrane.clap"
ditto "$component" "$out/Membrane.component"

for b in "$out/Membrane.clap" "$out/Membrane.component"; do
    # Refuse a build that needs a newer macOS, isn't arm64-only, or doesn't say this version.
    binary="$b/Contents/MacOS/Membrane"
    minos=$(vtool -show-build "$binary" | awk '/minos/ {print $2}')
    [ "$minos" = "$minimum" ] || { echo "error: $b needs macOS $minos, expected $minimum" >&2; exit 1; }
    [ "$(lipo -archs "$binary")" = "arm64" ] || { echo "error: $b isn't arm64-only" >&2; exit 1; }
    plist=$(plutil -extract CFBundleShortVersionString raw "$b/Contents/Info.plist")
    [ "$plist" = "$version" ] || { echo "error: $b says version $plist, expected $version" >&2; exit 1; }
    case "$b" in *.component) # without AudioComponents, macOS doesn't see the Audio Unit at all
        plutil -extract AudioComponents raw "$b/Contents/Info.plist" > /dev/null 2>&1 ||
            { echo "error: $b's Info.plist has no AudioComponents" >&2; exit 1; } ;;
    esac
    # Seal the whole bundle afresh, without this Mac's extended attributes.
    xattr -cr "$b"
    codesign --force --deep --sign - --timestamp=none "$b"
    codesign --verify --deep --strict "$b"
done

python3 scripts/md2html.py --version "$version" "Membrane manual" "$out/Manual.html" docs/manual/manual.md \
    docs/manual/appendix-stretch.md docs/manual/appendix-pitch.md docs/manual/appendix-body.md \
    docs/manual/appendix-marble.md docs/manual/appendix-actuator.md docs/manual/appendix-bow.md \
    docs/manual/appendix-snares.md docs/manual/appendix-shell.md \
    docs/manual/appendix-bottom-head.md docs/manual/appendix-plate.md
python3 scripts/md2html.py --version "$version" "Membrane: installing and testing" "$out/Install and testing.html" \
    docs/release/INSTALL.md

# Without extended attributes: macOS tags files with provenance metadata that needn't travel.
(cd dist && ditto -c -k --norsrc --noextattr --keepParent "$name" "$name.zip")
rm -rf "$out" # only the zip stays
echo "Packaged dist/$name.zip (Membrane $version, macOS $minos+, arm64)"
