#!/bin/sh
# Wraps the built simulator as "SO-101 Simulator.app", an app that can be
# double-clicked, kept in the Dock and found with Spotlight.
#
#   simulator/tools/make_app.sh             makes simulator/build/SO-101 Simulator.app
#   simulator/tools/make_app.sh --install   ... and puts a copy in /Applications
#
# The app carries the model, the font and the joint map inside it. It still
# uses this project folder for everything else: the scripts in streamer/, the
# recordings, and the screenshots/ and videos/ folders. If the project folder
# is moved, or the simulator is rebuilt, run this again.
#
# The app is for this Mac: it needs GLFW and TinyXML2 from Homebrew and the
# Python the project was built with, as the simulator itself does.
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
BUILD="$HERE/build"
APP="$BUILD/SO-101 Simulator.app"

if [ ! -x "$BUILD/simulator" ]; then
    echo "No simulator at $BUILD/simulator. Build it first:" >&2
    echo "  cmake -S simulator -B simulator/build && cmake --build simulator/build" >&2
    exit 1
fi

rm -rf "$APP"
mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Resources/assets"
cp "$BUILD/simulator" "$APP/Contents/MacOS/simulator"
cp -R "$HERE/model" "$APP/Contents/Resources/model"
cp "$HERE/joint_map.txt" "$APP/Contents/Resources/joint_map.txt"
cp "$HERE/assets/font.pgm" "$APP/Contents/Resources/assets/font.pgm"
cp "$HERE/assets/icon.icns" "$APP/Contents/Resources/icon.icns"

# What macOS needs to know about the app. NSHighResolutionCapable is what
# makes the window sharp on a Retina screen.
cat > "$APP/Contents/Info.plist" <<'PLIST'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleName</key><string>SO-101 Simulator</string>
    <key>CFBundleDisplayName</key><string>SO-101 Simulator</string>
    <key>CFBundleIdentifier</key><string>com.so101.simulator</string>
    <key>CFBundleExecutable</key><string>simulator</string>
    <key>CFBundleIconFile</key><string>icon</string>
    <key>CFBundlePackageType</key><string>APPL</string>
    <key>CFBundleShortVersionString</key><string>1.0</string>
    <key>CFBundleVersion</key><string>1</string>
    <key>CFBundleInfoDictionaryVersion</key><string>6.0</string>
    <key>LSMinimumSystemVersion</key><string>11.0</string>
    <key>LSApplicationCategoryType</key><string>public.app-category.education</string>
    <key>NSHighResolutionCapable</key><true/>
</dict>
</plist>
PLIST

# Signed for this Mac only ("ad hoc"), which is what lets it run here.
codesign --force --sign - "$APP" >/dev/null 2>&1 || echo "Could not sign the app; it may still run." >&2
echo "Made $APP"

if [ "$1" = "--install" ]; then
    TARGET="/Applications"
    [ -w "$TARGET" ] || TARGET="$HOME/Applications"
    mkdir -p "$TARGET"
    rm -rf "$TARGET/SO-101 Simulator.app"
    cp -R "$APP" "$TARGET/"
    echo "Put a copy in $TARGET"
fi
