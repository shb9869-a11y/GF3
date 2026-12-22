#!/bin/bash
# GF3 Lab — one-click install for macOS
# Run: double-click INSTALL_MAC.command in the GF3 folder (or: bash INSTALL_MAC.command in Terminal).
# Installs Python 3.12 if needed, sets up two environments (lab/.venv and BodyTracker3D/.venv)
# and puts "GF3 Lab.app" on the desktop. Safe to run again (it repairs what is missing).
set -e
LAB="$(cd "$(dirname "$0")" && pwd)"
GF3="$(dirname "$LAB")"
BT3D="$LAB/BodyTracker3D"
step() { echo ""; echo "[$1/5] $2"; }

find_py312() {
  for c in /Library/Frameworks/Python.framework/Versions/3.12/bin/python3.12 \
           /opt/homebrew/bin/python3.12 /usr/local/bin/python3.12 python3.12; do
    if command -v "$c" >/dev/null 2>&1 && "$c" -c "import tkinter" >/dev/null 2>&1; then
      echo "$c"; return 0
    fi
  done
  return 1
}

echo "GF3 Lab installer — folder: $GF3"

step 1 "Python 3.12"
if ! PY="$(find_py312)"; then
  PKG="/tmp/python-3.12.10-macos11.pkg"
  echo "Python 3.12 (with tkinter) not found — downloading the official installer..."
  curl -L -o "$PKG" "https://www.python.org/ftp/python/3.12.10/python-3.12.10-macos11.pkg"
  echo "The Python installer will open. Click through it (it asks for your Mac password),"
  echo "then run INSTALL_MAC.command again."
  open "$PKG"
  exit 1
fi
echo "Python: $PY"

step 2 "Lab environment (Robot Hospital, tview, GF3 Control)"
[ -x "$LAB/.venv/bin/python" ] || "$PY" -m venv "$LAB/.venv"
VPY="$LAB/.venv/bin/python"
"$VPY" -m pip install --upgrade pip
"$VPY" -m pip install -r "$LAB/requirements-lab.txt"
"$VPY" -m pip install -e "$LAB/robot-hospital"

step 3 "Camera tracking environment (BodyTracker3D — several minutes the first time)"
[ -x "$BT3D/.venv/bin/python" ] || "$PY" -m venv "$BT3D/.venv"
BPY="$BT3D/.venv/bin/python"
"$BPY" -m pip install --upgrade pip
"$BPY" -m pip install -r "$BT3D/requirements.txt"

step 4 "Check"
"$VPY" -c "import tkinter, moteus, moteus_gui, serial, yaml, numpy, matplotlib, cv2, websockets, hospital; print('lab environment OK')"
"$BPY" -c "import cv2, mediapipe, ultralytics, websockets; print('camera environment OK')"

step 5 "Desktop app"
APP="$HOME/Desktop/GF3 Lab.app"
rm -rf "$APP"
mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Resources"
cat > "$APP/Contents/MacOS/GF3Lab" <<EOF
#!/bin/bash
cd "$LAB"
exec "$VPY" "$LAB/gf3_lab.py"
EOF
chmod +x "$APP/Contents/MacOS/GF3Lab"
cat > "$APP/Contents/Info.plist" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
  <key>CFBundleName</key><string>GF3 Lab</string>
  <key>CFBundleDisplayName</key><string>GF3 Lab</string>
  <key>CFBundleIdentifier</key><string>org.seoulopenmedia.gf3lab</string>
  <key>CFBundleExecutable</key><string>GF3Lab</string>
  <key>CFBundleIconFile</key><string>gf3lab</string>
  <key>CFBundlePackageType</key><string>APPL</string>
  <key>CFBundleShortVersionString</key><string>1.0</string>
  <key>NSHighResolutionCapable</key><true/>
  <key>NSCameraUsageDescription</key><string>Camera tracking for GF3 control</string>
</dict></plist>
EOF
ICONSET="$(mktemp -d)/gf3lab.iconset"
mkdir -p "$ICONSET"
for s in 16 32 128 256 512; do
  sips -z $s $s "$LAB/gf3_lab.png" --out "$ICONSET/icon_${s}x${s}.png" >/dev/null
  d=$((s*2)); sips -z $d $d "$LAB/gf3_lab.png" --out "$ICONSET/icon_${s}x${s}@2x.png" >/dev/null
done
iconutil -c icns "$ICONSET" -o "$APP/Contents/Resources/gf3lab.icns" || true
touch "$APP"

echo ""
echo "✅ Done! Double-click 'GF3 Lab' on the desktop."
echo "   If macOS warns the first time: right-click the app → Open."
echo "   The first time you use the camera, allow camera access (System Settings → Privacy & Security → Camera)."
