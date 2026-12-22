#!/bin/bash
# Robot Hospital — macOS install + desktop app (Robot Hospital.app)
# Run in Terminal:  bash apps/install_mac.command   (or double-click in Finder)
set -e
cd "$(dirname "$0")"
APPS_DIR="$(pwd)"
REPO="$(cd .. && pwd)"
VENV="$HOME/moteus-env"
echo "Robot Hospital folder: $REPO"

# find a python3 with working tkinter (python.org build preferred)
PY=""
for cand in /Library/Frameworks/Python.framework/Versions/Current/bin/python3 \
            /opt/homebrew/bin/python3 /usr/local/bin/python3 python3; do
  if command -v "$cand" >/dev/null 2>&1 && "$cand" -c "import tkinter" >/dev/null 2>&1; then
    PY="$cand"; break
  fi
done
if [ -z "$PY" ]; then
  echo "❌ No Python 3 that can open windows (tkinter) was found."
  echo "   Install from https://www.python.org/downloads/macos/ or, with Homebrew: brew install python-tk"
  exit 1
fi
echo "Python: $PY"

if [ ! -x "$VENV/bin/python" ]; then
  echo "Creating virtual environment: $VENV"
  "$PY" -m venv "$VENV"
fi
"$VENV/bin/python" -m pip install --upgrade pip >/dev/null
"$VENV/bin/python" -m pip install -e "$REPO" moteus-gui pyserial pyyaml
"$VENV/bin/python" -c "import tkinter, hospital.gui; print('app check OK')"

# create the desktop app
APP="$HOME/Desktop/Robot Hospital.app"
rm -rf "$APP"
mkdir -p "$APP/Contents/MacOS" "$APP/Contents/Resources"
cat > "$APP/Contents/MacOS/RobotHospital" <<EOF
#!/bin/bash
cd "$REPO"
exec "$VENV/bin/python" -m hospital.gui
EOF
chmod +x "$APP/Contents/MacOS/RobotHospital"
cat > "$APP/Contents/Info.plist" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
  <key>CFBundleName</key><string>Robot Hospital</string>
  <key>CFBundleDisplayName</key><string>Robot Hospital</string>
  <key>CFBundleIdentifier</key><string>org.seoulopenmedia.robothospital</string>
  <key>CFBundleExecutable</key><string>RobotHospital</string>
  <key>CFBundleIconFile</key><string>hospital</string>
  <key>CFBundlePackageType</key><string>APPL</string>
  <key>CFBundleShortVersionString</key><string>1.0</string>
  <key>NSHighResolutionCapable</key><true/>
</dict></plist>
EOF

# icon (png → icns)
ICONSET="$(mktemp -d)/hospital.iconset"
mkdir -p "$ICONSET"
for s in 16 32 128 256 512; do
  sips -z $s $s "$APPS_DIR/hospital_icon.png" --out "$ICONSET/icon_${s}x${s}.png" >/dev/null
  d=$((s*2)); sips -z $d $d "$APPS_DIR/hospital_icon.png" --out "$ICONSET/icon_${s}x${s}@2x.png" >/dev/null
done
iconutil -c icns "$ICONSET" -o "$APP/Contents/Resources/hospital.icns" || true
touch "$APP"

echo ""
echo "✅ Done! Double-click the 'Robot Hospital' app on the desktop."
echo "   If macOS warns about an unidentified developer the first time: right-click the app → Open."
