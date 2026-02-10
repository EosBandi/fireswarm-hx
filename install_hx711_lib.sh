#!/bin/bash
# Install bundled HX711 C library and Python binding
# Run with: sudo bash install_hx711_lib.sh

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
LIB_DIR="$SCRIPT_DIR/lib"

if [ ! -d "$LIB_DIR" ]; then
    echo "ERROR: lib/ directory not found at $LIB_DIR"
    exit 1
fi

# Detect Python version
PY_VER=$(python3 -c "import sys; print(f'{sys.version_info.major}.{sys.version_info.minor}')")
echo "Detected Python $PY_VER"

# Determine the target user (the one who invoked sudo, or current user)
TARGET_USER="${SUDO_USER:-$USER}"
TARGET_HOME=$(eval echo "~$TARGET_USER")

# Install libhx711.so to system library path
echo "Installing libhx711.so to /usr/local/lib/ ..."
cp "$LIB_DIR/libhx711.so" /usr/local/lib/
ldconfig

# Install Python binding to user's site-packages
PY_BINDING=$(ls "$LIB_DIR"/HX711.cpython-*.so 2>/dev/null | head -1)
if [ -z "$PY_BINDING" ]; then
    echo "ERROR: No HX711 Python binding found in $LIB_DIR"
    exit 1
fi

SITE_PACKAGES="$TARGET_HOME/.local/lib/python$PY_VER/site-packages"
mkdir -p "$SITE_PACKAGES"
echo "Installing Python binding to $SITE_PACKAGES ..."
cp "$PY_BINDING" "$SITE_PACKAGES/"
chown "$TARGET_USER:$TARGET_USER" "$SITE_PACKAGES/$(basename "$PY_BINDING")"

# Verify
echo ""
echo "Verifying installation..."
su - "$TARGET_USER" -c "python3 -c 'from HX711 import SimpleHX711; print(\"HX711 library OK\")'" 2>&1

echo ""
echo "Installation complete."
