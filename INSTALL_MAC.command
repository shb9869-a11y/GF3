#!/bin/bash
# GF3 Lab — macOS installer. Double-click this file, or run: bash INSTALL_MAC.command
cd "$(dirname "$0")"
bash "lab/install_mac.sh"
status=$?
echo ""
if [ $status -ne 0 ]; then echo "Install stopped. Read the message above, then run this file again."; fi
read -n 1 -s -r -p "Press any key to close..."
echo
