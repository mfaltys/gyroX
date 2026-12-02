#!/usr/bin/env bash
# ============================================================
#  lap_detector build script (ESP32-S3) - Git Bash version
#
#  Self-contained ESP-IDF project in apps/lap_detector - its own
#  sdkconfig + build dir, so it never fights the C3 gyroX root project.
#
#  Usage:   ./build_detector.sh               -> idf.py build
#           ./build_detector.sh flash -p COMx -> flash
#           ./build_detector.sh set-target esp32s3   (one-time)
#           ./build_detector.sh monitor       -> serial monitor
#
#  Windows-native equivalent: build_detector.bat
# ============================================================
set -e

# ESP-IDF warns about (and historically misbehaves in) MSYS/Mingw envs.
# Git Bash sets MSYSTEM=MINGW64 which trips that guard - drop it so idf.py
# sees a plain Windows environment. Our PATH already carries the tools.
unset MSYSTEM

# NOTE: env vars passed to python.exe must be Windows-style paths (C:/...),
# but PATH entries must be MSYS-style (/c/...) for bash to find the exes.
export IDF_TOOLS_PATH="C:/Espressif/tools"
export IDF_PATH="C:/esp/v6.0.1/esp-idf"
export IDF_PYTHON_ENV_PATH="C:/Espressif/tools/python/v6.0.1/venv"
export IDF_CCACHE_ENABLE=1
export ESP_IDF_VERSION=6.0.1
export ESP_ROM_ELF_DIR="C:/Espressif/tools/esp-rom-elfs/20241011"

# ESP32-S3 uses the XTENSA toolchain (riscv kept for esp-rom-elf tools).
export PATH="/c/Espressif/tools/xtensa-esp-elf/esp-15.2.0_20251204/xtensa-esp-elf/bin:$PATH"
export PATH="/c/Espressif/tools/riscv32-esp-elf/esp-15.2.0_20251204/riscv32-esp-elf/bin:$PATH"
export PATH="/c/Espressif/tools/ccache/4.12.1/ccache-4.12.1-windows-x86_64:$PATH"
export PATH="/c/Espressif/tools/cmake/4.0.3/bin:$PATH"
export PATH="/c/Espressif/tools/ninja/1.12.1:$PATH"

PY="/c/Espressif/tools/python/v6.0.1/venv/Scripts/python.exe"

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR/apps/lap_detector"

ACTION="$*"
[ -z "$ACTION" ] && ACTION="build"

exec "$PY" "$SCRIPT_DIR/idf_run.py" $ACTION