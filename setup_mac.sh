#!/bin/bash
# setup_mac.sh -- Rawshan on macOS (Apple Silicon or Intel): environment + camera SDK with the Ferret.
#
# The Windows .venv in git can't run on a Mac (Windows Python, .dll/.pyd). So on a Mac Rawshan gets
# its own environment .venv-mac (not in git), built by this script:
#   1. Homebrew packages: python@3.12, cmake, libusb (Open3D's macOS wheel links Homebrew libusb).
#   2. .venv-mac with requirements-mac.txt (same versions as the Windows .venv) + rawshan_repo.pth.
#   3. Orbbec SDK with the CR-Scan Ferret: builds vendor/orbbec-sdk (our fork, v2.10.6, FerretDevice)
#      for this Mac and puts libOrbbecSDK into pyorbbecsdk in place of Orbbec's own -- the same thing
#      the patched OrbbecSDK.dll does on Windows.
#   4. Depth library: copies the macOS extensions of the fork, patches libob_frame_processor.dylib so
#      it accepts the Ferret (setup/mac/patch_frameprocessor.py: both x86_64 and arm64 halves) and
#      signs it again (ad-hoc).
#   5. Check: pyorbbecsdk loads our SDK, lists cameras.
#
# Usage:   ./setup_mac.sh            (again after `git pull` if vendor/orbbec-sdk changed: --rebuild)
#          PYTHON=/path/to/python3.12 ./setup_mac.sh   (your own Python 3.12, e.g. from uv -- then
#          Homebrew python@3.12 is not installed; the system python3 is never touched):
#          PYTHON="$(~/.local/bin/uv python find 3.12)" ./setup_mac.sh
#          ./setup_mac.sh --rebuild  (build the SDK again)
#          ./setup_mac.sh --sdk-only (only steps 3-5)
# Runs on Linux too (system python3.12, no Homebrew) -- handy for a test bench.
set -euo pipefail

cd "$(dirname "$0")"
REPO="$(pwd)"
VENV="$REPO/.venv-mac"
BUILD="$REPO/build/orbbec-sdk"
OB_SRC="$REPO/vendor/orbbec-sdk"
OS="$(uname -s)"
ARCH="$(uname -m)"
REBUILD=0
SDK_ONLY=0
for a in "$@"; do
    case "$a" in
        --rebuild) REBUILD=1 ;;
        --sdk-only) SDK_ONLY=1 ;;
        -h|--help) sed -n 2,22p "$0"; exit 0 ;;
        *) echo "unknown option: $a"; exit 2 ;;
    esac
done

say() { printf '\n\033[1m== %s\033[0m\n' "$*"; }
die() { printf '\n\033[31m[!] %s\033[0m\n' "$*"; exit 1; }

# ---------------------------------------------------------------- 1. system packages
PY=""
if [ "$OS" = "Darwin" ]; then
    say "1/5 Xcode Command Line Tools, Homebrew: python@3.12 cmake libusb"
    xcode-select -p >/dev/null 2>&1 || { xcode-select --install || true;
        die "Install the Xcode Command Line Tools (a window has opened), then run ./setup_mac.sh again."; }
    if ! command -v brew >/dev/null 2>&1; then
        for b in /opt/homebrew/bin/brew /usr/local/bin/brew; do
            [ -x "$b" ] && eval "$("$b" shellenv)" && break
        done
    fi
    command -v brew >/dev/null 2>&1 || die "Homebrew not found. Install it from https://brew.sh (one command in Terminal), then run ./setup_mac.sh again."
    if [ "$SDK_ONLY" = 0 ]; then
        PKGS="cmake libusb"
        [ -n "${PYTHON:-}" ] || PKGS="python@3.12 $PKGS"
        for p in $PKGS; do
            # only this package: no auto-update, no upgrades of what is already installed
            brew list --versions "$p" >/dev/null 2>&1 || HOMEBREW_NO_AUTO_UPDATE=1 HOMEBREW_NO_INSTALL_UPGRADE=1 \
                HOMEBREW_NO_INSTALLED_DEPENDENTS_CHECK=1 brew install "$p"
        done
    fi
    PY="${PYTHON:-$(brew --prefix python@3.12)/bin/python3.12}"
else
    say "1/5 (Linux) python3.12, cmake, g++ from the system"
    PY="${PYTHON:-$(command -v python3.12 || true)}"
    for t in cmake g++; do command -v "$t" >/dev/null 2>&1 || die "$t not found (apt install cmake g++)"; done
fi
[ -x "$PY" ] || die "Python 3.12 not found ($PY)"
"$PY" -c 'import sys; sys.exit(sys.version_info[:2] != (3, 12))' || die "$PY is not Python 3.12 (open3d / pyorbbecsdk2 wheels need 3.12)"

# ---------------------------------------------------------------- 2. .venv-mac
if [ "$SDK_ONLY" = 0 ]; then
    say "2/5 .venv-mac + Python packages (requirements-mac.txt)"
    [ -x "$VENV/bin/python" ] || "$PY" -m venv "$VENV"
    "$VENV/bin/python" -m pip install -q --upgrade pip
    "$VENV/bin/python" -m pip install -r requirements-mac.txt
fi
[ -x "$VENV/bin/python" ] || die ".venv-mac is missing: run ./setup_mac.sh without --sdk-only"
SITE="$("$VENV/bin/python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"
# The package is seen through a .pth, as in the Windows .venv: .venv-mac/lib/python3.12/site-packages -> repo
echo "../../../.." > "$SITE/rawshan_repo.pth"
OBPKG="$SITE/pyorbbecsdk"
[ -d "$OBPKG" ] || die "pyorbbecsdk is not installed in .venv-mac (pip install pyorbbecsdk2==2.1.2)"

# ---------------------------------------------------------------- 3. Orbbec SDK with the Ferret
if [ "$OS" = "Darwin" ]; then LIBEXT=dylib; else LIBEXT=so; fi
LIB="$(find "$BUILD" -name "libOrbbecSDK.*$LIBEXT*" -type f 2>/dev/null | head -1 || true)"
if [ "$REBUILD" = 1 ] || [ -z "$LIB" ]; then
    say "3/5 Building the Orbbec SDK with the CR-Scan Ferret (vendor/orbbec-sdk) -- a few minutes"
    rm -rf "$BUILD"
    mkdir -p "$REPO/build"          # the cmake log goes here; a fresh clone has no build/
    EXTRA=()
    [ "$OS" = "Darwin" ] && EXTRA+=("-DCMAKE_OSX_ARCHITECTURES=$ARCH")
    cmake -S "$OB_SRC" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release \
        -DOB_BUILD_EXAMPLES=OFF -DOB_BUILD_TOOLS=OFF -DOB_BUILD_TESTS=OFF -DOB_BUILD_DOCS=OFF \
        ${EXTRA[@]+"${EXTRA[@]}"} > "$REPO/build/orbbec-cmake.log" 2>&1 \
        || { tail -30 "$REPO/build/orbbec-cmake.log"; die "cmake failed, full log: build/orbbec-cmake.log"; }
    JOBS="$(sysctl -n hw.ncpu 2>/dev/null || nproc 2>/dev/null || echo 4)"
    cmake --build "$BUILD" -j "$JOBS" > "$REPO/build/orbbec-build.log" 2>&1 \
        || { tail -30 "$REPO/build/orbbec-build.log"; die "SDK build failed, full log: build/orbbec-build.log"; }
    LIB="$(find "$BUILD" -name "libOrbbecSDK.*$LIBEXT*" -type f | head -1)"
else
    say "3/5 Orbbec SDK already built ($LIB) -- ./setup_mac.sh --rebuild to build again"
fi
[ -n "$LIB" ] || die "libOrbbecSDK not found in $BUILD after the build"

# Orbbec's own library from the wheel is kept once in orbbec_wheel_orig/, for going back.
if [ ! -d "$OBPKG/orbbec_wheel_orig" ]; then
    mkdir "$OBPKG/orbbec_wheel_orig"
    cp -p "$OBPKG"/libOrbbecSDK* "$OBPKG/OrbbecSDKConfig.xml" "$OBPKG/orbbec_wheel_orig/" 2>/dev/null || true
    cp -pR "$OBPKG/extensions" "$OBPKG/orbbec_wheel_orig/" 2>/dev/null || true
fi
# pyorbbecsdk.*.so loads @loader_path/libOrbbecSDK.2.dylib (Linux: libOrbbecSDK.so.2)
rm -f "$OBPKG"/libOrbbecSDK*
if [ "$OS" = "Darwin" ]; then
    cp "$LIB" "$OBPKG/libOrbbecSDK.2.dylib"
    cp "$LIB" "$OBPKG/libOrbbecSDK.dylib"
else
    cp "$LIB" "$OBPKG/libOrbbecSDK.so.2"
    cp "$LIB" "$OBPKG/libOrbbecSDK.so"
fi
# Ferret section of the SDK config (heartbeat off, timestamp fitter off, 30 fps defaults)
cp "$OB_SRC/src/shared/environment/OrbbecSDKConfig.xml" "$OBPKG/OrbbecSDKConfig.xml"

# ---------------------------------------------------------------- 4. extensions + depth patch
say "4/5 Depth library: the fork's extensions, Ferret let into libob_frame_processor"
if [ "$OS" = "Darwin" ]; then EXTOS=macOS; else
    case "$ARCH" in x86_64) EXTOS=linux_x86_64 ;; aarch64|arm64) EXTOS=linux_arm64 ;; *) die "no extensions for $ARCH" ;; esac
fi
for e in frameprocessor filters firmwareupdater; do
    if [ -d "$OB_SRC/extensions/$e/$EXTOS" ]; then
        rm -rf "$OBPKG/extensions/$e"
        mkdir -p "$OBPKG/extensions/$e"
        cp -R "$OB_SRC/extensions/$e/$EXTOS/." "$OBPKG/extensions/$e/"
    fi
done
FP="$(ls "$OBPKG"/extensions/frameprocessor/libob_frame_processor.* | grep -v '\.orig$' | head -1)"
"$VENV/bin/python" "$REPO/setup/mac/patch_frameprocessor.py" "$FP" || die "could not patch $FP"
if [ "$OS" = "Darwin" ]; then
    # files copied from git have no quarantine flag, but be sure; the new SDK is signed by the linker.
    xattr -dr com.apple.quarantine "$OBPKG" 2>/dev/null || true
    codesign --force --sign - "$OBPKG/libOrbbecSDK.2.dylib" "$OBPKG/libOrbbecSDK.dylib" >/dev/null 2>&1 || true
fi

# ---------------------------------------------------------------- 5. check
say "5/5 Check: SDK version, cameras"
(cd "$REPO/build" && "$VENV/bin/python" - <<'PY'
import pyorbbecsdk as ob
try:
    ob.Context.set_logger_level(ob.OBLogLevel.WARNING)
except Exception:
    pass
v = ob.get_version() if hasattr(ob, "get_version") else "?"
print(f"Orbbec SDK {v} (must be 2.10.6 -- the fork with the Ferret)")
ctx = ob.Context()
devs = ctx.query_devices()
n = devs.get_count()
for i in range(n):
    info = devs.get_device_by_index(i).get_device_info()
    print(f"  camera: {info.get_name()}  PID 0x{info.get_pid():04X}  SN {info.get_serial_number()}")
if n == 0:
    print("  no camera seen now (not plugged in? see docs/mac.md -> 'camera not found')")
PY
) || die "pyorbbecsdk does not load -- see the error above"

say "Done. Start Rawshan: ./Rawshan.command  (or double-click it in Finder)"
