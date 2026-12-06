#!/usr/bin/env bash
# Build and open a native arm64 PCSX2.app. This path does not use Rosetta.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

if [[ "$(uname -s)" != "Darwin" || "$(uname -m)" != "arm64" ]]; then
	echo "This script builds native arm64 PCSX2 on macOS. This machine is $(uname -s) $(uname -m)." >&2
	exit 1
fi

if ! xcodebuild -version >/dev/null 2>&1; then
	if [[ -d /Applications/Xcode.app/Contents/Developer ]]; then
		export DEVELOPER_DIR="/Applications/Xcode.app/Contents/Developer"
		export PATH="${DEVELOPER_DIR}/usr/bin:${PATH}"
	fi
fi

if ! xcodebuild -version >/dev/null 2>&1; then
	echo "Install Xcode from the App Store and open it once so the license is accepted." >&2
	echo "Command Line Tools alone cannot build PCSX2." >&2
	exit 1
fi

if [[ -d /opt/homebrew/bin ]]; then
	export PATH="/opt/homebrew/bin:${PATH}"
fi

if ! command -v brew >/dev/null 2>&1; then
	echo "Install Homebrew from https://brew.sh and run this script again." >&2
	exit 1
fi

if ! xcrun metal -v >/dev/null 2>&1; then
	echo "Downloading the Metal toolchain..."
	xcodebuild -downloadComponent MetalToolchain
fi

export NONINTERACTIVE=1
export HOMEBREW_NO_ENV_HINTS=1
brew install cmake ninja ccache nasm pkg-config

DEPS="${PCSX2_DEPS_DIR:-${ROOT}/.deps}"
WORKDIR="${PCSX2_DEPS_WORKDIR:-${ROOT}/.deps-src}"
BUILD="${PCSX2_BUILD_DIR:-${ROOT}/build}"
DEPS_SCRIPT="${ROOT}/.github/workflows/scripts/macos/build-dependencies-arm64.sh"

mkdir -p "$WORKDIR"
if [[ ! -f "${DEPS}/lib/cmake/Qt6/Qt6Config.cmake" ]]; then
	echo "Building arm64 dependencies into ${DEPS}"
	(
		cd "$WORKDIR"
		bash "$DEPS_SCRIPT" "$DEPS"
	)
else
	echo "Using dependencies in ${DEPS}"
fi

cmake -S "$ROOT" -B "$BUILD" \
	-G Ninja \
	-DCMAKE_PREFIX_PATH="$DEPS" \
	-DCMAKE_BUILD_TYPE=Release \
	-DCMAKE_OSX_ARCHITECTURES=arm64 \
	-DDISABLE_ADVANCE_SIMD=ON \
	-DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF \
	-DUSE_LINKED_FFMPEG=ON \
	-DCMAKE_C_COMPILER_LAUNCHER=ccache \
	-DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
	-DCMAKE_DISABLE_PRECOMPILE_HEADERS=ON

cmake --build "$BUILD" --parallel

APP="$(find "$BUILD" -type d -name 'PCSX2.app' -print -quit)"
if [[ -z "${APP}" || ! -d "${APP}" ]]; then
	echo "Build finished but PCSX2.app was not found under ${BUILD}." >&2
	exit 1
fi

FW="${APP}/Contents/Frameworks"
if [[ -f "${FW}/libMoltenVK.dylib" && ! -e "${FW}/libMoltenVK.1.dylib" ]]; then
	ln -s libMoltenVK.dylib "${FW}/libMoltenVK.1.dylib"
fi

BIN="$(find "${APP}/Contents/MacOS" -type f -print -quit)"
ARCHS="$(lipo -archs "$BIN" 2>/dev/null || echo unknown)"
if [[ "$ARCHS" != "arm64" ]]; then
	echo "Expected an arm64-only binary at ${BIN}, got: ${ARCHS}" >&2
	exit 1
fi

codesign --force --deep --sign - "$APP"

cat <<EOF

Native arm64 PCSX2:
  ${APP}

A BIOS dump from a PlayStation 2 you own goes here, as loose files:
  ${HOME}/Library/Application Support/PCSX2/bios

EOF

if [[ "${PCSX2_NO_OPEN:-0}" != "1" ]]; then
	open "$APP"
fi
