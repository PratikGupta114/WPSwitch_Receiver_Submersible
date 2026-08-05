#!/bin/bash
# Unified build wrapper with per-variant version management for WPSwitch Submersible ControlUnit
#
# Usage:
#   ./build.sh <variant> [version flags] [idf.py arguments...]
#
# Version flags (optional, placed after variant name):
#   -i, --increment                Bump patch version (x.y.z -> x.y.z+1)
#   --minor                        Bump minor version (x.y.z -> x.y+1.0)
#   --major                        Bump major version (x.y.z -> x+1.0.0)
#   -v, --version <value>          Set explicit version (e.g. 1.0.0)
#   -d, --description "text"       Description for the version change
#
# Examples:
#   ./build.sh prototype build
#   ./build.sh prototype -i build
#   ./build.sh prototype --minor --description "Added MQTT reconnect" build
#   ./build.sh prototype -v 1.0.0 --description "First production release" build
#   ./build.sh rev1 --increment build

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VERSION_MANAGER="${SCRIPT_DIR}/scripts/version_manager.py"

# ── Argument parsing ─────────────────────────────────────────────────────────

if [ $# -eq 0 ]; then
    echo "Usage: $0 <variant_name> [version flags] [idf.py arguments...]"
    echo ""
    echo "Version flags:"
    echo "  -i, --increment                Bump patch version"
    echo "  --minor                         Bump minor version"
    echo "  --major                         Bump major version"
    echo "  -v, --version <value>           Set explicit version"
    echo "  -d, --description \"text\"        Description for the version change"
    echo ""
    echo "Examples:"
    echo "  $0 prototype build"
    echo "  $0 prototype -i build"
    echo "  $0 prototype -v 1.0.0 --description \"First release\" build"
    exit 1
fi

export BOARD_VARIANT="$1"
shift

# Parse version flags — everything else is forwarded to idf.py
VERSION_ACTION=""       # "", "increment", or "set"
VERSION_VALUE=""        # explicit version for "set"
BUMP_TYPE=""            # "", "--minor", "--major" (for increment)
DESCRIPTION=""          # optional description
IDF_ARGS=()

while [ $# -gt 0 ]; do
    case "$1" in
        -i|--increment)
            VERSION_ACTION="increment"
            shift
            ;;
        --minor)
            VERSION_ACTION="increment"
            BUMP_TYPE="--minor"
            shift
            ;;
        --major)
            VERSION_ACTION="increment"
            BUMP_TYPE="--major"
            shift
            ;;
        -v|--version)
            VERSION_ACTION="set"
            if [ $# -lt 2 ]; then
                echo "Error: --version requires a value (e.g. --version 1.0.0)" >&2
                exit 1
            fi
            VERSION_VALUE="$2"
            shift 2
            ;;
        -d|--description)
            if [ $# -lt 2 ]; then
                echo "Error: --description requires a value" >&2
                exit 1
            fi
            DESCRIPTION="$2"
            shift 2
            ;;
        *)
            IDF_ARGS+=("$1")
            shift
            ;;
    esac
done

# ── Source ESP-IDF environment ───────────────────────────────────────────────

if ! command -v idf.py &> /dev/null; then
    if [ -f "$HOME/esp/esp-idf-v6.0.2/export.sh" ]; then
        . "$HOME/esp/esp-idf-v6.0.2/export.sh" > /dev/null 2>&1
    elif [ -f "$HOME/esp/esp-idf-v6.0.1/export.sh" ]; then
        . "$HOME/esp/esp-idf-v6.0.1/export.sh" > /dev/null 2>&1
    elif [ -f "$HOME/esp/esp-idf/export.sh" ]; then
        . "$HOME/esp/esp-idf/export.sh" > /dev/null 2>&1
    fi
fi

# ── Resolve version ─────────────────────────────────────────────────────────

if [ -n "$DESCRIPTION" ]; then
    if [ "$VERSION_ACTION" = "increment" ]; then
        PROJECT_VERSION=$(python3 "$VERSION_MANAGER" increment "$BOARD_VARIANT" $BUMP_TYPE --description "$DESCRIPTION")
    elif [ "$VERSION_ACTION" = "set" ]; then
        PROJECT_VERSION=$(python3 "$VERSION_MANAGER" set "$BOARD_VARIANT" "$VERSION_VALUE" --description "$DESCRIPTION")
    else
        PROJECT_VERSION=$(python3 "$VERSION_MANAGER" get "$BOARD_VARIANT")
    fi
else
    if [ "$VERSION_ACTION" = "increment" ]; then
        PROJECT_VERSION=$(python3 "$VERSION_MANAGER" increment "$BOARD_VARIANT" $BUMP_TYPE)
    elif [ "$VERSION_ACTION" = "set" ]; then
        PROJECT_VERSION=$(python3 "$VERSION_MANAGER" set "$BOARD_VARIANT" "$VERSION_VALUE")
    else
        PROJECT_VERSION=$(python3 "$VERSION_MANAGER" get "$BOARD_VARIANT")
    fi
fi

# ── Build ────────────────────────────────────────────────────────────────────

echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "  BOARD_VARIANT : ${BOARD_VARIANT}"
echo "  PROJECT_VER   : ${PROJECT_VERSION}"
echo "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"

if [ ${#IDF_ARGS[@]} -eq 0 ]; then
    idf.py -B "build_${BOARD_VARIANT}" -DPROJECT_VER_OVERRIDE="${PROJECT_VERSION}" build
else
    idf.py -B "build_${BOARD_VARIANT}" -DPROJECT_VER_OVERRIDE="${PROJECT_VERSION}" "${IDF_ARGS[@]}"
fi
