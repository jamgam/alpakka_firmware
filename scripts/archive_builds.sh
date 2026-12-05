#!/bin/sh
# Build the Alpakka Lite firmware for every archived board (1000 Hz) and
# archive each .uf2 with its .txt/.patch companions, as described in the
# readme's "Archiving builds" section.
#
# Usage: sh scripts/archive_builds.sh <label> [summary]
#   <label>    short tag for the work in the build, e.g. turn-buttons
#   [summary]  what the build contains, written to the .txt
#
# Each board builds in its own build/archive-<board> directory, so the
# regular build/ (used by make load / make session) is left untouched and no
# make clean is needed when switching boards.

set -e

LABEL="$1"
SUMMARY="${2:-$1}"
if [ -z "$LABEL" ]; then
    echo "Usage: sh scripts/archive_builds.sh <label> [summary]" >&2
    exit 1
fi
case "$LABEL" in
    *[!A-Za-z0-9._-]*) echo "Label must be [A-Za-z0-9._-] only: $LABEL" >&2; exit 1;;
esac

DEVICE=alpakka_lite
TICK=${TICK:-1000}  # Override for test builds, eg TICK=8000.
ARCHIVE=${ARCHIVE:-$HOME/alpakka-lite-firmware-builds}  # Where builds are kept.
APP=${APP:-$HOME/ctrl-app}  # The Ctrl app checkout, for its commit and patch.
# "<board>:<archive subfolder>"
TARGETS="pico2:pico2 waveshare_rp2350_zero:pico2-zero"

cd "$(dirname "$0")/.."

BRANCH=$(git rev-parse --abbrev-ref HEAD)
COMMIT=$(git rev-parse --short HEAD)
DIRTY=""
[ -n "$(git status --porcelain --untracked-files=no)" ] && DIRTY="dirty_"

APP_COMMIT="(not found)"
APP_DIRTY=""
if [ -d "$APP/.git" ]; then
    APP_COMMIT=$(git -C "$APP" rev-parse --short HEAD)
    [ -n "$(git -C "$APP" status --porcelain --untracked-files=no)" ] && APP_DIRTY="-dirty"
fi

make version

for target in $TARGETS; do
    BOARD=${target%%:*}
    FOLDER=${target#*:}
    BUILD_DIR=build/archive-$BOARD
    echo "=== Building $DEVICE BOARD=$BOARD CFG_TICK_FREQUENCY=$TICK ($BUILD_DIR)"
    cmake . -B "$BUILD_DIR" -DDEVICE=$DEVICE -DPICO_BOARD=$BOARD \
        -DCFG_TICK_FREQUENCY=$TICK -UCFG_IMU_TICK_SAMPLES -UCFG_PROFILE_LAYERS
    make -C "$BUILD_DIR" -j16

    # Device/tick/chip go in the folder name (both boards are RP2350), so
    # the file name only carries what differs between builds. A rebuild of
    # the same label at the same commit gets a -2, -3... suffix instead of
    # overwriting; the date lives in the .txt.
    DEST=$ARCHIVE/$FOLDER/${DEVICE}_${TICK}hz_rp2350
    NAME=${DIRTY}${LABEL}-${COMMIT}
    N=2
    BASE=$NAME
    while [ -e "$DEST/$NAME.uf2" ]; do
        NAME=$BASE-$N
        N=$((N + 1))
    done
    # .txt/.patch companions go in a subfolder, keeping the .uf2s easy to
    # browse.
    DETAILS=$DEST/details
    mkdir -p "$DETAILS"
    cp "$BUILD_DIR/alpakka.uf2" "$DEST/$NAME.uf2"
    {
        echo "Label:    $LABEL"
        echo "Summary:  $SUMMARY"
        echo "Command:  DEVICE=$DEVICE BOARD=$BOARD CFG_TICK_FREQUENCY=$TICK make"
        echo "Device:   $DEVICE"
        echo "Board:    $BOARD"
        echo "Tick:     ${TICK} Hz"
        echo "Branch:   $BRANCH"
        echo "Commit:   $COMMIT${DIRTY:+ (dirty)}"
        echo "Ctrl app: $APP_COMMIT$APP_DIRTY"
        echo "Built:    $(date -Iseconds)"
    } > "$DETAILS/$NAME.txt"
    if [ -n "$DIRTY" ]; then
        git diff HEAD > "$DETAILS/$NAME.patch"
    fi
    if [ -n "$APP_DIRTY" ]; then
        git -C "$APP" diff HEAD > "$DETAILS/$NAME.ctrl-app.patch"
    fi
    echo "=== Archived $DEST/$NAME.uf2"
done
