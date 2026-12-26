#!/usr/bin/env bash
# Compile all Arduino .ino examples under examples/v2/ with arduino-cli.
# Stages each sketch into a fixed runner directory with a shared --build-path
# so arduino-cli keeps sketchLocation constant and reuses compiled library/core
# objects (LovyanHAL, Wire, SPI, core.a) across all sketches.
# Usage:
#   scripts/check-examples.sh [--fqbn esp32:esp32:esp32] [--library /path/to/extra_lib] [--clean-per-sketch] [filter...]
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
FQBN="esp32:esp32:esp32"
SHARED_BUILD=1
EXTRA_LIBS=()
FILTERS=()
filter_hits=()

while [ $# -gt 0 ]; do
    case "$1" in
        --fqbn)
            FQBN="$2"
            shift 2
            ;;
        --library)
            EXTRA_LIBS+=(--library "$2")
            shift 2
            ;;
        --clean-per-sketch)
            SHARED_BUILD=0
            shift
            ;;
        -*)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
        *)
            FILTERS+=("$1")
            filter_hits+=(0)
            shift
            ;;
    esac
done

WORK_DIR="$(mktemp -d /tmp/lhal_examples.XXXXXX)"
trap 'rm -rf "$WORK_DIR"' EXIT
SHARED_BUILD_DIR="$WORK_DIR/build"
RUNNER_DIR="$WORK_DIR/runner"
mkdir -p "$SHARED_BUILD_DIR" "$RUNNER_DIR"

pass=0
fail=0
failed_list=()
idx=0

while IFS= read -r ino; do
    sketch_dir="$(dirname "$ino")"
    rel_dir="${sketch_dir#${REPO_ROOT}/}"
    if [ "${#FILTERS[@]}" -gt 0 ]; then
        matched=0
        i=0
        while [ "$i" -lt "${#FILTERS[@]}" ]; do
            case "$rel_dir" in
                *"${FILTERS[$i]}"*)
                    matched=1
                    filter_hits[$i]=$((filter_hits[$i] + 1))
                    ;;
            esac
            i=$((i + 1))
        done
        [ "$matched" -eq 1 ] || continue
    fi
    log_file="$WORK_DIR/log_${idx}.txt"
    if [ "$SHARED_BUILD" -eq 1 ]; then
        rm -rf "$RUNNER_DIR"/* "$SHARED_BUILD_DIR/sketch"
        cp -R "$sketch_dir"/. "$RUNNER_DIR"/
        ino_base="$(basename "$ino")"
        if [ "$ino_base" != "runner.ino" ]; then
            mv "$RUNNER_DIR/$ino_base" "$RUNNER_DIR/runner.ino"
        fi
        target_dir="$RUNNER_DIR"
        build_dir="$SHARED_BUILD_DIR"
    else
        target_dir="$sketch_dir"
        build_dir="$WORK_DIR/build_${idx}"
        mkdir -p "$build_dir"
    fi
    if arduino-cli compile --fqbn "$FQBN" --build-path "$build_dir" --library "$REPO_ROOT" ${EXTRA_LIBS[@]+"${EXTRA_LIBS[@]}"} "$target_dir" >"$log_file" 2>&1; then
        echo "PASS  $rel_dir"
        pass=$((pass + 1))
    else
        echo "FAIL  $rel_dir"
        grep -m 3 'error:' "$log_file" || tail -n 5 "$log_file"
        fail=$((fail + 1))
        failed_list+=("$rel_dir")
    fi
    idx=$((idx + 1))
done < <(find "$REPO_ROOT/examples/v2" -name '*.ino' | sort)

echo "=== Summary: pass=$pass fail=$fail (fqbn=$FQBN, shared_build=$SHARED_BUILD) ==="
if [ "$fail" -ne 0 ]; then
    printf 'Failed: %s\n' "${failed_list[@]}" >&2
    exit 1
fi
if [ "$pass" -eq 0 ]; then
    echo "Error: no example matched filters: ${FILTERS[*]:-<all>}" >&2
    exit 1
fi
if [ "${#FILTERS[@]}" -gt 0 ]; then
    i=0
    while [ "$i" -lt "${#FILTERS[@]}" ]; do
        if [ "${filter_hits[$i]}" -eq 0 ]; then
            echo "Error: filter '${FILTERS[$i]}' matched 0 examples" >&2
            exit 1
        fi
        i=$((i + 1))
    done
fi
