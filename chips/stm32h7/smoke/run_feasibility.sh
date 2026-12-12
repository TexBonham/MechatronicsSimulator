#!/usr/bin/env bash
# Overlay feasibility check (ADR 0019 decision 0): builds the smoke firmware and the client, then runs each model for
# the given number of 1 ms periods (default 1000) on a fresh Renode. Not run by CI.
# Usage: run_feasibility.sh <renode portable dir> <external_control_client source dir> [periods] [work dir]
set -euo pipefail

renode_dir=$(realpath "$1")
client_dir=$(realpath "$2")
periods=${3:-1000}
work=$(realpath -m "${4:-$(mktemp -d)}")
here=$(cd "$(dirname "$0")" && pwd)
chip=$(dirname "$here")
mkdir -p "$work"

arm-none-eabi-gcc -std=c11 -Wall -Wextra -Werror -pedantic -O2 -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 \
    -mfloat-abi=hard -ffreestanding -nostdlib -T "$here/firmware/smoke.ld" -Wl,-Map="$work/smoke.map" \
    -o "$work/smoke.elf" "$here/firmware/smoke.c"
cmake -S "$client_dir" -B "$work/client" -DAPP_NAME=feasibility -DAPP_SOURCES_DIR="$here/client" \
    -DAPP_NON_INTERACTIVE=ON > "$work/client-configure.log"
cmake --build "$work/client" > "$work/client-build.log"

status=0
port=$((20000 + RANDOM % 20000))
for model in i2c hx711; do
    port=$((port + 1))
    log="$work/renode-$model.log"
    console="$work/console-$model"
    rm -f "$console"
    mkfifo "$console"
    exec 4<> "$console"
    "$renode_dir/renode" --disable-gui --console --plain \
        -e "\$platform=@$chip/stm32h7_renode_reference_platform.repl" \
        -e "\$overlay=@$chip/mechsim_overlay.repl" \
        -e "\$i2c_model=@$chip/models/MechsimI2CTarget.cs" \
        -e "\$hx711_model=@$chip/models/MechsimHX711.cs" \
        -e "\$elf=@$work/smoke.elf" -e "\$port=$port" \
        -e "include @$here/feasibility.resc" < "$console" > "$log" 2>&1 &
    renode_pid=$!
    for _ in $(seq 1 60); do
        if grep -qE ":$(printf '%04X' "$port") [0-9A-F:]+ 0A" /proc/net/tcp /proc/net/tcp6 2> /dev/null; then
            break
        fi
        sleep 1
    done
    echo "== $model (port $port)"
    if ! "$work/client/feasibility" "$port" "$model" "$periods"; then
        status=1
    fi
    kill "$renode_pid" 2> /dev/null || true
    wait "$renode_pid" 2> /dev/null || true
    exec 4>&-
done
echo "work dir: $work"
exit $status
