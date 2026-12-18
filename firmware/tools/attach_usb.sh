#!/usr/bin/env bash
# Переподключение USB-железа к WSL (usbipd).
# ВАЖНО: при каждом ребуте/перепрошивке FC usbipd-сессия отваливается —
# запускать этот скрипт заново.
#
#   ./tools/attach_usb.sh [fc-busid] [tx-busid]
set -uo pipefail

FC_BUSID="${1:-1-2}"   # COM17 — полётник
TX_BUSID="${2:-1-7}"   # COM18 — пульт

for busid in "$FC_BUSID" "$TX_BUSID"; do
    echo "attach busid=$busid"
    usbipd.exe attach --wsl --busid "$busid" 2>&1 | tail -1
done
sleep 2
echo "--- видимые порты ---"
python3 "$(dirname "$0")/bench.py" ports
