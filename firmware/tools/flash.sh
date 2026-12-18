#!/usr/bin/env bash
# Заливка прошивки в FC по USB (STM32 DFU) — одна команда, с верификацией.
#
#   ./tools/flash.sh [file.bin]      # по умолчанию build-fw/blimp_fc.bin
#
# Сценарий:
#   1) Если плата в DFU — сразу прошиваем.
#   2) Если работает Betaflight — автоматически командуем ему 'bl' (bootloader).
#   3) Если ни то, ни другое — печатаем, как войти в DFU кнопкой BOOT.
#
# Проверка: содержимое flash читается обратно и сравнивается с образом
# (dfu-util сам не верифицирует — ловим порченую запись/не тот адрес).
#
# Права на USB: udev-правило /etc/udev/rules.d/50-stm32dfu.rules (см. docs);
# запасной путь — wsl.exe -u root (WSL2).
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="${1:-$ROOT/build-fw/blimp_fc.bin}"
DFU_UTIL="${DFU_UTIL:-/home/daniyar/blimp-workspace/dfu-util/extracted/usr/bin/dfu-util}"

[ -f "$BIN" ] || { echo "Нет $BIN — соберите прошивку (cmake -B build-fw ... && cmake --build build-fw)"; exit 1; }
[ -x "$DFU_UTIL" ] || { echo "Нет dfu-util: $DFU_UTIL (apt-get download dfu-util && dpkg-deb -x ...)"; exit 1; }

# dfu-util с фоллбэком на root (права USB в WSL)
dfu() {
    if ! "$DFU_UTIL" "$@"; then
        echo "нет доступа к USB — повторяю от root..."
        wsl.exe -u root -e "$DFU_UTIL" "$@"
    fi
}

dfu_list() { "$DFU_UTIL" -l 2>/dev/null | grep -q "0483:df11" || wsl.exe -u root -e "$DFU_UTIL" -l 2>/dev/null | grep -q "0483:df11"; }

if ! dfu_list; then
    echo "DFU не найден. Пробую отправить 'bl' в Betaflight..."
    python3 - <<'PYEOF' || true
import serial, time
from serial.tools import list_ports
fc = next((p.device for p in list_ports.comports() if "Betaflight" in (p.description or "")), None)
if not fc:
    raise SystemExit(1)
s = serial.Serial(fc, 115200, timeout=0.5)
s.write(b"\r\n"); time.sleep(0.2); s.write(b"#\r\n"); time.sleep(0.5); s.read(2048)
s.write(b"bl\r\n"); time.sleep(1.0); s.close()
print("команда 'bl' отправлена в", fc)
PYEOF
    for _ in 1 2 3 4 5 6; do
        sleep 2
        dfu_list && break
    done
fi

if ! dfu_list; then
    echo "DFU так и не появился."
    echo "Войдите в DFU вручную: удерживать BOOT на плате при подключении USB."
    exit 1
fi

SIZE=$(stat -c%s "$BIN")
echo "DFU найден. Записываю $BIN ($SIZE байт)..."

# 1) запись БЕЗ leave (остаёмся в DFU для проверки)
dfu -a 0 -s 0x08000000 -D "$BIN" >/dev/null
# 2) верификация чтением
echo "Проверка чтением flash... (файл появится в Windows: \\\\wsl.localhost\\Ubuntu\\tmp) — не пугайся, это нормально"
READBACK=/tmp/blimp_readback.bin
rm -f "$READBACK"
dfu -a 0 -s 0x08000000:${SIZE}:force -U "$READBACK" >/dev/null || true
if [ -s "$READBACK" ] && cmp -s "$BIN" "$READBACK"; then
    echo "VERIFY OK: flash совпадает с образом"
else
    echo "VERIFY FAIL: содержимое flash НЕ совпадает с образом!"
    [ -s "$READBACK" ] && cmp -l "$BIN" "$READBACK" | head -5 || echo "(чтение не удалось)"
    exit 1
fi

# 3) старт приложения (если не запрошен --stay: остаться в DFU).
# ВАЖНО (AN2606): после «leave» (Go-команды) периферия НЕ в reset-состоянии.
# Альтернатива с ЧИСТЫМ стартом: --stay + переподключение БЕЗ кнопок —
# аппаратный сброс с BOOT0=0 грузит приложение с флеша в чистом состоянии.
if [ "${2:-}" = "--stay" ] || [ "${1:-}" = "--stay" ]; then
    echo "OK: прошито и проверено. Плата ОСТАЛАСЬ в DFU (--stay):"
    echo "переподключи USB БЕЗ нажатий — чистый старт с флеша."
    exit 0
fi
dfu -a 0 -s 0x08000000:leave -D "$BIN" >/dev/null
echo "OK: прошито и проверено. Плата запускает новую прошивку (Go-старт)."
