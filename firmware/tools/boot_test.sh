#!/usr/bin/env bash
# boot_test.sh — вердикт «что делает плата при ЧИСТОМ сбросе» (тест H1/H2).
#
# Сценарий одной итерации:
#   1) прошить образ И оставить плату в DFU (flash.sh --stay / dfu-util без :leave);
#   2) переподключить USB БЕЗ нажатия кнопок (аппаратный сброс, BOOT0=0);
#   3) usbipd.exe attach --wsl --busid X-Y  (иначе устройства не будет в WSL!);
#   4) ./tools/boot_test.sh
#
# Вердикты (код выхода):
#   MSP (0)     — стартует Betaflight (MSP отвечает): чистый сброс грузит флеш,
#                 BOOT_ADD0 в порядке, H1 ОТКЛОНЁН;
#   CDC (0)     — перечислился USB CDC, но MSP молчит (наша прошивка?):
#                 приложение стартует, H1 ОТКЛОНЁН;
#   DFU (2)     — чистый старт уходит в ROM-загрузчик: BOOT_ADD0 -> system
#                 memory (или BOOT0 залип на «1») — H1 ПОДТВЕРЖДЁН;
#   SILENT (3)  — ни DFU, ни CDC за таймаут: BOOT_ADD0 в «пустоту» (H1) или
#                 падение приложения на старте.
#
# --ob : (только при подключённой плате в DFU) попытка прочитать оптион-байты
#        BOOT_ADD0/1 через dfu-util; при неудаче — подсказка про STM32CubeProgrammer.
# --fault : прочитать и расшифровать аварийный карман (scratch-сектор 0x08060000, сектор 7):
#        причина прошлого падения/зависания (kind, CFSR/HFSR/BFAR, стадия).
#
# Переменные: TIMEOUT=20 (сек), PORT=/dev/ttyACM0 (явный порт вместо поиска).
set -uo pipefail

DFU_UTIL="${DFU_UTIL:-/home/daniyar/blimp-workspace/dfu-util/extracted/usr/bin/dfu-util}"
TIMEOUT="${TIMEOUT:-20}"

dfu_run() { "$DFU_UTIL" "$@" 2>/dev/null || wsl.exe -u root -e "$DFU_UTIL" "$@" 2>/dev/null; }

find_dfu() { dfu_run --list | grep -q "0483:df11"; }
find_cdc() {
    if [ -n "${PORT:-}" ]; then [ -c "$PORT" ] && echo "$PORT" && return 0; return 1; fi
    # Только устройства ST (0483:5740 — наш CDC / Betaflight VCP); CH343 и прочие
    # адаптеры на /dev/ttyACM* не путаем с платой.
    for p in /dev/ttyACM*; do
        [ -c "$p" ] || continue
        n="${p##*/}"
        [ "$(cat "/sys/class/tty/$n/device/../idVendor" 2>/dev/null)" = "0483" ] || continue
        echo "$p"
        return 0
    done
    return 1
}

# MSP_API_VERSION (v1, cmd=1): '$M<' size=0 cmd=1 cks=1 -> ответ '$M>' + версия
msp_probe() {
    python3 - "$1" <<'PY'
import sys, serial
port = sys.argv[1]
for _ in range(3):
    try:
        s = serial.Serial(port, 115200, timeout=1)
        s.write(b"$M<\x00\x01\x01")
        r = s.read(32)
        s.close()
    except Exception as e:
        print(f"MSP: порт недоступен ({e})"); raise SystemExit(1)
    if b"$M>" in r:
        i = r.index(b"$M>")
        size, cmd = r[i+3], r[i+4]
        if cmd == 1 and size >= 3:
            print(f"MSP: API v{r[i+5]}.{r[i+6]}.{r[i+7]} (Betaflight отвечает)")
            raise SystemExit(0)
        print(f"MSP: странный ответ {r.hex()}"); raise SystemExit(0)
print("MSP: тишина")
raise SystemExit(1)
PY
}

usb_product() {
    # строка продукта USB для /dev/ttyACMx (sysfs, без udev)
    local dev="/sys/class/tty/${1##*/}/device"
    for f in "$dev/../product" "$dev/../../product"; do
        [ -r "$f" ] && { cat "$f"; return 0; }
    done
    echo "?"
}

read_option_bytes() {
    if ! find_dfu; then echo "DFU не найден — --ob работает только с платой в DFU."; exit 1; fi
    local alt base
    alt=$(dfu_run --list | grep -i "option" | head -1 | sed -n 's/.*alt=\([0-9]*\).*/\1/p')
    base=$(dfu_run --list | grep -i "option" | head -1 | sed -n 's|.*\/\(0x[0-9A-Fa-f]*\)\/.*|\1|p')
    if [ -z "$alt" ] || [ -z "$base" ]; then
        echo "dfu-util не видит сегмент Option Bytes в этом загрузчике."
        echo "Прочитать оптион-байты: STM32CubeProgrammer (Windows) -> Option Bytes:"
        echo "  BOOT_ADD0 (0x1FFF0010) = 0x0080 (boot -> флеш) | 0x2000 (AXIM-флеш)"
        echo "  BOOT_ADD1 (0x1FFF0018) = 0x0040 (boot -> system memory)"
        echo "  RDP = 0xAA (level 0)"
        exit 1
    fi
    echo "Сегмент Option Bytes: alt=$alt base=$base — читаю 32 байта..."
    rm -f /tmp/blimp_ob.bin
    dfu_run -a "$alt" -s "${base}:32:force" -U /tmp/blimp_ob.bin >/dev/null
    python3 - /tmp/blimp_ob.bin "$base" <<'PY'
import sys
d = open(sys.argv[1], 'rb').read()
print("RAW:", d.hex(' '))
base = int(sys.argv[2], 16)
if len(d) >= 0x1C:
    b0 = int.from_bytes(d[0x10:0x12], 'little')  # RM0431: BOOT_ADD0 @ +0x10
    b1 = int.from_bytes(d[0x18:0x1A], 'little')  # BOOT_ADD1 @ +0x18
    print(f"BOOT_ADD0=0x{b0:04X} -> boot 0x{b0<<14:08X}  (норма: 0x0080->0x00200000 или 0x2000->0x08000000)")
    print(f"BOOT_ADD1=0x{b1:04X} -> boot 0x{b1<<14:08X}  (норма: 0x0040->0x00100000)")
else:
    print("мало байт — расшифровку смотри вручную (см. research-hardware-mamba.md §3)")
PY
}

read_fault() {
    if ! find_dfu; then echo "DFU не найден — нужна плата в загрузчике."; exit 1; fi
    rm -f /tmp/blimp_fault.bin
    dfu_run -a 0 -s 0x08060000:64:force -U /tmp/blimp_fault.bin >/dev/null
    python3 - /tmp/blimp_fault.bin <<'PY'
import sys
d = open(sys.argv[1], 'rb').read()
if len(d) < 32:
    print("scratch не прочитан"); raise SystemExit(1)
w = [int.from_bytes(d[i:i+4], 'little') for i in range(0, len(d) - len(d) % 4, 4)]
magic, reset_flags, count, stage = w[0], w[1], w[2], w[3]
cfsr, hfsr, bfar, mmfar = w[4], w[5], w[6], w[7]
if magic == 0xFFFFFFFF and count == 0xFFFFFFFF:
    print("scratch пуст (стерто) — прошивка ни разу не стартовала с записью")
    raise SystemExit(0)
kind = magic & 0xFF
# Словарь держать в синхроне с src/board/diag_kind.h (единый источник кодов).
names = {1: "HardFault", 2: "MemManage", 3: "BusFault", 4: "UsageFault",
         0xF0: "Error_Handler (тактирование)", 0xFF: "зависание (IWDG)"}
if magic == 0xFFFFFFFF:
    print("kind  = нет аварии (обычный старт)")
else:
    print(f"kind  = {names.get(kind, hex(kind))}")
print(f"стартов в сессии питания: {count}")
rflags = []
for bit, name in ((25, "BOR"), (26, "PIN"), (27, "POR"), (28, "SFT(программный)"),
                  (29, "IWDG(сторожевой)"), (30, "WWDG"), (31, "LPWR")):
    if reset_flags & (1 << bit):
        rflags.append(name)
print(f"источник сброса (RCC->CSR=0x{reset_flags:08X}): " + (" ".join(rflags) if rflags else "—"))
print(f"stage = {stage}  (1-4: board init, 5-8: драйверы, 10-14: цикл)")
leg = {"MMFSR": ["IACCVIOL", "DACCVIOL", "MUNSTKERR", "MSTKERR", "MLSPERR", "MMARVALID"],
       "BFSR": ["IBUSERR", "PRECISERR", "IMPRECISERR", "UNSTKERR", "STKERR", "LSPERR", "BFARVALID"],
       "UFSR": ["UNDEFINSTR", "INVSTATE", "INVPC", "NOCP", "STKOF", "UNALIGNED"]}
for name, val, shift in (("MMFSR", cfsr & 0xFF, 0), ("BFSR", (cfsr >> 8) & 0xFF, 8),
                         ("UFSR", (cfsr >> 16) & 0xFFFF, 16)):
    set_bits = [leg[name][i] for i in range(len(leg[name])) if val & (1 << i)]
    if set_bits:
        print(f"{name}: " + " ".join(set_bits))
if cfsr:
    print(f"CFSR=0x{cfsr:08X}  HFSR=0x{hfsr:08X}  BFAR=0x{bfar:08X}  MMFAR=0x{mmfar:08X}")
# PC/LR заполняются только при fault (kind != 0): иначе это мусор .noinit.
if magic != 0xFFFFFFFF and len(w) > 13 and w[13] not in (0, 0xFFFFFFFF):
    print(f"fault_pc = 0x{w[13]:08X}  (сверить с build-fw/blimp_fc.map — имена функций)")
if magic != 0xFFFFFFFF and len(w) > 14 and w[14] not in (0, 0xFFFFFFFF):
    print(f"fault_lr = 0x{w[14]:08X}")

# [8..12] — диагностика USB прошлого запуска (см. board.hpp, g_usb_diag)
if len(w) > 12 and w[8] == 0x55534201:
    irq, setup, din, dout = [(w[9] >> s) & 0xFF for s in (0, 8, 16, 24)]
    rst, stall = w[10] & 0xFF, (w[10] >> 8) & 0xFF
    print(f"USB: IRQ={irq} SETUP={setup} DataIn={din} DataOut={dout} "
          f"Reset={rst} StallEP0={stall}")
    bits = [(4, "RXFLVL"), (11, "USBSUSP"), (12, "USBRST"),
            (13, "ENUMDNE"), (18, "IEPINT"), (19, "OEPINT")]
    setb = [n for b, n in bits if w[11] & (1 << b)]
    print(f"USB: GINTSTS=0x{w[11]:08X} [" + (" ".join(setb) if setb else "—") + "]"
          f"  GINTMSK=0x{w[12]:08X}")
    if irq == 0:
        print("USB-вердикт: прерывания OTG_FS НЕ приходили — проверять NVIC/"
              "вектор/48 МГц (CLK48=PLLQ)")
    elif setup == 0:
        print("USB-вердикт: IRQ приходили, но SETUP не принимались — "
              "EP0 не армлен/ядро не видит трафик")
    elif din == 0:
        print("USB-вердикт: SETUP принимались, но ответы (DataIn) не уходили — "
              "машина EP0/FIFO")
    else:
        print("USB-вердикт: EP0 отвечал (SETUP и DataIn были) — смотреть "
              "дальше по DataOut/Reset/SET_CONFIGURATION")
else:
    print("USB-диагностики в кармане нет (старый формат или мусор .noinit)")
PY
}

if [ "${1:-}" = "--ob" ]; then read_option_bytes; exit 0; fi
if [ "${1:-}" = "--fault" ]; then read_fault; exit 0; fi

echo "Жду проявления платы после чистого сброса (до ${TIMEOUT} с)..."
echo "(если ничего нет — проверь usbipd.exe attach --wsl --busid X-Y)"
for _ in $(seq 1 "$TIMEOUT"); do
    if find_dfu; then
        echo ""
        echo "ВЕРДИКТ: DFU — плата после чистого сброса ушла в ROM-загрузчик."
        echo "  => H1 ПОДТВЕРЖДЁН: BOOT_ADD0 указывает на system memory (или BOOT0=1)."
        echo "  => Лечение: выставить BOOT_ADD0=0x0080 (см. ./tools/boot_test.sh --ob"
        echo "     и research-hardware-mamba.md §3)."
        exit 2
    fi
    if PORT_FOUND=$(find_cdc); then
        PROD=$(usb_product "$PORT_FOUND")
        echo ""
        echo "Порт: $PORT_FOUND (USB product: \"$PROD\")"
        if msp_probe "$PORT_FOUND"; then
            echo "ВЕРДИКТ: MSP — стартует Betaflight. Чистый сброс грузит флеш."
            echo "  => H1 ОТКЛОНЁН (BOOT_ADD0 в порядке); прошлая тишина — наша прошивка/старт."
        else
            echo "ВЕРДИКТ: CDC — приложение стартовало и перечислило USB CDC, MSP молчит."
            echo "  => H1 ОТКЛОНЁН; если это наша прошивка (\"Blimp FC\") — старт успешен."
        fi
        exit 0
    fi
    sleep 1
done

echo ""
echo "ВЕРДИКТ: SILENT — ни DFU, ни CDC за ${TIMEOUT} с."
echo "  => либо BOOT_ADD0 указывает в несуществующую память (H1),"
echo "  => либо приложение падает на старте (но это должно было быть исправлено"
echo "     линкером: _estack теперь 0x2003C000 — проверь, что прошит НОВЫЙ образ)."
exit 3
