#!/usr/bin/env bash
# Скачивает STM32CubeF7 (только каталог Drivers/) в third_party/STM32CubeF7.
# Нужен для кросс-сборки прошивки (HAL + CMSIS + startup). В git не коммитится.
# Версия зафиксирована (пин) — сборка воспроизводима независимо от master.
#
# ВАЖНО: HAL и CMSIS Device — git-сабмодули STM32CubeF7 (см. .gitmodules там):
# без `git submodule update --init` их каталоги пустые и сборка падает
# («Cannot find source file ... system_stm32f7xx.c»). BSP-сабмодули не нужны.
set -euo pipefail

CUBE_TAG="v1.18.0"

cd "$(dirname "$0")/.."
DEST="third_party/STM32CubeF7"

# Сабмодули, без которых прошивка не собирается (HAL + CMSIS Device).
SUBMODULES=(
    "Drivers/STM32F7xx_HAL_Driver"
    "Drivers/CMSIS/Device/ST/STM32F7xx"
)

# Файлы-маяки: guard сверяется с ФАЙЛАМИ, а не каталогом Drivers/ — при
# неподнятых сабмодулях каталог Drivers/ существует, но внутри пусто.
REQUIRED=(
    "Drivers/STM32F7xx_HAL_Driver/Inc/stm32f7xx_hal.h"
    "Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal.c"
    "Drivers/CMSIS/Device/ST/STM32F7xx/Source/Templates/system_stm32f7xx.c"
    "Drivers/CMSIS/Device/ST/STM32F7xx/Source/Templates/gcc/startup_stm32f722xx.s"
    "Drivers/CMSIS/Include/core_cm7.h"
)

check_required() {
    local f
    for f in "${REQUIRED[@]}"; do
        [ -f "$DEST/$f" ] || return 1
    done
    return 0
}

if check_required; then
    echo "STM32CubeF7 уже скачан: $DEST"
    exit 0
fi

# Каталог есть, но это не git-репозиторий (например, оборванный кэш) —
# пересоздаём.
if [ -d "$DEST" ] && [ ! -d "$DEST/.git" ]; then
    echo "third_party/STM32CubeF7 есть, но без .git — удаляю и клонирую заново"
    rm -rf "$DEST"
fi

if [ ! -d "$DEST/.git" ]; then
    echo "Клонирую STM32CubeF7 $CUBE_TAG (sparse, только Drivers/) в $DEST ..."
    git clone --depth 1 --branch "$CUBE_TAG" --filter=blob:none --sparse \
        https://github.com/STMicroelectronics/STM32CubeF7.git "$DEST"
fi

git -C "$DEST" sparse-checkout set Drivers

# Поднимаем ТОЛЬКО нужные сабмодули (HAL + CMSIS Device). --depth 1: пины —
# конкретные SHA, GitHub их отдаёт shallow-фетчем; fallback — полный фетч.
echo "Инициализирую сабмодули: ${SUBMODULES[*]} ..."
git -C "$DEST" submodule update --init --depth 1 "${SUBMODULES[@]}" \
    || git -C "$DEST" submodule update --init "${SUBMODULES[@]}"

# Контроль после загрузки: нужные файлы реально на месте.
if ! check_required; then
    for f in "${REQUIRED[@]}"; do
        [ -f "$DEST/$f" ] && continue
        echo "ОШИБКА: после загрузки нет $DEST/$f" >&2
    done
    exit 1
fi

echo "Готово: $DEST/Drivers"
