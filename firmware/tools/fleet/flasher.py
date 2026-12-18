"""fleet flash — полная прошивка узла (erase_flash + write_flash).

Процедура (как в flashing_instructions.txt релиза DroneBridge):
  1. определить чип автоматически (esptool chip-id);
  2. выбрать каталог варианта релиза (esp32, esp32s3, esp32c3, ...) —
     либо свой каталог с бинарями (--fw <путь>);
  3. esptool erase-flash;
  4. esptool write-flash по адресам из flash_args.txt
     (bootloader + partition-table + db_esp32 + www).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

from esptool_client import (ChipInfo, Esptool, EsptoolError, FlashImage,
                            find_release_dir, parse_flash_args, resolve_image_file)

# Разметка по умолчанию, если в каталоге нет flash_args.txt
# (flashing_instructions.txt релиза: esp32/s2 — bootloader с 0x1000, остальные с 0x0)
DEFAULT_LAYOUT = {
    "esp32":  [("--flash_mode", "dio", "--flash_size", "2MB", "--flash_freq", "40m"),
               (0x1000, "bootloader.bin"), (0x8000, "partition-table.bin"),
               (0x10000, "db_esp32.bin"), (0x190000, "www.bin")],
    "_default": [("--flash_mode", "dio", "--flash_size", "2MB", "--flash_freq", "80m"),
                 (0x0, "bootloader.bin"), (0x8000, "partition-table.bin"),
                 (0x10000, "db_esp32.bin"), (0x190000, "www.bin")],
}


@dataclass
class FlashResult:
    port: str
    chip: ChipInfo
    variant_dir: Path
    images: list[FlashImage] = field(default_factory=list)
    log: list[str] = field(default_factory=list)
    ok: bool = False


def _load_images(variant_dir: Path, chip: str) -> tuple[list[str], list[FlashImage]]:
    """Опции write_flash + список образов: flash_args.txt либо DEFAULT_LAYOUT."""
    flash_args = variant_dir / "flash_args.txt"
    if flash_args.exists():
        options, images = parse_flash_args(flash_args.read_text())
    else:
        entry = DEFAULT_LAYOUT.get(chip, DEFAULT_LAYOUT["_default"])
        options = list(entry[0])
        images = [FlashImage(addr=a, path=p) for a, p in entry[1:]]
    return options, images


def flash_node(port: str, fw: str = "dronebridge", variant: str | None = None,
               esptool: Esptool | None = None,
               release_root: Path | None = None,
               erase: bool = True,
               on_log=None, on_progress=None) -> FlashResult:
    """Полная прошивка узла. Бросает EsptoolError при фатальных ошибках.

    on_log — колбэк (строка) для стриминга лога процесса по мере появления
    (используется веб-слоем); в result.log попадают те же строки.
    on_progress — колбэк (доля 0..1, стадия) для индикатора прогресса
    (стадии: identify / erase / write).

    Порт — локальный (/dev/ttyACM0) либо serial-over-IP URL
    (rfc2217://host:port, socket://host:port): прошивка по сети через
    шлюз esp_rfc2217_server, USB не нужен.
    """
    esptool = esptool or Esptool()

    def prog(fraction: float, stage: str) -> None:
        if on_progress is not None:
            on_progress(fraction, stage)

    chip = esptool.identify(port)
    prog(0.1, "identify")
    if not chip.chip:
        raise EsptoolError(f"{port}: не удалось определить тип чипа")

    if fw == "dronebridge":
        variant_dir = find_release_dir(variant or chip.chip, root=release_root)
    else:
        variant_dir = Path(fw)
        if not variant_dir.is_dir():
            raise EsptoolError(f"--fw: каталог {variant_dir} не найден")

    options, images = _load_images(variant_dir, chip.chip)
    files = [resolve_image_file(variant_dir, img.path) for img in images]

    result = FlashResult(port=port, chip=chip, variant_dir=variant_dir, images=images)

    def emit(line: str) -> None:
        result.log.append(line)
        if on_log is not None:
            on_log(line)

    emit(f"чип: {chip.chip_pretty or chip.chip}, вариант: {variant_dir.name}")
    for img, fpath in zip(images, files):
        emit(f"  {img.addr:#08x}  {fpath.name}")

    if erase:
        er = esptool.erase_flash(port)
        emit("erase-flash: " + ("ok" if er.ok else f"ошибка: {er.output.strip()[-200:]}"))
        if not er.ok:
            return result
    prog(0.4, "erase")

    wr = esptool.write_flash(port, options, images, files)
    prog(1.0, "write")
    emit("write-flash: " + ("ok" if wr.ok else f"ошибка: {wr.output.strip()[-200:]}"))
    result.ok = wr.ok
    return result
