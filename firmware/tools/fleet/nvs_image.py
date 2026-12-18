"""Генератор и парсер образов NVS-раздела ESP32 (без внешних зависимостей).

Формат взят из реализации ESP-IDF (nvs_types.hpp / nvs_page.hpp) и официального
генератора nvs_partition_gen.py (components/nvs_flash/nvs_partition_generator).
Совместим побайтно: тесты сверяют вывод с golden-образом, собранным официальным
инструментом.

Структура (см. tests/test_nvs_image.py для схемы):
  - образ = N страниц по 4096 байт;
  - страница: заголовок 32 байта (state u32, seq u32, version u8=0xFE, crc32
    заголовка на байтах [4:28]), битовая карта 32 байта (по 2 бита на слот,
    записанный слот = бит 2i очищен), слоты записей по 32 байта (макс. 126);
  - запись: [0]=ns_index, [1]=тип, [2]=span (число слотов), [3]=chunk_index
    (0xFF), [4:8]=crc32 (zlib.crc32(b[0:4]+b[8:32], 0xFFFFFFFF)), [8:24]=ключ,
    [24:32]=данные; строки — span>1, длина в [24:26], crc данных в [28:32],
    сами байты строки идут в следующих слотах;
  - запись-пространство имён: ns_index=0, тип U8, ключ=имя, значение=индекс.

Используется для программной настройки узлов DroneBridge: образ с namespace
`settings` прошивается esptool'ом по адресу раздела nvs (0x9000, см.
partitions.csv прошивки).
"""

from __future__ import annotations

import struct
import zlib
from dataclasses import dataclass
from typing import Iterable

NVS_PAGE_SIZE = 4096
NVS_ENTRY_SIZE = 32
NVS_ENTRY_COUNT = 126  # слотов на страницу
NVS_HEADER_SIZE = 32
NVS_BITMAP_OFFSET = 32
NVS_FIRST_ENTRY_OFFSET = 64

# Коды типов (nvs_types.hpp / nvs_partition_gen.py)
TYPE_U8 = 0x01
TYPE_I8 = 0x11
TYPE_U16 = 0x02
TYPE_I16 = 0x12
TYPE_U32 = 0x04
TYPE_I32 = 0x14
TYPE_U64 = 0x08
TYPE_I64 = 0x18
TYPE_SZ = 0x21  # строка (NUL-терминированная)

# Состояния страницы
STATE_UNINITIALIZED = 0xFFFFFFFF
STATE_ACTIVE = 0xFFFFFFFE
STATE_FULL = 0xFFFFFFFC

NVS_VERSION = 0xFE
CHUNK_ANY = 0xFF

_TYPE_BY_ENCODING = {
    "u8": TYPE_U8, "i8": TYPE_I8,
    "u16": TYPE_U16, "i16": TYPE_I16,
    "u32": TYPE_U32, "i32": TYPE_I32,
    "u64": TYPE_U64, "i64": TYPE_I64,
    "string": TYPE_SZ,
}
_ENCODING_BY_TYPE = {v: k for k, v in _TYPE_BY_ENCODING.items()}
_PACK_BY_ENCODING = {
    "u8": "<B", "i8": "<b", "u16": "<H", "i16": "<h",
    "u32": "<I", "i32": "<i", "u64": "<Q", "i64": "<q",
}
_PRIMITIVE_ENCODINGS = {"u8", "i8", "u16", "i16", "u32", "i32", "u64", "i64"}


class NvsError(Exception):
    """Ошибка формата/построения образа NVS."""


def _crc(data: bytes) -> int:
    """CRC32 в соглашении NVS: zlib.crc32(data, 0xFFFFFFFF)."""
    return zlib.crc32(data, 0xFFFFFFFF) & 0xFFFFFFFF


def _entry_crc(entry: bytes) -> int:
    """CRC записи: по байтам [0:4] и [8:32] (см. Item::calculateCrc32)."""
    assert len(entry) == NVS_ENTRY_SIZE
    return _crc(entry[0:4] + entry[8:32])


@dataclass(frozen=True)
class NvsItem:
    """Прочитанная из образа запись."""
    namespace: str
    key: str
    nvs_type: str          # 'string', 'u8', 'i8', 'u16', 'i16', 'u32', 'i32', 'u64', 'i64'
    value: object          # str или int

    @property
    def is_string(self) -> bool:
        return self.nvs_type == "string"


class _Page:
    """Одна страница образа (4096 байт) + курсор записи."""

    def __init__(self, seq: int):
        self.buf = bytearray(b"\xff" * NVS_PAGE_SIZE)
        self.seq = seq
        self.entry_num = 0
        struct.pack_into("<I", self.buf, 0, STATE_ACTIVE)
        struct.pack_into("<I", self.buf, 4, seq)
        self.buf[8] = NVS_VERSION
        self._write_header_crc()

    def _write_header_crc(self) -> None:
        struct.pack_into("<I", self.buf, 28, _crc(self.buf[4:28]))

    def _write_bitmap_slot(self, slot: int) -> None:
        bitnum = slot * 2
        byte_idx = bitnum // 8
        bit_offset = bitnum & 7
        self.buf[NVS_BITMAP_OFFSET + byte_idx] &= ~(1 << bit_offset) & 0xFF

    def _write_raw(self, data: bytes, slots: int) -> None:
        off = NVS_FIRST_ENTRY_OFFSET + NVS_ENTRY_SIZE * self.entry_num
        self.buf[off:off + len(data)] = data
        for _ in range(slots):
            self._write_bitmap_slot(self.entry_num)
            self.entry_num += 1

    def write_primitive(self, ns_index: int, key: str, encoding: str, value: int) -> None:
        entry = bytearray(b"\xff" * NVS_ENTRY_SIZE)
        entry[0] = ns_index
        entry[1] = _TYPE_BY_ENCODING[encoding]
        entry[2] = 1  # span
        entry[3] = CHUNK_ANY
        key_bytes = key.encode()
        if len(key_bytes) > 15:
            raise NvsError(f"ключ слишком длинный: {key!r}")
        entry[8:24] = key_bytes.ljust(16, b"\x00")  # как nvs_partition_gen: NUL-паддинг
        try:
            struct.pack_into(_PACK_BY_ENCODING[encoding], entry, 24, value)
        except struct.error as e:
            raise NvsError(f"значение {value} не влезает в тип {encoding}: {e}") from e
        struct.pack_into("<I", entry, 4, _entry_crc(entry))
        self._write_raw(bytes(entry), 1)

    def write_string(self, ns_index: int, key: str, value: str) -> None:
        key_bytes = key.encode()
        if len(key_bytes) > 15:
            raise NvsError(f"ключ слишком длинный: {key!r}")
        data = value.encode() + b"\x00"
        data_slots = (len(data) + 31) & ~31
        data_slots //= NVS_ENTRY_SIZE
        span = data_slots + 1
        entry = bytearray(b"\xff" * NVS_ENTRY_SIZE)
        entry[0] = ns_index
        entry[1] = TYPE_SZ
        entry[2] = span
        entry[3] = CHUNK_ANY
        entry[8:24] = key_bytes.ljust(16, b"\x00")
        struct.pack_into("<H", entry, 24, len(data))
        struct.pack_into("<I", entry, 28, _crc(data))
        struct.pack_into("<I", entry, 4, _entry_crc(entry))
        self._write_raw(bytes(entry) + data, span)

    def slots_needed(self, encoding: str, value: object) -> int:
        if encoding == "string":
            datalen = len(str(value).encode()) + 1
            return 1 + ((datalen + 31) & ~31) // NVS_ENTRY_SIZE
        return 1

    def mark_full(self) -> None:
        state = struct.unpack("<I", self.buf[0:4])[0]
        if state == STATE_ACTIVE:
            struct.pack_into("<I", self.buf, 0, STATE_FULL)
            self._write_header_crc()


class _Builder:
    """Постраничная сборка образа (повторяет логику nvs_partition_gen)."""

    def __init__(self, total_pages: int):
        self.total_pages = total_pages
        self.pages: list[_Page] = []
        self._new_page()

    @property
    def cur(self) -> _Page:
        return self.pages[-1]

    def _new_page(self) -> None:
        if len(self.pages) >= self.total_pages:
            raise NvsError("данные не влезают в образ — увеличьте size")
        if self.pages:
            self.cur.mark_full()
        self.pages.append(_Page(seq=len(self.pages)))

    def _place(self, need: int, write, is_string: bool = False) -> None:
        """Разместить запись (need слотов) на текущей странице или на новой.

        Правило nvs_partition_gen: строка занимает страницу не полностью
        (entry_num + span >= 126 → новая страница), примитив может занять
        последний слот.
        """
        if need > NVS_ENTRY_COUNT:
            raise NvsError("запись не влезает в одну страницу")
        free_after = NVS_ENTRY_COUNT - self.cur.entry_num
        fits = need < free_after + (0 if is_string else 1)
        if not fits:
            self._new_page()
        write()

    def add_namespace(self, name: str) -> int:
        ns_index = 1
        self._place(1, lambda: self.cur.write_primitive(0, name, "u8", ns_index))
        return ns_index

    def add_item(self, ns_index: int, key: str, value: object, encoding: str) -> None:
        encoding = encoding.lower()
        if encoding not in _TYPE_BY_ENCODING:
            raise NvsError(f"неизвестная кодировка {encoding!r} для {key!r}")
        if encoding == "string":
            value = str(value)
            need = self.cur.slots_needed(encoding, value)
            self._place(need, lambda: self.cur.write_string(ns_index, key, value),
                        is_string=True)
        else:
            self._place(1, lambda: self.cur.write_primitive(ns_index, key, encoding, int(value)))

    def finalize(self) -> bytes:
        # Дозаполняем образ страницами с заголовками (как nvs_partition_gen):
        # страницы с данными и пустые — с заголовками FULL, последняя страница
        # остаётся стёртой (0xFF) — как reserved-страница у генератора.
        while len(self.pages) < self.total_pages - 1:
            self._new_page()
        if len(self.pages) < self.total_pages:
            self.cur.mark_full()  # после этой страницы есть стёртая
        out = bytearray()
        for p in self.pages:
            out += p.buf
        # последняя страница остаётся стёртой (0xFF)
        out += b"\xff" * (self.total_pages * NVS_PAGE_SIZE - len(out))
        return bytes(out)


def build_image(items: Iterable[tuple], size: int = 0x6000,
                namespace: str = "settings") -> bytes:
    """Собрать образ NVS.

    items: итерабельное (key, value, encoding); encoding: 'string','u8',...'i64'.
    size: точный размер образа (равен размеру раздела nvs, 0x6000).
    namespace: имя пространства имён (у DroneBridge — 'settings').

    Структура страниц повторяет nvs_partition_gen: страницы с данными помечены
    FULL (кроме случая единственной страницы), последняя страница образа остаётся
    стёртой (0xFF) — NVS инициализирует её при первой записи.
    """
    if size <= 0 or size % NVS_PAGE_SIZE != 0:
        raise NvsError(f"size должен быть кратен {NVS_PAGE_SIZE}: {size}")
    builder = _Builder(size // NVS_PAGE_SIZE)
    ns_index = builder.add_namespace(namespace)
    for key, value, encoding in items:
        builder.add_item(ns_index, key, value, encoding)
    return builder.finalize()


def parse_image(data: bytes, verify: bool = True) -> list[NvsItem]:
    """Распарсить образ NVS в список записей.

    verify=True — проверять CRC заголовков и записей (ошибка → NvsError).
    Страницы без заголовка (0xFF) пропускаются. Возвращает элементы в порядке
    записи; пространства имён разворачиваются по именам.
    """
    if len(data) == 0 or len(data) % NVS_PAGE_SIZE != 0:
        raise NvsError(f"размер образа не кратен {NVS_PAGE_SIZE}: {len(data)}")
    items: list[NvsItem] = []
    for page_idx in range(len(data) // NVS_PAGE_SIZE):
        page = data[page_idx * NVS_PAGE_SIZE:(page_idx + 1) * NVS_PAGE_SIZE]
        state = struct.unpack("<I", page[0:4])[0]
        if state == STATE_UNINITIALIZED:
            continue
        if verify:
            stored = struct.unpack("<I", page[28:32])[0]
            if stored != _crc(page[4:28]):
                raise NvsError(f"страница {page_idx}: crc заголовка не сходится")
        ns_names: dict[int, str] = {}
        bitmap = page[NVS_BITMAP_OFFSET:NVS_BITMAP_OFFSET + 32]
        slot = 0
        while slot < NVS_ENTRY_COUNT:
            bitnum = slot * 2
            if bitmap[bitnum // 8] & (1 << (bitnum & 7)):
                slot += 1  # слот не записан
                continue
            off = NVS_FIRST_ENTRY_OFFSET + NVS_ENTRY_SIZE * slot
            entry = page[off:off + NVS_ENTRY_SIZE]
            ns_index, nvs_type, span, _chunk = entry[0], entry[1], entry[2], entry[3]
            if span == 0:
                raise NvsError(f"страница {page_idx}, слот {slot}: span=0")
            if verify:
                if struct.unpack("<I", entry[4:8])[0] != _entry_crc(entry):
                    raise NvsError(f"страница {page_idx}, слот {slot}: crc записи не сходится")
            key = entry[8:24].split(b"\x00")[0].decode(errors="replace")
            if nvs_type in _ENCODING_BY_TYPE and nvs_type != TYPE_SZ:
                encoding = _ENCODING_BY_TYPE[nvs_type]
                value = struct.unpack(_PACK_BY_ENCODING[encoding], entry[24:24 + struct.calcsize(_PACK_BY_ENCODING[encoding])])[0]
                if ns_index == 0:
                    ns_names[value] = key
                else:
                    items.append(NvsItem(ns_names.get(ns_index, f"ns{ns_index}"), key, encoding, value))
            elif nvs_type == TYPE_SZ:
                datalen = struct.unpack("<H", entry[24:26])[0]
                payload = page[off + NVS_ENTRY_SIZE: off + NVS_ENTRY_SIZE * span]
                payload = payload[:datalen]
                if verify:
                    if struct.unpack("<I", entry[28:32])[0] != _crc(payload):
                        raise NvsError(f"страница {page_idx}, слот {slot}: crc строки не сходится")
                text = payload.split(b"\x00")[0].decode(errors="replace")
                items.append(NvsItem(ns_names.get(ns_index, f"ns{ns_index}"), key, "string", text))
            else:
                # BLOB и прочее — не используется в settings, пропускаем
                pass
            slot += span
    return items
