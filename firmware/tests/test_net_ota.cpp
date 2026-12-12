// Тесты blimpnet: перенос файлов / OTA (net_ota.hpp) — payload FILE_*,
// crc32, накопитель образа (порядок чанков, лимиты, итоговая проверка).

#include "test_framework.hpp"

#include "core/net/net.hpp"

#include <cstring>

using namespace blimp::net;

namespace {

// Эталон: zlib.crc32("123456789") == 0xCBF43926.
constexpr uint32_t kCrc32Vector = 0xCBF43926u;

// «Образ»: детерминированный буфер, режется на чанки разной длины.
constexpr size_t kImageSize = 5000;  // >= kMinImage (4 КБ)
uint8_t g_image[kImageSize];

uint32_t image_crc()
{
    return crc32_update(0, g_image, sizeof g_image);
}

void fill_image()
{
    for (size_t i = 0; i < kImageSize; ++i) {
        g_image[i] = static_cast<uint8_t>(i * 31 + 7);
    }
}

}  // namespace

TEST(ota_crc32_vectors)
{
    const uint8_t digits[] = "123456789";
    CHECK(crc32_update(0, digits, 9) == kCrc32Vector);
    // Инкрементальность: кусками тот же результат.
    uint32_t crc = crc32_update(0, digits, 4);
    crc = crc32_update(crc, digits + 4, 5);
    CHECK(crc == kCrc32Vector);
    CHECK(crc32_update(0, nullptr, 0) == 0);
}

TEST(ota_payload_roundtrip)
{
    uint8_t buf[kMaxPayload];

    CHECK(make_file_start(buf, sizeof buf, 0x123456, 0x89ABCDEF) == kFileStartLen);
    uint32_t size = 0, crc = 0;
    CHECK(parse_file_start(buf, kFileStartLen, size, crc));
    CHECK(size == 0x123456);
    CHECK(crc == 0x89ABCDEF);

    const uint8_t data[] = {1, 2, 3, 4, 5};
    CHECK(make_file_chunk(buf, sizeof buf, 0x1000, data, sizeof data) == 9);
    uint32_t offset = 0;
    const uint8_t *payload = nullptr;
    size_t payload_len = 0;
    CHECK(parse_file_chunk(buf, 9, offset, payload, payload_len));
    CHECK(offset == 0x1000);
    CHECK(payload_len == sizeof data);
    CHECK(std::memcmp(payload, data, sizeof data) == 0);

    CHECK(make_file_status(buf, sizeof buf, 2, 0xABCDEF01) == 5);
    uint8_t status = 9;
    uint32_t written = 0;
    CHECK(parse_file_status(buf, 5, status, written));
    CHECK(status == 2);
    CHECK(written == 0xABCDEF01);

    // Битые входы.
    CHECK(!parse_file_start(buf, 3, size, crc));
    uint8_t bad[kFileStartLen] = {9, 0, 0, 0, 0, 0, 0, 0, 0};
    CHECK(!parse_file_start(bad, sizeof bad, size, crc));
    CHECK(make_file_chunk(buf, sizeof buf, 0, data, 0) == 0);
    CHECK(make_file_chunk(buf, sizeof buf, 0, data, kMaxPayload) == 0);
    CHECK(!parse_file_chunk(buf, 4, offset, payload, payload_len));
}

TEST(ota_accumulator_happy_path)
{
    fill_image();
    OtaAccumulator acc;
    CHECK(acc.start(kImageSize, image_crc()) == OtaAccumulator::Status::Ok);
    CHECK(acc.active());

    // Чанки разной длины, строго по offset.
    uint32_t offset = 0;
    size_t chunk = 235;
    while (offset < kImageSize) {
        const size_t len = chunk < kImageSize - offset ? chunk : kImageSize - offset;
        CHECK(acc.chunk(offset, g_image + offset, len) == OtaAccumulator::Status::Ok);
        offset += len;
        chunk = chunk == 235 ? 100 : 235;
    }
    CHECK(acc.written() == kImageSize);
    CHECK(acc.end() == OtaAccumulator::Status::Ok);
    CHECK(!acc.active());
}

TEST(ota_accumulator_errors)
{
    fill_image();
    OtaAccumulator acc;

    // Чанк без START.
    CHECK(acc.chunk(0, g_image, 10) == OtaAccumulator::Status::ErrState);
    // END без START.
    CHECK(acc.end() == OtaAccumulator::Status::ErrState);

    // Размер вне лимитов.
    CHECK(acc.start(10, 0) == OtaAccumulator::Status::ErrSize);
    CHECK(acc.start(0xFFFFFFFF, 0) == OtaAccumulator::Status::ErrSize);

    // Двойной START.
    CHECK(acc.start(kImageSize, image_crc()) == OtaAccumulator::Status::Ok);
    CHECK(acc.start(kImageSize, image_crc()) == OtaAccumulator::Status::ErrBusy);

    // Не по порядку.
    CHECK(acc.chunk(100, g_image, 10) == OtaAccumulator::Status::ErrOffset);

    // Превышение образа.
    OtaAccumulator acc2;
    CHECK(acc2.start(kImageSize, 0) == OtaAccumulator::Status::Ok);
    CHECK(acc2.chunk(0, g_image, 3000) == OtaAccumulator::Status::Ok);
    CHECK(acc2.chunk(3000, g_image, 3000) == OtaAccumulator::Status::ErrSize);

    // Неполный образ на END.
    OtaAccumulator acc3;
    CHECK(acc3.start(kImageSize, image_crc()) == OtaAccumulator::Status::Ok);
    CHECK(acc3.chunk(0, g_image, 100) == OtaAccumulator::Status::Ok);
    CHECK(acc3.end() == OtaAccumulator::Status::ErrSize);

    // Плохая контрольная сумма.
    OtaAccumulator acc4;
    CHECK(acc4.start(kImageSize, image_crc() ^ 1) == OtaAccumulator::Status::Ok);
    uint32_t off = 0;
    while (off < kImageSize) {
        const size_t len = kImageSize - off > 235 ? 235 : kImageSize - off;
        acc4.chunk(off, g_image + off, len);
        off += len;
    }
    CHECK(acc4.end() == OtaAccumulator::Status::ErrCrc);

    // abort сбрасывает.
    acc.abort();
    CHECK(!acc.active());
    CHECK(acc.chunk(0, g_image, 10) == OtaAccumulator::Status::ErrState);
}

TEST(ota_accumulator_retransmit_idempotent)
{
    // Восстановление прогресса (issue #22): клиент повторяет чанк с НОВЫМ
    // seq после потери ответа-прогресса; приёмник не пишет повторно и не
    // рвёт сессию, а отвечает текущим written.
    fill_image();
    OtaAccumulator acc;
    CHECK(acc.start(kImageSize, image_crc()) == OtaAccumulator::Status::Ok);

    CHECK(acc.chunk(0, g_image, 235) == OtaAccumulator::Status::Ok);
    CHECK(acc.written() == 235);

    // Повтор уже записанного чанка — без записи (crc не портится).
    CHECK(acc.chunk(0, g_image, 235) == OtaAccumulator::Status::Duplicate);
    CHECK(acc.written() == 235);
    CHECK(acc.crc() == crc32_update(0, g_image, 235));

    // Частичное перекрытие (чужая сегментация) — ошибка отступа.
    CHECK(acc.chunk(100, g_image + 100, 235) == OtaAccumulator::Status::ErrOffset);
    CHECK(acc.written() == 235);

    // Дырка (чанк впереди written) — ошибка отступа, сессия жива.
    CHECK(acc.chunk(470, g_image + 470, 235) == OtaAccumulator::Status::ErrOffset);
    CHECK(acc.written() == 235);

    // Продолжение с правильного отступа — обычный приём.
    CHECK(acc.chunk(235, g_image + 235, 235) == OtaAccumulator::Status::Ok);
    CHECK(acc.written() == 470);
    // Повтор первого чанка после продвижения — Duplicate.
    CHECK(acc.chunk(235, g_image + 235, 235) == OtaAccumulator::Status::Duplicate);
    CHECK(acc.written() == 470);
    CHECK(acc.chunk(0, g_image, 235) == OtaAccumulator::Status::Duplicate);
    CHECK(acc.written() == 470);
}

TEST(ota_accumulator_end_idempotent)
{
    // Повторный END (клиент не получил ответ-статус) — ТОТ ЖЕ результат,
    // а не ErrState (иначе повтор END выглядит как отказ образа).
    fill_image();
    OtaAccumulator acc;
    CHECK(acc.start(kImageSize, image_crc()) == OtaAccumulator::Status::Ok);
    CHECK(acc.chunk(0, g_image, 100) == OtaAccumulator::Status::Ok);
    CHECK(acc.end() == OtaAccumulator::Status::ErrSize);   // неполный образ
    CHECK(acc.end() == OtaAccumulator::Status::ErrSize);   // повтор — тот же
    CHECK(!acc.active());
    CHECK(acc.chunk(100, g_image + 100, 10) == OtaAccumulator::Status::ErrState);

    // Новая сессия после END — работает (ended_ сбрасывается).
    OtaAccumulator acc2;
    CHECK(acc2.start(kImageSize, image_crc() ^ 1) == OtaAccumulator::Status::Ok);
    uint32_t off = 0;
    while (off < kImageSize) {
        const size_t len = kImageSize - off > 235 ? 235 : kImageSize - off;
        acc2.chunk(off, g_image + off, len);
        off += len;
    }
    CHECK(acc2.end() == OtaAccumulator::Status::ErrCrc);
    CHECK(acc2.end() == OtaAccumulator::Status::ErrCrc);   // повтор — тот же

    // END без START — ErrState; abort сбрасывает кэш END.
    OtaAccumulator acc3;
    CHECK(acc3.end() == OtaAccumulator::Status::ErrState);
    CHECK(acc3.start(kImageSize, image_crc()) == OtaAccumulator::Status::Ok);
    CHECK(acc3.chunk(0, g_image, 100) == OtaAccumulator::Status::Ok);
    CHECK(acc3.end() == OtaAccumulator::Status::ErrSize);
    acc3.abort();
    CHECK(acc3.end() == OtaAccumulator::Status::ErrState);
}

int main()
{
    return testfw::run_all();
}
