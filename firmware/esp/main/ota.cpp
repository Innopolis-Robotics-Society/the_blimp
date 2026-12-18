// OTA-приём по blimpnet (см. ota.hpp).

#include "ota.hpp"

#include <cstring>

#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "core/net/net_ota.hpp"
#include "task_queue.hpp"
#include "util_time.hpp"

namespace blimp::node {

namespace {

constexpr const char *kTag = "ota";

using blimp::net::kMaxPayload;
using blimp::net::kMsgFileChunk;
using blimp::net::kMsgFileEnd;
using blimp::net::kMsgFileStart;
using blimp::net::OtaAccumulator;
using blimp::net::make_file_status;
using blimp::net::parse_file_chunk;
using blimp::net::parse_file_start;

// Статусы ответа — значения Status из net_ota.hpp.
using Status = OtaAccumulator::Status;

blimp::net::Router *g_router = nullptr;

// Состояние приёма — ТОЛЬКО ota-задача.
OtaAccumulator g_acc;
esp_ota_handle_t g_ota_handle = 0;
bool g_handle_valid = false;
bool g_error_reported = false;  // об ошибке — ОДИН ответ, не спам каждый чанк
uint32_t g_last_activity_ms = 0;

// Кэш ответа FILE_END: клиент повторяет END, если не получил ответ (потеря
// обратного кадра — issue #22). Повтор END отвечает ТЕМ ЖЕ статусом, а не
// ошибкой; тот же кэш — ответ на запоздалые повторы чанков завершённой
// сессии (ревью MAJOR-2: ErrState на провод не уходит).
bool g_end_done = false;
uint8_t g_end_status = 0;
uint32_t g_end_written = 0;
bool g_reboot_pending = false;  // образ принят — ждём тишины повторов
uint32_t g_last_end_ms = 0;     // последний обмен завершённой сессии

// Тишина повторов клиента перед ребутом (а не фиксированная пауза): пока
// клиент стучится повторами END/чанков, кэш жив и отвечает — ребут только
// когда повторы стихли (ревью MAJOR-2: повтор, упавший в свежую сессию
// после ребута, раньше давал ложный отказ «образ отвергнут»).
constexpr uint32_t kRebootDelayMs = 2000;

// Очередь сообщений (SPSC: deliver-колбэки -> ota-задача).
struct Item {
    uint16_t src = 0;
    uint8_t type = 0;
    uint8_t len = 0;
    uint8_t data[kMaxPayload] = {};
};
TaskQueue<Item, 16> g_queue;  // запас: потеря ACK'нутого чанка фатальна

// Ответ FILE_END-статусом — ЛУЧШЕ-EFFORT (без need_ack): статус и так
// дублирует смысл (клиент ждёт его отдельно), а need_ack на ответах забивал
// kMaxPending неACK'нутыми ретрансмиссиями и душил радио-очередь.
// Прогресс отвечает на КАЖДЫЙ повтор чанка (см. handle_chunk): потерянный
// обратный кадр восстанавливается повтором запроса (issue #22).
void respond(uint16_t dst, uint8_t status, uint32_t written)
{
    if (g_router == nullptr) {
        return;
    }
    uint8_t payload[8];
    const size_t n = make_file_status(payload, sizeof payload, status, written);
    if (n > 0) {
        g_router->send(dst, kMsgFileEnd, payload, n, false);
    }
}

// Ответ на FILE_END с кэшем (повтор END — тем же статусом).
void respond_end(uint16_t src, uint8_t status, uint32_t written)
{
    g_end_done = true;
    g_end_status = status;
    g_end_written = written;
    g_last_end_ms = now_ms();
    respond(src, status, written);
}

void cleanup_ota()
{
    if (g_handle_valid) {
        esp_ota_abort(g_ota_handle);
        g_handle_valid = false;
    }
    g_acc.abort();
}

// Ответ об ошибке приёма — один раз за сессию (дальше молчим до нового
// START): иначе каждый последующий чанк порождал ответ-спам, глушивший эфир.
void report_error(uint16_t src, uint8_t status, uint32_t written)
{
    cleanup_ota();
    if (!g_error_reported) {
        g_error_reported = true;
        respond(src, status, written);
    }
}

// FILE_START: стирание слота — секунды, но это ota-задача.
void handle_start(uint16_t src, const uint8_t *data, size_t len)
{
    if (g_reboot_pending) {
        // Образ принят, узел ждёт ребут: новую сессию НЕ принимаем и НЕ
        // молчим (молчание + кэш давали ложный успех повторного запуска —
        // ревью-fix1 MAJOR-1), а отвечаем явным отказом. Клиент поднимает
        // «приёмник отверг данные: статус 1».
        respond(src, static_cast<uint8_t>(Status::ErrBusy), 0);
        return;
    }
    uint32_t size = 0;
    uint32_t crc = 0;
    if (!parse_file_start(data, len, size, crc)) {
        respond(src, static_cast<uint8_t>(Status::ErrSize), 0);
        return;
    }
    if (g_acc.active()) {
        cleanup_ota();  // предыдущий приём оборван — начинаем заново
    }
    Status st = g_acc.start(size, crc);
    if (st != Status::Ok) {
        respond(src, static_cast<uint8_t>(st), 0);
        return;
    }
    g_error_reported = false;
    g_end_done = false;  // новая сессия — кэш END не актуален

    const esp_partition_t *part = esp_ota_get_next_update_partition(nullptr);
    if (part == nullptr) {
        ESP_LOGE(kTag, "нет OTA-слота");
        g_acc.abort();
        respond(src, static_cast<uint8_t>(Status::ErrSize), 0);
        return;
    }
    if (esp_ota_begin(part, size, &g_ota_handle) != ESP_OK) {
        ESP_LOGE(kTag, "esp_ota_begin failed");
        g_acc.abort();
        respond(src, static_cast<uint8_t>(Status::ErrSize), 0);
        return;
    }
    g_handle_valid = true;
    g_last_activity_ms = now_ms();  // иначе таймаут «тишины» сработает мгновенно
    ESP_LOGI(kTag, "приём образа: %u Б, слот %s", static_cast<unsigned>(size),
             part->label);}

// FILE_CHUNK: строго по offset; ошибка — аварийный конец (ответ сразу).
// Повтор уже записанного чанка (ретрансмиссия клиента после потери
// ответа-прогресса — issue #22) — НЕ ошибка: не пишем повторно, отвечаем
// ТЕКУЩИМ ПРОГРЕССОМ (written). То же при дырке (offset > written):
// клиент ресинхронизируется по written и повторяет с места обрыва.
void handle_chunk(uint16_t src, const uint8_t *data, size_t len)
{
    uint32_t offset = 0;
    const uint8_t *payload = nullptr;
    size_t payload_len = 0;
    if (!parse_file_chunk(data, len, offset, payload, payload_len)) {
        return;
    }
    const Status st = g_acc.chunk(offset, payload, payload_len);
    if (st == Status::Duplicate || st == Status::ErrOffset) {
        respond(src, static_cast<uint8_t>(Status::Ok), g_acc.written());
        g_last_activity_ms = now_ms();
        return;
    }
    if (st == Status::ErrState) {
        // Вне сессии (запоздалый повтор после END/сбоя/ребута): ErrState на
        // провод не уходим (иначе клиент примет его за отказ — ревью MAJOR-2),
        // но и кэшем НЕ отвечаем: чанк чужой/новой сессии неотличим от
        // повтора завершённой, а ответ кэшем — ложный прогресс (ревью-fix1
        // MAJOR-1). Молчим: честный тишина/таймаут у клиента.
        return;
    }
    if (st != Status::Ok) {
        ESP_LOGE(kTag, "чанк %u: ошибка %u", static_cast<unsigned>(offset),
                 static_cast<unsigned>(st));
        report_error(src, static_cast<uint8_t>(st), g_acc.written());
        return;
    }
    esp_err_t werr = ESP_OK;
    if (!g_handle_valid) {
        werr = ESP_ERR_INVALID_STATE;
    } else {
        werr = esp_ota_write(g_ota_handle, payload, payload_len);
    }
    if (werr != ESP_OK) {
        ESP_LOGE(kTag, "esp_ota_write failed: %s (len=%u, off=%u)",
                 esp_err_to_name(werr), static_cast<unsigned>(payload_len),
                 static_cast<unsigned>(offset));
        report_error(src, static_cast<uint8_t>(Status::ErrSize),
                     g_acc.written());
        return;
    }
    // ПРОГРЕСС после каждого чанка — клиент двигает окно по нему (а не по ACK
    // ядра). Обратный трафик мал (15 Б против 252 Б чанка).
    respond(src, static_cast<uint8_t>(Status::Ok), g_acc.written());
    g_last_activity_ms = now_ms();
}

// FILE_END: проверка crc/полноты + esp_ota_end; успех — переключение загрузки
// (ребут — после тишины повторов, см. ota_task). Повтор END (клиент не получил
// ответ) — ответ КЭШЕМ тем же статусом.
void handle_end(uint16_t src)
{
    if (g_end_done) {
        respond(src, g_end_status, g_end_written);
        g_last_end_ms = now_ms();
        return;
    }
    const uint32_t written = g_acc.written();
    const Status st = g_acc.end();
    if (st == Status::ErrState) {
        // END вне сессии (повтор после ребута/чужой обмен): молчим — клиент
        // даст честное «нет FILE_END-статуса», а не ложный отказ
        // «образ отвергнут» (ревью MAJOR-2).
        return;
    }
    if (st != Status::Ok || !g_handle_valid ||
        esp_ota_end(g_ota_handle) != ESP_OK) {
        ESP_LOGW(kTag, "образ отвергнут: %u", static_cast<unsigned>(st));
        g_handle_valid = false;
        respond_end(src, static_cast<uint8_t>(st == Status::Ok ? Status::ErrCrc : st),
                    written);
        return;
    }
    g_handle_valid = false;

    const esp_partition_t *part = esp_ota_get_next_update_partition(nullptr);
    if (part == nullptr ||
        esp_ota_set_boot_partition(part) != ESP_OK) {
        ESP_LOGE(kTag, "переключение загрузки не удалось");
        respond_end(src, static_cast<uint8_t>(Status::ErrSize), written);
        return;
    }
    ESP_LOGI(kTag, "образ принят (%u Б), загрузка со следующего старта",
             static_cast<unsigned>(written));
    respond_end(src, static_cast<uint8_t>(Status::Ok), written);
    g_reboot_pending = true;  // ребут — после тишины повторов (ota_task)
}

void ota_task(void *)
{
    for (;;) {
        Item item;
        if (!g_queue.pop(item)) {
            // Образ принят — ребут после тишины повторов клиента (кэш
            // ответа жив, пока клиент стучится — см. handle_end).
            if (g_reboot_pending &&
                now_ms() - g_last_end_ms >= kRebootDelayMs) {
                esp_restart();
            }
            // Таймаут оборванного приёма: чанки перестали идти.
            if (g_acc.active() && now_ms() - g_last_activity_ms > 30000) {
                ESP_LOGW(kTag, "приём оборван (тишина 30 с) — сброс");
                cleanup_ota();
            }
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        switch (item.type) {
        case kMsgFileStart:
            handle_start(item.src, item.data, item.len);
            break;
        case kMsgFileChunk:
            handle_chunk(item.src, item.data, item.len);
            break;
        case kMsgFileEnd:
            handle_end(item.src);
            break;
        default:
            break;
        }
    }
}

}  // namespace

void ota_init(blimp::net::Router *router)
{
    g_router = router;
    xTaskCreate(&ota_task, "blimp_ota", 6144, nullptr, 4, nullptr);
    ESP_LOGI(kTag, "up: OTA-приём включён");
}

void ota_on_message(const blimp::net::Message &msg)
{
    // FILE_END с данными — это ОТВЕТ-статус (нам ответили), не запрос.
    if (msg.type == blimp::net::kMsgFileEnd && msg.len != 0) {
        return;
    }
    if (msg.len > kMaxPayload) {
        return;
    }
    Item slot;
    slot.src = msg.src;
    slot.type = msg.type;
    slot.len = static_cast<uint8_t>(msg.len);
    std::memcpy(slot.data, msg.data, msg.len);
    if (!g_queue.push(slot)) {
        // очередь полна: кадр уже ACK'нут ядром, но мы его теряем —
        // итоговая проверка crc32 не даст переключить битый образ.
        ESP_LOGW(kTag, "очередь полна — чанк потерян");
    }
}

bool ota_busy()
{
    return g_acc.active();
}

}  // namespace blimp::node
