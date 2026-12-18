// USB CDC ACM (Virtual COM Port) поверх USB OTG FS + HAL PCD. См. usb_cdc_stm32.hpp.

#include "drivers/usb_cdc_stm32.hpp"

#include "board/board.hpp"
#include "blimp_config.h"

#include <cstring>

namespace {

// Реестр: колбэки HAL приходят в глобальные функции (см. внизу файла).
blimp::drivers::UsbCdc *g_usb = nullptr;

// Счётчик диагностики USB (board::g_usb_diag): насыщающийся байт (до 255)
// в слове word, байт номер byte_index (0..3). Пишется в контексте прерывания.
void diag_bump(volatile uint32_t &word, uint32_t byte_index)
{
    const uint32_t shift = 8U * byte_index;
    const uint32_t v = (word >> shift) & 0xFFU;
    if (v < 0xFFU) {
        word = (word & ~(0xFFU << shift)) | ((v + 1U) << shift);
    }
}

/* ==================== Дескрипторы ==================== */

// Конечные точки: EP0 control; EP1 OUT/IN — bulk (данные CDC);
// EP2 IN — interrupt (уведомления CDC, не используются, но по спеке ACM).
// Уведомления — на EP2, а не EP3: у OTG_FS своя TX-FIFO на каждую IN-точку,
// и HAL рекомендует держать используемые IN-точки подряд (EP1, EP2), иначе
// FIFO неиспользуемой точки съедает/портит память FIFO (SetTxFiFo(n) пишет
// DIEPTXF[n-1], точке EP3 без явного SetTxFiFo досталась бы FIFO нулевого
// размера).
constexpr uint8_t kEpDataOut = 0x01;
constexpr uint8_t kEpDataIn = 0x81;
constexpr uint8_t kEpNotifIn = 0x82;
constexpr uint8_t kEp0Mps = 64;

// Device descriptor (CDC ACM: класс задаётся на уровне интерфейса).
const uint8_t kDeviceDesc[] = {
    18,     // bLength
    1,      // bDescriptorType = DEVICE
    0x00, 0x02,  // bcdUSB 2.00
    2,      // bDeviceClass = CDC
    0,      // bDeviceSubClass
    0,      // bDeviceProtocol
    64,     // bMaxPacketSize0
    static_cast<uint8_t>(BLIMP_USB_VID & 0xFF), static_cast<uint8_t>(BLIMP_USB_VID >> 8),
    static_cast<uint8_t>(BLIMP_USB_PID & 0xFF), static_cast<uint8_t>(BLIMP_USB_PID >> 8),
    0x00, 0x01,  // bcdDevice 1.00
    1,      // iManufacturer
    2,      // iProduct
    3,      // iSerialNumber
    1,      // bNumConfigurations
};

// Configuration descriptor (весь набор, 67 байт): comm-интерфейс (CDC ACM)
// + data-интерфейс (bulk IN/OUT).
const uint8_t kConfigDesc[] = {
    // Configuration (9)
    9, 2, 67, 0, 2, 1, 0, 0x80, 50,
    // Communication interface (9): if 0, CDC ACM, 1 EP
    9, 4, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    // CDC Header (5): bcdCDC 1.10
    5, 0x24, 0x00, 0x10, 0x01,
    // CDC ACM (4): line coding + send break
    4, 0x24, 0x02, 0x02,
    // CDC Union (5): master if 0, slave if 1
    5, 0x24, 0x06, 0x00, 0x01,
    // CDC Call Management (5): по data-интерфейсу 1
    5, 0x24, 0x01, 0x00, 0x01,
    // Notification endpoint (7): EP2 IN interrupt, 8 байт
    7, 5, kEpNotifIn, 0x03, 8, 0, 10,
    // Data interface (9): if 1, 2 EP, CDC data
    9, 4, 1, 0, 2, 0x0A, 0x00, 0x00, 0,
    // Data EP OUT (7): bulk 64
    7, 5, kEpDataOut, 0x02, 64, 0, 0,
    // Data EP IN (7): bulk 64
    7, 5, kEpDataIn, 0x02, 64, 0, 0,
};

// Строковые дескрипторы: 0 — язык, 1 — производитель, 2 — продукт.
// 3 — серийник (из UID МК) собирается динамически.
const uint8_t kStringLang[] = {4, 3, 0x09, 0x04};
const char kManufacturer[] = "Blimp";
const char kProduct[] = "Blimp FC";

// Серийный номер из 96-битного UID STM32F722 (8 hex-символов).
uint8_t string_serial_len(uint8_t *out)
{
    constexpr uint32_t kUidBase = 0x1FF07A10UL;
    const uint32_t uid = *reinterpret_cast<const uint32_t *>(kUidBase) ^
                         *reinterpret_cast<const uint32_t *>(kUidBase + 4U);
    static const char kHex[] = "0123456789ABCDEF";
    out[0] = 2 + 8 * 2;
    out[1] = 3;  // STRING
    for (size_t i = 0; i < 8; ++i) {
        out[2 + 2 * i] = kHex[(uid >> (4 * (7 - i))) & 0xF];
        out[3 + 2 * i] = 0;
    }
    return out[0];
}

// ASCII -> строковый дескриптор UTF-16LE. Возвращает длину (0 — переполнение).
uint8_t string_from_ascii(uint8_t *out, size_t cap, const char *s)
{
    const size_t n = std::strlen(s);
    const uint8_t total = static_cast<uint8_t>(2 + 2 * n);
    if (total > cap) {
        return 0;
    }
    out[0] = total;
    out[1] = 3;  // STRING
    for (size_t i = 0; i < n; ++i) {
        out[2 + 2 * i] = static_cast<uint8_t>(s[i]);
        out[3 + 2 * i] = 0;
    }
    return total;
}

// Standard/Class request codes и типы дескрипторов (USB 2.0, CDC PSTN 1.2).
constexpr uint8_t kReqGetStatus = 0x00;
constexpr uint8_t kReqClearFeature = 0x01;
constexpr uint8_t kReqSetFeature = 0x03;
constexpr uint8_t kReqSetAddress = 0x05;
constexpr uint8_t kReqGetDescriptor = 0x06;
constexpr uint8_t kReqGetConfiguration = 0x08;
constexpr uint8_t kReqSetConfiguration = 0x09;
constexpr uint8_t kReqGetInterface = 0x0A;
constexpr uint8_t kReqSetInterface = 0x0B;

constexpr uint8_t kReqTypeMask = 0x60;
constexpr uint8_t kReqTypeStandard = 0x00;
constexpr uint8_t kReqTypeClass = 0x20;
constexpr uint8_t kReqRecipientMask = 0x1F;
constexpr uint8_t kReqRecipientEndpoint = 0x02;

constexpr uint8_t kDescDevice = 1;
constexpr uint8_t kDescConfig = 2;
constexpr uint8_t kDescString = 3;

constexpr uint8_t kCdcSetLineCoding = 0x20;
constexpr uint8_t kCdcGetLineCoding = 0x21;
constexpr uint8_t kCdcSetControlLineState = 0x22;
constexpr uint8_t kCdcSendBreak = 0x23;

uint16_t le16(const uint8_t *p)
{
    return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

}  // namespace

namespace blimp::drivers {

bool UsbCdc::init()
{
    g_usb = this;

    __HAL_RCC_USB_OTG_FS_CLK_ENABLE();

    // Явный сброс USB-периферии («грязный» старт после Go-команды ROM-DFU,
    // AN2606): загрузчик оставил OTG_FS настроенным и подключённым (pull-up
    // на D+) — регистры ядра/адрес/FIFO не в reset-состоянии. Сброс возвращает
    // ядро в чистое состояние и ГАСИТ pull-up: хост гарантированно видит
    // disconnect старого (DFU) устройства, а не «тихую» подмену.
    __HAL_RCC_USB_OTG_FS_FORCE_RESET();
    __HAL_RCC_USB_OTG_FS_RELEASE_RESET();

    hpcd_.Instance = USB_OTG_FS;
    hpcd_.Init.dev_endpoints = 4;  // EP0..EP3
    hpcd_.Init.speed = PCD_SPEED_FULL;
    hpcd_.Init.ep0_mps = kEp0Mps;
    hpcd_.Init.phy_itface = PCD_PHY_EMBEDDED;
    hpcd_.Init.Sof_enable = DISABLE;
    hpcd_.Init.low_power_enable = DISABLE;
    hpcd_.Init.lpm_enable = DISABLE;
    hpcd_.Init.battery_charging_enable = DISABLE;
    hpcd_.Init.vbus_sensing_enable = DISABLE;  // без VBUS-сенсора: всегда «подключено»
    hpcd_.Init.use_dedicated_ep1 = DISABLE;
    hpcd_.Init.use_external_vbus = DISABLE;
    if (HAL_PCD_Init(&hpcd_) != HAL_OK) {
        return false;
    }

    // FIFO (слова по 4 байта): RX 128 слов + TX FIFO по номеру IN-точки:
    // EP0 32 + EP1 (bulk) 48 + EP2 (notif) 16 = 224 слов (896 Б) —
    // вписывается в 1.25 КБ RAM OTG_FS (320 слов).
    HAL_PCDEx_SetRxFiFo(&hpcd_, 0x80);
    HAL_PCDEx_SetTxFiFo(&hpcd_, 0, 0x20);
    HAL_PCDEx_SetTxFiFo(&hpcd_, 1, 0x30);
    HAL_PCDEx_SetTxFiFo(&hpcd_, 2, 0x10);

    // EP0 ОБЯЗАТЕЛЬНО открывается через HAL_PCD_EP_Open — как USBD_LL_OpenEP
    // в эталонном ST-стеке (STM32_USB_Device_Library: при сбросе открыты обе
    // ветви EP0). Это выставляет ep->maxpacket = 64 для IN и OUT. Без этого
    // USB_EPStartXfer (ll_usb.c) обрезает ЛЮБУЮ EP0 IN-передачу до 0 байт
    // («if (xfer_len > maxpacket) xfer_len = maxpacket», maxpacket == 0), и
    // хост получает ZLP вместо дескриптора: «Device Descriptor Request
    // Failed» — именно так перечисление падало на Mamba F722.
    HAL_PCD_EP_Open(&hpcd_, 0x00, kEp0Mps, EP_TYPE_CTRL);
    HAL_PCD_EP_Open(&hpcd_, 0x80, kEp0Mps, EP_TYPE_CTRL);

    // Свежая сессия диагностики USB (см. board.hpp, g_usb_diag): счётчики
    // обнуляются здесь, копия в scratch-сектор уедет при СЛЕДУЮЩЕМ старте.
    blimp::board::g_usb_diag[0] = 0x55534201U;  // магия «USB\x01»
    blimp::board::g_usb_diag[1] = 0U;
    blimp::board::g_usb_diag[2] = 0U;

    HAL_NVIC_SetPriority(OTG_FS_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(OTG_FS_IRQn);

    // Пауза в отключённом состоянии перед подключением: HAL_PCD_Init оставил
    // DCTL.SDIS (soft disconnect), HAL_PCD_Start его снимет. Без заметной
    // паузы хост не успевает заметить пропадание старого (DFU) устройства и
    // не начинает перечисление заново — «Blimp FC» тогда не появится никогда.
    constexpr uint32_t kDisconnectDelayMs = BLIMP_USB_DISCONNECT_MS;
    HAL_Delay(kDisconnectDelayMs);

    return HAL_PCD_Start(&hpcd_) == HAL_OK;
}

size_t UsbCdc::write(const uint8_t *data, size_t len)
{
    if (data == nullptr || len == 0) {
        return 0;
    }
    __disable_irq();
    const uint16_t used = static_cast<uint16_t>(tx_tail_ - tx_head_);
    size_t free = kTxRingSize - used;
    __enable_irq();
    if (len > free) {
        tx_dropped_ = tx_dropped_ + static_cast<uint32_t>(len - free);
        len = free;
    }
    for (size_t i = 0; i < len; ++i) {
        tx_ring_[static_cast<uint16_t>(tx_tail_ + i) & (kTxRingSize - 1)] = data[i];
    }
    tx_tail_ = static_cast<uint16_t>(tx_tail_ + len);

    __disable_irq();
    kick_tx_locked();
    __enable_irq();
    return len;
}

size_t UsbCdc::read(uint8_t *out, size_t cap)
{
    if (out == nullptr || cap == 0) {
        return 0;
    }
    const uint16_t used = static_cast<uint16_t>(rx_tail_ - rx_head_);
    size_t n = used;
    if (n > cap) {
        n = cap;
    }
    for (size_t i = 0; i < n; ++i) {
        out[i] = rx_ring_[static_cast<uint16_t>(rx_head_ + i) & (kRxRingSize - 1)];
    }
    rx_head_ = static_cast<uint16_t>(rx_head_ + n);
    return n;
}

void UsbCdc::kick_tx_locked()
{
    if (tx_busy_ || !configured_) {
        return;
    }
    const uint16_t used = static_cast<uint16_t>(tx_tail_ - tx_head_);
    if (used == 0) {
        return;
    }
    size_t chunk = used;
    if (chunk > sizeof(tx_tmp_)) {
        chunk = sizeof(tx_tmp_);
    }
    // Копия в линейный буфер: bulk IN должен жить до конца передачи.
    for (size_t i = 0; i < chunk; ++i) {
        tx_tmp_[i] = tx_ring_[static_cast<uint16_t>(tx_head_ + i) & (kTxRingSize - 1)];
    }
    tx_pending_ = static_cast<uint16_t>(chunk);
    tx_busy_ = true;
    HAL_PCD_EP_Transmit(&hpcd_, kEpDataIn, tx_tmp_, static_cast<uint32_t>(chunk));
}

/* ==================== EP0 ==================== */

void UsbCdc::ep0_start_in(const uint8_t *data, uint16_t total, uint16_t wlength)
{
    if (data != ep0_buf_ && total > 0) {
        if (total > sizeof(ep0_buf_)) {
            total = sizeof(ep0_buf_);
        }
        std::memcpy(ep0_buf_, data, total);
    }
    ep0_len_ = total;
    if (wlength < ep0_len_) {
        ep0_len_ = wlength;
    }
    ep0_pos_ = 0;
    ep0_state_ = Ep0State::DataIn;
    ep0_in_next();
}

void UsbCdc::ep0_in_next()
{
    uint16_t chunk = static_cast<uint16_t>(ep0_len_ - ep0_pos_);
    if (chunk > kEp0Mps) {
        chunk = kEp0Mps;
    }
    HAL_PCD_EP_Transmit(&hpcd_, 0x80, &ep0_buf_[ep0_pos_], chunk);
    ep0_pos_ = static_cast<uint16_t>(ep0_pos_ + chunk);
}

void UsbCdc::ep0_start_out(uint16_t wlength)
{
    ep0_len_ = wlength;
    ep0_pos_ = 0;
    ep0_state_ = Ep0State::DataOut;
    uint16_t chunk = wlength;
    if (chunk > kEp0Mps) {
        chunk = kEp0Mps;
    }
    HAL_PCD_EP_Receive(&hpcd_, 0x00, ep0_buf_, chunk);
}

void UsbCdc::ep0_status_in()
{
    ep0_state_ = Ep0State::StatusIn;
    HAL_PCD_EP_Transmit(&hpcd_, 0x80, nullptr, 0);
}

void UsbCdc::ep0_stall()
{
    diag_bump(blimp::board::g_usb_diag[2], 1U);  // счётчик Stall EP0
    ep0_state_ = Ep0State::Idle;
    // SetStall на EP0 сам переармирует приём SETUP (см. hal_pcd.c).
    HAL_PCD_EP_SetStall(&hpcd_, (ep0_req_type_ & 0x80U) != 0U ? 0x80 : 0x00);
}

void UsbCdc::handle_setup(const uint8_t req[8])
{
    const uint8_t bm = req[0];
    const uint8_t code = req[1];
    const uint16_t value = le16(&req[2]);
    const uint16_t index = le16(&req[4]);
    const uint16_t length = le16(&req[6]);

    ep0_req_type_ = bm;
    ep0_req_ = code;

    const uint8_t type = bm & kReqTypeMask;
    const uint8_t recipient = bm & kReqRecipientMask;

    if (type == kReqTypeStandard) {
        switch (code) {
        case kReqSetAddress:
            HAL_PCD_SetAddress(&hpcd_, static_cast<uint8_t>(value & 0x7F));
            ep0_status_in();
            return;
        case kReqGetDescriptor: {
            const uint8_t dtype = static_cast<uint8_t>(value >> 8);
            const uint8_t didx = static_cast<uint8_t>(value & 0xFF);
            if (dtype == kDescDevice) {
                ep0_start_in(kDeviceDesc, sizeof(kDeviceDesc), length);
            } else if (dtype == kDescConfig) {
                ep0_start_in(kConfigDesc, sizeof(kConfigDesc), length);
            } else if (dtype == kDescString) {
                uint8_t n = 0;
                if (didx == 0) {
                    std::memcpy(ep0_buf_, kStringLang, sizeof(kStringLang));
                    n = sizeof(kStringLang);
                } else if (didx == 1) {
                    n = string_from_ascii(ep0_buf_, sizeof(ep0_buf_), kManufacturer);
                } else if (didx == 2) {
                    n = string_from_ascii(ep0_buf_, sizeof(ep0_buf_), kProduct);
                } else if (didx == 3) {
                    n = string_serial_len(ep0_buf_);
                }
                if (n == 0) {
                    ep0_stall();
                } else {
                    ep0_start_in(ep0_buf_, n, length);
                }
            } else {
                ep0_stall();  // DEVICE_QUALIFIER и пр. — не поддерживаем
            }
            return;
        }
        case kReqSetConfiguration:
            set_configuration(static_cast<uint8_t>(value & 0xFF));
            ep0_status_in();
            return;
        case kReqGetConfiguration:
            ep0_buf_[0] = configured_ ? 1 : 0;
            ep0_start_in(ep0_buf_, 1, length);
            return;
        case kReqGetStatus:
            ep0_buf_[0] = 0;
            ep0_buf_[1] = 0;
            ep0_start_in(ep0_buf_, 2, length);
            return;
        case kReqGetInterface:
            ep0_buf_[0] = 0;
            ep0_start_in(ep0_buf_, 1, length);
            return;
        case kReqSetInterface:
            ep0_status_in();
            return;
        case kReqClearFeature:
            if (recipient == kReqRecipientEndpoint && value == 0) {
                HAL_PCD_EP_ClrStall(&hpcd_, static_cast<uint8_t>(index & 0xFF));
            }
            ep0_status_in();
            return;
        case kReqSetFeature:
            if (recipient == kReqRecipientEndpoint && value == 0) {
                HAL_PCD_EP_SetStall(&hpcd_, static_cast<uint8_t>(index & 0xFF));
            }
            ep0_status_in();
            return;
        default:
            ep0_stall();
            return;
        }
    }

    if (type == kReqTypeClass) {
        switch (code) {
        case kCdcSetLineCoding:
            ep0_start_out(length);
            return;
        case kCdcGetLineCoding:
            ep0_start_in(line_coding_, sizeof(line_coding_), length);
            return;
        case kCdcSetControlLineState:
            dtr_ = (value & 0x1U) != 0U;
            ep0_status_in();
            return;
        case kCdcSendBreak:
            ep0_status_in();
            return;
        default:
            ep0_stall();
            return;
        }
    }

    ep0_stall();
}

void UsbCdc::set_configuration(uint8_t value)
{
    if (value == 0) {
        configured_ = false;
        tx_busy_ = false;
        return;
    }
    HAL_PCD_EP_Open(&hpcd_, kEpDataOut, 64, EP_TYPE_BULK);
    HAL_PCD_EP_Open(&hpcd_, kEpDataIn, 64, EP_TYPE_BULK);
    HAL_PCD_EP_Open(&hpcd_, kEpNotifIn, 8, EP_TYPE_INTR);
    configured_ = true;

    // Начинаем приём данных от хоста (bulk OUT).
    __disable_irq();
    tx_busy_ = false;
    kick_tx_locked();
    __enable_irq();
    HAL_PCD_EP_Receive(&hpcd_, kEpDataOut, rx_tmp_, sizeof(rx_tmp_));
}

/* ==================== Колбэки PCD (контекст прерывания) ==================== */

void UsbCdc::on_setup()
{
    diag_bump(blimp::board::g_usb_diag[1], 1U);  // счётчик SETUP
    uint8_t req[8];
    std::memcpy(req, hpcd_.Setup, sizeof(req));
    handle_setup(req);
}

void UsbCdc::on_data_in(uint8_t epnum)
{
    diag_bump(blimp::board::g_usb_diag[1], 2U);  // счётчик DataIn (все EP)
    if (epnum == 0) {
        if (ep0_state_ == Ep0State::DataIn) {
            if (ep0_pos_ < ep0_len_) {
                ep0_in_next();
            } else {
                // Данные ушли — принимаем status stage (OUT ZLP).
                ep0_state_ = Ep0State::StatusOut;
                HAL_PCD_EP_Receive(&hpcd_, 0x00, nullptr, 0);
            }
        } else if (ep0_state_ == Ep0State::StatusIn) {
            // Status stage завершён — EP0 свободен для следующего SETUP.
            ep0_state_ = Ep0State::Idle;
        }
        return;
    }

    if (epnum == (kEpDataIn & 0x7F)) {
        tx_head_ = static_cast<uint16_t>(tx_head_ + tx_pending_);
        tx_pending_ = 0;
        tx_busy_ = false;
        __disable_irq();
        kick_tx_locked();
        __enable_irq();
    }
}

void UsbCdc::on_data_out(uint8_t epnum)
{
    diag_bump(blimp::board::g_usb_diag[1], 3U);  // счётчик DataOut (все EP)
    if (epnum == 0) {
        if (ep0_state_ == Ep0State::DataOut) {
            // Данные control-записи приняты (целиком или куском).
            ep0_pos_ = static_cast<uint16_t>(ep0_pos_ + kEp0Mps);
            if (ep0_pos_ < ep0_len_) {
                // Следующий кусок (многопакетный OUT).
                uint16_t chunk = static_cast<uint16_t>(ep0_len_ - ep0_pos_);
                if (chunk > kEp0Mps) {
                    chunk = kEp0Mps;
                }
                HAL_PCD_EP_Receive(&hpcd_, 0x00, &ep0_buf_[ep0_pos_], chunk);
                return;
            }
            if (ep0_req_ == kCdcSetLineCoding) {
                std::memcpy(line_coding_, ep0_buf_, sizeof(line_coding_));
            }
            ep0_status_in();
        } else if (ep0_state_ == Ep0State::StatusOut) {
            // Status stage (OUT ZLP) завершён — EP0 свободен.
            ep0_state_ = Ep0State::Idle;
        }
        return;
    }

    if (epnum == (kEpDataOut & 0x7F)) {
        // Один принятый пакет — в RX-кольцо; заново вооружаем приём.
        const uint32_t n = hpcd_.OUT_ep[epnum].xfer_count;
        for (uint32_t i = 0; i < n; ++i) {
            const uint16_t used = static_cast<uint16_t>(rx_tail_ - rx_head_);
            if (used >= kRxRingSize) {
                rx_dropped_ = rx_dropped_ + (n - i);
                break;
            }
            rx_ring_[rx_tail_ & (kRxRingSize - 1)] = rx_tmp_[i];
            rx_tail_ = static_cast<uint16_t>(rx_tail_ + 1);
        }
        HAL_PCD_EP_Receive(&hpcd_, kEpDataOut, rx_tmp_, sizeof(rx_tmp_));
    }
}

void UsbCdc::on_reset()
{
    diag_bump(blimp::board::g_usb_diag[2], 0U);  // счётчик Reset/ENUMDNE
    // ENUMDNE: переговоры завершены, ждём SET_CONFIGURATION.
    configured_ = false;
    tx_busy_ = false;
    tx_pending_ = 0;
    ep0_state_ = Ep0State::Idle;
}

}  // namespace blimp::drivers

extern "C" {

void blimp_usb_irq(void)
{
    if (g_usb != nullptr) {
        // Снимок регистров ядра на момент входа в прерывание (диагностика:
        // boot_test.sh --fault покажет, приходили ли прерывания вообще).
        blimp::board::g_usb_diag[3] = g_usb->handle().Instance->GINTSTS;
        blimp::board::g_usb_diag[4] = g_usb->handle().Instance->GINTMSK;
        diag_bump(blimp::board::g_usb_diag[1], 0U);  // счётчик IRQ
        HAL_PCD_IRQHandler(&g_usb->handle());
    }
}

// Тактирование/прерывание USB — здесь (периферия), пины — в board/.
void HAL_PCD_MspInit(PCD_HandleTypeDef *hpcd)
{
    (void)hpcd;
    __HAL_RCC_USB_OTG_FS_CLK_ENABLE();
}

// Диспетчеризация колбэков HAL -> экземпляр UsbCdc (единственный).
void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *hpcd)
{
    if (g_usb != nullptr && hpcd == &g_usb->handle()) {
        g_usb->on_setup();
    }
}

void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    if (g_usb != nullptr && hpcd == &g_usb->handle()) {
        g_usb->on_data_in(epnum);
    }
}

void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    if (g_usb != nullptr && hpcd == &g_usb->handle()) {
        g_usb->on_data_out(epnum);
    }
}

void HAL_PCD_ResetCallback(PCD_HandleTypeDef *hpcd)
{
    if (g_usb != nullptr && hpcd == &g_usb->handle()) {
        g_usb->on_reset();
    }
}

}  // extern "C"
