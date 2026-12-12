// Интеграционный слой: суперцикл прошивки.
//
// Порядок вызовов жёсткий и детерминированный:
//   ввод периферии -> оценка состояния -> failsafe -> управление -> смешивание -> моторы.
// Логики здесь быть не должно — только сборка модулей (docs/architecture.md, слой 3).
//
// Радиолинк: ELRS-приёмник в MAVLink-режиме (UART 460800 8N1) — вход
// RC_CHANNELS_OVERRIDE (ручки) + RADIO_STATUS, выход — телеметрия.
//
// USB CDC (Virtual COM Port): тот же MAVLink-поток (телеметрия/диагностика/
// команды) — канал наблюдаемости №1. Отказ одного драйвера НЕ останавливает
// прошивку: ошибка уходит в STATUSTEXT и флаги SYS_STATUS, остальное работает.
//
// UART2 (uart2 ↔ esp1, пины PA2/PA3): blimpnet-мост к ESP-узлу — телеметрия
// уходит в сеть кадрами TELEMETRY «MAVLink внутри» (docs/p2p-network.md),
// входящие кадры разбираются net-стеком (src/core/net) и попадают в link;
// события MAVLink оттуда — те же, что из radio/usb.

#include "board/board.hpp"
#include "blimp_config.h"
#include "core/control/control.hpp"
#include "core/estimator/estimator.hpp"
#include "core/failsafe/failsafe.hpp"
#include "core/mavlink/link.hpp"
#include "core/mavlink/params.hpp"
#include "core/mavlink/tunnel.hpp"
#include "core/mixer/mixer.hpp"
#include "core/motors/motor_output.hpp"
#include "core/net/net_mavlink_bridge.hpp"
#include "drivers/dshot_stm32.hpp"
#include "drivers/imu_icm42688.hpp"
#include "drivers/rng_stm32.hpp"
#include "drivers/uart_stm32.hpp"
#include "drivers/usb_cdc_stm32.hpp"

#include <cstdio>

#include <stm32f7xx_hal.h>

namespace {

// Базовый тик суперцикла задаётся в blimp_config.h (BLIMP_LOOP_HZ).
constexpr uint32_t kTickMs = 1000U / BLIMP_LOOP_HZ;

// Каналы пульта -> оси ручного задания (конвенция: ch1=roll, ch2=pitch,
// ch3=throttle/forward, ch4=yaw; см. docs/architecture.md, модуль control).
constexpr size_t kRcRoll = 0;
constexpr size_t kRcPitch = 1;
constexpr size_t kRcForward = 2;
constexpr size_t kRcYaw = 3;

// Биты MAV_SYS_STATUS_SENSOR_* в SYS_STATUS: present/enabled — что обслуживаем,
// health — что сейчас исправно (флаги ошибок драйверов/связи).
constexpr uint32_t kSensorRc = MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
constexpr uint32_t kSensorUwb = MAV_SYS_STATUS_SENSOR_VISION_POSITION;
constexpr uint32_t kSensorImu = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL;

blimp::estimator::Estimator estimator;
blimp::estimator::GyroBiasCalibrator gyro_cal;
blimp::control::Controller controller;
blimp::failsafe::Monitor failsafe;
blimp::mixer::Mixer mixer;
blimp::motors::MotorOutput motor_output;
blimp::control::Setpoint setpoint;
blimp::mavlink::Link link;
blimp::drivers::Stm32Uart radio_uart(BLIMP_RADIO_UART, BLIMP_RADIO_UART_BAUD);
blimp::drivers::Stm32Uart esp_uart(BLIMP_ESP_UART, BLIMP_ESP_UART_BAUD);
blimp::drivers::UsbCdc usb_cdc;
blimp::drivers::Icm42688 imu;
blimp::drivers::Stm32Dshot dshot;

// Транспорт blimpnet поверх UART к ESP-мосту: write() копирует кадр в
// TX-кольцо на время вызова — контракт net::Transport соблюдён.
class EspNetTransport final : public blimp::net::Transport {
public:
    explicit EspNetTransport(blimp::drivers::Stm32Uart &uart) : uart_(uart) {}

    bool transmit(const uint8_t *frame, size_t len) override
    {
        const size_t n = uart_.write(frame, len);
        if (n != len) {
            ++tx_short;  // TX-кольцо не приняло кадр целиком — потерян
        }
        return n == len;
    }

    uint32_t tx_short = 0;  // обрывы записи (диагностика, STATUSTEXT)

private:
    blimp::drivers::Stm32Uart &uart_;
};

// События MAVLink из blimpnet: колбэк приёма вызывается синхронно из
// net_router.on_bytes() в этом же тике суперцикла.
blimp::mavlink::Event net_events = blimp::mavlink::Event::None;

// Объекты net-стека (функциональные статики в main(); указатели — для
// колбэка доставки ниже).
blimp::net::MavlinkBridge *net_bridge_ptr = nullptr;
blimp::mavlink::MavlinkTunnel *net_tunnel_ptr = nullptr;

// Доставка из net-стека: RPC_REQUEST (0x06) — возвратный канал
// web-конфигуратора (MavlinkTunnel: исходящий MAVLink-поток -> hex в ответ);
// прочее — мост «MAVLink внутри» (TELEMETRY -> link).
void on_net_deliver(void *ctx, const blimp::net::Message &msg)
{
    if (msg.type == blimp::net::kMsgRpcRequest && net_tunnel_ptr != nullptr) {
        net_tunnel_ptr->on_rpc_request(msg);
        return;
    }
    blimp::net::MavlinkBridge::deliver_fn(ctx, msg);
}

// Кусок входящего MAVLink-потока из blimpnet -> link. Source::Net — свой
// автомат разбора (контракт link.hpp: по одному на источник; потоки radio/usb/
// net рвутся независимо и не теряют кадры друг друга).
void on_net_mavlink(void *, const uint8_t *bytes, size_t len)
{
    net_events |= link.parse(bytes, len, blimp::mavlink::Link::Source::Net);
}

blimp::net::NetConfig make_net_cfg()
{
    blimp::net::NetConfig cfg;
    cfg.node_id = static_cast<uint16_t>(BLIMP_NODE_ID);
    // Стартовое значение seq — случайное (спека blimpnet: иначе кадры после
    // ребута коллидируют со старыми (src, seq) в дедуп-кеше соседей).
    // Источник — аппаратный RNG (drivers/rng_stm32: «на железе — RNG»).
    const uint32_t r = blimp::drivers::random_u32();
    cfg.seq_start = static_cast<uint16_t>(r ^ (r >> 16));
    return cfg;
}

blimp::net::NodeApp::Config make_net_app_cfg()
{
    blimp::net::NodeApp::Config cfg;
    cfg.role = 1;     // борт (air; роль узла в HELLO — как Role::Air у ESP)
    cfg.app_ver = 1;  // версия прошивки FC (в HELLO)
    cfg.hello_period_ms = BLIMP_NET_HELLO_PERIOD_MS;
    return cfg;
}

}  // namespace

int main()
{
    // Такты/пины; board::init() сам уходит в ROM-DFU, если до сброса пришла
    // команда MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN (param1=3).
    blimp::board::init();

    // Инициализация драйверов — НЕ фатальна: ошибка любого драйвера не
    // останавливает прошивку, а уходит в диагностику (STATUSTEXT + SYS_STATUS).
    // Маркеры стадий: при зависании карман назовёт последнюю (точка гибели).
    blimp::board::diag_stage(5);
    const bool radio_ok = radio_uart.init();
    blimp::board::diag_stage(6);
    const bool usb_ok = usb_cdc.init();
    blimp::board::diag_stage(7);
    link.log_status(MAV_SEVERITY_INFO, "blimp_fc: start");
    link.log_status(radio_ok ? MAV_SEVERITY_INFO : MAV_SEVERITY_ERROR,
                    radio_ok ? "radio uart: ok" : "radio uart: FAIL");
    link.log_status(usb_ok ? MAV_SEVERITY_INFO : MAV_SEVERITY_ERROR,
                    usb_ok ? "usb cdc: ok" : "usb cdc: FAIL");

    // IMU (ICM-42688-P): ориентация в estimator и телеметрии. Не фатально:
    // без IMU ориентации нет, остальное работает.
    const bool imu_ok = imu.init();
    link.log_status(imu_ok ? MAV_SEVERITY_INFO : MAV_SEVERITY_ERROR,
                    imu_ok ? "imu icm42688: ok" : "imu icm42688: FAIL");

    // DShot-вывод моторов (пины — board::dshot_pins_init).
    const bool dshot_ok = dshot.init();
    link.log_status(dshot_ok ? MAV_SEVERITY_INFO : MAV_SEVERITY_ERROR,
                    dshot_ok ? "dshot: ok" : "dshot: FAIL");

    // UART к ESP-мосту (blimpnet): не фатально — без него мост молчит.
    const bool esp_uart_ok = esp_uart.init();
    link.log_status(esp_uart_ok ? MAV_SEVERITY_INFO : MAV_SEVERITY_ERROR,
                    esp_uart_ok ? "esp uart: ok" : "esp uart: FAIL");

    // blimpnet-стек (uart2 ↔ esp1): собирается после board::init() —
    // seq_start берётся из RNG (net_seq_seed). Логика — в core/net;
    // суперцикл ниже только подаёт байты и время.
    static EspNetTransport esp_net(esp_uart);
    static blimp::net::NetConfig net_cfg = make_net_cfg();
    static blimp::net::Router net_router(net_cfg, esp_net);
    static blimp::net::NodeApp net_app(net_router, make_net_app_cfg());
    static blimp::net::MavlinkBridge net_bridge(net_router, net_app);
    static blimp::mavlink::MavlinkTunnel net_tunnel(net_router);
    net_bridge_ptr = &net_bridge;
    net_tunnel_ptr = &net_tunnel;
    net_router.set_deliver(&on_net_deliver, &net_bridge);
    net_bridge.set_mavlink_sink(&on_net_mavlink, nullptr);
    // Возвратный канал web-конфигуратора: входящий hex RPC -> тот же поток
    // link, что TELEMETRY-unwrap моста (Source::Net).
    net_tunnel.set_sink(&on_net_mavlink, nullptr);

    // Параметры FC (ADR-0005): полная поверхность control::Params в
    // стандартном протоколе MAVLink PARAM_* (одинаково через USB и blimpnet).
    // Хранение — RAM (правки живут до перезагрузки — см. params.hpp).
    static blimp::mavlink::ParamTable param_table;
    (void)blimp::control::bind_params(param_table, controller.params());
    link.set_params(&param_table);

    // Стадия: драйверы инициализированы (итого 5 моргов до этого места).
    // Далее — heartbeat: мигаем 2 Гц в основном цикле.
    blimp::board::diag_stage(8);
    blimp::board::led_blink(1);

    // Старт завершён — свежий бюджет сторожевого таймера перед циклом
    // (старт медленный: -O0 + морги + перечисление USB — см. watchdog_init).
    blimp::board::watchdog_kick();
    blimp::board::diag_stage(10);  // цикл стартует

    uint32_t last_ms = HAL_GetTick();
    uint32_t last_rc_ms = last_ms;
    uint32_t last_led_ms = last_ms;
    uint32_t last_net_log_ms = last_ms;  // сводка blimpnet в STATUSTEXT
    uint32_t last_net_svc = 0;           // service-ответы (PONG) на момент сводки
    uint32_t last_net_short = 0;         // обрывы записи esp-транспорта
    uint32_t last_net_mav_tx = 0;        // TELEMETRY-куски MAVLink уведено
    uint32_t last_net_mav_rx = 0;        // TELEMETRY-куски MAVLink развернуто
    bool have_rc = false;       // был ли хоть один RC_CHANNELS_OVERRIDE
    bool armed_logged = false;  // прошлое состояние арма (для STATUSTEXT)
    bool rc_ok_logged = true;   // прошлое состояние RC-линка (для STATUSTEXT)
    uint32_t reboot_at_ms = 0;  // 0 — сброс не запрошен (события Reboot/DFU)
    bool reboot_to_bl = false;  // запрошен вход в bootloader (DFU)
    while (true) {
        blimp::board::diag_stage(11);
        const uint32_t now_ms = HAL_GetTick();
        if (now_ms - last_ms < kTickMs) {
            continue;  // ждём следующий тик (TODO: тик от аппаратного таймера, не SysTick)
        }
        const float dt_s = static_cast<float>(now_ms - last_ms) * 1e-3f;
        last_ms = now_ms;

        // Индикатор арма (LED0): вооружён — горит постоянно; нет — heartbeat 2 Гц.
        if (motor_output.armed()) {
            blimp::board::led_set(true);
        } else if (now_ms - last_led_ms >= 500U) {
            last_led_ms = now_ms;
            blimp::board::led_toggle();
        }
        if (motor_output.armed() != armed_logged) {
            armed_logged = motor_output.armed();
            link.log_status(MAV_SEVERITY_INFO, armed_logged ? "ARMED" : "DISARMED");
        }

        // 1. Ввод: MAVLink-поток от ELRS-приёмника (UART) и из USB CDC -> link:
        //    RC_CHANNELS_OVERRIDE -> ручки (estimator.update_rc); COMMAND_LONG
        //    (reboot/DFU); прочие сообщения линка — в link.radio(). UWB-позиция
        //    от ESP-моста и чтение IMU — TODO (отдельные драйверы).
        uint8_t rx_buf[128];
        size_t rx_n = radio_uart.read(rx_buf, sizeof(rx_buf));
        blimp::mavlink::Event events = link.parse(rx_buf, rx_n);
        rx_n = usb_cdc.read(rx_buf, sizeof(rx_buf));
        // У USB — свой автомат разбора: потоки радио и USB рвутся независимо.
        events |= link.parse(rx_buf, rx_n, blimp::mavlink::Link::Source::Usb);
        // blimpnet (uart2 ↔ esp1): входящий поток -> net-стек (кадры
        // разбираются, доставленное идёт в link колбэком on_net_mavlink);
        // события MAVLink из него — те же, что из radio/usb.
        rx_n = esp_uart.read(rx_buf, sizeof(rx_buf));
        net_events = blimp::mavlink::Event::None;
        if (rx_n > 0) {
            net_router.on_bytes(rx_buf, rx_n);
        }
        events |= net_events;
        // Таймеры net-стека (ретрансмиссии/соседи) и HELLO-маяк по расписанию.
        net_router.tick(now_ms);
        net_app.tick(now_ms);
        if (blimp::mavlink::has(events, blimp::mavlink::Event::RcChannels)) {
            last_rc_ms = now_ms;
            have_rc = true;
            setpoint.manual.roll = link.rc().norm[kRcRoll];
            setpoint.manual.pitch = link.rc().norm[kRcPitch];
            // Тяга — как у вертолёта: НИЗ стика = 0, ВВЕРХ = больше.
            // (Раньше ось была «от центра» (-1..1) — путала на стенде:
            // «половина хода» оставалась в нуле.) Обратный ход — задача A6.
            setpoint.manual.forward = (link.rc().norm[kRcForward] + 1.0f) / 2.0f;
            setpoint.manual.yaw = link.rc().norm[kRcYaw];
        }

        // Перезагрузка / вход в DFU по MAVLink-команде: с задержкой, чтобы
        // успеть выслать COMMAND_ACK и осушить TX-буферы радио/USB.
        if (blimp::mavlink::has(events, blimp::mavlink::Event::Reboot) ||
            blimp::mavlink::has(events, blimp::mavlink::Event::RebootBootloader)) {
            reboot_to_bl = blimp::mavlink::has(events, blimp::mavlink::Event::RebootBootloader);
            reboot_at_ms = now_ms + BLIMP_REBOOT_ACK_DELAY_MS;
        }
        if (reboot_at_ms != 0 && static_cast<int32_t>(now_ms - reboot_at_ms) >= 0) {
            if (reboot_to_bl) {
                blimp::board::reboot_to_bootloader();
            }
            blimp::board::reboot();
        }

        // 2. Оценка состояния: IMU -> ориентация (predict).
        //    TODO: estimator.update_uwb() от ESP-моста (UWB-позиция).
        blimp::estimator::ImuSample imu_sample;
        if (imu_ok && imu.read(imu_sample)) {
            // Смещение гиро калибруется на стоящем борту (обычно — старт):
            // вычитается из каждого сэмпла до estimator.predict.
            (void)gyro_cal.feed(imu_sample, dt_s);
            gyro_cal.apply(imu_sample);
            estimator.predict(imu_sample, dt_s);
        }

        // 3. Безопасность.
        const bool rc_ok = have_rc && (now_ms - last_rc_ms) < BLIMP_RC_TIMEOUT_MS;
        // Живость RC-линка по фронту: без этого «застывшие» значения ручек
        // неотличимы от живых (эхо повторяет последнее состояние).
        if (rc_ok != rc_ok_logged) {
            rc_ok_logged = rc_ok;
            link.log_status(rc_ok ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING,
                            rc_ok ? "RC: link OK" : "RC: LINK LOST");
        }

        // UWB требуется только в position_hold (A4): в ручном режиме его
        // отсутствие — не авария, иначе Hold морозил бы тягу на стенде без
        // моста и моторы никогда не крутились бы по стикам.
        const bool uwb_ok = estimator.state().uwb_valid || !setpoint.position_hold;
        const blimp::failsafe::Action action = failsafe.update(
            {/*rc_ok=*/rc_ok, /*uwb_ok=*/uwb_ok, /*battery_ok=*/true});

        // 4. Управление -> смешивание -> моторы.
        const blimp::mixer::Axes axes = controller.update(estimator.state(), setpoint, dt_s);
        float motors[blimp::mixer::Mixer::kMotors] = {0.0f, 0.0f, 0.0f, 0.0f};
        mixer.mix(axes, motors);
        // Политика вывода: арминг по RC-переключателю + действия failsafe
        // поверх смесителя; кадры DShot уходят на моторы каждый тик.
        motor_output.update_arming(link.rc().us[BLIMP_RC_ARM_CH - 1], action);
        motor_output.update(motors, action, dt_s);
        uint16_t frames[blimp::motors::kMotors];
        for (size_t i = 0; i < blimp::motors::kMotors; ++i) {
            frames[i] = motor_output.frame(i);
        }
        dshot.send(frames);

        // 5. Телеметрия наружу (link с рейт-планировщиком и flow control).
        blimp::mavlink::Telemetry tlm;
        tlm.uptime_s = now_ms / 1000U;
        tlm.armed = motor_output.armed();
        tlm.battery_mv = 0;     // TODO: ADC батареи
        tlm.time_boot_ms = now_ms;
        tlm.time_us = static_cast<uint64_t>(now_ms) * 1000ULL;
        // Флаги ошибок: radio/RC — по факту работы радио, IMU — по датчику,
        // UWB — по оценщику.
        tlm.sensors_present = kSensorRc | kSensorImu | kSensorUwb;
        tlm.sensors_enabled = kSensorRc | kSensorImu | kSensorUwb;
        tlm.sensors_health = (radio_ok && rc_ok ? kSensorRc : 0U) |
                             (imu_ok ? kSensorImu : 0U) |
                             (estimator.state().uwb_valid ? kSensorUwb : 0U);
        for (size_t i = 0; i < 3; ++i) {
            tlm.position_m[i] = estimator.state().position_m[i];
            tlm.velocity_mps[i] = estimator.state().velocity_mps[i];
        }
        // Сырой UWB-сэмпл — ТОЛЬКО от ESP-моста (TODO: estimator.update_uwb).
        // До его появления честно шлём «UWB нет», а не подменяем позицией
        // оценщика: GCS не должен видеть фейковые данные с quality=100.
        tlm.uwb_m[0] = tlm.uwb_m[1] = tlm.uwb_m[2] = 0.0f;
        tlm.uwb_age_ms = 0;
        tlm.uwb_quality = 0;
        tlm.uwb_valid = false;
        // Ориентация (Эйлер) + угловые скорости корпуса из IMU.
        tlm.attitude_rad[0] = estimator.state().attitude.roll_rad;
        tlm.attitude_rad[1] = estimator.state().attitude.pitch_rad;
        tlm.attitude_rad[2] = estimator.state().attitude.yaw_rad;
        for (size_t i = 0; i < 3; ++i) {
            tlm.attitude_rate_rps[i] = imu_sample.gyro_rps[i];
        }
        // Эхо ручек («стик-эхо»): принятые RC-каналы — в телеметрию.
        for (size_t i = 0; i < blimp::rc::RcChannels::kCount; ++i) {
            tlm.rc_us[i] = link.rc().us[i];
        }
        // Реальная тяга моторов (DShot) — в GCS для отладки стенда.
        for (size_t i = 0; i < blimp::motors::kMotors; ++i) {
            tlm.motor_dshot[i] = motor_output.throttle(i);
        }

        uint8_t tx_buf[blimp::mavlink::kMaxFrameLen];
        const size_t tx_n = link.encode_due(now_ms, tlm, tx_buf, sizeof(tx_buf));
        if (tx_n > 0) {
            // Одна и та же телеметрия — в радио (ELRS -> CRSF для пульта) и в
            // USB CDC (мониторинг/GCS на PC).
            blimp::board::diag_stage(12);  // перед передачей телеметрии
            // Flow control: при переполнении буфера радио пропускаем запись
            // в РАДИО (кадр теряется только для радио); USB получает всё.
            if (link.radio_tx_allowed()) {
                radio_uart.write(tx_buf, tx_n);
            }
            blimp::board::diag_stage(13);  // radio write завершён
            if (usb_cdc.configured()) {
                usb_cdc.write(tx_buf, tx_n);
            }
            // Та же телеметрия — в blimpnet («MAVLink внутри», TELEMETRY
            // 0x10): best-effort, отказ транспорта кадр теряет (для сети),
            // суперцикл не блокируется.
            net_bridge.send_mavlink(tx_buf, tx_n);
            // Возвратный канал web-конфигуратора (RPC pull через шлюз esp1:
            // его консоль печатает только текст ответов RPC — см. tunnel.hpp).
            net_tunnel.push(tx_buf, tx_n);
        }

        // Наблюдаемость blimpnet: раз в период — сводка принятого в STATUSTEXT
        // (src/type последнего и сколько; ответ на PING виден и на esp1).
        if (now_ms - last_net_log_ms >= BLIMP_NET_RXLOG_PERIOD_MS) {
            last_net_log_ms = now_ms;
            const blimp::net::MavlinkBridge::RxNotice notice =
                net_bridge.take_rx_notice();
            if (notice.count > 0) {
                char text[48];
                std::snprintf(text, sizeof text,
                              "net: rx %lu type=0x%02X src=0x%04X",
                              static_cast<unsigned long>(notice.count),
                              static_cast<unsigned>(notice.last_type),
                              static_cast<unsigned>(notice.last_src));
                link.log_status(MAV_SEVERITY_INFO, text);
            }
            // Диагностика отправки: service-ответы (PONG на PING) и обрывы
            // записи в esp-транспорт (кадр потерян — TX-кольцо).
            const uint32_t svc = net_bridge.stats().rx_service;
            const uint32_t short_writes = esp_net.tx_short;
            if (svc != last_net_svc || short_writes != last_net_short) {
                last_net_svc = svc;
                last_net_short = short_writes;
                char text[48];
                std::snprintf(text, sizeof text, "net: svc %lu short %lu",
                              static_cast<unsigned long>(svc),
                              static_cast<unsigned long>(short_writes));
                link.log_status(MAV_SEVERITY_INFO, text);
            }
            // Диагностика «MAVLink внутри»: сколько кусков уведено/развернуто
            // (unwrap TELEMETRY -> link.parse).
            const uint32_t mav_tx = net_bridge.stats().tx_msgs;
            const uint32_t mav_rx = net_bridge.stats().rx_msgs;
            if (mav_tx != last_net_mav_tx || mav_rx != last_net_mav_rx) {
                last_net_mav_tx = mav_tx;
                last_net_mav_rx = mav_rx;
                char text[48];
                std::snprintf(text, sizeof text, "net: mav tx %lu rx %lu",
                              static_cast<unsigned long>(mav_tx),
                              static_cast<unsigned long>(mav_rx));
                link.log_status(MAV_SEVERITY_INFO, text);
            }
        }
        blimp::board::diag_stage(14);  // итерация завершена
        blimp::board::watchdog_kick();
    }
}
