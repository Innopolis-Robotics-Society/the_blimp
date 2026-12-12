#pragma once

// blimp_config.h — ЕДИНСТВЕННОЕ место всех ручек конфигурации прошивки.
//
// Каждое значение обёрнуто в #ifndef: его можно переопределить без правки
// файла — флагом компилятора, например:
//   -DBLIMP_ESP_UART_BAUD=115200U
//
// Значения по умолчанию — ЗАГЛУШКИ (кроме отмеченных): уточняются по фактической
// плате Mamba F722 APP (шелкография/схема/бетафлайт-таргет как справка по пинам).
// Связано: docs/hardware.md.

/* ==================== MCU и память ==================== */

// Модель MCU (информационно). Должна совпадать с тем, что подобрано в
// src/board/stm32f722_flash.ld (объёмы FLASH/RAM) и в имени startup-файла.
#ifndef BLIMP_MCU_MODEL
#define BLIMP_MCU_MODEL "STM32F722RET6"   // по Betaflight MAMBAF722_2022B (STM32F722, 512K flash)
#endif

/* ==================== Тактирование ==================== */

// Кварц 8 МГц — подтверждено по Betaflight: HSE_VALUE ?= 8000000
// (make/Makefile), для F7-таргетов не переопределяется; MAMBAF722_2022B
// своего HSE_VALUE не задаёт. Значение также идёт в HSE_VALUE HAL
// (src/board/stm32f7xx_hal_conf.h) — от него зависит расчёт бод UART.
#ifndef BLIMP_HSE_HZ
#define BLIMP_HSE_HZ 8000000U
#endif

// LED индикации платы: 1 — active-low (LOW на пине = светодиод ГОРИТ).
// Проверено наблюдением на Mamba F722 APP: boot_stage_marker оставлял пин
// LOW — LED «залипался» включённым после морга.
#ifndef BLIMP_LED_ACTIVE_LOW
#define BLIMP_LED_ACTIVE_LOW 1
#endif

#ifndef BLIMP_SYSCLK_HZ
#define BLIMP_SYSCLK_HZ 216000000U        // TODO: целевая частота ядра (F7: до 216 МГц)
#endif

/* ==================== Суперцикл ==================== */

#ifndef BLIMP_LOOP_HZ
#define BLIMP_LOOP_HZ 1000U               // базовый тик, Гц
#endif

/* ==================== Флот ==================== */

// SysID борта в MAVLink: уникален для каждого аппарата флота (1..N).
#ifndef BLIMP_SYSID
#define BLIMP_SYSID 1U
#endif

/* ==================== UART: ESP-мост (UWB +телеметрия) ==================== */
// Мост: UWB-позиция в FC и MAVLink-телеметрия/команды по Wi-Fi.
// TODO: пины/UART/AF — заглушки, уточнить по разводке платы.

#ifndef BLIMP_ESP_UART
#define BLIMP_ESP_UART USART2
#endif
#ifndef BLIMP_ESP_UART_BAUD
// 115200 — под стенд: бит-банг DShot гасит прерывания ~53 мкс на мотор-кадр
// (300 кбит/с), а F722 USART принимает без FIFO (запас 2 байта = 22 мкс при
// 921600) — при 921600 это 30–70% потерь входящих кадров (UART ORE). При
// 115200 байт (87 мкс) переживает маску — потери ~0, телеметрии (~2 КБ/с)
// хватает с запасом. Вернуть 921600 — после DShot через TIM+DMA или DMA-RX
// UART (TODO firmware.cmake), либо поднять ручкой компиляции.
#define BLIMP_ESP_UART_BAUD 115200U
#endif
#ifndef BLIMP_ESP_UART_TX_PORT
#define BLIMP_ESP_UART_TX_PORT GPIOA
#endif
#ifndef BLIMP_ESP_UART_TX_PIN
#define BLIMP_ESP_UART_TX_PIN GPIO_PIN_2
#endif
#ifndef BLIMP_ESP_UART_RX_PORT
#define BLIMP_ESP_UART_RX_PORT GPIOA
#endif
#ifndef BLIMP_ESP_UART_RX_PIN
#define BLIMP_ESP_UART_RX_PIN GPIO_PIN_3
#endif
#ifndef BLIMP_ESP_UART_AF
#define BLIMP_ESP_UART_AF GPIO_AF7_USART2
#endif

/* ==================== blimpnet: узел FC ==================== */
// FC — узел blimpnet поверх uart2 (кадры «MAVLink внутри», телеметрия в
// TELEMETRY 0x10; docs/p2p-network.md).

// Node id узла (таблица адресации docs/p2p-network.md: 0x0001 — FC борта №1;
// уникален в сети, 0xFFFF зарезервирован за broadcast).
#ifndef BLIMP_NODE_ID
#define BLIMP_NODE_ID 0x0001U
#endif

// Период HELLO-маяка, мс. Должен быть заметно меньше таймаута протухания
// соседа (NetConfig::neighbor_timeout_ms = 400 мс): иначе сосед «теряется»
// дольше допустимого (требование стенда: потеря соседа <= 500 мс).
#ifndef BLIMP_NET_HELLO_PERIOD_MS
#define BLIMP_NET_HELLO_PERIOD_MS 200U
#endif

// Период сводки принятого blimpnet в STATUSTEXT (наблюдаемость через USB), мс.
#ifndef BLIMP_NET_RXLOG_PERIOD_MS
#define BLIMP_NET_RXLOG_PERIOD_MS 1000U
#endif

/* ==================== UART: CRSF (ELRS) ==================== */
// Вариант А (CRSF, не используется в текущей схеме): тот же разъём UART1
// платы (PB6/PB7), бод CRSF обычно 420000. Пины — по Betaflight
// MAMBAF722_2022B: UART1_TX_PIN PB6, UART1_RX_PIN PB7.

#ifndef BLIMP_CRSF_UART
#define BLIMP_CRSF_UART USART1
#endif
#ifndef BLIMP_CRSF_UART_BAUD
#define BLIMP_CRSF_UART_BAUD 420000U
#endif
#ifndef BLIMP_CRSF_UART_TX_PORT
#define BLIMP_CRSF_UART_TX_PORT GPIOB
#endif
#ifndef BLIMP_CRSF_UART_TX_PIN
#define BLIMP_CRSF_UART_TX_PIN GPIO_PIN_6
#endif
#ifndef BLIMP_CRSF_UART_RX_PORT
#define BLIMP_CRSF_UART_RX_PORT GPIOB
#endif
#ifndef BLIMP_CRSF_UART_RX_PIN
#define BLIMP_CRSF_UART_RX_PIN GPIO_PIN_7
#endif
#ifndef BLIMP_CRSF_UART_AF
#define BLIMP_CRSF_UART_AF GPIO_AF7_USART1
#endif

/* ============ UART: радиолинк ELRS (MAVLink-режим) ============ */
// ELRS в MAVLink-режиме (вариант Б): UART FC ↔ RX фиксированно 460800 8N1,
// чистый MAVLink-поток. Вход: RC_CHANNELS_OVERRIDE (ручки, 100 Гц) и
// RADIO_STATUS (flow control/качество, 100 Гц); выход: телеметрия.
// Подробности: docs/protocol.md, docs/adr/0003, backlog/research-elrs-mavlink-compat.md.

// Пины: UART1 платы (приёмник ELRS припаян к «первому UART»), PB6/PB7 —
// по Betaflight MAMBAF722_2022B (UART1_TX_PIN PB6, UART1_RX_PIN PB7).
// ВНИМАНИЕ: PA9/PA10 (старые заглушки) на этой плате — MOTOR4/MOTOR7!

#ifndef BLIMP_RADIO_UART
#define BLIMP_RADIO_UART USART1
#endif
#ifndef BLIMP_RADIO_UART_BAUD
#define BLIMP_RADIO_UART_BAUD 460800U   // фиксировано прошивкой ELRS в MAVLink-режиме!
#endif
#ifndef BLIMP_RADIO_UART_TX_PORT
#define BLIMP_RADIO_UART_TX_PORT GPIOB
#endif
#ifndef BLIMP_RADIO_UART_TX_PIN
#define BLIMP_RADIO_UART_TX_PIN GPIO_PIN_6
#endif
#ifndef BLIMP_RADIO_UART_RX_PORT
#define BLIMP_RADIO_UART_RX_PORT GPIOB
#endif
#ifndef BLIMP_RADIO_UART_RX_PIN
#define BLIMP_RADIO_UART_RX_PIN GPIO_PIN_7
#endif
#ifndef BLIMP_RADIO_UART_AF
#define BLIMP_RADIO_UART_AF GPIO_AF7_USART1
#endif

/* ==================== Телеметрия: периоды и flow control ==================== */
// Периоды исходящей телеметрии (рейт-планировщик link). Частоты — минимально
// достаточные: пропускная способность ELRS-MAVLink мала (~0.6–2.4 кБ/с).

// Сторожевой таймер IWDG: таймаут до аварийного сброса, мс (зависание ->
// сброс -> аварийный выход в DFU, см. board::watchdog_init).
#ifndef BLIMP_IWDG_TIMEOUT_MS
#define BLIMP_IWDG_TIMEOUT_MS 10000U
#endif

// Пауза в отключённом состоянии USB перед подключением (UsbCdc::init), мс.
#ifndef BLIMP_USB_DISCONNECT_MS
#define BLIMP_USB_DISCONNECT_MS 250U
#endif

#ifndef BLIMP_HEARTBEAT_PERIOD_MS
#define BLIMP_HEARTBEAT_PERIOD_MS 1000U
#endif
#ifndef BLIMP_SYS_STATUS_PERIOD_MS
#define BLIMP_SYS_STATUS_PERIOD_MS 1000U
#endif
#ifndef BLIMP_LOCAL_POSITION_PERIOD_MS
#define BLIMP_LOCAL_POSITION_PERIOD_MS 100U
#endif

#ifndef BLIMP_ATTITUDE_PERIOD_MS
#define BLIMP_ATTITUDE_PERIOD_MS 100U
#endif

// Эхо ручек (RC_CHANNELS) — тест «стик-эхо» A1: ручки пульта видны в GCS.
#ifndef BLIMP_RC_CHANNELS_PERIOD_MS
#define BLIMP_RC_CHANNELS_PERIOD_MS 200U
#endif

// Тяга моторов в GCS (SERVO_OUTPUT_RAW) — отладка стенда.
#ifndef BLIMP_SERVO_OUTPUT_PERIOD_MS
#define BLIMP_SERVO_OUTPUT_PERIOD_MS 100U
#endif
#ifndef BLIMP_UWB_STATUS_PERIOD_MS
#define BLIMP_UWB_STATUS_PERIOD_MS 100U
#endif

// Flow control по RADIO_STATUS.txbuf (свободный % TX-буфера приёмника):
// отправка ставится на паузу ниже BLIMP_TXBUF_PAUSE_PCT и возобновляется от
// BLIMP_TXBUF_RESUME_PCT (гистерезис).

#ifndef BLIMP_TXBUF_PAUSE_PCT
#define BLIMP_TXBUF_PAUSE_PCT 50U
#endif
#ifndef BLIMP_TXBUF_RESUME_PCT
#define BLIMP_TXBUF_RESUME_PCT 90U
#endif

/* ==================== SPI: IMU ==================== */
// IMU: ICM-42688-P на SPI1 (Mamba F722 APP / MAMBAF722_2022B).
// Пины: SCK PA5, MISO PA6, MOSI PA7 (AF5), CS PA4 (программный).
// Ориентация датчика: Betaflight GYRO_1_ALIGN = ALIGN_CW270_DEG.

#ifndef BLIMP_IMU_SPI_AF
#define BLIMP_IMU_SPI_AF GPIO_AF5_SPI1
#endif
#ifndef BLIMP_IMU_ALIGN_CW_DEG
#define BLIMP_IMU_ALIGN_CW_DEG 270
#endif

#ifndef BLIMP_IMU_SPI
#define BLIMP_IMU_SPI SPI1
#endif
#ifndef BLIMP_IMU_SPI_SCK_PORT
#define BLIMP_IMU_SPI_SCK_PORT GPIOA
#endif
#ifndef BLIMP_IMU_SPI_SCK_PIN
#define BLIMP_IMU_SPI_SCK_PIN GPIO_PIN_5
#endif
#ifndef BLIMP_IMU_SPI_MISO_PORT
#define BLIMP_IMU_SPI_MISO_PORT GPIOA
#endif
#ifndef BLIMP_IMU_SPI_MISO_PIN
#define BLIMP_IMU_SPI_MISO_PIN GPIO_PIN_6
#endif
#ifndef BLIMP_IMU_SPI_MOSI_PORT
#define BLIMP_IMU_SPI_MOSI_PORT GPIOA
#endif
#ifndef BLIMP_IMU_SPI_MOSI_PIN
#define BLIMP_IMU_SPI_MOSI_PIN GPIO_PIN_7
#endif
#ifndef BLIMP_IMU_SPI_CS_PORT
#define BLIMP_IMU_SPI_CS_PORT GPIOA
#endif
#ifndef BLIMP_IMU_SPI_CS_PIN
#define BLIMP_IMU_SPI_CS_PIN GPIO_PIN_4
#endif

/* ==================== DShot: моторы ==================== */
// TODO: таймер/каналы/пины — заглушки, уточнить по разводке платы.

#ifndef BLIMP_DSHOT_RATE
#define BLIMP_DSHOT_RATE 300U             // DShot150/300/600 (кбит/с)
#endif

// Сглаживание тяги моторов (мс): RC приходит редкими ступенями (~5 Гц),
// без сглаживания мотор «дёргается». Мгновенный стоп (Kill/дизарм) — без
// сглаживания. 0 — выключить сглаживание.
#ifndef BLIMP_THROTTLE_SMOOTH_MS
#define BLIMP_THROTTLE_SMOOTH_MS 100U
#endif

// RC-канал переключателя арминга (1..16, нумерация как у пульта).
#ifndef BLIMP_RC_ARM_CH
#define BLIMP_RC_ARM_CH 5
#endif
#ifndef BLIMP_DSHOT_TIM
#define BLIMP_DSHOT_TIM TIM3
#endif
// Пины моторов — по Betaflight MAMBAF722_2022B: MOTOR1 PC8, MOTOR2 PC9,
// MOTOR3 PA8, MOTOR4 PA9 (старые заглушки PB0/PB1/PB4/PB5 на этой плате —
// MOTOR5/6/8 и SPI3_SDO!). TODO: таймеры (PC8/PC9 — TIM3, PA8/PA9 — TIM1).

#ifndef BLIMP_DSHOT_M1_PORT
#define BLIMP_DSHOT_M1_PORT GPIOC
#endif
#ifndef BLIMP_DSHOT_M1_PIN
#define BLIMP_DSHOT_M1_PIN GPIO_PIN_8
#endif
#ifndef BLIMP_DSHOT_M2_PORT
#define BLIMP_DSHOT_M2_PORT GPIOC
#endif
#ifndef BLIMP_DSHOT_M2_PIN
#define BLIMP_DSHOT_M2_PIN GPIO_PIN_9
#endif
#ifndef BLIMP_DSHOT_M3_PORT
#define BLIMP_DSHOT_M3_PORT GPIOA
#endif
#ifndef BLIMP_DSHOT_M3_PIN
#define BLIMP_DSHOT_M3_PIN GPIO_PIN_8
#endif
#ifndef BLIMP_DSHOT_M4_PORT
#define BLIMP_DSHOT_M4_PORT GPIOA
#endif
#ifndef BLIMP_DSHOT_M4_PIN
#define BLIMP_DSHOT_M4_PIN GPIO_PIN_9
#endif

/* ==================== Батарея (ADC) ==================== */
// По Betaflight MAMBAF722_2022B: ADC_VBAT_PIN PC1 (ADC3_IN11), делитель
// по DEFAULT_VOLTAGE_METER_SCALE 115 (x10). TODO: драйвер ADC.

#ifndef BLIMP_BATT_ADC
#define BLIMP_BATT_ADC ADC3
#endif
#ifndef BLIMP_BATT_ADC_CHANNEL
#define BLIMP_BATT_ADC_CHANNEL ADC_CHANNEL_11
#endif
#ifndef BLIMP_BATT_DIVIDER
#define BLIMP_BATT_DIVIDER 11.0f          // коэффициент делителя напряжения
#endif
#ifndef BLIMP_BATT_LOW_MV
#define BLIMP_BATT_LOW_MV 6400U           // TODO: под АКБ, суммарно, мВ
#endif
#ifndef BLIMP_BATT_CRIT_MV
#define BLIMP_BATT_CRIT_MV 6000U          // TODO: под АКБ, суммарно, мВ
#endif

/* ==================== USB CDC (Virtual COM Port) ==================== */
// USB OTG FS (PA11/PA12 = DM/DP, AF10) — канал наблюдаемости №1:
// тот же MAVLink-поток (телеметрия/диагностика/команды), что и в радио.
// VID/PID — стандартные ST VCP (0483:5740): драйверы (cdc_acm/usbser)
// подхватывают устройство по классу без установки драйверов.

#ifndef BLIMP_USB_DM_PORT
#define BLIMP_USB_DM_PORT GPIOA
#endif
#ifndef BLIMP_USB_DM_PIN
#define BLIMP_USB_DM_PIN GPIO_PIN_11
#endif
#ifndef BLIMP_USB_DP_PORT
#define BLIMP_USB_DP_PORT GPIOA
#endif
#ifndef BLIMP_USB_DP_PIN
#define BLIMP_USB_DP_PIN GPIO_PIN_12
#endif
#ifndef BLIMP_USB_AF
#define BLIMP_USB_AF GPIO_AF10_OTG_FS
#endif
#ifndef BLIMP_USB_VID
#define BLIMP_USB_VID 0x0483U
#endif
#ifndef BLIMP_USB_PID
#define BLIMP_USB_PID 0x5740U
#endif

/* ==================== Перезагрузка/DFU ==================== */
// Задержка между командой MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN и сбросом:
// успеть выслать COMMAND_ACK и осушить TX-буферы (мс).
#ifndef BLIMP_REBOOT_ACK_DELAY_MS
#define BLIMP_REBOOT_ACK_DELAY_MS 250U
#endif

/* ==================== Failsafe: таймауты ==================== */

// Таймаут «свежести» RC для failsafe (Kill при молчании). ВНИМАНИЕ: ELRS в
// MAVLink-режиме шлёт RC_CHANNELS_OVERRIDE при ИЗМЕНЕНИЯХ (в покое кадров
// нет секундами!) — короткий таймаут убивал арминг у неподвижного пилота.
// 15 с покрывает паузы покоя/осмотр стенда; быстрый аварийный стоп —
// через ch5 вниз (мгновенно). Это ВРЕМЕННАЯ мера до A7: настоящий контроль
// линка по RSSI/LQ (RADIO_STATUS) — по нему Kill будет быстрым и честным.
#ifndef BLIMP_RC_TIMEOUT_MS
#define BLIMP_RC_TIMEOUT_MS 15000U        // потеря RC -> Kill
#endif
#ifndef BLIMP_UWB_TIMEOUT_MS
#define BLIMP_UWB_TIMEOUT_MS 300U         // потеря UWB -> Hold
#endif
