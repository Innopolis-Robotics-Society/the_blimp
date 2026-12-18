# Отчёт: кастомная прошивка EdgeTX для RadioMaster TX12 MK2 с работающим CLI по USB-VCP

**Дата:** 2026-11-30
**База:** EdgeTX v2.12.6 (тег `v2.12.6`, commit `d218bfef`), семейство `taranis`, `PCB=X7`, `PCBREV=TX12MK2`, FLAVOUR `tx12mk2`, MCU STM32F407xE
**Результат:** `edgetx-tx12mk2-cli.bin` + `edgetx-tx12mk2-bootloader-cli-fix1.bin` + патч `edgetx-cli-fix.patch` (все файлы в `/home/daniyar/blimp-workspace/edgetx-build/`)
**Версия в прошивке:** radio → `edgetx-tx12mk2-2.12.6 (d218bfef)`, bootloader → `2.12.6-cli-fix1`

---

## 0. TL;DR — что не так и что сделано

CLI на v2.12.6 «глухой» по USB-VCP из-за **двух независимых дефектов на одном и том же пути** (плюс один дефект надёжности вывода):

| # | Дефект | Статус |
|---|--------|--------|
| 1 | `VCP_DeInit_FS()` уничтожает RX-колбэк CLI (`receiveDataCb = nullptr`), а новая USB-библиотека зовёт его **на каждом bus-reset**; `VCP_Init_FS()` колбэк не восстанавливает. Регрессия поведения относительно стека 2.8 (там reset НЕ вызывал DeInit класса). | **Наш фикс** (в апстриме на 2026-11-30 не исправлено) |
| 2 | Windows 10/11 без ST-драйвера: дескриптор устройства `bDeviceClass=00` без IAD → usbser цепляется к MI_00 (Code 10), интерфейс данных MI_01 без драйвера (Code 28) → COM-порт есть, данных ноль в обе стороны. | **Апстрим-фикс #8082** (merged 2026-11-18, после 2.12.6) — перенесён |
| 3 | TX-ринг CDC: `usbSerialPutc()` перезаписывает неотправленные байты, байты «в полёте» освобождаются слишком рано → крупный вывод CLI теряется/калечится. | **Апстрим-фикс #8148** (merged 2026-11-27, после 2.12.6) — перенесён |

Патч: `/home/daniyar/blimp-workspace/edgetx-build/edgetx-cli-fix.patch` (5 файлов, +90/−29 строк).

---

## 1. Root cause

Ниже — цитаты кода v2.12.6 (до патча). Пометки **[доказано кодом]** / **[гипотеза]**.

### 1.1 Потеря RX-колбэка CLI при деинициализации CDC — регрессия USB-стека 2.8 → 2.12 **[доказано кодом]**

**Цепочка приёма CLI** (единственный путь, по которому CLI получает байты):

`VCP_Receive_FS()` → `receiveDataCb` (= `cliReceiveData`) → stream-buffer → `cliTask`:

```c
// radio/src/targets/common/arm/stm32/usbd_cdc.cpp (v2.12.6)
static int8_t VCP_Receive_FS(uint8_t* Buf, uint32_t *Len)
{
  auto _rxCb = receiveDataCb;
  if (_rxCb) _rxCb(/*_ctx,*/ Buf, *Len);   // <-- если nullptr, байты молча в мусор
  ...
}
```

`receiveDataCb` устанавливается **только** через `usbSerialSetReceiveDataCb()`, который зовётся из
`serialInit(SP_VCP, …)` → `serialSetCallBacks()` → `cliSetSerialDriver()`:

```c
// radio/src/cli.cpp
void cliSetSerialDriver(void* ctx, const etx_serial_driver_t* drv)
{
  ...
  if (drv) {
    if (drv->setReceiveCb) drv->setReceiveCb(ctx, cliReceiveData);  // receiveDataCb = cliReceiveData
    cliSetSendCb(ctx, drv->sendByte);
```

**Проблема:** деинициализация CDC уничтожает колбэк, а инициализация его **не восстанавливает**:

```c
// radio/src/targets/common/arm/stm32/usbd_cdc.cpp (v2.12.6)
static int8_t VCP_Init_FS(void)
{
  cdcConnected = true;                 // восстановлено только это
  USBD_CDC_SetTxBuffer(&hUsbDevice, UserTxBufferFS, 0);
  USBD_CDC_SetRxBuffer(&hUsbDevice, UserRxBufferFS);
  return USBD_OK;
}

static int8_t VCP_DeInit_FS(void)
{
  cdcConnected = false;
  receiveDataCb = nullptr;             // <-- колбэк приёма УНИЧТОЖЕН
  baudRateCb = nullptr;
  ...
}
```

**Кто зовёт `VCP_DeInit_FS` (через `USBD_CDC_DeInit` → fops->DeInit):**

```c
// radio/src/thirdparty/STM32_USB_Device_Library/Core/Src/usbd_core.c (v2.12.6)
USBD_StatusTypeDef USBD_LL_Reset(USBD_HandleTypeDef *pdev)
{
  ...
  if (pdev->pClass[0] != NULL)
  {
    if (pdev->pClass[0]->DeInit != NULL)
    {
      if (pdev->pClass[0]->DeInit(pdev, (uint8_t)pdev->dev_config) != USBD_OK)  // <-- на КАЖДОМ bus-reset
      ...
```

(Внутри `USBD_CDC_DeInit` вызов `fops->DeInit()` защищён проверкой `pClassDataCmsit[classId] != NULL`,
т.е. срабатывает на любом reset **после** первой SET_CONFIGURATION.)

**Почему на 2.8.0 работало:** старая USB-библиотека (STM32_USB-Host-Device_Lib_V2.2.0) на reset класс
НЕ деинициализировала:

```c
// radio/src/thirdparty/STM32_USB-Host-Device_Lib_V2.2.0/.../usbd_core.c (v2.8.0)
static uint8_t USBD_Reset(USB_OTG_CORE_HANDLE *pdev)
{
  DCD_EP_Open(...0x00...);   // только EP0
  DCD_EP_Open(...0x80...);
  pdev->dev.device_status = USB_OTG_DEFAULT;
  pdev->dev.usr_cb->DeviceReset(pdev->cfg.speed);
  return USBD_OK;            // <-- class_cb->DeInit НЕ вызывается
}
```

Новая библиотека введена коммитом `c9334ebda3` «refactor: USB HAL conversion + USB lib update (#4207)»
(2023-12, попало в 2.9/2.10+). С этого момента любое событие bus-reset **после** конфигурации CDC
(Windows-переинициализация драйвера/порта, `usbipd attach` в WSL, цикл SET_CONFIGURATION(0)→(1),
некоторые хабы при resume) уничтожает колбэк, и он больше не восстанавливается до следующего
вызова `serialInit(SP_VCP, …)`.

**Порядок в main.cpp усугубляет:** колбэк ставится ДО старта USB-стека:

```c
// radio/src/main.cpp (v2.12.6)
      else if (getSelectedUsbMode() == USB_SERIAL_MODE) {
        serialInit(SP_VCP, serialGetMode(SP_VCP));   // колбэк установлен...
      }
      usbStart();                                     // ...а тут могут пойти reset'ы
```

**Почему симптом выглядит как «ноль байтов в ОБЕ стороны»:**
- RX молчит (`receiveDataCb == nullptr`) → CLI не получает команд → не отвечает и не эхоит ввод;
- TX-путь формально жив, но CLI печатает только в ответ на команды; единственное, что он пишет
  сам (приглашение `"> "` в `cliTask`), печатается **до** старта USB и молча выбрасывается:

```c
// radio/src/targets/common/arm/stm32/usbd_cdc.cpp
void usbSerialPutc(void*, uint8_t c)
{
  ...
  if (!cdcConnected) return;   // до SET_CONFIGURATION всё в мусор
```

### 1.2 Битый TX-ринг CDC — потеря/порча крупного вывода **[доказано кодом, исправлено апстримом]**

Апстрим-PR **#8148** «fix(usb): CDC transmit ring overwrote unsent data» (merged 2026-11-27, в 2.12.6 **нет**):

> Large output over the USB serial port (CLI, or anything else writing to the USB-VCP port) lost or
> garbled data once the 2 KB transmit ring filled up. […] `usbSerialPutc()` wrote into the ring
> without checking for room. […] The SOF handler advanced the read index as soon as it queued an
> IN transfer. […] Before, a 1 KB dump already lost most of its output.

Дефект в v2.12.6 (цитата до патча):

```c
  UserTxBufferFS[APP_Tx_ptr_in] = c;
  APP_Tx_ptr_in = (APP_Tx_ptr_in + 1) % APP_TX_DATA_SIZE;   // без проверки свободного места
```

Это **не** причина тотальной тишины, но причина потери/калечения ответов. Фикс перенесён.

### 1.3 Дескрипторы USB и привязка драйверов Windows **[доказано кодом апстрима, исправлено апстримом]**

Апстрим-PR **#8082** «fix(usb): report CDC device class in USB Serial (VCP) mode» (merged 2026-11-18,
в 2.12.6 **нет**):

> USB Serial (VCP) mode doesn't give you a COM port on a clean Windows 10/11 install. The device
> descriptor says class 00 and there's no IAD, so Windows treats the radio as composite and loads
> usbccgp, which splits the CDC interfaces apart. usbser binds MI_00 on its own and fails with Code 10,
> MI_01 gets no driver (Code 28) […]

В v2.12.6 `usbd_desc.c`: `bDeviceClass = 0x00`. Фикс: в режиме Serial выставлять `0x02/0x02/0x00`
(CDC/ACM на уровне устройства) — тогда штатный usbser Windows цепляется ко всему устройству.
Фикс перенесён дословно.

### 1.4 Что осталось гипотезой **[гипотеза]**

- **Какой именно из дефектов (1.1 или 1.3) «поймали» вы на своём Windows** — без доступа к железу/хосту
  определить нельзя. Наблюдение «переключение USB-VCP из UI (прямой `serialInit`) не лечит» формально
  лучше укладывается в 1.3 (проблема на стороне драйверов хоста — настройка радио её не лечит),
  тогда как «2.8.0-selfbuild работал» лучше укладывается в 1.1 (стек 2.8 не терял колбэк).
  **Оба варианта закрыты патчем.**
- Имя порта «Radiomaster TX12 Serial Port» = строка-дескриптор `USB_NAME " Serial Port"` — по ней
  нельзя надёжно определить, какой именно драйвер Windows привязался (usbser vs ST VCP).
- Тест «из WSL»: если использовался `usbipd`, то (а) attach делает bus-reset — это ровно сценарий 1.1,
  (б) при composite-устройстве важно аттачить CDC-интерфейсы целиком; при аттаче только одного
  интерфейса `/dev/ttyACM0` тоже будет «глухим». Рекомендации по проверке — раздел 5.

---

## 2. Что изменено (патч)

Файл патча: **`/home/daniyar/blimp-workspace/edgetx-build/edgetx-cli-fix.patch`** (применяется к чистому `v2.12.6`,
`git apply edgetx-cli-fix.patch`).

| Файл | Изменение |
|------|-----------|
| `radio/src/targets/common/arm/stm32/usbd_cdc.cpp` | **(1)** `VCP_DeInit_FS()` больше **не** стирает `receiveDataCb`/`baudRateCb` (это регистрации уровня приложения, а не состояние CDC-экземпляра). **(2)** Перенос #8148: `APP_Tx_ptr_done`/`APP_Tx_dropped`, `usbSerialFreeSpace()` по «done»-указателю, `usbSerialPutc()` не перезаполняет ринг (считает dropped), `VCP_TransmitCplt_FS()` резервирует байты до завершения IN-трансфера. |
| `radio/src/hal/usb_driver.h` | Декларация `usbSerialDroppedCount()` (из #8148). |
| `radio/src/cli.cpp` | Перенос части #8148: `cliPutc()`/`cliUsbWaitTx()` — CLI ждёт места в TX-ринге максимум 200 мс, дальше дропает (порт закрыт — не блокируем всё). Адаптация: в 2.12.6 нет `cliTxWait`/`CLI_FILE_ACCESS` (это master-only), поэтому эти блоки не трогались. |
| `radio/src/targets/common/arm/stm32/usbd_desc.c` | Перенос #8082: `bDeviceClass/bDeviceSubClass = 0x02/0x02` в режиме USB Serial. |
| `radio/src/main.cpp` | `serialInit(SP_VCP, …)` перенесён **после** `usbStart()` (защита от порядка инициализации; с фиксом (1) строго говоря избыточно, но устраняет сам класс гонок). |

Собранный бинарник проверен: символы `cliPutc`/`cliUsbWaitTx`/`VCP_DeInit_FS` присутствуют,
строки `serialpassthrough`, `readsd` на месте.

---

## 3. Сборка (воспроизводимо)

### 3.1 Инструменты

- **arm-gnu-toolchain 14.2.rel1 (GCC 14.2.1) — ОБЯЗАТЕЛЕН.** Репозиторий жёстко проверяет версию
  (`radio/src/CMakeLists.txt`: `VERSION_EQUAL "14.2.1"`). Проверено: с системным GCC 13.2.1 сборка
  падает на линковке — bootloader раздувается до 33 360 байт и не влезает в 32-КБ регион
  (`cannot move location counter backwards (from 08008250 to 08008000)`), т.е. 13.2 непригоден.
  В этой среде `developer.arm.com` не резолвится, поэтому использована эквивалентная сборка
  **xpack-arm-none-eabi-gcc 14.2.1** (тот же GCC 14.2.1): `https://github.com/xpack-dev-tools/arm-none-eabi-gcc-xpack/releases/download/v14.2.1-1.1/xpack-arm-none-eabi-gcc-14.2.1-1.1-linux-x64.tar.gz`
  (при наличии доступа к developer.arm.com можно ставить официальный `arm-gnu-toolchain-14.2.rel1-x86_64-arm-none-eabi.tar.xz`).
- cmake ≥ 3.13 (использован 3.28.3), make, git.
- Python 3 (использован 3.12) + пакеты **в venv**: `lz4 Pillow pyyaml jinja2`.

### 3.2 Команды

```bash
cd /home/daniyar/blimp-workspace/edgetx-build

# 1) venv для python-скриптов сборки
python3 -m venv venv
./venv/bin/pip install lz4 Pillow pyyaml jinja2

# 2) исходники
git clone --branch v2.12.6 --depth 1 https://github.com/EdgeTX/edgetx.git edgetx
cd edgetx
git submodule update --init --recursive --depth 1

# 3) патч
git apply ../edgetx-cli-fix.patch

# 4) конфигурация (tx12mk2: семейство taranis -> PCB=X7, PCBREV=TX12MK2)
EDGETX_VERSION_TAG=2.12.6-cli-fix1 cmake --preset firmware \
  -DPCB=X7 -DPCBREV=TX12MK2 \
  -DCMAKE_BUILD_TYPE=Release \
  -DARM_TOOLCHAIN_DIR=/home/daniyar/blimp-workspace/edgetx-build/toolchain/xpack-arm-none-eabi-gcc-14.2.1-1.1/bin/ \
  -DPython3_EXECUTABLE=/home/daniyar/blimp-workspace/edgetx-build/venv/bin/python

# 5) сборка ТОЛЬКО прошивки и загрузчика (Qt/Companion не нужны)
PATH=/home/daniyar/blimp-workspace/edgetx-build/venv/bin:$PATH cmake --build build/fw --target firmware bootloader -j12
```

### 3.3 Артефакты

| Файл | Назначение | Размер | SHA-256 |
|------|-----------|--------|---------|
| `/home/daniyar/blimp-workspace/edgetx-build/edgetx-tx12mk2-cli.bin` | Полный образ: bootloader + прошивка (то, что пишется через «Write Firmware») | 522 648 B | `256dd2c2a80d8c47e7e11f7c2b93ad9b531619bfbd01daf9bcc5f980fddfaea0` |
| `/home/daniyar/blimp-workspace/edgetx-build/edgetx-tx12mk2-bootloader-cli-fix1.bin` | Только bootloader (32 КБ регион; встроен в основной образ) | 32 120 B | `a65be8ec589ce3a016cbd26811ff5722bc44bc46da60c6917a0dddf8aad1d319` |

(Оригиналы сборки: `edgetx/build/fw/firmware.bin`, `edgetx/build/fw/bootloader.bin`.)

---

## 4. Как прошивать (делать самостоятельно — железо не трогалось!)

Через **bootloader** (штатный путь, не требует ПК):

1. Скопировать `edgetx-tx12mk2-cli.bin` на SD-карту в папку **`\FIRMWARES\`**.
2. Выключить пульт.
3. **Зажать оба нижних трима внутрь** (к центру) и включить питание — откроется меню загрузчика.
4. Выбрать **«Write Firmware»** → указать `edgetx-tx12mk2-cli.bin` → подтвердить.
5. Дождаться окончания записи → «Exit» — пульт перезагрузится.

Примечания:
- Образ `firmware.bin` содержит встроенную копию bootloader, поэтому «Write Firmware» обновляет и
  загрузчик тоже. Отдельный `edgetx-tx12mk2-bootloader-cli-fix1.bin` нужен только если потребуется
  прошить загрузчик отдельно (например, через DFU/Companion).
- Альтернатива — EdgeTX Buddy / Companion (DFU), но это тоже операция с железом — выполняется вами.
- После прошивки сделайте бэкап настроек (они не сбрасываются, но по регламенту обновления — сохраните).

---

## 5. Как проверить работу CLI

1. Радио: **Система → Оборудование → «USB-VCP» → «CLI»**. (На TX12MK2 с внутренним ELRS/CRSF прошивка
   сама выставляет CLI, если там стоял «OFF» — см. `storage/storage_common.cpp`.)
2. USB-режим: «Serial» (в вашем случае «Serial (авто)») — при подключении выберите Serial в меню USB.
3. На ПК открыть терминал на порту «Radiomaster TX12 Serial Port» (Putty/SecureCRT/`python -m serial.tools.miniterm`):
   скорость не важна (VCP), подойдут 115200 8N1; **окончание строки — CR или LF**.
4. **Важно:** баннера при подключении НЕТ и быть не может (приглашение `"> "` печатается один раз при
   старте задачи CLI — ещё до инициализации USB). Просто нажмите **Enter** — должно появиться `> `.
5. Проверочные команды:
   - `help` — список команд;
   - `beep 880 300` — радио пискнёт (проверка и RX, и TX, и звука);
   - `stackinfo`, `meminfo` — текстовый вывод;
   - `readsd 0 1 1` — данные с SD;
   - `p 0x08000000 256` — дамп памяти (заодно проверка фикса #8148: вывод не должен рваться;
     крупный дамп `p 0x08000000 4096` должен прийти целиком).
6. Эхо: каждый набранный символ должен отображаться (CLI эхом возвращает ввод).

---

## 6. Если всё ещё тихо — диагностика (порядок действий)

1. **Диспетчер устройств Windows** (до и после прошивки): свойства COM-порта.
   Ошибки **Code 10 / Code 28** на дочерних устройствах «Radiomaster TX12…» = проблема привязки
   драйверов (сценарий 1.3). После прошивки с фиксом #8082 удалите устройство и переустановите
   драйвер (обновить драйвер → «USB Serial Device»).
2. **Linux-хост напрямую** (не WSL): `minicom -D /dev/ttyACM0` или `screen /dev/ttyACM0 115200`.
   Если на Linux работает, а на Windows нет — остаточная проблема на стороне Windows.
3. **WSL**: используйте `usbipd attach --wsl` для CDC-интерфейсов целиком (оба интерфейса 0/1
   устройства). Аттач только одного интерфейса даёт «глухой» `/dev/ttyACM0`. Помните: attach/detach
   делает bus-reset — на старой прошивке это гарантированно убивало CLI (сценарий 1.1), на новой — нет.
4. Другой кабель / другой порт ПК (нужен кабель с DATA, не зарядочный).

---

## 7. Юридическая часть выводов

- **Доказано кодом:** механизм 1.1 (потеря `receiveDataCb` при `VCP_DeInit_FS`, вызываемом из
  `USBD_LL_Reset` на каждом bus-reset; отсутствие восстановления в `VCP_Init_FS`; порядок
  `serialInit`→`usbStart` в `main.cpp`); отличие поведения стека 2.8 (`USBD_Reset` без DeInit класса);
  дефект TX-ринга 1.2 и дескрипторов 1.3 (подтверждены и исправлены апстримом #8148/#8082 после v2.12.6).
- **Гипотеза:** какой именно из сценариев (1.1 или 1.3) реализовался на вашем конкретном
  Windows/WSL-окружении; поведение конкретного драйвера Windows по имени порта.
- **Не делалось** (по ограничениям): любые операции с железом (прошивка, serial-порты, USB).
  Все выводы — по исходникам v2.12.6/v2.8.0, апстрим-коммитам/PR и результатам сборки.

## 8. Ссылки

- Апстрим-фикс TX-ринга: https://github.com/EdgeTX/edgetx/pull/8148 (merge `922fdf04`)
- Апстрим-фикс дескрипторов Windows: https://github.com/EdgeTX/edgetx/pull/8082 (merge `7496434c`)
- USB-библиотека, изменившая поведение reset: коммит `c9334ebda3` «USB HAL conversion + USB lib update (#4207)»
- Релиз v2.12.6: https://github.com/EdgeTX/edgetx/releases/tag/v2.12.6 (2026-11-29; #8082/#8148 в него не вошли)
