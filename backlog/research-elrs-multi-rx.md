# Управление несколькими приёмниками ELRS с одного пульта

Исследование: как управлять двумя аппаратами (флот дирижаблей) с одного пульта **RadioMaster TX12 MkII** (внутренний ELRS 2.4 ГГц, JR-бей, ELRS Backpack) и двух приёмников **Happymodel EP1/EP2** (ELRS 2.4 ГГц) так, чтобы каждый приёмник работал со своим аппаратом и гарантированно реагировал только нужный аппарат.

Все утверждения сопровождены ссылками на первоисточники: expresslrs.org, исходники github.com/ExpressLRS/ExpressLRS, официальный мануал EdgeTX (edgetx.gitbook.io — это мануал, на который ссылается edgetx.org), radiomasterrc.com. То, что не найдено в первоисточниках, явно помечено **«не подтверждено»**.

---

## 1. Краткое резюме

1. **Несколько приёмников могут быть привязаны к одному пульту — это штатная ситуация.** Binding phrase хешируется в 6-байтовый UID; все устройства с одной фразой разделяют один UID и «биндятся» друг с другом. Правило ExpressLRS: **одна активная фраза = один активный передатчик**, но приёмников может быть сколько угодно. <https://www.expresslrs.org/quick-start/binding/> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/python/build_flags.py> <https://www.expresslrs.org/software/teamracing/>
2. **Если два привязанных приёмника включены одновременно без защиты — оба реагируют на стики, оба могут армиться.** Это прямо сказано в документации: «In a default setup, if the pilot plugged in a new model and armed, both models will respond and arm which is incredibly undesirable». <https://www.expresslrs.org/software/teamracing/>
3. **Штатный механизм изоляции — Model Match**: приёмник отдаёт каналы в полётный контроллер только если его Model ID совпадает с Receiver ID текущей модели пульта. При несовпадении линк «подключается», но данные в FC не идут (LED приёмника — 3 быстрых мигания, в Lua — «Model Mismatch»). <https://www.expresslrs.org/software/model-config-match/> <https://www.expresslrs.org/quick-start/binding/>
4. **Model Match проверяется в OTA-протоколе**: TX XOR-ит Model ID в байт UID5 SYNC-пакета (маска `0x3f`, т.е. эффективно 6 бит / 64 значения); RX сравнивает UID5 и только при совпадении пропускает RC-кадры к FC. <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/OTA/OTA.h> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/tx_main.cpp> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx_main.cpp>
5. **Альтернатива Model Match — Team Racing (ELRS ≥ 3.4.0)**: несколько приёмников на одном пульте, выбор активного приёмника переключателем; неактивные принудительно уходят в failsafe и выключают телеметрию. Заточен под «переключиться на другой модель», не под одновременный полёт двух аппаратов. <https://www.expresslrs.org/software/teamracing/> <https://github.com/ExpressLRS/ExpressLRS/releases/tag/3.4.0>
6. **Пульт может держать внутренний и внешний (JR-бей) модуль активными одновременно** — но оба модуля транслируют каналы одной и той же модели, т.е. оба аппарата получат одинаковые команды. Полностью независимое управление двумя аппаратами с одного пульта (разные органы управления на разные линки) первоисточниками **не подтверждено**; рабочая схема — переключение моделей (каждая модель со своим Receiver ID и своим профилем RF-конфигурации). <https://edgetx.gitbook.io/edgetx-user-manual/color-radios/model-settings/model-setup/internal-external-rf> <https://www.expresslrs.org/software/model-config-match/> <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller>
7. **Рекомендуемая схема для 1 TX + 2 RX**: два приёмника с одной binding phrase, Model Match ON, две модели EdgeTX (Receiver ID 0 и 1), каждый RX со своим Model ID; опционально Team Racing-переключатель для быстрого выбора аппарата; failsafe каждого RX и каждого FC — последний рубеж безопасности. Backpack в этой схеме — только телеметрия/сервис, не второй RC-линк. <https://www.expresslrs.org/software/model-config-match/> <https://www.expresslrs.org/software/backpack-telemetry/>

---

## 2. Биндинг и поведение нескольких приёмников

### 2.1 Семантика binding phrase (UID)

- Binding phrase задаётся в ExpressLRS Configurator при прошивке или в WebUI (для устройств с Wi-Fi и ELRS ≥ 3.0). Рекомендация — уникальная фраза от 8 буквенно-цифровых символов. <https://www.expresslrs.org/quick-start/binding/>
- Фраза **не является паролем и не шифрует связь** — это средство анти-коллизий (anti-collision), чтобы не «сбивать» чужие модели; любой, кто знает фразу, может подключиться. <https://www.expresslrs.org/quick-start/binding/>
- Механизм из исходников: фраза хешируется как `MD5("-DMY_BINDING_PHRASE=\"<фраза>\"")`, из дайджеста берутся первые 6 байт — это и есть UID. То же самое делает Web-конфигуратор (`generateUID`). <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/python/build_flags.py> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/python/binary_configurator.py>
- UID используется и для генерации FHSS-последовательности/seed (`OtaGetUidSeed()` → `FHSSrandomiseFHSSsequence()`): устройства с одним UID «прыгают» по одним и тем же частотам. <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/OTA/OTA.h> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx_main.cpp>
- Традиционный биндинг (без фразы): TX отправляет свой UID приёмнику по MSP (в кадре 4 байта UID), приёмник сохраняет его; сохранённый бинд переживает перезагрузки (опция «Volatile Bind» делает бинд энергозависимым). <https://www.expresslrs.org/quick-start/binding/> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx_main.cpp>
- Совместимость: первое число версии прошивки TX и RX должно совпадать (3.x с 3.x и т.п.). <https://www.expresslrs.org/quick-start/binding/>

### 2.2 Несколько приёмников на одном TX

- **Да, несколько приёмников могут быть привязаны к одному пульту.** Документация Model Matching прямо описывает ситуацию: «ExpressLRS uses a binding phrase, which means the transmitter will connect to any receiver built with that binding phrase». <https://www.expresslrs.org/software/model-config-match/>
- Team Racing документирует конфигурацию «Multiple receivers bound to that transmitter's binding phrase, all powered at the same time» как валидную и штатную. <https://www.expresslrs.org/software/teamracing/>
- Обратное правило: **«ExpressLRS rule is one active transmitter per binding phrase»** — два пульта с одной фразой одновременно включать нельзя. <https://www.expresslrs.org/software/teamracing/>

### 2.3 Что происходит, если два привязанных приёмника включены одновременно

**Оба реагируют на стики.** Точное поведение из первоисточников:

1. Оба приёмника с одинаковым UID синхронизируются с TX (одинаковая FHSS-последовательность), оба принимают RC-пакеты. <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx_main.cpp>
2. Оба отдают каналы своим полётным контроллерам: в исходниках фильтр стоит только на Model Match и полноте кадра — «No channels packets to the FC or PWM pins if no model match», т.е. при совпадающем/выключенном Model Match данные проходят к FC на каждом приёмнике. <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx_main.cpp>
3. Документация подтверждает исход: «In a default setup, if the pilot plugged in a new model and armed, both models will respond and arm which is incredibly undesirable». <https://www.expresslrs.org/software/teamracing/>
4. Телеметрия: оба приёмника отвечают в одни и те же телеметрийные слоты (слот вычисляется как `OtaNonce % telemetryRatio`), поэтому телеметрия двух включённых приёмников будет коллизионной/недостоверной — это **вывод из исходников** (`HandleSendDataDl` в rx_main.cpp), прямого текста в документации не найдено. <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx_main.cpp>

**Вывод**: без Model Match или Team Racing одновременно включённые два привязанных приёмника означают, что оба аппарата получают одни и те же команды. Это главный риск схемы, и он штатно устраняется разделением 3.

---

## 3. Model Match: как работает и как настроить

### 3.1 Принцип

- ExpressLRS хранит **отдельный профиль конфигурации для каждого «Receiver number»** (номера приёмника, заданного в модели EdgeTX): Packet Rate, Telem Ratio, Switch Mode, Model Match, Max Power, Dynamic Power. Остальные параметры — глобальные. <https://www.expresslrs.org/software/model-config-match/>
- Термины «Receiver number» (EdgeTX) и «Model Match number / Model ID» (приёмник) — одно и то же значение. <https://www.expresslrs.org/software/model-config-match/>
- При включённом Model Match приёмник **подключается** к TX, но **не отдаёт данные в FC**, если номера не совпадают. Это защищает от управления «не той» моделью (например, от переключения на модель квадрокоптера с настройками дирижабля). <https://www.expresslrs.org/software/model-config-match/>

Таблица поведения из документации: <https://www.expresslrs.org/software/model-config-match/>

| TX ModelMatch | TX Receiver ID | RX Model ID | Результат |
|---|---|---|---|
| Off | любой | Off (255) | подключается и работает как обычно |
| Off | любой | A | подключается, но не работает с FC |
| On | любой | Off (255) | подключается, но не работает с FC |
| On | A | A | подключается и работает как обычно |
| On | B | A | подключается, но не работает с FC |

Важно: **обе стороны должны согласовать режим** — «Both sides of the connection must agree on their Model Match setting». <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>

### 3.2 Где это в OTA-протоколе (исходники)

- SYNC-пакет содержит байты `UID4`, `UID5`; для connection достаточно совпадения `UID4` и верхних 2 бит `UID5` («Only require the first 18 bits of the UID to match to establish a connection»). <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/OTA/OTA.h> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx_main.cpp>
- При включённом Model Match TX XOR-ит Model ID в `UID5` SYNC-пакета: `syncPtr->UID5 ^= (~crsfTransmitter.modelId) & MODELMATCH_MASK`, где `MODELMATCH_MASK = 0x3f`. `modelId` приходит из EdgeTX (поле Receiver number). <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/tx_main.cpp> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/OTA/OTA.h>
- RX сравнивает: `modelMatched = otaSync->UID5 == (UID[5] ^ modelXor)`; при `modelId = 255` (0xff) XOR не действует — matching отключён. RC-кадры к FC/PWM идут только при `connectionHasModelMatch` («the last 6 bits must modelmatch before sending any data to the FC»). <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx_main.cpp>
- RX сообщает статус в телеметрии битом `modelMatch` в LinkStats; TX показывает предупреждение «Model Mismatch» в Lua (`LUA_FLAG_MODEL_MATCH`). <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/OTA/OTA.h> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/tx-crsf/TXModuleParameters.cpp>
- Следствие маски `0x3f`: **эффективно различимы 64 значения Model ID (6 бит)** — «не подтверждено» документацией, это вывод из кода. <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/OTA/OTA.h>

### 3.3 Пошаговая настройка

Из документации: <https://www.expresslrs.org/software/model-config-match/> <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>

1. Задать **Receiver number** в Model Setup → Internal/External RF (на TX12 это страница Setup модели) — например 0 для аппарата A и 1 для аппарата B. Каждая модель EdgeTX должна иметь уникальный номер. <https://edgetx.gitbook.io/edgetx-user-manual/bw-radios/model-select/setup> <https://edgetx.gitbook.io/edgetx-user-manual/color-radios/model-settings/model-setup/internal-external-rf>
2. Убедиться, что нужный приёмник подключён и LQ высокий.
3. В ExpressLRS Lua выставить **Model Match = On** — приёмник запишет себе текущий Receiver number как свой Model Match number. В Lua после значения опции показывается текущий Receiver ID.
4. Альтернатива (Wi-Fi RX): в WebUI приёмника задать «Model Match» напрямую; при этом «Model Match» всё равно должен быть On в Lua. <https://www.expresslrs.org/software/model-config-match/>
5. Повторить для второго приёмника с другой моделью/номером.

Сброс: в Lua выставить Model Match = Off на подключённом приёмнике (очищает номер → 255), либо в WebUI задать 255; кратковременное On→Off / Off→On также перепривязывает/очищает номер («This must be done while the TX module and Receiver are both powered up and connected/bound»). <https://www.expresslrs.org/software/model-config-match/> <https://www.expresslrs.org/quick-start/binding/>

### 3.4 Ограничения и версии

- При несовпадении связь остаётся «полу-подключённой» («Connects but does not communicate to FC») — приёмник не отваливается, LED мигает паттерном «Model Mismatch» (3 быстрых мигания). <https://www.expresslrs.org/software/model-config-match/> <https://www.expresslrs.org/quick-start/binding/>
- Model Match не разделяет RF-параметры «по приёмникам» — он разделяет их «по Receiver number»; Packet Rate и пр. общие для всех аппаратов, привязанных к одному номеру. <https://www.expresslrs.org/software/model-config-match/>
- Версии: страница документации существует с 20.08.2021, механизм присутствует в актуальной прошивке (master, ветка 4.x) — **точная версия появления в release notes не найдена, «не подтверждено»**. Настройка через WebUI относится к эпохе ELRS 3.x (Web UI представлен в 3.0). <https://www.expresslrs.org/software/model-config-match/> <https://www.expresslrs.org/quick-start/webui/>
- Смена Model Match на лету меняет поведение линка (Lua предупреждает о возможных desync/FAILSAFE при изменении параметров). <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>

---

## 4. Один пульт, два модуля (internal + external) — возможно ли

### 4.1 Железо TX12 MkII

- Внутренний RF: чип **ExpressLRS (ELRS)** (вариант CC2500 — другой), диапазон 2.400–2.480 ГГц; **Module Bay: JR-compatible module bay for additional modules**; прошивки: EdgeTX (пульт) / ExpressLRS (RF-модуль). <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller>
- Значит, внешний ELRS-модуль (Ranger Nano/Micro, Bandit и т.п. — линейка модулей RadioMaster) физически устанавливается в бей. <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller>

### 4.2 EdgeTX: два модуля одновременно

- В EdgeTX секции Internal RF и External RF настраиваются одинаково и **независимо включаются/выключаются** для каждой модели («The Internal / External RF modules are 'active' for a model when the buttons are yellow»). Оба модуля могут быть активны одновременно. <https://edgetx.gitbook.io/edgetx-user-manual/color-radios/model-settings/model-setup/internal-external-rf> <https://edgetx.gitbook.io/edgetx-user-manual/bw-radios/model-select/setup>
- У каждого модуля свой **Receiver number** (для CRSF — то, что ELRS называет Model ID). <https://edgetx.gitbook.io/edgetx-user-manual/color-radios/model-settings/model-setup/internal-external-rf>
- **Но**: оба модуля транслируют каналы одной и той же модели. Поле «Channel Range — Channels that will be used» задаётся для каждого модуля, однако это диапазон каналов *одной модели*, а не независимые наборы органов управления: стики/переключатели пульта физически общие. <https://edgetx.gitbook.io/edgetx-user-manual/color-radios/model-settings/model-setup/internal-external-rf>
- Следствие: два активных модуля = два линка с **одинаковыми командами** (если не разделить Channel Range между модулями; как ELRS пронумерует каналы на приёмнике при узком диапазоне — **не подтверждено**, вынести на проверку железа, раздел 8). Независимое «одновременное управление двумя аппаратами разными ручками» с одного пульта первоисточниками **не подтверждено**.
- Рабочий паттерн из документации ELRS — **переключение модели пульта** как переключение RF-профиля: «a single drone being used for long-range and freestyle can have its RF params switched quickly by changing the model on the radio»; и для Gemini: «Use Model Config Matching to set the correct antenna mode based on the active Model on the radio». <https://www.expresslrs.org/software/model-config-match/> <https://www.expresslrs.org/software/gemini/>

### 4.3 Переключение модели: переинициализация и задержка

- Переключение модели в EdgeTX: Manage Models (цветные) / Model Select (монохромные, TX12 MkII — монохромный 128×64 LCD). <https://edgetx.gitbook.io/edgetx-user-manual/color-radios/select-model> <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller>
- При смене модели TX-модуль берёт конфигурацию, сохранённую для Receiver number этой модели (Packet Rate, Telem Ratio, Model Match, Power...). <https://www.expresslrs.org/software/model-config-match/>
- **Точное время переинициализации модуля/переподключения приёмника в документации не найдено — «не подтверждено».** Косвенно: изменение Packet Rate «FORCES A DISCONNECT» (не менять в полёте), а изменение параметров при активном арминге может дать desync и FAILSAFE. <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>
- Механика безопасности при переключении модели (с Model Match): выбранный RX начинает получать совпадающий SYNC и отдаёт каналы; «чужой» RX видит mismatch и **прекращает отдачу каналов в свой FC**. <https://www.expresslrs.org/software/model-config-match/> <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx_main.cpp>

### 4.4 Роль Backpack

- TX Backpack **не является вторым RC-линком**. Его функции: форвардинг CRSF-телеметрии по ESPNOW/Wi-Fi («forward CRSF telemetry frames to any peer... Every telemetry message that your transmitter receives from the craft will be re-transmitted via ESPNOW»), MAVLink через Wi-Fi UDP (для GCS), VTX Admin. <https://www.expresslrs.org/software/backpack-telemetry/> <https://www.expresslrs.org/software/mavlink/>
- В схеме «1 TX + 2 RX» backpack полезен только как телеметрийный/сервисный мост **активного** линка (телеметрия именно того приёмника, который сейчас подключён). Второго канала управления он не даёт. <https://www.expresslrs.org/software/backpack-telemetry/>

---

## 5. Настройка приёмников (WiFi UI / Lua)

### 5.1 WebUI приёмника (EP1/EP2 — ESP-based, Wi-Fi)

EP1/EP2 — ESP-based приёмники с Wi-Fi (WebUI доступен без дополнительного железа). <https://www.expresslrs.org/quick-start/receivers/hmep2400/> <https://www.expresslrs.org/quick-start/webui/>

Вход в Wi-Fi: авто-Wi-Fi при отсутствии связи (~60 с, LED быстро мигает), либо Lua → Wifi Connectivity → Enable RX WiFi, либо удержание boot-кнопки 5 с. Подключение к AP «ExpressLRS RX…», пароль `expresslrs`, страница `http://10.0.0.1/` или `http://elrs_rx.local`. <https://www.expresslrs.org/quick-start/webui/>

Настраивается на приёмнике (WebUI / Lua → Other Devices):

| Параметр | Где | Источник |
|---|---|---|
| Model Match (Model ID; 255 = выкл.) | WebUI / присваивается из Lua вкл. Model Match | <https://www.expresslrs.org/software/model-config-match/> |
| Team Race: Channel + Position | Lua → Other Devices → приёмник → Team Race | <https://www.expresslrs.org/software/teamracing/> |
| Failsafe (для PWM-выводов): режим + позиции | WebUI (Connections tab), Lua [Set Failsafe Pos] | <https://www.expresslrs.org/quick-start/webui/> <https://www.expresslrs.org/quick-start/transmitters/lua-howto/> |
| SBUS Failsafe: No Pulses / Last Pos | Lua → Other Devices | <https://www.expresslrs.org/quick-start/transmitters/lua-howto/> |
| Serial Protocol (CRSF/SBUS/SUMD/Inverted...), baud | WebUI (Serial tab), Lua (Protocol) | <https://www.expresslrs.org/quick-start/webui/> <https://www.expresslrs.org/quick-start/transmitters/lua-howto/> |
| Antenna Mode (Diversity/Ant1/Ant2) | Lua (для RX с diversity) | <https://www.expresslrs.org/quick-start/transmitters/lua-howto/> |
| Wi-Fi credentials, обновление прошивки, Import/Export конфига | WebUI (WiFi/Update/Import-Export tabs) | <https://www.expresslrs.org/quick-start/webui/> |
| Binding / сброс бинда (Volatile Bind) | WebUI/Lua; бинд-режим 3x power cycle / кнопка (ELRS ≥ 3.4) | <https://www.expresslrs.org/quick-start/binding/> |

### 5.2 Настраивается на TX (Lua / модель EdgeTX), per Receiver number

| Параметр | Где | Источник |
|---|---|---|
| Receiver number (Model ID) | EdgeTX: Model Setup → Internal/External RF | <https://edgetx.gitbook.io/edgetx-user-manual/bw-radios/model-select/setup> |
| Model Match On/Off (со стороны TX) | ExpressLRS Lua | <https://www.expresslrs.org/quick-start/transmitters/lua-howto/> |
| Packet Rate, Telem Ratio, Switch Mode | ExpressLRS Lua (сохраняются per Receiver number) | <https://www.expresslrs.org/software/model-config-match/> |
| Max Power, Dynamic Power | ExpressLRS Lua | <https://www.expresslrs.org/software/model-config-match/> |
| Каналы/миксы/Outputs (что летит в эфир) | EdgeTX: модель (Inputs/Mixes/Outputs) | <https://edgetx.gitbook.io/edgetx-user-manual/bw-radios/model-select/setup> |
| Binding (кнопка [Bind] в Lua) | ExpressLRS Lua | <https://www.expresslrs.org/quick-start/binding/> |

Примечания: индикатор связи в Lua — «C» в правом верхнем углу; «Model Mismatch» — приёмник на связи, но выбрана не та модель; сообщение «Armed» предупреждает о том, что смена параметров может дать FAILSAFE. <https://www.expresslrs.org/quick-start/transmitters/lua-howto/> <https://www.expresslrs.org/quick-start/binding/>

---

## 6. Безопасность и failsafe

### 6.1 Failsafe каждого приёмника

- Режимы failsafe в прошивке RX: `FAILSAFE_NO_PULSES`, `FAILSAFE_LAST_POSITION`, `FAILSAFE_SET_POSITION` (для PWM-выводов настраиваются позиции). <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/include/common.h> <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>
- Для SBUS-вывода: «No Pulses» — RX перестаёт отправлять сообщения; «Last Pos» — продолжает слать последние позиции с битом Failsafe. <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>
- Для нашего варианта (EP1/EP2 → FC по CRSF, `serialrx_inverted = off`, `serialrx_halfduplex = off`, Telemetry = Enabled) поведение при потере линка — **на стороне FC**: RX перестаёт обновлять каналы, и FC «should failsafe as normal» (формулировка из Team Racing-документации). <https://www.expresslrs.org/quick-start/receivers/configuring-fc/> <https://www.expresslrs.org/software/teamracing/>
- Точные политики failsafe Betaflight/INAV/ArduPilot (arming, kill switch, время таймаута) в разрешённых первоисточниках не рассматриваются — **«не подтверждено»**, настраивать по документации соответствующей FC.

### 6.2 Поведение при потере линка / исключение двойной реакции

- При отсутствии Model Match **оба** включённых приёмника отдают каналы и оба армятся. Гарантировать реакцию только нужного аппарата можно двумя штатными механизмами: <https://www.expresslrs.org/software/teamracing/>
  1. **Model Match** (рекомендуется, раздел 3): «чужой» RX при активной модели видит mismatch и не отдаёт каналы в FC (включая PWM-пины: «No channels packets to the FC or PWM pins if no model match»). <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/src/rx_main.cpp>
  2. **Team Racing** (ELRS ≥ 3.4.0): выбор активного приёмника переключателем (задаётся Channel + Position на каждом RX); «Any non-selected model is failsafed and will have its telemetry disabled», неактивный RX «не выводит PWM или channel data via UART». <https://www.expresslrs.org/software/teamracing/> <https://github.com/ExpressLRS/ExpressLRS/releases/tag/3.4.0>
- Ограничение Team Racing: все аппараты используют одни и те же RF-параметры (packet rate/switch mode), и документация прямо **не рекомендует** держать несколько аппаратов в воздухе одновременно, переключая их TeamRace-свитчем. <https://www.expresslrs.org/software/teamracing/>
- Аминг-логика целиком на FC (ELRS лишь транслирует состояние канала/флага armed в OTA-кадре). Порядок эксплуатации: армить только после проверки, что выбран нужный аппарат; при смене модели/позиции TeamRace-свитча — сначала disarm. <https://github.com/ExpressLRS/ExpressLRS/blob/master/src/lib/OTA/OTA.h> <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>
- Фраза бинда — не секрет и не шифрование (раздел 2.1): используйте уникальную фразу, чтобы чужой TX с другой фразой не мог подключиться (анти-коллизии, не безопасность в криптографическом смысле). <https://www.expresslrs.org/quick-start/binding/>
- Один активный передатчик на фразу: не запускать второй TX с той же фразой. <https://www.expresslrs.org/software/teamracing/>
- Опция «Volatile Bind» (Lua/WebUI): бинд стирается при перезагрузке RX — удобно для стендовых тестов, неудобно для эксплуатации. <https://www.expresslrs.org/quick-start/binding/>

---

## 7. Альтернативы и рекомендация

### 7.1 Варианты

| Вариант | Суть | Оценка по первоисточникам |
|---|---|---|
| **A. Model Match + 2 модели EdgeTX** | Модель 1 (Receiver ID 0) ↔ RX1, Модель 2 (Receiver ID 1) ↔ RX2; переключение модели выбирает аппарат | Штатный механизм; «чужой» RX молчит в FC. Конфиги TX-модуля переключаются вместе с моделью. <https://www.expresslrs.org/software/model-config-match/> |
| **B. Team Racing (≥ 3.4.0)** | Одна модель, свитч выбирает активный RX; неактивный — failsafe + телеметрия off | Быстрое переключение без смены модели; общие RF-параметры и общие каналы для обоих аппаратов; не для одновременного полёта. <https://www.expresslrs.org/software/teamracing/> |
| **C. Внешний ELRS-модуль в JR-бее** | Второй независимый RF-линк (своя частотная пара/свой UID-модуль) | Железо TX12 позволяет (JR-compatible bay); но оба модуля шлют каналы одной модели → оба аппарата реагируют одинаково, пока не разделены модели/Channel Range (поведение последнего — «не подтверждено»). <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller> <https://edgetx.gitbook.io/edgetx-user-manual/color-radios/model-settings/model-setup/internal-external-rf> |
| **D. Второй пульт** | Полностью независимый линк и независимое одновременное управление (своей binding phrase на каждом TX) | Единственный полностью подтверждённый путь к **одновременному независимому** управлению двумя аппаратами (правило «one active transmitter per binding phrase» — значит два TX = две фразы = два независимых UID-домена). Дешёвые ELRS-пульты существуют (та же линейка RadioMaster), конкретные цены — «не подтверждено». <https://www.expresslrs.org/software/teamracing/> <https://radiomasterrc.com/products/tx12-mark-ii-radio-controller> |
| **E. Второй аппарат по Wi-Fi/дашборду** | MAVLink через backpack Wi-Fi UDP (телеметрия/параметры/миссии), не RC-управление | Подтверждено для телеметрии/управления миссиями через GCS (ELRS ≥ 3.5 + TX Backpack ≥ 1.5); не заменяет RC-линк; AirPort официально не рекомендован для MAVLink с 3.5. <https://www.expresslrs.org/software/mavlink/> <https://www.expresslrs.org/software/backpack-telemetry/> |

### 7.2 Рекомендуемая схема (1 TX + 2 RX)

1. **Оба EP1/EP2 — одна binding phrase** (уникальная), прошивка одной мажорной ветки с TX-модулем. <https://www.expresslrs.org/quick-start/binding/>
2. **Model Match ON на всех**: модель «Dirigible-1» → Receiver ID 0 → RX1 (Model ID 0); модель «Dirigible-2» → Receiver ID 1 → RX2 (Model ID 1). Переключение модели гарантирует, что не выбранный RX не отдаёт каналы в свой FC. <https://www.expresslrs.org/software/model-config-match/>
3. **Опционально Team Racing** (если прошивка ≥ 3.4.0) — для выбора аппарата свитчем без смены модели; помнить про общие RF-параметры и запрет одновременного полёта. <https://www.expresslrs.org/software/teamracing/>
4. **Не включать питание обоих аппаратов одновременно без Model Match/Team Racing** — иначе оба реагируют на стики. <https://www.expresslrs.org/software/teamracing/>
5. **Backpack** — только телеметрия/MAVLink/Wi-Fi дашборд активного аппарата (удобно для наземного мониторинга второго дирижабля, стоящего на земле). <https://www.expresslrs.org/software/mavlink/>
6. Если понадобится **одновременное** независимое управление двумя аппаратами — второй пульт (вариант D); внешний модуль (C) сам по себе не решает задачу из-за общих каналов модели.

---

## 8. Что проверить на железе (чек-лист)

1. [ ] Версии прошивок: TX-модуль TX12 и оба EP1/EP2 — одной мажорной ветки (3.x/4.x); для EP-приёмников при обновлении с 2.x через Wi-Fi сначала прошить 2.5.2, затем 3.x (адвизори Happymodel EP). <https://www.expresslrs.org/quick-start/receivers/hmep2400/>
2. [ ] Оба RX прошиты с **одной** binding phrase (уникальной); у TX — та же фраза. <https://www.expresslrs.org/quick-start/binding/>
3. [ ] Модель 1: Internal RF = CRSF, Receiver ID 0, Model Match On; модель 2: Receiver ID 1, Model Match On (Lua показывает «(ID: N)» рядом с Model Match). <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>
4. [ ] RX1: Model ID 0; RX2: Model ID 1 (присвоить через Lua Model Match On при активной нужной модели или через WebUI). <https://www.expresslrs.org/software/model-config-match/>
5. [ ] Проверить признаки mismatch: LED RX — 3 быстрых мигания, Lua — «Model Mismatch» при выбранной «не той» модели. <https://www.expresslrs.org/quick-start/binding/>
6. [ ] Тест №1 (без винтов/с закреплённой тягой): включить ОБА аппарата, выбрать модель 1 — реагирует только аппарат 1; переключить на модель 2 — только аппарат 2. Зафиксировать наблюдаемое время переключения (в документации не нормировано — «не подтверждено»).
7. [ ] Тест №2: с Model Match Off (временно) убедиться в понятном риске — оба реагируют; вернуть On. <https://www.expresslrs.org/software/teamracing/>
8. [ ] Опционально Team Racing: задать Channel/Position на каждом RX, проверить, что неактивный RX уходит в failsafe и его телеметрия пропадает. <https://www.expresslrs.org/software/teamracing/>
9. [ ] Failsafe каждого RX: для PWM/SBUS-выводов — режим No Pulses/Set Position; для CRSF — проверить failsafe соответствующего FC (Betaflight/INAV/ArduPilot) на отсутствие RC-кадров. <https://www.expresslrs.org/quick-start/transmitters/lua-howto/> <https://www.expresslrs.org/quick-start/receivers/configuring-fc/>
10. [ ] FC каждого аппарата: Serial RX = CRSF на нужном UART, `serialrx_inverted = off`, `serialrx_halfduplex = off`, Telemetry = Enabled. <https://www.expresslrs.org/quick-start/receivers/configuring-fc/>
11. [ ] Телеметрия: Telem Ratio ≠ Off; в EdgeTX Model Setup → Telemetry — Discover new sensors для каждого аппарата (сенсоры пересоздаются после смены модели). <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>
12. [ ] Проверить гипотезу «разделение Channel Range между внутренним и внешним модулями» (если планируется схема C): нумерация каналов на RX при узком диапазоне — **не подтверждено**, замерить Channel Monitor на FC. <https://edgetx.gitbook.io/edgetx-user-manual/color-radios/model-settings/model-setup/internal-external-rf>
13. [ ] Замерить задержку «смена модели → полный контроль» и «потеря линка → failsafe FC» на своих FC/прошивках — в первоисточниках не нормировано.
14. [ ] Backpack (опц.): включить Telemetry = ESPNOW / MAVLink Wi-Fi для наземного дашборда; убедиться, что это не влияет на RC-связь. <https://www.expresslrs.org/software/backpack-telemetry/> <https://www.expresslrs.org/software/mavlink/>
15. [ ] Аминг-процедура: армить только выбранный аппарат после визуальной/LED-проверки выбора («C» в Lua, верный Model ID). <https://www.expresslrs.org/quick-start/transmitters/lua-howto/>

---

Исследование выполнено AI-агентом; перед использованием проверить пункты раздела 8.
