# Топологии управления флотом из нескольких аппаратов при ограниченном железе

Исследование: как управлять двумя дирижаблями (2× Mamba F722 со своей прошивкой, MAVLink 2 по Wi-Fi через ESP32-мост, RC — ELRS/CRSF) при строго ограниченном железе: 1 пульт RadioMaster TX12 MkII (ELRS 2.4 ГГц + backpack), 2 ELRS-приёмника EP1/EP2, ~5 ESP32, 1 Raspberry Pi 5 (базовая станция: bridge + дашборд). Планируются автономные миссии, заливаемые на борт.

Все утверждения сопровождены ссылками на первоисточники (официальная документация QGroundControl, ArduPilot, MAVLink, MAVSDK, Bitcraze, ROS/MAVROS, PX4 и исследовательские статьи arXiv/IEEE). То, что не найдено в первоисточниках, явно помечено как **«не подтверждено»**. Смежные материалы: `research-elrs-mavlink-compat.md` (MAVLink поверх ELRS, backpack, порты) и `research-radio-firmware.md` (RC-часть, Model Match) в этой же папке.

---

## 1. Краткое резюме

1. **Адресация в мульти-аппаратных GCS строится на MAVLink SysID**: каждому аппарату — уникальный `MAV_SYSID` (1, 2, …), команды и миссии несут поля `target_system`/`target_component`; GCS по конвенции берёт SysID из верхнего конца диапазона (255). QGroundControl, MAVProxy, MAVSDK, MAVROS работают по этой модели, и все они «умеют» несколько аппаратов поверх одной UDP-сети (нужны только уникальные SysID). <https://mavlink.io/en/guide/routing.html> <https://mavlink.io/en/services/mavlink_id_assignment.html> <https://ardupilot.org/copter/docs/common-multi-vehicle-flying.html>
2. **Один Wi-Fi-эфир на оба борта — рабочая схема, подтверждённая практикой**: ArduPilot прямо описывает мульти-аппаратные полёты через mesh-совместимые телеметрийные мосты (DroneBridge ESP32, RFD900): «1 радио на аппарат + 1 на наземную станцию». Наши ESP32-мосты укладываются в этот паттерн. <https://ardupilot.org/copter/docs/common-multi-vehicle-flying.html>
3. **RC-канал у нас один (один пульт)** — это главное отличие от рекомендаций «RC transmitter for each vehicle» из той же страницы ArduPilot. Переключение между аппаратами — через модели EdgeTX + ELRS Model Match, который гарантирует, что приёмник не отдаёт управление в FC, если номер модели не совпадает («Connects but does not communicate to FC»). <https://ardupilot.org/copter/docs/common-multi-vehicle-flying.html> <https://www.expresslrs.org/software/model-config-match/>
4. **Топология (г) «гибрид» — наиболее устойчивая**: пульт (низкая задержка, независимый от Wi-Fi канал) ведёт один приоритетный аппарат; второй летит автономной миссией с мониторингом и низкочастотными командами с дашборда RPi. Чистое «управление с дашборда» годится только как низкочастотный канал: паттерн «proof of life» из PX4 Offboard (непрерывный поток setpoint ≥2 Гц, иначе failsafe) показывает, что внешнее управление должно быть непрерывным потоком с таймаутом, а не разовыми командами. <https://docs.px4.io/main/en/flight_modes/offboard.html>
5. **Арбитража конфликтующих команд MAVLink не определяет**: допускается только один выполняющийся long-running command (повтор — `MAV_RESULT_TEMPORARILY_REJECTED`), а приоритет «RC vs GCS» — зона ответственности прошивки. MAVROS прямо предупреждает, что RC-override «not recommended to use in automatic control because lack of safety mechanisms», а в ArduPilot допуск на управление через GCS фильтруется параметром `SYSID_MYGCS`. Значит, правило «один источник — один канал управления» нужно закладывать в свою прошивку. <https://mavlink.io/en/services/command.html> <https://wiki.ros.org/mavros>
6. **Потери связи**: ArduPilot задаёт референс таймингов — radio failsafe по тишине RC >1 с (`RC_FS_TIMEOUT`), GCS failsafe по тишине HEARTBEAT >5 с (`FS_GCS_TIMEOUT`); причём «продолжить миссию в Auto» и «продолжить пилотируемый полёт» — опциональные биты `FS_OPTIONS`, и после восстановления связи автоматического возврата в прежний режим не происходит. <https://ardupilot.org/copter/docs/radio-failsafe.html> <https://ardupilot.org/copter/docs/gcs-failsafe.html>
7. **Опыт похожих проектов подтверждает применимость «одного радио на N аппаратов» при низкой частоте команд**: Bitcraze Swarm — один crazyradio на рой (адреса в одном канале), команды «параллельно или последовательно»; CrazyChoir (ROS 2) — один dongle на группу Crazyflie, позиционные setpoint «в несколько герц», что специально сделано для снижения нагрузки на общий канал. Для нашего медленного флота из 2 аппаратов это запас большой. <https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/0.1.34/user-guides/sbs_swarm_interface/> <https://arxiv.org/abs/2302.00716>

---

## 2. Мульти-аппаратные GCS: как адресуются команды (SysID)

### 2.1 Модель адресации MAVLink

- MAVLink-сеть состоит из **систем** (аппараты, GCS, антенные трекеры), каждая — из одного или нескольких **компонентов** (автопилот, камера…). У системы — уникальный **System ID**, у компонента — уникальный внутри системы **Component ID**; оба значения 1–255. <https://mavlink.io/en/guide/routing.html>
- Команды адресуются полями `target_system` (кто выполняет) и `target_component`; если поля опущены или равны 0 — сообщение считается **broadcast**. Компонент обрабатывает сообщение, если оно broadcast либо адресовано его паре sysid/compid; адресные сообщения пересылаются (routing) только на те каналы, откуда ранее видели целевую систему. <https://mavlink.io/en/guide/routing.html>
- **Распределение SysID — ручное** (автоматического аллокатора нет; MAVLink его и не предоставляет). Конвенция: автопилоты получают последовательно растущие ID от 1 (1 — дефолт автопилота), GCS — убывающие от 255, SDK — в середине диапазона. «If you have multiple vehicles, ground stations, or other systems on the same network, you will need to ensure they are each allocated their own ID.» <https://mavlink.io/en/services/mavlink_id_assignment.html>
- SysID автопилота задаётся параметром стека: `MAV_SYSID` (ArduPilot; `SYSID_THISMAV` в прошивках 4.6 и ранее) / `MAV_SYS_ID` (PX4). <https://ardupilot.org/mavproxy/docs/getting_started/multi.html> <https://mavlink.io/en/services/mavlink_id_assignment.html>
- **Миссии адресуются так же**: сообщения Mission-протокола (`MISSION_COUNT`, `MISSION_REQUEST_INT`, `MISSION_ITEM_INT`, `MISSION_ACK`, `MISSION_CURRENT`, `MISSION_SET_CURRENT`, `MISSION_CLEAR_ALL`) несут `target_system`/`target_component` и `mission_type` (MISSION / FENCE / RALLY); в `MISSION_ACK.opaque_id` при загрузке возвращается ID плана, сгенерированный прошивкой. <https://mavlink.io/en/services/mission.html>
- **Команды**: `COMMAND_LONG`/`COMMAND_INT` + `COMMAND_ACK`; «only one instance of a particular long running command can execute at a time» — повтор выполняющейся команды должен быть отклонён с `MAV_RESULT_TEMPORARILY_REJECTED`. <https://mavlink.io/en/services/command.html>
- Синхронизация времени между компонентами — отдельный протокол `TIMESYNC` (оценка смещения часов по round-trip). <https://mavlink.io/en/services/timesync.html>

### 2.2 QGroundControl

- QGC по умолчанию умеет auto-connect, в т.ч. **«UDP — auto-connect via UDP broadcast»**; вручную создаются ссылки типов Serial/TCP/UDP (UDP: local port, remote hosts). <https://docs.qgroundcontrol.com/master/en/qgc-user-guide/settings_view/comm_links.html>
- Механика мульти-аппаратности (dev guide): «LinkManager always has a UDP port open waiting for a vehicle heartbeat» → при получении HEARTBEAT «MultiVehicleManager … creates a new vehicle object based on the information in the HEARTBEAT message»; далее для каждого Vehicle свои PARAM/Mission-загрузки. Иными словами, **оба аппарата могут работать в одну UDP-ссылку QGC — они различаются по SysID из HEARTBEAT**. <https://docs.qgroundcontrol.com/master/en/qgc-dev-guide/communication_flow.html>
- В Fly View «Map: Displays the positions of all connected vehicles and the mission for the current vehicle» — т.е. есть понятие «текущего» аппарата, команды и миссии уходят ему. <https://docs.qgroundcontrol.com/master/en/qgc-user-guide/fly_view/fly_view.html>
- Мульти-аппаратный UI подтверждается и инструментом Mock Link: «Mock Link allows you to create and stop links to multiple simulated (mock) vehicles… When there is more than one connection the multiple-vehicle UI will appear». <https://docs.qgroundcontrol.com/master/en/qgc-dev-guide/tools/mock_link.html>
- Конкретный дефолтный UDP-порт QGC в текущей документации **не подтверждён** (порт задаётся в настройках ссылки). Для справки: ELRS TX Backpack шлёт телеметрию в GCS на UDP 14550 и слушает 14555 — см. `research-elrs-mavlink-compat.md`, <https://www.expresslrs.org/software/mavlink/>.

### 2.3 MAVProxy

- Требование: «all vehicles … have different `MAV_SYSID` parameter values». <https://ardupilot.org/mavproxy/docs/getting_started/multi.html>
- Активным считается один аппарат («active vehicle»): «Most MAVProxy modules are designed to talk to only 1 vehicle at a time… To change which vehicle is active, use the Vehicle dropdown menu». Команда `vehicle <n>` переключает активный аппарат, `alllinks <cmd>` шлёт команду всем по очереди (например, `alllinks mode rtl`). <https://ardupilot.org/mavproxy/docs/getting_started/multi.html>
- Модуль `swarm` — GUI для роёв «typically 2-10 vehicles»: смена режимов (по одному и группой), arm/disarm, «Kill-switch to immediately disarm»; предварительно настраиваются `MAV_SYSID` и `FOLL_SYSID`. <https://ardupilot.org/mavproxy/docs/modules/swarm.html>

### 2.4 MAVSDK

- Класс `Mavsdk` «is used to discover vehicles and manage active connections»: `systems()` возвращает все обнаруженные системы, `subscribe_on_new_system()` уведомляет о появлении нового; плагины (Action, Telemetry, Mission…) создаются **на каждый `System` отдельно**. <https://mavsdk.mavlink.io/main/en/cpp/api_reference/classmavsdk_1_1_mavsdk.html>
- Официальный пример `multiple_drones` подключает несколько URL-соединений («udpin://0.0.0.0:14540 udpin://0.0.0.0:14541» — свой UDP-порт на аппарат), дожидается обнаружения всех систем («We usually receive heartbeats at 1Hz») и параллельно выполняет takeoff/land для каждого `System`. <https://github.com/mavlink/MAVSDK/blob/main/cpp/examples/multiple_drones/multiple_drones.cpp>
- Пример `fly_multiple_drones` принимает пары «UDP-порт + файл плана (.plan)» на каждый дрон и заливает свой план каждому — готовый шаблон «синхронизации миссий» для двух аппаратов. <https://github.com/mavlink/MAVSDK/blob/main/cpp/examples/fly_multiple_drones/fly_multiple_drones.cpp>
- Отдельного документа «MAVSDK swarm» в доках нет; рабочая схема — несколько соединений/систем в одном `Mavsdk` (по примерам выше). **Не подтверждено**: встроенная координация/арбитраж между аппаратами в MAVSDK.

### 2.5 ROS / MAVROS

- Узел MAVROS адресует FCU параметрами `~target_system_id` (default 1) и `~target_component_id` (default 1), сам идентифицируется `~system_id` (default 1) и `~component_id` (default 240); идентификаторы можно переопределить в URL (`udp://…?ids=sysid,compid`), «ids from URL overrides ids given by parameters». <https://wiki.ros.org/mavros>
- Следствие для мульти-аппаратности: по одному узлу MAVROS (свой namespace и свои `target_system_id`) на каждый аппарат — стандартный приём; каждый узел работает со «своим» SysID. <https://wiki.ros.org/mavros>
- Важное предупреждение там же, про RC-override: «APM requires setup FCU param SYSID_MYGCS to match mavros system id. **Not recommended to use in automatic control because lack of safety mechanisms.** Use one of setpoint plugins and OFFBOARD mode.» <https://wiki.ros.org/mavros>

### 2.6 Что реально работает по одной Wi-Fi-сети

- Все перечисленные GCS/SDK различают аппараты по **SysID в HEARTBEAT**, а не по транспорту: общий UDP-порт (QGC), разные UDP-порты (MAVSDK-примеры) или разные узлы MAVROS — всё рабочие варианты. <https://docs.qgroundcontrol.com/master/en/qgc-dev-guide/communication_flow.html> <https://github.com/mavlink/MAVSDK/blob/main/cpp/examples/multiple_drones/multiple_drones.cpp> <https://wiki.ros.org/mavros>
- Аппараты с mesh-совместимыми мостами (в т.ч. **DroneBridge ESP32**) подключаются по схеме «1 радио на аппарат + 1 на GCS» — это прямо рекомендованный ArduPilot способ мульти-аппаратных полётов без пары радиомодемов на каждый борт. <https://ardupilot.org/copter/docs/common-multi-vehicle-flying.html>
- Условие корректной работы: **уникальные `MAV_SYSID` на обоих бортах** (иначе GCS не сможет разделить потоки), и по желанию — пониженные частоты телеметрии: «Optionally reduce the telemetry data rate for each vehicle to reduce network traffic». <https://ardupilot.org/copter/docs/common-multi-vehicle-flying.html>

---

## 3. Сравнение топологий управления

Общие ориентиры по задержкам (честные, без выдумывания цифр для нашего железа):

- RC-канал ELRS документация характеризует как «low latency RC link»; конкретные цифры задержки для пары TX12 MkII + EP1/EP2 — **не подтверждено** (см. смежное исследование `research-elrs-mavlink-compat.md`). <https://github.com/ExpressLRS/ExpressLRS/releases/tag/3.5.0>
- Экспериментальное исследование пилотирования квадрокоптера при задержках 0.2/0.4/0.6/0.8/1.0 с: «High latency values also increased task completion time … and reduced average flight speed»; рост задержки повышал и «симуляторную болезнь». Там же: «A common upper bound for tolerable latency in VR systems is usually taken as 20 ms». Вывод для нас: даже 0.5–1.0 с задержки не «убивают» управление медленным аппаратом, но заметно деградируют; для FPV/быстрого манёвра нужны десятки мс. <https://arxiv.org/abs/1807.11123>
- Для контура «дашборд → борт» важен паттерн PX4 Offboard: внешний контроллер обязан слать непрерывный «proof of life» поток setpoint **≥2 Гц**, иначе срабатывает offboard-loss failsafe (`COM_OF_LOSS_T`, действие `COM_OBL_RC_ACT`) — т.е. Wi-Fi-управление должно быть потоковым и с таймаутом, а не «шлём команду когда получилось». <https://docs.px4.io/main/en/flight_modes/offboard.html>
- Человек-оператор — узкое место: веб-эксперимент по телепилотированию одного vs двух роботов показал «the hardship for a single human when teleoperating with more than one robot, which indicates the necessity of shared autonomy in multi-robot systems». <https://arxiv.org/abs/2212.06462>
- **Не подтверждено**: готовые цифры задержки именно для цепочки «RPi 5 → Wi-Fi → ESP32 → UART → Mamba F722» (нужен замер, см. раздел 8).

| Топология | Задержка | Надёжность | Риски | Требования к железу |
|---|---|---|---|---|
| (а) Один пульт, переключение моделей (EdgeTX + ELRS Model Match) | Минимальная (RC-канал ELRS, «low latency») | Высокая для *активного* аппарата; второй в момент переключения без RC | При переключении модели второй аппарат без ручного управления; ошибочное переключение модели; телеметрия ELRS/bird идёт только от активной модели (вывод из Model Match — проверить, см. §8) | Имеющееся: TX12 MkII + 2×EP; прошивки с Model Match |
| (б) Автономные миссии на обоих + мониторинг с дашборда | Задержка некритична (миссия на борту) | Высокая: независимость от Wi-Fi и пульта после старта | Ошибки планирования/карты UWB; рассинхрон стартов; нет оперативного вмешательства без переключения режим | FC с приёмом миссий (наш случай), RPi/дашборд для мониторинга |
| (в) Управление с дашборда (виртуальные ручки по Wi-Fi) | Суммарно Wi-Fi + мост + обработка; типичные значения для нашей цепочки **не подтверждено** (замерить); ориентир: деградация уже с ~0.2 с, VR-порог 20 мс | Средняя/низкая: общий Wi-Fi-эфир, обрыв = потеря управления; MAVROS: RC-override «lack of safety mechanisms» | Троттлинг/потери Wi-Fi; конфликт с RC-каналом; нужен watchdog «proof of life» ≥2 Гц + failsafe | RPi + ESP32-мост на каждом борту (есть); FC с приёмом setpoint/команд |
| (г) Гибрид: пульт на приоритетный аппарат, второй — автономно/с дашборда | Пульт-канал минимальный; второй — как (б)/(в) | Наиболее устойчивая: два независимых канала (ELRS и Wi-Fi) | Пульт обслуживает только один аппарат; при аварии на втором — время на реакцию (переключение модели/команды с дашборда) | Всё уже имеющееся; максимум пользы от Model Match |

Опорные факты к таблице:

- (а) ELRS Model Match: приёмник «will connect to the handset, but no data will be sent from the receiver to the flight controller», если `Receiver number` (OpenTX/EdgeTX) ≠ `Model Match number` (приёмник) — защита от управления «не тем» аппаратом при переключении моделей; конфигурация (packet rate, telem ratio, switch mode, мощность) хранится per-Receiver number. <https://www.expresslrs.org/software/model-config-match/>
- (а) Типовая рекомендация ArduPilot для мульти-аппаратных полётов — «RC transmitter for each vehicle»; у нас столько нет, поэтому вариант (а) — компромисс, а не рекомендуемая конфигурация. <https://ardupilot.org/copter/docs/common-multi-vehicle-flying.html>
- (б) Миссии заливаются на борт заранее по Mission-протоколу (адресно, по `target_system`), борт исполняет их автономно; телеметрия `MISSION_CURRENT`/`MISSION_ITEM_REACHED` позволяет дашборду следить за прогрессом. <https://mavlink.io/en/services/mission.html>
- (в) Для управления с дашборда годятся команды/сообщения низкой частоты: Guided-подобные setpoint (`SET_POSITION_TARGET_LOCAL_NED`, `SET_POSITION_TARGET_GLOBAL_INT`, `SET_ATTITUDE_TARGET`) и `MAV_CMD_*` через `COMMAND_LONG` — набор, который ArduPilot принимает в Guided-режиме от GCS/companion. <https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html>
- (в) Практика роёв подтверждает, что позиционные задания можно слать редко: в CrazyChoir «communication of position setpoints can be performed at a low communication rate, in the order of a few Hertz. This fact reduces the number of messages on the communication links» — специально для сценариев с несколькими аппаратами на общем канале. <https://arxiv.org/abs/2302.00716>
- (г) Разделение каналов: RC (ELRS 2.4 ГГц, пульт) и телеметрия/миссии (Wi-Fi, ESP32-мост) физически независимы — обрыв Wi-Fi не снимает ручное управление с приоритетного аппарата (это архитектурный факт нашего железа; поведение при потере каждого канала — раздел 5).

---

## 4. Координация аппаратов и разделение воздушного пространства

### 4.1 Разделение пространства маленького зала (2 аппарата)

- Базовый и самый надёжный приём для двух медленных аппаратов — **статичное разделение**: разные высотные эшелоны и/или взаимно исключающие зоны/коридоры в миссиях. В ArduPilot это геозоны (fences): цилиндрическая «tin can» вокруг Home с ограничением радиуса и высоты (`FENCE_*`) <https://ardupilot.org/copter/docs/common-ac2_simple_geofence.html> и полигональные/круговые **inclusion/exclusion** заборы (до 70 точек, можно несколько одновременно, хранятся и загружаются как миссии), поведение при нарушении — `FENCE_ACTION` (напр. RTL). <https://ardupilot.org/copter/docs/common-polygon_fence.html>
- Важная оговорка из документации: «For safety, plan your polygon fences anticipating the path of whatever `FENCE_ACTION` is selected upon breach» — зоны надо делать с запасом под фактическую траекторию реакции. <https://ardupilot.org/copter/docs/common-polygon_fence.html>
- На нашей прошивке fence-механику нужно реализовать самим (ArduPilot-параметры — референс семантики); готовой реализации для Mamba F722 custom firmware **не подтверждено**.
- Избегать «зонтика» из динамического разделения для 2 аппаратов: академические де-конфликты траекторий (перепланирование, barrier-методы) избыточны, если миссии заранее проверяются на пересечения (это оценочное суждение, не утверждение из источника).

### 4.2 Синхронизация миссий

- Миссии заливаются **на каждый борт отдельно** (Mission-протокол, адресно); идентичность планов можно контролировать по `MISSION_CURRENT.mission_id`/`opaque_id`, возвращаемым в `MISSION_ACK`. <https://mavlink.io/en/services/mission.html>
- Перемотка/установка текущего пункта: `MISSION_SET_CURRENT` или `MAV_CMD_DO_SET_MISSION_CURRENT`. <https://mavlink.io/en/services/mission.html>
- Синхронный старт: стандартного «start all at time T» в MAVLink **не подтверждено**. Реалистичная схема: общий эталон времени (протокол `TIMESYNC` либо GPS/NTP-время на RPi) + команда старта обоим бортам с минимальным разносом; рассинхрон — параметр, который надо замерять (раздел 8). <https://mavlink.io/en/services/timesync.html>
- Готовый шаблон «свой план каждому аппарату» — пример MAVSDK `fly_multiple_drones` (UDP-порт + .plan на дрон). <https://github.com/mavlink/MAVSDK/blob/main/cpp/examples/fly_multiple_drones/fly_multiple_drones.cpp>

### 4.3 Общая UWB-карта

- Единая система координат зала (в которой живёт UWB-карта) должна быть единым «local frame» для обоих бортов и дашборда: MAVLink-команды с позициями локально привязаны к `MAV_FRAME` (напр. LOCAL_NED), и оба аппарата должны интерпретировать их одинаково. <https://mavlink.io/en/services/mission.html>
- Внешняя локализация (UWB/mocap) — стандартный вход для «non-GPS navigation»; ArduPilot собирает отдельный лендинг по навигации без GPS (методы на базе внешних оценок позиции). <https://ardupilot.org/copter/docs/common-non-gps-navigation-landing-page.html>
- Indoor-полёты ArduPilot выносит в отдельный гайд (ограничения GPS-фейлсейфов и т.п. в помещении). <https://ardupilot.org/copter/docs/indoor-flying.html>
- Индустриальный прецедент «UWB + ROS2 + рой»: система с «UWB-based Situated Communication» для масштабируемых MAV-свармов — подтверждает совместимость UWB-локализации и мульти-аппаратной коммуникации. <https://arxiv.org/abs/2104.09274>
- Для нашей связки «общая UWB-карта → задания обоим бортам» достаточно: (1) одинаковый frame на обоих FC, (2) один источник карты/позиций (RPi или один из ESP32-мостов), (3) проверка согласованности frame при заливке миссий. Детали схемы распределения UWB-якорей — за рамками этого исследования (**не подтверждено**).

### 4.4 Базовые приёмы предотвращения столкновений для 2 аппаратов

1. **Пространственное разделение (зоны/высоты)** — см. 4.1; для 2 аппаратов это покрывает 90% риска.
2. **Де-конфликт траекторий на этапе планирования**: взаимно исключающие коридоры в миссиях + запас по времени прохождения общих точек.
3. **Обмен позициями по общему каналу** с ограничением частоты: в статье про DTSA описано, как рой делит один радиоканал временными слотами под трансляцию позиций, и подчёркнут риск устаревших данных при большом числе аппаратов (для 2 аппаратов этот риск минимален). <https://arxiv.org/abs/2202.00919>
4. **Follow/offset-режим** как референс: в ArduPilot есть Follow-режим и `FOLL_SYSID`; в Mission Planner «swarming» — leader с фиксированными X/Y/Z-офсетами у follower’ов («beta… neither easy to use nor 100% reliable») — годится как идея «второй держит дистанцию», но не как готовое решение для нашей прошивки. <https://ardupilot.org/mavproxy/docs/modules/swarm.html> <https://ardupilot.org/planner/docs/swarming.html>
5. **Не подтверждено**: готовые алгоритмы collision avoidance для нашего FC (нужна своя реализация, напр. простейшая проверка «запетённых» сфер вокруг каждого аппарата по UWB-позициям).

---

## 5. Отказы и передача управления

### 5.1 Потеря RC (ELRS) на аппарате

- Референс-семантика ArduPilot (radio failsafe): срабатывает при пропадании RC-сигнала дольше `RC_FS_TIMEOUT` (default = 1 с) или принудительно низком throttle; действия настраиваются (ничего/land/RTL/SmartRTL), опции `FS_OPTIONS`: bit 0 «Continue if in auto mode on Radio Failsafe», bit 2 «Continue if in guided mode». Ключевое: **после восстановления связи автоматического возврата в прежний режим не происходит** — режим остаётся failsafe-ным, пока пилот/GCS не переключит его. <https://ardupilot.org/copter/docs/radio-failsafe.html>
- Рекомендуемая политика для нас (дирижабль, медленный): потеря RC в ручном режиме → удержание позиции/управляемый спуск; в автономной миссии → продолжить миссию (паттерн `FS_OPTIONS` bit 0). Наша прошивка должна реализовать это сама — готовой реализации **не подтверждено**.
- ELRS Model Match при «half connection» (совпал bind phrase, не совпал номер модели): «the receiver will connect to the handset, but no data will be sent from the receiver to the flight controller» — т.е. со стороны FC это выглядит как потеря RC (сработает radio failsafe). <https://www.expresslrs.org/software/model-config-match/>

### 5.2 Потеря Wi-Fi (телеметрия/миссии/дашборд)

- Референс-семантика ArduPilot (GCS failsafe): следит за HEARTBEAT от GCS; при тишине >`FS_GCS_TIMEOUT` (default = 5 с) — действие по `FS_GCS_ENABLE` (RTL/Land/SmartRTL/BRAKE…); опции `FS_OPTIONS`: bit 1 «Continue if in auto mode on GCS Failsafe», bit 4 «Continue in pilot control on GCS Failsafe». Если GCS **никогда** не подключался — GCS failsafe не активируется. После восстановления связи автоматического возврата в прежний режим нет. <https://ardupilot.org/copter/docs/gcs-failsafe.html>
- Паттерн watchdog для внешнего (дашбордного) управления — PX4 Offboard: непрерывный поток setpoint ≥2 Гц как «proof of life», таймаут `COM_OF_LOSS_T`, действие при потере `COM_OBL_RC_ACT`. Для своей прошивки это готовое ТЗ: если дашборд владеет каналом — требовать поток ≥2 Гц и уходить в безопасное поведение при его прекращении. <https://docs.px4.io/main/en/flight_modes/offboard.html>
- Разумная политика для нас: Wi-Fi-обрыв **не должен** ронять аппарат — продолжение миссии (автономность) либо удержание, в зависимости от режима (паттерн `FS_OPTIONS` bit 1).

### 5.3 Переключение «на кого управляем» в полёте

- Через пульт: смена модели EdgeTX + Model Match гарантирует, что приёмник «не той» модели не отдаёт RC в FC (см. 5.1). Практический риск — интервал, когда ни один аппарат не под RC: пока модель переключена, второй аппарат либо в автономии, либо уходит в radio failsafe (1 с тишины). Вывод: **переключать можно только когда второй аппарат в автономном/безопасном режиме** — это рекомендация, основанная на `RC_FS_TIMEOUT` = 1 с и Model Match. <https://ardupilot.org/copter/docs/radio-failsafe.html> <https://www.expresslrs.org/software/model-config-match/>
- Через GCS: QGC выбирает «текущий» аппарат (команды/миссии — ему) <https://docs.qgroundcontrol.com/master/en/qgc-user-guide/fly_view/fly_view.html>; MAVProxy — `vehicle <n>` / dropdown, либо `alllinks` на все сразу. <https://ardupilot.org/mavproxy/docs/getting_started/multi.html>
- ArduPilot также поддерживает несколько RC-приёмников на одном автопилоте «for redundancy or hand-off between multiple transmitters» (`SERIALx_PROTOCOL=23`), но «this configuration only is valid for autopilots that use an IOMCU co-processor» — для Mamba F722 это, скорее всего, неприменимо (**не подтверждено** наличие IOMCU у нашей платы). <https://ardupilot.org/copter/docs/common-multiple-rx.html>

### 5.4 Конфликт команд

- MAVLink **не определяет арбитраж** источников: ограничение есть только на параллельные long-running команды (повтор → `MAV_RESULT_TEMPORARILY_REJECTED`); кто «победит» при одновременных RC-override и GCS-команде — зависит от прошивки. <https://mavlink.io/en/services/command.html>
- MAVROS прямо предостерегает от RC-override в автоматическом управлении («lack of safety mechanisms») и требует согласования `SYSID_MYGCS` в ArduPilot — т.е. стеки хотя бы фильтруют, *какой* GCS имеет право управлять. <https://wiki.ros.org/mavros>
- Рекомендуемое правило для своей прошивки (закладывать явно): приоритет RC > дашборд > автономная миссия (для вмешательств), либо жёсткое «владение каналом»: активный источник один, переход — командой с подтверждением; broadcast-сообщения (`target_system=0`) не должны менять состояние (в MAVLink они легальны). <https://mavlink.io/en/guide/routing.html>

---

## 6. Опыт похожих проектов и практик

### 6.1 Bitcraze Crazyflie swarm (одно радио на N дронов)

- Официальный tutorial «Swarm interface»: рой («2 or more») управляется классом `Swarm` из cflib; список URI с адресами (напр. `radio://0/20/2M/E7E7E7E701`, `…E702`, …) — **один и тот же radio-канал (`radio://0/...`) с разными адресами**: «URIs in a swarm using the same radio must also be on the same channel». <https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/0.1.34/user-guides/sbs_swarm_interface/>
- «Swarm is a wrapper class which facilitates the execution of functions given by the user for each copter and can execute them **in parallel or sequentially**»; `parallel_safe()` запускает функцию для всех параллельно («One thread per Crazyflie»). Т.е. «очередь/токенизация управления» на уровне библиотеки — это последовательная или параллельная рассылка команд на N адресов по одному dongle. <https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/0.1.34/user-guides/sbs_swarm_interface/>
- **Не подтверждено**: официальная «токенизация» на уровне радиопротокола в документации Bitcraze. Статья DTSA (2022) констатирует, что у Crazyflie широковещательный обмен позициями, а «TDMA is not yet implemented» в прошивке, и предлагает свой динамический TDMA с временными слотами (каждый агент передаёт в свой слот). <https://arxiv.org/abs/2202.00919>

### 6.2 Академические indoor-мульти-аппаратные системы

- **CrazyChoir (ROS 2)**: фреймворк для роёв Crazyflie; радиочасть — класс `RadioHandler` (ROS 2 node на каждый dongle), который «allows each dongle to communicate with multiple Crazyflies» через URI-адреса; на схеме — рой из 5 квадрокоптеров и **2 радиодонгла**; для масштабирования рекомендуются позиционные setpoint «в несколько герц», тогда как attitude/rate setpoint требуют высоких частот. <https://arxiv.org/abs/2302.00716>
- **UWB + ROS2 для масштабируемых свармов**: работа описывает experimental PoC, где большинство систем из-за инфраструктуры централизованы, и предлагает UWB-based situated communication — прямой прецедент связки «UWB-локализация + мульти-аппаратная сеть». <https://arxiv.org/abs/2104.09274>
- **STAR**: недорогой сварм-стенд на Crazyflie с fiducial-локализацией — подтверждает практику «дешёвое железо + внешняя локализация + центральный PC». <https://arxiv.org/abs/2406.16671>
- **DTSA**: общий радиоканал роя делится временными слотами (TDMA), при большом числе аппаратов «the time to transmit comes very late … making its last transmitted information very outdated» — аргумент в пользу низкочастотного обмена позициями и малого числа аппаратов (у нас 2). <https://arxiv.org/abs/2202.00919>

### 6.3 Телеприсутствие/телеуправление по Wi-Fi: задержки

- Эксперимент с пилотированием квадрокоптера (HMD) при инъекции задержки 0.2–1.0 с: рост задержки увеличивает время выполнения задачи, снижает среднюю скорость и повышает «симуляторную болезнь»; операторы частично адаптируются сессиями; упомянут общий VR-ориентир «tolerable latency … usually taken as 20 ms». <https://arxiv.org/abs/1807.11123>
- Веб-эксперимент по телепилотированию двух роботов одним оператором: «evidence of the hardship for a single human when teleoperating with more than one robot, which indicates the necessity of shared autonomy». Прямой урок для топологии (а)/(г): один оператор на два аппарата — нагрузка выше, второй аппарат должен быть максимально автономным. <https://arxiv.org/abs/2212.06462>
- Модельная работа о статистике closed-loop latency телеприсутствия (оператор/робот/edge-база): показывает, что «system design based on average performance leads to under[performance]» — проектировать нужно под хвосты распределения задержки, а не по средней. <https://arxiv.org/abs/2205.05314>
- **Не подтверждено**: публичные «гайды по задержкам телеприсутствия по Wi-Fi» с цифрами именно для нашей цепочки (RPi5 + ESP32 + UART) — требуется замер (раздел 8).

### 6.4 Мульти-аппаратные GCS-практики

- ArduPilot «Multi-Vehicle Flying»: подключение нескольких аппаратов к одной GCS (QGC/Mission Planner), уникальные `MAV_SYSID`, опциональное снижение частот телеметрии, управление через выбор активного подключения; «To retake control of a vehicle manually, use the vehicle's transmitter to change to a manual mode». <https://ardupilot.org/copter/docs/common-multi-vehicle-flying.html>
- Mission Planner swarming (beta): leader + followers с X/Y/Z-офсетами, waypoints в Guided; «admittedly neither easy to use nor 100% reliable»; «Currently the code does no path prediction etc.»; указан эксперимент «два квадрокоптера в 20 м» как стартовый. <https://ardupilot.org/planner/docs/swarming.html>
- MAVProxy: `vehicle <n>`, `alllinks <cmd>`, GUI-модуль `swarm` (2–10 аппаратов, групповые режимы, kill-switch). <https://ardupilot.org/mavproxy/docs/getting_started/multi.html> <https://ardupilot.org/mavproxy/docs/modules/swarm.html>

---

## 7. Рекомендуемая схема для нашего железа

**Распределение ролей (топология «г» — гибрид):**

1. **Пульт TX12 MkII (ELRS) — аппарат №1 (приоритетный)**: единственный канал ручного пилотажа; модель в EdgeTX с `Receiver number` + Model Match на EP-приёмнике №1. Аппарат №1 — тот, на котором отрабатываются ручные сценарии и аварийное вмешательство. <https://www.expresslrs.org/software/model-config-match/>
2. **Аппарат №2 — автономные миссии** (заливаются на борт по Wi-Fi/MAVLink), мониторинг с дашборда RPi; опционально — низкочастотные команды с дашборда (Guided-подобные setpoint/`MAV_CMD_*` в несколько герц, паттерн «proof of life» ≥2 Гц с failsafe при потере потока). <https://docs.px4.io/main/en/flight_modes/offboard.html> <https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html>
3. **RPi 5 — единая базовая станция**: MAVLink-роутер/бридж (правила routing MAVLink: адресные сообщения — только к известным системам), дашборд (QGC или свой UI) с двумя аппаратами в одном окне; SysID: аппараты 1 и 2 (`MAV_SYSID`), GCS/дашборд — 255. <https://mavlink.io/en/guide/routing.html> <https://mavlink.io/en/services/mavlink_id_assignment.html>
4. **ESP32-мосты** — телеметрия/миссии обоих аппаратов в общий Wi-Fi (схема «1 радио на аппарат + 1 на GCS» из документации ArduPilot про DroneBridge ESP32). <https://ardupilot.org/copter/docs/common-multi-vehicle-flying.html>
5. **Миссии и координация**: заранее де-конфликтованные траектории (разные высотные эшелоны/коридоры), зоны-ограничения (семантика ArduPilot fences как референс), старт по команде с дашборда, контроль прогресса по `MISSION_CURRENT`; общий UWB-frame для обоих FC и дашборда. <https://ardupilot.org/copter/docs/common-polygon_fence.html> <https://mavlink.io/en/services/mission.html>
6. **Политика отказов (закладывать в свою прошивку явно)**:
   - потеря RC на аппарате №1: удержание/управляемый спуск (радио-фейлсейф ~1 с как ориентир); в автономной миссии — продолжить миссию (паттерн `FS_OPTIONS` bit 0). <https://ardupilot.org/copter/docs/radio-failsafe.html>
   - потеря Wi-Fi: продолжение миссии на обоих (паттерн `FS_OPTIONS` bit 1), пульт-канал не затронут. <https://ardupilot.org/copter/docs/gcs-failsafe.html>
   - дашборд-управление: watchdog «proof of life» ≥2 Гц → безопасное поведение при тишине. <https://docs.px4.io/main/en/flight_modes/offboard.html>
   - приоритет источников: RC > дашборд > автономная миссия; broadcast-команды не меняют состояние; один владелец канала в каждый момент. <https://mavlink.io/en/services/command.html> <https://wiki.ros.org/mavros>
7. **Переключение пульта на аппарат №2** — только как аварийный/штатный сценарий при условии, что аппарат №1 в безопасном/автономном режиме (иначе radio failsafe сработает в течение ~1 с). <https://ardupilot.org/copter/docs/radio-failsafe.html>

**Честные риски:**

- **Один пульт = один RC-канал**: одновременно ручное управление двумя аппаратами невозможно; при аварии на втором — время реакции = время переключения модели + переустановки связи (не измерено, **не подтверждено**). Рекомендация ArduPilot «RC transmitter for each vehicle» нами не выполняется. <https://ardupilot.org/copter/docs/common-multi-vehicle-flying.html>
- **Телеметрия ELRS/bird привязана к активной модели**: при переключении модели поток MAVLink-over-ELRS идёт от активного приёмника; параллельная телеметрия двух аппаратов через один пульт не идёт (вывод из Model Match + устройства backpack — проверить экспериментально, §8). <https://www.expresslrs.org/software/model-config-match/>
- **Общий Wi-Fi-эфир**: телеметрия двух аппаратов, миссии и (опционально) видео делят один канал; при флуде страдает латентность (снижение частот телеметрии — рекомендация ArduPilot). <https://ardupilot.org/copter/docs/common-multi-vehicle-flying.html>
- **Нет готового арбитража команд** в MAVLink; конфликт «дашборд vs RC vs миссия» решает только наша прошивка. <https://mavlink.io/en/services/command.html>
- **Failsafe-семантику (RC/Wi-Fi/watchdog) нужно реализовать самим** — цитированные тайминги из ArduPilot/PX4 это референс, а не готовый код для Mamba F722 custom firmware.
- **Один оператор на два аппараты — нагрузка выше**, второй аппарат должен быть максимально автономным. <https://arxiv.org/abs/2212.06462>

---

## 8. Что проверить экспериментально (чек-лист)

1. [ ] **Замер end-to-end задержки** цепочки «RPi 5 → Wi-Fi → ESP32 → UART → FC → ответ» (ping/эхо MAVLink) для одного и двух аппаратов одновременно, с видео и без; зафиксировать среднее и p95 (ориентир по последствиям: деградация управления с ~0.2 с, VR-порог ~20 мс). <https://arxiv.org/abs/1807.11123>
2. [ ] **Адресация SysID**: выставить `MAV_SYSID` 1 и 2; проверить, что команды/миссии с `target_system=1/2` уходят только нужному борту, а broadcast не меняет состояние второго. <https://mavlink.io/en/guide/routing.html>
3. [ ] **QGC/дашборд с двумя аппаратами в одной UDP-ссылке**: оба видны, миссии заливаются по очереди на каждый, переключение «текущего» аппарата работает. <https://docs.qgroundcontrol.com/master/en/qgc-dev-guide/communication_flow.html>
4. [ ] **Поведение при потере Wi-Fi** в каждом режиме (ручной/миссия/дашборд-управление) на своей прошивке: продолжение миссии? удержание? что видит дашборд? Сверить с семантикой `FS_GCS_TIMEOUT`/`FS_OPTIONS`. <https://ardupilot.org/copter/docs/gcs-failsafe.html>
5. [ ] **Поведение при потере RC** (выключить пульт, увести за дальность, Model Match mismatch): время до реакции (ориентир `RC_FS_TIMEOUT` = 1 с), действие failsafe, отсутствие автоматического возврата в режим после восстановления. <https://ardupilot.org/copter/docs/radio-failsafe.html> <https://www.expresslrs.org/software/model-config-match/>
6. [ ] **Переключение моделей на пульте в полёте**: время переустановки ELRS-связи, поведение обоих аппаратов в интервале, работает ли MAVLink-over-ELRS/backpack только для активной модели. <https://www.expresslrs.org/software/model-config-match/>
7. [ ] **Конфликт команд**: одновременно миссия/команда с дашборда и RC-вмешательство; проверить заложенный приоритет источников и отсутствие «рваного» поведения (повтор long-running команды → `MAV_RESULT_TEMPORARILY_REJECTED`). <https://mavlink.io/en/services/command.html>
8. [ ] **Watchdog «proof of life»** дашборд-управления: поток ≥2 Гц, при обрыве — безопасное поведение за заданный таймаут. <https://docs.px4.io/main/en/flight_modes/offboard.html>
9. [ ] **Синхронный старт миссий**: измерить рассинхрон старта двух бортов по одной команде; проверить `TIMESYNC`/общее время. <https://mavlink.io/en/services/timesync.html>
10. [ ] **Зоны/fences**: срабатывание при попытке вылета из зоны у каждого аппарата, поведение `FENCE_ACTION`-аналога, отсутствие ложных срабатываний из-за шума UWB. <https://ardupilot.org/copter/docs/common-polygon_fence.html>
11. [ ] **Общая UWB-карта**: согласованность frame «дашборд ↔ борт 1 ↔ борт 2» (одна и та же точка карты = одна и та же физическая точка для всех участников). <https://ardupilot.org/copter/docs/common-non-gps-navigation-landing-page.html>
12. [ ] **Нагрузка на Wi-Fi**: одновременная загрузка миссий на 2 борта + телеметрия; при деградации — снизить частоты телеметрии (рекомендация ArduPilot). <https://ardupilot.org/copter/docs/common-multi-vehicle-flying.html>
13. [ ] **Юзабилити**: один оператор ведёт аппарат №1 пультом и следит за №2 по дашборду — сценарий на срыв/пропуск событий (см. про human bottleneck). <https://arxiv.org/abs/2212.06462>
14. [ ] **Аварийная передача управления**: штатный сценарий «пульт переключить на аппарат №2» на земле и в воздухе; зафиксировать регламент (когда допустимо).

---

Исследование выполнено AI-агентом; перед использованием проверить пункты раздела 8.
