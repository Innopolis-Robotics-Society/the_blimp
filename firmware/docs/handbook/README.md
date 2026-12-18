# Хендовер-пакет документации the_blimp

Передаваемый пакет документации проекта «Автономный дирижабль»: чтобы новый
человек или команда могли взять проект **без устной истории** — собрать,
прошить, поднять сеть и выполнить полётные процедуры.

Пакет — навигатор, а не дубликат: каждый раздел даёт рабочие команды и
ссылается на **первоисточники** в репозитории (их текст — источник истины).
Актуально на 2026-12-12 (см. [roadmap](../../../backlog/roadmap.md) — статусы
живут там и в GitHub Issues, здесь статусы не копируются).

## Состав пакета

| Раздел | Содержание |
|---|---|
| [build.md](build.md) | **Сборка**: окружение, хост-тесты, кросс-сборка прошивки, CI |
| [flashing.md](flashing.md) | **Прошивка**: `tools/flash.sh`, remote DFU, attach_usb, диагностика аварий/флеш-карман, ловушки старта |
| [network.md](network.md) | **Сеть**: blimpnet, ESP-узлы, fleet (discover/provision/monitor/OTA), дашборд |
| [flight-procedures.md](flight-procedures.md) | **Полётные процедуры**: стенд с моторами, арминг, failsafe «потеря RC = Kill», привязной полёт, отказы |

## Первые 30 минут

1. [README.md](../../../README.md) — что за проект и структура репозитория.
2. [GLOSSARY.md](../../../GLOSSARY.md) — термины (борт, узел, база, Kill,
   карман диагностики, Go-старт…). Дальше этот пакет их использует.
3. [backlog/roadmap.md](../../../backlog/roadmap.md) — треки A–F, вехи M1–M4,
   текущее состояние; **актуальные статусы — только там** (и в GitHub Issues).
4. [build.md](build.md) — соберите и прогоните тесты (это же делает CI).
5. Дальше по задаче: [flashing.md](flashing.md) (железо FC),
   [network.md](network.md) (железо ESP/флот),
   [flight-procedures.md](flight-procedures.md) (стенд/полёты).

## Карта первоисточников (где истина)

| Вопрос | Источник |
|---|---|
| Задачи, критерии, статусы | [backlog/roadmap.md](../../../backlog/roadmap.md), GitHub Issues |
| Архитектура, топология связи, модель failsafe | [backlog/software-plan.md](../../../backlog/software-plan.md) (§2 топология, §3.6 failsafe) |
| Модули прошивки, потоки данных | [firmware/docs/architecture.md](../architecture.md) |
| Железо, пины, состояние стенда | [firmware/docs/hardware.md](../hardware.md) |
| MAVLink-диалект v0, каналы | [firmware/docs/protocol.md](../protocol.md), [dialects/blimp.xml](../../dialects/blimp.xml) |
| Протокол blimpnet v0 | [firmware/docs/p2p-network.md](../p2p-network.md) |
| Решения (stack, ground link, from scratch) | [firmware/docs/adr/](../adr/) |
| Правила для агентов/разработчиков | [AGENTS.md](../../../AGENTS.md), [firmware/AGENTS.md](../../AGENTS.md) |
| Ловушки стенда, процедуры прошлых сессий | [firmware/docs/handoffs/](../handoffs/) — открывать перед любой работой с железом |
| Инструменты стенда и флота | [firmware/tools/README.md](../../tools/README.md), [backlog/fleet-tool.md](../../../backlog/fleet-tool.md), [backlog/fleet-web.md](../../../backlog/fleet-web.md), [backlog/fleet-ota.md](../../../backlog/fleet-ota.md) |
| Срочный MVP: полёт на MicoAir H743 V2 | [backlog/mvp-h743-manual.md](../../../backlog/mvp-h743-manual.md) |

## Конвенции

- Секреты (binding phrase ELRS, ESP-NOW) — в `firmware/tools/logs/*.txt`
  (gitignored, `tools/logs/`): в документы и команды их не вставлять.
- Термины — по [GLOSSARY.md](../../../GLOSSARY.md): Kill, узел, база, карман
  диагностики, Go-старт и т.д.
- Команды ниже проверены на текущем дереве; пути от корня репозитория `the_blimp`,
  если не указано «из `firmware/`».
