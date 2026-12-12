"""Веб-интерфейс tools/fleet (сервер + фронтенд), без внешних зависимостей.

Слои:
  web/backend.py  — общий бэкенд поверх ядра CLI (RealBackend; FakeBackend —
                    тестовая фикстура веб-слоя);
  web/server.py   — HTTP-сервер (http.server) и JSON API;
  web/fleetmap.py — карта флота: треки, якоря UWB, статусы, роли (D2);
  web/sysid.py    — реестр SysID сети: агрегация наблюдений по источникам (D4);
  web/eventlog.py — журнал событий флота: лимит, порядок, таймстампы (D4);
  web/mission.py  — миссии: точки/заливка/выполнение, транспорт (D3);
  web/simrunner.py — мост e2e к настоящему сим-контуру (mission_host) (D3);
  web/static/     — фронтенд (один index.html, HTML+CSS+JS без сборщика).
"""
