# dronesim — контекст для Claude Code

Симулятор FPV-квадрика, где электроника считается формулами по всей цепочке: батарея → провода/XT60 → LC-шина с конденсатором → ESC (MOSFET: потери, нагрев, выбросы Vds) → BLDC-мотор (R(T), L, противо-ЭДС, железо, нагрев) → проп → рама 6DOF. Плюс полётник в стиле Betaflight, DShot, CRSF, BEC. Цель — собрать свой дрон из компонентов, полетать и увидеть реальные цифры: где нагрузка, где перегруз, что сгорит.

Хозяин — Изай: FPV-пилот, 5" 6S (klaudewerk: SpeedyBee F405 V5 + 55A 4-в-1), пишет свой полётник на ESP32-C3, Arch Linux + Hyprland.

## Правила
- Весь текст для пользователя (GUI, отчёты, сообщения тестов, README, комменты) — по-русски.
- Всё собирается и работает на Linux (Arch). Зависимости только из репозиториев Arch/AUR или вендоринг в `third_party/`.
- Российские источники и сервисы не использовать.
- Физика честная: если число оценено, а не из даташита — пометить `# оценка`. Не подгонять тесты под баги — чинить модель.
- Готово = собрано, запущено, проверено (тесты/скриншоты), а не «написал код».

## Сборка
```
cmake -B build && cmake --build build -j
./build/dronesim klaudewerk.ini            # полёт + отчёт о нагрузках
./build/dronesim klaudewerk.ini --bench    # стенд тяги
./build/dronesim-gui                       # GUI (после P0-3)
cd build && ctest --output-on-failure      # тесты (после P0-5)
python3 plot.py flight.csv                 # графики из лога
```
Пока ядро не разобрано (TODO P0-1), CMake собирает монолитный `src/dronesim.c`. Простой `make` тоже работает.

## Устройство
- `src/sim.h` — **контракт API ядра** (Cfg, метаданные полей, Sim, шаг, отчёт, стенд). Его реализуют `src/sim.c` + `src/cfg.c`; консоль — `src/cli.c`. Меняешь API → обнови всех, кто его использует.
- `src/dronesim.c` — старый монолит, эталон поведения для P0-1 (после переноса удалить).
- `gui/` — Dear ImGui + ImPlot + GLFW/OpenGL (библиотеки в `third_party/`).
- `src/bfcli.*`, `src/bf_sitl.*` — Betaflight (импорт/экспорт CLI, мост к SITL).
- `tests/` — инварианты и сценарии совместимости (ctest).
- `presets/{motors,batteries,props,esc,frames,builds}/*.ini` — каталог компонентов; ini частичные, накладываются поверх конфига.
- `docs/research/REPORT.md` + `notes/` — исследование: KiCad/SPICE, силовая часть, прошивки в эмуляции, физика и аэро, ко-симуляция. Основа для TODO.

Соглашения физики: тело x вперёд, y влево, z вверх; мир z вверх. Моторы Betaflight Quad X, пропы внутрь: M1 зад-право CW, M2 перед-право CCW, M3 зад-лево CCW, M4 перед-лево CW. Шаг физики 5 мкс; гиро 8 кГц; PID 4 кГц.

## Как запустить рой агентов
Агенты лежат в `.claude/agents/`. В Claude Code в корне репы:

> Прочитай TODO.md. Запусти параллельно агентов: core-engineer на P0-1 и P0-2, gui-builder на P0-3, component-librarian и test-swarm на P0-4/P0-5, betaflight-integrator на P1-1/P1-2. Каждый работает только в своих файлах, отмечает статус в TODO.md и в конце отчитывается. Потом прогони всё целиком, почини, что сломалось, и закоммить.

Владение файлами (чтобы агенты не дрались):
| агент | файлы |
|---|---|
| core-engineer | `src/sim.*`, `src/cfg.c`, `src/cli.c`, `CMakeLists.txt`, `Makefile` |
| gui-builder | `gui/`, `third_party/` |
| betaflight-integrator | `src/bfcli.*`, `src/bf_sitl.*`, `tools/`, `docs/BETAFLIGHT.md` |
| test-swarm | `tests/` |
| component-librarian | `presets/`, `docs/COMPONENTS.md` |
| research-scout | `docs/research/`, `TODO.md` (только добавляет задачи) |

Кто упёрся в чужой файл — пишет просьбу в отчёте, а не правит сам.
