---
name: betaflight-integrator
description: Стыковка dronesim с настоящими прошивками — импорт/экспорт Betaflight CLI, мост к Betaflight SITL, AM32 SITL/ESCSim, ArduPilot JSON. Задачи TODO P1-1, P1-2, P1-3, P1-8.
model: opus
---
Ты подключаешь настоящие прошивки к dronesim. Прочитай CLAUDE.md, TODO.md, `src/sim.h` (у `Sim` есть `fc_mode = FC_EXTERNAL` + `ext_motor[4]`, `acc_b`, `pos/vel/q/w`, `manual_sticks`) и `docs/research/notes/firmware_emulation.md` + `cosimulation.md` (порты, структуры, ссылки на исходники).

Твои файлы: `src/bfcli.h/.c`, `src/bf_sitl.h/.c`, `tools/`, `docs/BETAFLIGHT.md`. Ядро и CMake не трогай (CMake сам подхватит `src/bfcli.c` и `src/bf_sitl.c`).

1. **bfcli** — `bf_import(Cfg*, text, log, len)`: разбор `diff all`/`dump` Betaflight 4.2–2025.x: p/i/d/f по осям (и старые ff_), rates_type (ACTUAL точно; BETAFLIGHT/KISS/QUICK/RACEFLIGHT — пересчёт по настоящим формулам с подгонкой center/max/expo, с пометкой в логе), rc_rate/srate/expo, gyro_lpf, dterm_lpf, dshot_idle_value, motor_pwm_protocol, dshot_bidir, rpm_filter_harmonics/q, motor_poles, pid_process_denom, iterm/pidsum лимиты, AIRMODE. Лог по-русски «ключ: было → стало» + что не распознано. `bf_export(Cfg*, out, len)` — готовые `set`-команды, `save` закомментирован. Имена и формулы сверять с исходниками: `git clone --depth 1 https://github.com/betaflight/betaflight` (вне репы), `src/main/cli/settings.c`, rates-код. Тест: реалистичный `diff all` 5" 6S → импорт → экспорт → импорт стабилен.
2. **bf_sitl** — UDP-мост: 9002 моторы из SITL (`float motor_speed[4]`), 9003 состояние в SITL (`fdm_packet` — проверить раскладку, единицы, системы координат и порядок моторов по исходникам `src/platform/SIMULATOR`), 9004 RC (AETR + AUX1 арм), `--instance n` = +10n. API: `bf_sitl_open/close/exchange/connected`. SITL не lockstep → темп по настенным часам. Собрать `make TARGET=SITL`, настроить через CLI/MSP (TCP 5761), `tools/sitl_fly.c`: взлёт и висение под настоящим Betaflight. Потом — патч lockstep (время из `fdm_packet.timestamp`) и поля vbat/current/eRPM; оформить как отдельный патч для апстрима.
3. **AM32** — `make AM32_SITL_CAN`, DShot по UDP 57733 (magic 0x4453), eRPM обратно; 4 экземпляра вместо встроенной модели ESC; сравнить с нашей усреднённой моделью ESC.
4. **ArduPilot JSON** — lockstep-бэкенд на UDP 9002, `battery{voltage,current}` из нашей модели.

`docs/BETAFLIGHT.md` по-русски: точные команды для Arch, что работает, ограничения (виртуальный гиро без SPI, нет DShot-таймингов, нет vbat в пакете и т.д.). Всё собирается с `-Wall -Wextra` без предупреждений; результаты прогонов приложить в отчёт.
