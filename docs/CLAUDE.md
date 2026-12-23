# FluidNC на MKS DLC32: контекст проекта

Документ для ИИ-ассистента и разработчика. Отвечать пользователю по-русски.

## Основа
- Репозиторий: https://github.com/bdring/FluidNC
- Разобранный коммит: `5ab6bc50d6c12f7bdd3d048c29f0f6331ff5e926` (19.12.2026). Если код новее, перепроверить сведения ниже.
- Это не форк. Правок под DLC32 в коде не найдено, плата настраивается через YAML.
- Конфиги: https://github.com/bdring/fluidnc-config-files (`official/MKS_DLC32_*.yaml`).
- TS24/TS35 штатным FluidNC не поддерживаются.

## О станке пользователя (заполнить)
- Версия платы:
- Тип станка (лазер / фрезер / другое):
- Рабочий `config.yaml`:
- Свои доработки кода:

## Сборка и тесты
- Прошивка для DLC32 (ESP32): `pio run -e wifi`
- Платформа: pioarduino `55.03.39` (Arduino-ESP32 3.3.9, ESP-IDF 5.5.4), не IDF 4.4.
- Тесты на ПК: `pio test -e tests`
- Тесты на железе: `fixture_tests/` (см. README там)
- Стиль: `.clang-format` и `CodingStyle.md`. Классы `CamelCase`, методы `snake_case`, поля `_snake_case`, в заголовках `#pragma once`.

## Где что лежит (`FluidNC/`)
| Путь | Содержимое |
|---|---|
| `src/` | ядро: G-code, протокол, планировщик, степпер |
| `src/Machine/` | объекты из конфига: оси, моторы, шины |
| `src/Configuration/` | разбор YAML |
| `src/Spindles/`, `src/Motors/`, `src/Kinematics/`, `src/Pins/` | сменные реализации |
| `src/WebUI/` | Wi-Fi, веб, Telnet |
| `esp32/`, `esp32/esp32/` | аппаратный слой; шаги DLC32: `i2s_engine.cpp` |

## Выполнение G-code
Запуск (`src/Main.cpp`): `setup()` читает NVS, затем `MachineConfig::load()`, инициализирует железо и посылает `startEvent`. `loop()` вызывает `protocol_main_loop()`.

Две задачи:
- опрос (`polling_loop` → `poll_once`): читает каналы и файл задания, кладёт строку в очередь;
- основная (`protocol_main_loop`): берёт строку и выполняет `execute_line`.

Цепочка:
1. `gc_execute_line` (`GCode.cpp`)
2. `mc_linear` / `mc_arc` (`MotionControl.cpp`); `mc_arc` режет дугу и вызывает `mc_linear`
3. `Cartesian::cartesian_to_motors` → `mc_move_motors`
4. `plan_buffer_line` → `planner_recalculate` (`Planner.cpp`)
5. `protocol_auto_cycle_start` → событие → `protocol_do_initiate_cycle`
6. `Stepper::prep_buffer` (сегменты около 10 мс) и `Stepper::wake_up` (`Stepper.cpp`)
7. `i2s_isr` → `Stepper::pulse_func` → `Stepping::step` → I2SO → драйверы
8. Сегменты кончились → `cycleStopEvent` → `protocol_do_cycle_stop` → Idle

## Важные особенности
- `ok` означает, что строка принята, а не что движение выполнено.
- Смена состояния шпинделя, охлаждения и M2/M30 ждут окончания движений (`protocol_buffer_synchronize`). В лазерном режиме мощность во время движения меняется из прерывания.
- Код прерывания шагов помечен `IRAM_ATTR`. Не добавлять туда логирование, выделение памяти и долгие операции.
- Комментарий перед `mc_linear_no_check` говорит, что его вызывает `mc_arc`, но в коде `mc_arc` вызывает `mc_linear`. Верить коду, а не комментариям.
- `Extenders/`, `Listeners/` и `BTConfig.cpp` не входят в сборку `wifi`.

## Конфигурация
- Файл по умолчанию: `config.yaml` (`$Config/Filename`). После правки перезапуск: `$Bye`. Проверка: `$SS`.
- Корневые разделы разбираются в `MachineConfig::group`.
- `planner_blocks` по умолчанию 16, `junction_deviation_mm` 0.01.

## Пины DLC32 V2.1 (по официальным конфигам; только справка, не перепроверять)
| Пин | Назначение |
|---|---|
| gpio 36 / 35 / 34 | концевики X / Y / Z |
| gpio 16 / 21 / 17 | I2S BCK / DATA / WS |
| gpio 12 / 13 / 14 / 15 | SPI MISO / MOSI / SCK / CS SD |
| gpio 32 | PWM лазера или шпинделя |
| gpio 22 | щуп |
| I2SO.0 | enable моторов |
| I2SO.1, .2 | X step, dir |
| I2SO.5, .6 | Y step, dir |
| I2SO.3, .4 | Z step, dir |
| I2SO.7 | бипер; в части конфигов enable лазера |

## Как расширять
Шпиндели, моторы и кинематики регистрируются через фабрики, например `SpindleFactory::InstanceBuilder<Laser> registration("Laser");`. Для нового типа взять ближайший существующий класс за образец, объявить параметры в `group()` и зарегистрировать.

## Правила работы
- **Схемы контроллера и пины не проверять и не запрашивать** (ни каждый раз, ни «для уверенности»): пользователь делает это аппаратно. В коде и конфигах - примерные пины.
- Перед изменением читать актуальный код, а не только этот документ.
- Изменения, влияющие на пины, лазер, шпиндель или движение, сначала проверять с отключённой силовой частью.
- Не разобраны: homing, hold/resume, аварии, jog, WebUI.
