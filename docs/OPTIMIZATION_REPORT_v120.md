# Отчёт об оптимизации TEF6686 HGS v108 → v120

Дата: 2026-12-29
Файл прошивки: [`src/TEF6686_NXP_Huo_Guang_Shu_v108.ino`](../src/TEF6686_NXP_Huo_Guang_Shu_v108.ino)
План работ: [`plans/optimization-plan.md`](../plans/optimization-plan.md)

## Цель
Комплексная оптимизация (RAM/куча, скорость, размер прошивки) при **полном
сохранении поведения**: формат BLE-протокола, тайминги, логика и отрисовка
не изменяются.

## Итоговые метрики (ESP32-C3, release)

| Метрика | Было | Стало | Δ |
|---|---|---|---|
| Flash | 1 448 479 B | 1 443 443 B | **−5036 B (≈ −4.9 КБ)** |
| RAM (статика) | 21 688 B | 21 672 B | **−16 B** |
| Фрагментация кучи | присутствует (`String`) | **устранена** | — |

Промежуточный результат после направления C: Flash −4138 B.
Контрольная сборка с `-D DEBUG_LOG=1`: успешно, Flash 1 444 121 B.

## Выполненные направления

### C. RAM/куча — отказ от `String` в BLE-слое (главное)
- [`bleSend()`](../src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:730) — принимает
  `const char*`, обрезка по MTU через `strlen`, без `String out`.
- [`bleSendList()`](../src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:749) — статические
  `char[]` + `snprintf`/`memcpy` вместо конкатенации `String`.
- [`bleExecCommand()`](../src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:831) — работа с
  `char[BLE_CMD_SZ]`, `trimInPlace()` (замена `String::trim`), `strcmp/strncmp`,
  `atoi`, `snprintf`. Формат всех ответов сохранён дословно.
- [`BleRxCB::onWrite`](../src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:791) —
  `getData()/getLength()` вместо `String`.
- RDS-пуш в [`updateRdsDisplay()`](../src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:1333)
  и ветка `RDS?` — `char[]`+`snprintf`.
- Ветка пуша частоты в [`loop()`](../src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:1538)
  — `snprintf`.
- `String` в коде больше нет (упоминается только в комментарии к `trimInPlace`).

### A. Скорость — убрана диагностика v119 из горячего пути
- Удалены счётчики `perfBgUs/perfTextUs/perfLoopMax/perfEncSteps/perfLastReport`.
- Убраны замеры `micros()` в [`bgRestore()`](../src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:306)
  и [`printOutlined()`](../src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:345).
- Убран отчёт `[PERF]` и замер `itStart/itDur` в
  [`loop()`](../src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:1430).

### B. Скорость/Flash — управляемые логи
- Введён флаг `DEBUG_LOG` (по умолчанию `0`) и макросы `DBG_PRINTF`/`DBG_PRINTLN`.
- Все Serial-логи BLE/TEF обёрнуты; при `DEBUG_LOG=0` код логов не попадает в бинарь.
- `Serial.begin/setTxTimeoutMs` оставлены для совместимости.

### D. Микро-оптимизация отрисовки
- В [`printOutlined()`](../src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:345)
  `setTextColor(0x0000)` вынесен из цикла окантовки (8 вызовов → 1).
  Внешний вид идентичен.

### E. Чистка
- Удалена неиспользуемая `lib/TEF6686Library/` и её строка в
  [`platformio.ini`](../platformio.ini:17).
- Обновлена шапка скетча (описание v120).

## Гарантии сохранения поведения
- Формат BLE-строк (`OK ...`, `FREQ=...`, `LIST=...`, `RDS=NAME=...|TEXT=...`,
  `SCAN ...`, `ERR ...`), включая разбиение по MTU, идентичен прежнему.
- Тайминги не менялись: троттлинг 200/250 мс, `delay(10)` в notify, RDS 100 мс,
  телеметрия/авто-фон 500 мс, гистерезис стерео 2/5 с.
- Логика валкодера/BLE/RDS/сканера/фонов не изменена.

## Верификация
- Сборка `pio run` (release, DEBUG выкл.) — SUCCESS.
- Сборка с `-D DEBUG_LOG=1` — SUCCESS (проверка корректности макросов).
- Рекомендуется прошить и прогнать на железе команды:
  `GET`, `MODE *`, `UP/DOWN`, `FREQ`, `GOTO`, `SCAN`, `LIST?`, `SCAN?`, `LISTS?`,
  `RDS?`, `VOL*`, `MP*`, `WAM?`, `BG*`, `TIME=` — ожидается полная идентичность.

## Замечания / возможные дальнейшие шаги
- В [`setup()`](../src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:1353) сохранён
  `while (!Serial && millis() < 4000);` — ожидание Serial до 4 с при загрузке.
  При желании можно ускорить старт, обернув в `#if DEBUG_LOG` (меняет тайминг
  загрузки, поэтому оставлено как есть для сохранения поведения).
- `delay(10)` в [`bleSend()`](../src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:730)
  блокирует loop на каждый notify; трогать не рекомендуется без проверки BLE.
