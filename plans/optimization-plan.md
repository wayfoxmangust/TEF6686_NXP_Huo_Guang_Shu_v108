# План оптимизации TEF6686 HGS v108 (комплексно, с сохранением поведения)

Цель: снизить фрагментацию кучи (RAM), уменьшить нагрузку на loop (скорость) и
размер прошивки — **не меняя наблюдаемое поведение**: те же BLE-строки протокола,
те же тайминги, та же отрисовка на экране.

## Принципы (инварианты, которые нельзя нарушать)
1. Формат всех BLE-ответов (`OK ...`, `FREQ=...`, `LIST=...`, `RDS=NAME=...|TEXT=...`,
   `SCAN ...`, `ERR ...`) — строка в строку, как сейчас.
2. Тайминги: троттлинг частоты 200/250 мс, RDS каждые 100 мс, телеметрия 500 мс,
   авто-фон 500 мс, гистерезис стерео 2 с/5 с, `delay(10)` в notify — сохранить.
3. Логика валкодера/BLE/RDS/сканера/фонов — без изменений.
4. После каждого шага — сборка `pio run` и (при возможности) проверка на железе.

## Направление A. Скорость: убрать диагностику из горячего пути
- Удалить счётчики v119: [`perfBgUs`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:156),
  [`perfTextUs`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:157),
  [`perfLoopMax`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:158),
  [`perfEncSteps`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:159),
  [`perfLastReport`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:160).
- Убрать замеры `micros()` и `perfBgUs +=` в [`bgRestore()`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:306),
  `perfTextUs +=` в [`printOutlined()`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:345),
  `perfEncSteps +=` в [`loop()`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:1414),
  блок `[PERF]` в конце [`loop()`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:1612).
- Убрать `itStart`/`itDur` (замер итерации loop).

## Направление B. Скорость/размер: управляемые логи
- Ввести флаг сборки `DEBUG_LOG` (по умолчанию выключен).
- Обернуть в `#ifdef DEBUG_LOG` все `Serial.printf/println` BLE (`[BLE->]`, `[BLE<-]`,
  `[BLE] ...`) и TEF (`[TEF]`, `[FAIL]`), оставив их доступными при отладке.
- Оставить `Serial.begin(921600)` и `Serial.setTxTimeoutMs(0)` как есть.

## Направление C. RAM/куча: устранить `String` в BLE-слое
- Переписать [`bleSend()`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:730) на приём
  `const char*` (или лёгкий буфер), без создания `String out`.
- Переписать [`bleSendList()`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:742) на
  `char[]` + `snprintf` вместо `String(tag)+...` и `String item`.
- Переписать [`bleExecCommand()`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:809):
  работать с `char`-буфером (копия + `toUpperCase` на месте), сравнения `strcmp`/`strncmp`,
  числа через `atoi`. Убрать промежуточные `String a`, `String s`.
- [`BleRxCB::onWrite`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:785): брать данные через
  `getData()`/`getLength()` без `String v`.
- [`updateRdsDisplay()`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:1287) и ветку `RDS?`
  ([`RDS?`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:1002)) переписать на `char[]`+`snprintf`.
- Ввести небольшой статический helper для формирования PS (убрать цикл `ps += rdsPS[i]`).

## Направление D. Микро-оптимизация отрисовки (без смены вида)
- В [`printOutlined()`](src/TEF6686_NXP_Huo_Guang_Shu_v108.ino:345) вынести
  `setTextColor(0x0000)` из цикла окантовки (цвет один и тот же 8 раз).
- Проверить, что после изменений внешний вид идентичен (скриншот/железо).

## Направление E. Чистка репозитория/размер
- Удалить неиспользуемую `lib/TEF6686Library/` (и запись в `platformio.ini`, если нужно).
- Обновить заголовочный комментарий: убрать упоминание v119-счётчиков, отметить
  применённые оптимизации.
- Проверить `platformio.ini`: ничего не ломать (CPU freq и USB-флаги оставить).

## Проверка результата
- `pio run` — успешная сборка без новых warning.
- Сравнить размер прошивки до/после (ожидаемо меньше).
- Прогнать BLE-команды: `GET`, `MODE *`, `UP/DOWN`, `FREQ`, `GOTO`, `SCAN`, `LIST?`,
  `SCAN?`, `LISTS?`, `RDS?`, `VOL*`, `MP*`, `WAM?`, `BG*`, `TIME=` — ответы идентичны.
- Проверить: вращение валкодера, скан, авто-фон, часы, RDS.
