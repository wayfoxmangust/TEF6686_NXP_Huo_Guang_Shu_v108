/*  TEF6686 + ST7789 320x240 + валкодер + BLE (Nordic UART)
 *  Раскладка v7.2: ster/mono — над MHz, выровнены по его левому
 *  краю (динамический mhzX); часы прижаты к правому краю;
 *  телеметрия L/W/V — столбиком под счётчиком списка (y 128..188),
 *  уровень в целых дБ, WAM без процента; RadioText — внизу, на месте
 *  бывшей статус-строки; showMsg пишет в ту же зону и через 2 с
 *  возвращает RT. Прогресс скана — разово при старте и по BLE.
 *  Рядом со скетчем должны лежать bg_320x240_1.h ... bg_320x240_5.h
 *  (массивы bg_320x240_N[320*240], RGB565).
 *
 *  v120: видеоплеер. Ролики t1.vid/t2.vid (MJPEG: [4 байта длины
 *  кадра LE][JPEG 320x240]) встраиваются в прошивку через
 *  board_build.embed_files = src/t1.vid, src/t2.vid и читаются
 *  прямо из flash (openFLASH) — RAM не тратится. Ролик стартует
 *  после 60 с тишины валкодера (ролики чередуются), прерывается
 *  любым его движением или нажатием ENC_SW, после чего bgApplyAll
 *  возвращает обычный интерфейс. Во время ролика вся обычная
 *  индикация скрыта (гейты if (videoActive) в draw-функциях и
 *  bgRestore), BLE-команды и RDS работают как обычно. Плеер —
 *  конечный автомат: videoTick() декодирует максимум один кадр
 *  за проход loop(), BLE не блокируется.
 *
 *  v119: логика валкодера/BLE/RDS/сканера дословно повторяет
 *  стабильную версию (v118) — без троттлинга и canvas-буферов.
 *  Отличия: убран Serial.printf из списочной ветки валкодера и
 *  добавлены счётчики производительности: раз в 5 с в Serial
 *  печатается "[PERF] bg=.. text=.. loopMax=.. enc=.." (суммарные
 *  микросекунды bgRestore и printOutlined, худшая длительность
 *  итерации loop, число шагов валкодера за период).
 */

#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Preferences.h>

#include <BLEDevice.h>
#include <BLEServer.h>
#if ESP_ARDUINO_VERSION_MAJOR < 3
  #include <BLE2902.h>      // CCCD для notify (core 2.x; в 3.x добавляется сам)
#endif

#include "bg_320x240_1.h"   // const uint16_t bg_320x240_1[320*240] — базовый
#include "bg_320x240_2.h"
#include "bg_320x240_3.h"
#include "bg_320x240_4.h"
#include "bg_320x240_5.h"

#include <JPEGDEC.h>        // v120: декодер кадров роликов

const uint16_t* const bgList[5] = {
  bg_1, bg_2, bg_3, bg_4, bg_5
};
uint8_t bgIndex  = 0;       // текущий фон: 0 = bg_1 ... 4 = bg_5
bool    bgManual = false;   // фон задан вручную через BLE — авто-логика не трогает

/* ===== v120: видеоплеер — состояние =====
   Функции плеера — после секции валкодера (нужен encoderPos). */
extern const uint8_t t1_vid_start[] asm("_binary_src_t1_vid_start");
extern const uint8_t t1_vid_end[]   asm("_binary_src_t1_vid_end");
extern const uint8_t t2_vid_start[] asm("_binary_src_t2_vid_start");
extern const uint8_t t2_vid_end[]   asm("_binary_src_t2_vid_end");

volatile bool videoActive = false;   // играет ролик: обычная индикация скрыта
uint8_t  vidWhich = 0;               // 0 = t1, 1 = t2 — ролики чередуются
uint32_t lastEncMoveMs = 0;          // последнее движение валкодера

/* Авто-фон по качеству приёма */
const int      BG_LVL_STRONG = 500;  // 50 дБ — стерео-ветка (уровень в 0.1 дБ)
const int      BG_LVL_WEAK   = 400;  // 40 дБ — ниже считается слабым приёмом
const uint32_t BG_T1_MS      = 5000; // 5 с после установки станции
const uint32_t BG_T2_MS      = 10000;// 10 с на bg3 до перехода на bg5

uint32_t bgTuneAt   = 0;   // millis() последней установки станции
uint32_t bgStage3At = 0;   // момент перехода на bg3; 0 = стадия не активна

/* ===== Пины ===== */
#define ENC_A   1
#define ENC_B   3
#define ENC_SW  2

#define TFT_SCK  4
#define TFT_MOSI 6
#define TFT_CS   7
#define TFT_DC   21
#define TFT_RST  20
#define TFT_BL   5        // подсветка

/* ===== TEF6686 ===== */
const uint8_t TEF_ADDR  = 0x64;
const uint8_t MOD_FM    = 32;
const uint8_t MOD_AUDIO = 48;
const uint8_t MOD_APPL  = 64;

const int FREQ_MIN = 8750;   // 87.5 МГц
const int FREQ_MAX = 10800;  // 108.0 МГц
const int STEP_100K = 10;
#define ENC_INVERT -1        // инверсия направления валкодера

int currentFreq = 10010;
uint32_t lastTuneCmd = 0;    // момент последней команды перестройки
uint32_t stateSaveAt = 0;

/* ===== RDS: буферы ===== */
char    rdsPS[9];        // PS: название станции, 8 символов
char    rdsRT[65];       // RadioText: показанный на экране/ушедший в BLE
char    rdsRTNew[65];    // приёмный буфер RT: сегменты копим тут
uint8_t rdsRTAb    = 0;  // флаг версии A/B текущего приёмного буфера
uint8_t rdsRTRcvd  = 0;  // маска принятых сегментов 2A
uint32_t rdsRTLastMs = 0;
uint8_t psSeen = 0;      // маска принятых пар символов PS
bool    rdsPSDirty = false, rdsRTDirty = false;

/* ===== Часы: источник — приложение (BLE) или RDS CT ===== */
uint32_t timeEpoch  = 0;      // секунд с 1970-01-01 (местное время)
uint32_t timeBaseMs = 0;      // millis() в момент установки timeEpoch
bool     timeValid  = false;
uint8_t  timeSrc    = 0;      // 1 = приложение, 2 = RDS CT
bool     ctOnce     = false;  // первый принятый CT применяем сразу
uint32_t ctLastMs   = 0;
int      clockLastHM  = -1;   // последняя отрисованная пара час:минута
uint8_t  clockLastSrc = 0;

/* ===== Дисплей ===== */
Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);

/* ===== Раскладка v7.2 ===== */
const int FREQ_SIZE = 4;                 // частота: size 4 (24x32)
const int FREQ_MHZ_SIZE = 2;             // "MHz": size 2
const int FREQ_X = 8,  FREQ_Y = 3;       // частота: x 8, y 3..35
const int FREQ_W = 200;                  // зона частоты: до x=200
const int PS_SIZE  = 2;                  // RDS PS: size 2
const int PS_X = 10,   PS_Y = 40;        // PS: y 40..55
const int CLOCK_SIZE   = 3;              // часы: size 3 (18x24)
const int CLOCK_TW = 5 * 18;             // ширина "21:45" = 90 px
const int CLOCK_X = 320 - CLOCK_TW;      // правый край: x 230..320, впритык
const int CLOCK_Y = 5;                   // верх поля часов
const int RT_X = 10,   RT_Y = 218;       // RadioText: size 2, бывшая статус-строка
const int RT_MAXCH = 25;                 // (320 - 10) / 12 px
const int ST_X_RIGHT = 224;              // правый край поля stereo: до часов зазор 4 px
const int ST_FIELD_Y = 2;                // stereo/mono: над MHz, y 2..18
int mhzX = 158;                          // левый край "MHz" (обновляет drawFreq)
const int TELE_X = 4, TELE_Y = 128;      // телеметрия L/W/V: столбик под счётчиком
const int TELE_LINE_H = 20;              // шаг строки при size 2
const int CNT_SIZE = 2;                  // счётчик списка: size 2
const int CNT_X = 4,   CNT_Y = 100;      // левый край, y 100

/* WAM: три состояния цвета частоты */
enum WamState : uint8_t { WAM_GOOD, WAM_OK, WAM_BAD };
const uint16_t WAM_GOOD_TH = 150;   // <= 15% — отлично (жёлтый)
const uint16_t WAM_OK_TH   = 500;   // <= 50% — нормально (голубой), выше — плохо (красный)
const uint16_t WAM_HYST    = 50;    // гистерезис WAM: 5% — цвет не мигает на границе
const uint16_t COL_SKYBLUE = 0x65BF;   // голубой
WamState wamState = WAM_OK;
uint16_t wam10    = 0;
int      level10Disp = 0;          // уровень для телеметрии, 0.1 дБ
bool     stereoShown = false;      // защёлка стерео (заполняется в loop)

/* Счётчики производительности (v119): накапливаются между отчётами */
uint32_t perfBgUs   = 0;   // микросекунды bgRestore за период
uint32_t perfTextUs = 0;   // микросекунды printOutlined за период
uint32_t perfLoopMax = 0;  // худшая длительность итерации loop за период, us
uint32_t perfEncSteps = 0; // шагов валкодера за период
uint32_t perfLastReport = 0;

/* Гистерезис стерео: вход в stereo после 2 с подтверждения,
   выход в mono — после 5 с устойчивого моно */
const uint16_t STEREO_ON_MS  = 2000;
const uint16_t STEREO_OFF_MS = 5000;
/* Перерисовка уровня: только при изменении >= 1 дБ */
const int LVL_STEP10 = 10;

/* Пуш частоты в BLE: не чаще 5 сообщений/с при вращении,
   финальный пакет — после 250 мс тишины валкодера */
const uint32_t FREQ_PUSH_MIN_MS = 200;   // троттлинг активного вращения
const uint32_t FREQ_PUSH_IDLE_MS = 250;  // тишина = последнее положение долетело

uint32_t msgUntil = 0;
uint32_t freqRestoreAt = 0;        // когда вернуть частоту в своё поле

/* ===== Режимы: free / list / scanned / volume ===== */
enum ReceiverMode : uint8_t { MODE_FREE, MODE_LIST, MODE_SCANNED, MODE_VOLUME };
ReceiverMode mode = MODE_FREE;

const int MAX_ST = 50;
uint32_t stations[MAX_ST];     // список режима list
int      nStations = 0;
int      listIndex = 0;

uint32_t scanStations[MAX_ST]; // отдельный список режима scanned
int      nScan = 0;
int      scanIndex = 0;

/* Кнопка: серия коротких + переключение режимов удержанием */
const uint16_t SHORT_MAX_MS   = 500;   // короче — короткое нажатие
const uint16_t SERIES_GAP_MS  = 400;   // пауза, закрывающая серию коротких
const uint16_t HOLD_SWITCH_MS = 2000;  // шаг смены режима при удержании

int      pressCount = 0;
uint32_t lastRelease = 0;
bool     btnHeldDone = false;
uint32_t lastSwitchAt = 0;
bool     swStable = true, swPrevStable = true;
uint32_t swLastChange = 0, swPressTime = 0;

/* Сканер 88–108 МГц */
const int SCAN_MIN  = 8800;
const int SCAN_MAX  = 10800;
const int SCAN_STEP = 10;
const int SCAN_MIN_LEVEL = 400;      // порог сигнала: >= 40 дБ
const uint32_t SCAN_SETTLE_MS = 100;
bool     scanning = false;
int      scanPos = SCAN_MIN;
uint32_t scanNextAt = 0;

/* Громкость: AUDIO cmd 10, значение в 0.1 дБ */
const int16_t VOL_MIN = -600;
const int16_t VOL_MAX = 240;
const int16_t VOL_STEP = 20;
const int16_t VOL_DEFAULT = 0;
int16_t volume = 0;

/* iMS: подавление многолучёвки. Регистр write-only, статус держим в ESP */
bool mphSuppression = true;

/* WAM: порог статуса "многолучёвка обнаружена", единицы 0.1% */
const uint16_t WAM_ACTIVE_TH = 300;

/* ===== Прототипы ===== */
bool tefWrite(uint8_t module, uint8_t cmd, const uint16_t *params, uint8_t n);
bool tefRead(uint8_t module, uint8_t cmd, uint16_t *data, uint8_t n);
void tefTune(int freq10kHz);
void tefSetVolume(int16_t v);
void tefSetMphSuppression(bool on);
void rdsReset();
uint16_t wamColor();
void drawFreq(int freq10kHz);
void drawPS();
void drawRT();
void drawStereo();
void drawTelemetry();
void drawListCounter();
void clearListCounter();
void showModeField();
void showMsg(const char* s, uint16_t color = ST77XX_RED);
void enterMode(ReceiverMode m);
void startScan();
void saveStation();
void deleteCurrent();
void clearList();
void dispatchPresses(int n);
void bleSend(const String& s);
void bgRestore(int x, int y, int w, int h);
void bgSelect(uint8_t idx);
void bgApplyAll();
void bgAutoCheck();
void tuneTo(int f);
int  bleChunkLen();
bool modeFieldActive();
void drawTime();
void videoStart();   // v120
void videoStop();
void videoTick();

const char* modeName(ReceiverMode m) {
  switch (m) {
    case MODE_LIST:    return "list";
    case MODE_SCANNED: return "scanned";
    case MODE_VOLUME:  return "volume";
    default:           return "free";
  }
}

uint32_t* curList() { return (mode == MODE_SCANNED) ? scanStations : stations; }
int*      curN()    { return (mode == MODE_SCANNED) ? &nScan      : &nStations; }
int*      curIdx()  { return (mode == MODE_SCANNED) ? &scanIndex  : &listIndex; }

Preferences prefs;

void saveList() {
  prefs.begin("fm", false);
  prefs.putUChar("cnt", nStations);
  if (nStations) prefs.putBytes("lst", stations, nStations * sizeof(uint32_t));
  prefs.end();
}

void loadList() {
  prefs.begin("fm", true);
  nStations = prefs.getUChar("cnt", 0);
  if (nStations > MAX_ST) nStations = MAX_ST;
  if (nStations) prefs.getBytes("lst", stations, nStations * sizeof(uint32_t));
  prefs.end();
}

void saveScan() {
  prefs.begin("fms", false);
  prefs.putUChar("cnt", nScan);
  if (nScan) prefs.putBytes("lst", scanStations, nScan * sizeof(uint32_t));
  prefs.end();
}

void loadScan() {
  prefs.begin("fms", true);
  nScan = prefs.getUChar("cnt", 0);
  if (nScan > MAX_ST) nScan = MAX_ST;
  if (nScan) prefs.getBytes("lst", scanStations, nScan * sizeof(uint32_t));
  prefs.end();
}

// ================= Дисплей: фон, окантовка =================

/* Восстановить прямоугольник фона из flash на экран.
   v120: во время ролика фон не трогаем — кадры рисует JPEGDraw. */
void bgRestore(int x, int y, int w, int h) {
  if (videoActive) return;
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > 320) w = 320 - x;
  if (y + h > 240) h = 240 - y;
  if (w <= 0 || h <= 0) return;
  static uint16_t line[320];              // 640 байт DRAM, буфер одной строки
  const uint16_t* B = bgList[bgIndex];    // текущий фон
  uint32_t t0 = micros();                 // v119: замер времени SPI
  tft.startWrite();
  tft.setAddrWindow(x, y, w, h);
  for (int row = 0; row < h; row++) {
    memcpy_P(line, &B[(uint32_t)(y + row) * 320 + x], w * 2);
    tft.writePixels(line, w);
  }
  tft.endWrite();
  perfBgUs += micros() - t0;
}

/* Смена фона: полная перерисовка всех слоёв поверх нового фона */
void bgApplyAll() {
  bgRestore(0, 0, 320, 240);
  drawFreq(currentFreq);
  drawPS();
  drawRT();
  if (mode == MODE_LIST || mode == MODE_SCANNED) drawListCounter();
  drawTelemetry();
  clockLastHM = -1;                 // зона часов закрашена новым фоном — рисуем заново
  drawTime();
}

void bgSelect(uint8_t idx) {
  if (idx >= 5 || idx == bgIndex) return;
  bgIndex = idx;
  bgApplyAll();
}

/* Текст с тонкой тёмной окантовкой: 8 соседних позиций чёрным, затем цвет.
   Фон текста прозрачный — не затирает картинку. */
void printOutlined(int x, int y, const char* s, uint16_t color) {
  uint32_t t0 = micros();                 // v119: замер времени окантовки
  for (int8_t dy = -1; dy <= 1; dy++)
    for (int8_t dx = -1; dx <= 1; dx++) {
      if (dx == 0 && dy == 0) continue;
      tft.setCursor(x + dx, y + dy);
      tft.setTextColor(0x0000);
      tft.print(s);
    }
  tft.setCursor(x, y);
  tft.setTextColor(color);
  tft.print(s);
  perfTextUs += micros() - t0;
}

/* --- частота size 4 + "MHz" size 2, левый верх, цвет по WAM;
       запоминает левый край "MHz" в mhzX — к нему выравнивается
       поле stereo/mono (drawStereo вызывается в конце) --- */
void drawFreq(int freq10kHz) {
  if (videoActive) return;               // v120: во время ролика индикация скрыта
  bgRestore(0, 0, FREQ_W, 38);           // зона частоты: часы не задеты
  char buf[16];
  snprintf(buf, sizeof(buf), "%d.%02d", freq10kHz / 100, freq10kHz % 100);
  tft.setTextSize(FREQ_SIZE);
  tft.setTextColor(wamColor());           // прозрачный фон текста
  tft.setCursor(FREQ_X, FREQ_Y);
  tft.print(buf);
  /* "MHz" вдвое мельче, прижат к базовой линии цифр */
  tft.setTextSize(FREQ_MHZ_SIZE);
  int mx = tft.getCursorX() + 6;
  mhzX = mx;                              // левый край "MHz" — точка выравнивания stereo
  int my = FREQ_Y + (32 - 16);            // низ "MHz" совпадает с низом цифр
  tft.setCursor(mx, my);
  tft.print("MHz");
  drawStereo();
}

/* --- RDS PS: голубой, size 2 --- */
void drawPS() {
  if (videoActive) return;               // v120
  bgRestore(PS_X - 2, PS_Y - 1, 8 * 12 + 6, 18);
  tft.setTextSize(PS_SIZE);
  tft.setTextColor(ST77XX_CYAN);
  tft.setCursor(PS_X, PS_Y);
  tft.print(rdsPS);
}

/* --- RadioText: жёлтый с окантовкой, обрезка по ширине;
       живёт внизу, на месте бывшей статус-строки --- */
void drawRT() {
  if (videoActive) return;               // v120
  bgRestore(RT_X - 3, RT_Y - 3, 320 - RT_X + 6, 24);   // зачистка с запасом
  const char* p = rdsRT;
  while (*p == ' ') p++;                  // отступ от ведущих пробелов
  size_t n = strlen(p);
  if (n > RT_MAXCH) n = RT_MAXCH;
  char line[RT_MAXCH + 1];
  memcpy(line, p, n);
  line[n] = 0;
  printOutlined(RT_X, RT_Y, line, ST77XX_YELLOW);
}

/* --- stereo/mono над MHz: выравнивание по ЛЕВОМУ краю MHz
       (mhzX вычисляет drawFreq и зависит от числа цифр частоты).
       Пока в поле частоты показан режим — поле скрыто (mode text
       может пересечься со словом), вернётся вместе с частотой --- */
void drawStereo() {
  if (videoActive) return;               // v120
  if (modeFieldActive()) return;
  const char* s = stereoShown ? "ster" : "mono";
  bgRestore(mhzX - 2, 0, ST_X_RIGHT - mhzX + 4, 20);   // зачистка от края MHz до края поля
  printOutlined(mhzX, ST_FIELD_Y, s, stereoShown ? ST77XX_GREEN : ST77XX_ORANGE);
}

/* --- телеметрия столбиком под счётчиком списка: L/W/V по строке.
       Уровень и громкость — целые числа (дБ), WAM — без процента --- */
void drawTelemetry() {
  if (videoActive) return;               // v120
  if (scanning) return;                   // во время скана телеметрия скрыта
  int al = abs(level10Disp);
  char sL[20];
  snprintf(sL, sizeof(sL), "L:%d", al / 10);
  char sW[12];
  snprintf(sW, sizeof(sW), "W:%d", wam10 / 10);
  int av = abs(volume);
  char sV[12];
  snprintf(sV, sizeof(sV), "V:%s%d", volume < 0 ? "-" : "", av / 10);
  const char* lines[3] = { sL, sW, sV };
  uint16_t cols[3] = { ST77XX_WHITE, wamColor(), ST77XX_MAGENTA };
  bgRestore(TELE_X - 2, TELE_Y - 2, 130, 3 * TELE_LINE_H + 4);
  for (int i = 0; i < 3; i++)
    printOutlined(TELE_X, TELE_Y + i * TELE_LINE_H, lines[i], cols[i]);
}

/* --- часы size 3, прижаты к правому краю экрана --- */
void drawTime() {
  if (videoActive) return;               // v120
  if (!timeValid) return;
  uint32_t e = timeEpoch + (millis() - timeBaseMs) / 1000;
  int h = (e / 3600) % 24;
  int m = (e / 60) % 60;
  if (h * 100 + m == clockLastHM && timeSrc == clockLastSrc) return;
  clockLastHM  = h * 100 + m;
  clockLastSrc = timeSrc;

  bgRestore(CLOCK_X - 2, CLOCK_Y - 2, CLOCK_TW + 6, 28);  // зачистка с запасом
  char buf[8];
  snprintf(buf, sizeof(buf), "%02d:%02d", h, m);
  printOutlined(CLOCK_X, CLOCK_Y, buf,
                timeSrc == 1 ? ST77XX_GREEN : ST77XX_YELLOW);
}

/* --- счётчик списка, левый край, y 100; зачистка 28 px — не задевает
       первую строку телеметрии на y 126 --- */
void drawListCounter() {
  if (videoActive) return;               // v120
  if (mode != MODE_LIST && mode != MODE_SCANNED) return;
  bgRestore(0, CNT_Y - 4, 140, 28);
  tft.setTextSize(CNT_SIZE);
  char buf[24];                           // формальный предел для двух %d
  if (*curN()) snprintf(buf, sizeof(buf), "%d/%d", *curIdx() + 1, *curN());
  else         snprintf(buf, sizeof(buf), "empty");
  printOutlined(CNT_X, CNT_Y, buf, ST77XX_WHITE);
}

void clearListCounter() {
  if (videoActive) return;               // v120
  bgRestore(0, CNT_Y - 4, 140, 28);
}

/* Сообщение в нижнюю строку: saved/deleted — красным, скан — голубым.
   Через 2 с loop() вернёт туда RadioText. */
void showMsg(const char* s, uint16_t color) {
  if (videoActive) return;               // v120
  msgUntil = millis() + 2000;
  bgRestore(RT_X - 3, RT_Y - 3, 320 - RT_X + 6, 24);   // та же зона, что в drawRT
  tft.setTextSize(2);
  int w = strlen(s) * 12;
  int x = (320 - w) / 2;
  if (x < 2) x = 2;
  printOutlined(x, RT_Y, s, color);
}

bool modeFieldActive() {
  return freqRestoreAt && (int32_t)(millis() - freqRestoreAt) < 0;
}

/* Информация о режиме — в поле частоты, size 2, по центру левой зоны.
   Поле stereo при этом скрыто целиком (текст режима может пересечься
   со словом; зона stereo выходит за x200). Через 1 с после последнего
   обновления поле вернёт частоту. */
void showModeField() {
  if (videoActive) return;               // v120
  bgRestore(0, 0, FREQ_W, 38);
  bgRestore(mhzX - 2, 0, ST_X_RIGHT - mhzX + 4, 20);         // скрыть stereo целиком
  char buf[34];
  if (mode == MODE_LIST || mode == MODE_SCANNED)
    snprintf(buf, sizeof(buf), "MODE: %s %d/%d",
             mode == MODE_LIST ? "list" : "scan", *curIdx() + 1, *curN());
  else if (mode == MODE_VOLUME)
    snprintf(buf, sizeof(buf), "MODE: vol %s%d.%d",
             volume < 0 ? "-" : "", abs(volume) / 10, abs(volume) % 10);
  else
    snprintf(buf, sizeof(buf), "MODE: free");
  tft.setTextSize(2);
  int w = strlen(buf) * 12;
  int x = (FREQ_W - w) / 2;
  if (x < 2) x = 2;
  printOutlined(x, 11, buf, ST77XX_WHITE);
  freqRestoreAt = millis() + 1000;
}

/* Полная перестройка: частота + сброс RDS + отрисовка всех трёх строк.
   Единая точка для BLE-команд, смены режима, удаления и конца скана. */
void tuneTo(int f) {
  currentFreq = f;
  tefTune(f);
  rdsReset();
  if (!modeFieldActive()) drawFreq(f);
  drawPS();
  drawRT();
  bgTuneAt = millis();          // отсчёт 5 с заново
  bgStage3At = 0;
  bgSelect(0);                  // вернуться на базовый bg1
}

void enterMode(ReceiverMode m) {
  if (scanning && m != MODE_SCANNED) {              // уходим из скана — снять mute
    scanning = false;
    uint16_t zero = 0;
    tefWrite(MOD_AUDIO, 11, &zero, 1);
  }
  mode = m;
  prefs.begin("fm", false);
  prefs.putUChar("mode", (uint8_t)m);
  prefs.end();

  bgTuneAt = millis();
  bgStage3At = 0;
  bgSelect(0);                  // смена режима — базовый фон (полная перерисовка)

  switch (m) {
    case MODE_LIST:
      if (listIndex >= nStations) listIndex = 0;
      if (nStations) tuneTo(stations[listIndex]);
      break;
    case MODE_SCANNED:
      if (scanIndex >= nScan) scanIndex = 0;
      if (nScan && !scanning) tuneTo(scanStations[scanIndex]);
      break;
    case MODE_VOLUME:
      tefSetVolume(volume);                    // зафиксировать известное состояние
      break;
    default:
      break;
  }
  clearListCounter();                          // счётчик только в list/scanned
  if (m == MODE_LIST || m == MODE_SCANNED) drawListCounter();
  drawTelemetry();                             // столбик L/W/V — во всех режимах
  showModeField();                             // имя режима — в поле частоты
}

void saveStation() {                     // одиночное короткое в free
  for (int i = 0; i < nStations; i++)
    if (stations[i] == currentFreq) { showMsg("already"); return; }
  if (nStations >= MAX_ST) { showMsg("list full"); return; }
  stations[nStations++] = currentFreq;
  saveList();
  showMsg("saved");
}

void deleteCurrent() {                   // двойное короткое в list/scanned
  int n = *curN();
  if (!n) { showMsg("list empty"); return; }
  int* idx = curIdx();
  for (int k = *idx; k < n - 1; k++) curList()[k] = curList()[k + 1];
  (*curN())--;
  if (*idx >= *curN()) *idx = *curN() - 1;
  if (*idx < 0) *idx = 0;                          // clamp вниз
  if (mode == MODE_LIST) saveList(); else saveScan();
  if (*curN()) tuneTo(curList()[*idx]);
  drawListCounter();
  showMsg("deleted");
}

void clearList() {                       // пять коротких в list/scanned
  *curN() = 0;
  *curIdx() = 0;
  if (mode == MODE_LIST) saveList(); else saveScan();
  drawListCounter();                           // покажет "empty"
  showMsg("cleared");
}

void dispatchPresses(int n) {            // разбор завершённой серии коротких
  switch (n) {
    case 1:
      if      (mode == MODE_FREE)     saveStation();
      else if (mode == MODE_SCANNED)  startScan();
      else if (mode == MODE_VOLUME)   tefSetVolume(VOL_DEFAULT);
      /* MODE_LIST: одиночное короткое — без действия */
      break;
    case 2:
      if (mode == MODE_LIST || mode == MODE_SCANNED) deleteCurrent();
      break;
    case 5:
      if (mode == MODE_LIST || mode == MODE_SCANNED) clearList();
      break;
    default:                             // 3, 4, 6+ — не заданы
      break;
  }
}

void tefSetVolume(int16_t v) {
  if (v < VOL_MIN) v = VOL_MIN;
  if (v > VOL_MAX) v = VOL_MAX;
  uint16_t p = (uint16_t)(int16_t)v;
  tefWrite(MOD_AUDIO, 10, &p, 1);        // AUDIO cmd 10 Set_Volume, 0.1 дБ
  volume = v;
  drawTelemetry();
}

void tefSetMphSuppression(bool on) {
  uint16_t m = on ? 1 : 0;
  tefWrite(MOD_FM, 20, &m, 1);           // FM cmd 20 Set_MphSuppression: 0=off, 1=on
  mphSuppression = on;
}

void startScan() {
  if (scanning) return;                  // скан уже идёт — не начинаем заново
  nScan = 0;
  saveScan();
  scanIndex = 0;
  scanPos = SCAN_MIN;
  scanning = true;
  uint16_t mute = 1;
  tefWrite(MOD_AUDIO, 11, &mute, 1);     // mute на время скана
  tefTune(scanPos);
  scanNextAt = millis() + SCAN_SETTLE_MS + 200;
  bgRestore(TELE_X - 2, TELE_Y - 2, 130, 3 * TELE_LINE_H + 4); // телеметрия скрыта
  showMsg("scan 0/50", COL_SKYBLUE);     // разовое сообщение о старте
  bleSend("SCAN STARTED");               // приложению: скан стартовал
}

void scanStep() {                        // вызывать из loop(), один шаг за вызов
  if (!scanning) return;
  uint32_t now = millis();
  if (now < scanNextAt) return;

  // измеряем на текущей частоте (перестроились SCAN_SETTLE_MS назад)
  uint16_t q[7];
  if (tefRead(MOD_FM, 128, q, 7)) {
    int level10 = (int16_t)q[1];
    if (level10 >= SCAN_MIN_LEVEL) {
      bool dup = false;
      for (int i = 0; i < nScan; i++)
        if (abs((int)scanStations[i] - scanPos) < 5) { dup = true; break; }
      if (!dup && nScan < MAX_ST) scanStations[nScan++] = scanPos;
    }
  }

  scanPos += SCAN_STEP;
  if (scanPos > SCAN_MAX) {              // конец диапазона
    scanning = false;
    uint16_t zero = 0;
    tefWrite(MOD_AUDIO, 11, &zero, 1);   // mute off
    saveScan();
    scanIndex = 0;
    if (nScan) tuneTo(scanStations[0]);
    drawListCounter();
    drawTelemetry();                     // телеметрия вернулась после скана
    bleSend("SCAN DONE");                // скан завершён — один раз
  } else {
    tefTune(scanPos);
    scanNextAt = now + SCAN_SETTLE_MS;
    // прогресс скана на экран не пишем: в нижней строке живёт RT,
    // приложение видит ход скана по BLE-сообщениям
  }
}

/* Авто-фон по качеству приёма. Вызывать из loop() раз в 500 мс.
   Индексы: 0 = bg_1, 1 = bg_2, 2 = bg_3, 4 = bg_5. */
void bgAutoCheck() {
  if (videoActive) return;                       // v120: во время ролика фон не меняем
  if (bgManual) return;                          // ручной выбор — авто не трогает
  if (scanning || mode == MODE_VOLUME) return;   // в скане и в volume фон не меняем
  uint32_t now   = millis();
  uint32_t since = now - bgTuneAt;

  /* Уровень < 40 — слабый приём: bg3 сразу, без ожидания */
  if (level10Disp < BG_LVL_WEAK) {
    bgSelect(2);
    bgStage3At = 0;
    return;
  }

  /* Стерео и уровень >= 50: через 5 с bg3, ещё через 10 с bg5 */
  if (stereoShown && level10Disp >= BG_LVL_STRONG) {
    if (since < BG_T1_MS) return;                // держим базовый bg1
    if (bgStage3At == 0) { bgSelect(2); bgStage3At = now; return; }
    if (now - bgStage3At >= BG_T2_MS) bgSelect(4);
    return;
  }

  /* Моно (или стерео при 40..50 дБ): через 5 с bg2 */
  if (since >= BG_T1_MS) {
    bgSelect(1);
    bgStage3At = 0;
  }
}

// ================= BT BLE =================

#define BLE_NAME     "TEF6686-HGS-V108"
#define BLE_SVC_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_TX_UUID  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   // notify -> телефон
#define BLE_RX_UUID  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   // write  <- телефон

BLEServer*         bleServer = nullptr;
BLECharacteristic* bleTx     = nullptr;
bool               bleConnected = false;
volatile uint16_t  blePeerMtu = 23;    // согласованный MTU; до согласования — минимум

/* Команды из BLE-таски: кольцевая очередь */
#define BLE_CMD_Q  8
#define BLE_CMD_SZ 64
char    bleCmdQ[BLE_CMD_Q][BLE_CMD_SZ];
volatile uint8_t bleCmdHead = 0, bleCmdTail = 0;
portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;

/* Полезная нагрузка одного notify: MTU - 3, но не меньше 20 (MTU 23). */
int bleChunkLen() {
  int lim = blePeerMtu - 3;
  if (lim < 20) lim = 20;
  return lim;
}

void bleSend(const String& s) {                   // ответ телефону (notify)
  String out = s;
  int lim = bleChunkLen();
  if ((int)out.length() > lim) out = out.substring(0, lim);  // не длиннее канала
  if (bleTx && bleConnected) {
    bleTx->setValue((uint8_t*)out.c_str(), out.length());
    bleTx->notify();
    delay(10);
  }
  Serial.printf("[BLE->] %s\n", out.c_str());
}

void bleSendList(const char* tag, uint32_t* arr, int n) {  // список частот по запросу
  if (!n) { bleSend(String(tag) + "=EMPTY"); return; }
  bleSend(String(tag) + "=N:" + n);
  int cap = bleChunkLen();               // порция подстраивается под реальный MTU
  if (cap > 60) cap = 60;                // и не длиннее согласованного формата
  String part = String(tag) + "=D:";
  bool first = true;
  for (int i = 0; i < n; i++) {
    String item = String(arr[i]);
    int add = item.length() + (first ? 0 : 1);
    if (part.length() + add > cap) {
      bleSend(part);
      part = String(tag) + "=D:";
      first = true;
      add = item.length();
    }
    if (!first) part += ",";
    part += item;
    first = false;
  }
  if (!first) bleSend(part);
  bleSend(String(tag) + "=E");
}

class BleServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    bleConnected = true;
    blePeerMtu = 23;                     // до согласования — минимальный
    Serial.println("[BLE] подключено");
  }
  void onMtuChanged(BLEServer*, ble_gap_conn_desc*, uint16_t mtu) override {
    blePeerMtu = mtu;                    // реальный MTU после согласования
    Serial.printf("[BLE] MTU=%u\n", (unsigned)blePeerMtu);
  }
  void onDisconnect(BLEServer*) override {
    bleConnected = false;
    blePeerMtu = 23;
    BLEDevice::startAdvertising();
    Serial.println("[BLE] отключено, реклама пошла");
  }
};

class BleRxCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* ch) override {
    String v = ch->getValue();
    if (!v.length()) return;
    portENTER_CRITICAL(&bleMux);
    uint8_t next = (bleCmdHead + 1) % BLE_CMD_Q;
    if (next != bleCmdTail) {
      size_t n = v.length() < BLE_CMD_SZ - 1 ? v.length() : BLE_CMD_SZ - 1;
      memcpy(bleCmdQ[bleCmdHead], v.c_str(), n);
      bleCmdQ[bleCmdHead][n] = 0;
      bleCmdHead = next;
    }
    portEXIT_CRITICAL(&bleMux);
  }
};

static int32_t daysFromCivil(int y, int m, int d) {  // дата → дни с 1970-01-01
  y -= (m <= 2);
  int32_t era = (y >= 0 ? y : y - 399) / 400;
  uint32_t yoe = (uint32_t)(y - era * 400);
  uint32_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + (int32_t)doe - 719468;
}

void bleExecCommand(const char* raw) {            // исполняется ТОЛЬКО из loop()
  String s = raw; s.trim(); s.toUpperCase();
  Serial.printf("[BLE<-] %s\n", s.c_str());

  if (s == "SCAN") {
    if (mode != MODE_SCANNED) enterMode(MODE_SCANNED);
    if (!scanning) startScan();
    bleSend("SCAN STARTED");
    return;
  }

  if (s.startsWith("MODE ")) {
    String a = s.substring(5);
    ReceiverMode m;
    if      (a == "FREE") m = MODE_FREE;
    else if (a == "LIST") m = MODE_LIST;
    else if (a == "SCAN" || a == "SCANNED") m = MODE_SCANNED;
    else if (a == "VOL"  || a == "VOLUME")  m = MODE_VOLUME;
    else if (a == "0")    m = MODE_FREE;
    else if (a == "1")    m = MODE_LIST;
    else if (a == "2")    m = MODE_SCANNED;
    else if (a == "3")    m = MODE_VOLUME;
    else { bleSend("ERR MODE"); return; }
    enterMode(m);
    /* v109: частота в ответе — приложение узнаёт станцию сразу после
       входа в список, без повторного GET */
    bleSend(String("OK ") + modeName(m) + " FREQ=" + currentFreq);
    return;
  }

  /* Точный префикс — "VOL?" больше не превратится в vol=0 */
  if (s == "VOL" || s.startsWith("VOL ")) {
    String a = s.substring(s == "VOL" ? 3 : 4); a.trim();
    if (a.length()) {
      if (a[0] == '+' || a[0] == '-') tefSetVolume(volume + a.toInt());
      else                            tefSetVolume(a.toInt());
    }
    bleSend(String("VOL ") + volume);
    return;
  }

  if (s.startsWith("MP=")) {
    String a = s.substring(3);
    if      (a == "ON")  tefSetMphSuppression(true);
    else if (a == "OFF") tefSetMphSuppression(false);
    else { bleSend("ERR MP"); return; }
    bleSend(String("OK MP ") + (mphSuppression ? "ON" : "OFF"));
    return;
  }

  if (s == "MP?") {
    bleSend(String("MP=") + (mphSuppression ? "ON" : "OFF"));
    return;
  }

  if (s == "WAM?") {
    uint16_t q[7];
    if (!tefRead(MOD_FM, 128, q, 7)) { bleSend("ERR WAM"); return; }
    int wamq = q[3];                               // 0..1000, шаг 0.1%
    String st = (wamq >= WAM_ACTIVE_TH) ? "ON" : "OFF";
    bleSend(String("WAM=") + st + " VAL=" + (wamq / 10) + "." + (wamq % 10));
    return;
  }

  if (s.startsWith("FREQ ")) {
    int f = s.substring(5).toInt();
    if (f < FREQ_MIN || f > FREQ_MAX) { bleSend("ERR FREQ"); return; }
    if (mode != MODE_FREE) enterMode(MODE_FREE);
    tuneTo(f);
    stateSaveAt = millis() + 5000;
    bleSend(String("OK FREQ ") + f);
    return;
  }

  if (s.startsWith("GOTO ")) {                     // тап по станции из приложения
    int f = s.substring(5).toInt();
    if (f < FREQ_MIN || f > FREQ_MAX) { bleSend("ERR FREQ"); return; }
    if (scanning) { bleSend("BUSY SCAN"); return; }
    if (mode == MODE_LIST || mode == MODE_SCANNED) {
      int n = *curN();
      for (int i = 0; i < n; i++)
        if (curList()[i] == (uint32_t)f) { *curIdx() = i; break; }
      drawListCounter();
    }
    tuneTo(f);
    stateSaveAt = millis() + 5000;
    bleSend(String("OK GOTO ") + f);
    return;
  }

  if (s == "UP" || s == "DOWN") {
    int d = (s == "UP") ? 1 : -1;
    if (scanning) { bleSend("BUSY SCAN"); return; }
    if (mode == MODE_VOLUME) {
      tefSetVolume(volume + d * VOL_STEP);
      bleSend(String("VOL ") + volume);
    } else if (mode == MODE_LIST || mode == MODE_SCANNED) {
      int* idx = curIdx(); int n = *curN();
      if (!n) { bleSend("LIST EMPTY"); return; }
      *idx += d;
      if (*idx < 0)  *idx = n - 1;
      if (*idx >= n) *idx = 0;
      tuneTo(curList()[*idx]);
      drawListCounter();
      /* v109: частота в ответе — приложение позиционирует курсор
         по списку сразу, не дожидаясь ответа на GET */
      bleSend(String("OK ") + modeName(mode) + " " + (*idx + 1) + "/" + n
              + " FREQ=" + currentFreq);
    } else {
      int nf = currentFreq + d * STEP_100K;
      if (nf < FREQ_MIN) nf = FREQ_MIN;
      if (nf > FREQ_MAX) nf = FREQ_MAX;
      tuneTo(nf);
      stateSaveAt = millis() + 5000;
      bleSend(String("OK FREQ ") + currentFreq);
    }
    return;
  }

  if (s == "SAVE") {                               // сохранение из любого режима
    saveStation();
    bleSend(String("LIST=") + nStations);
    return;
  }

  if (s == "DEL") {
    if (mode == MODE_LIST || mode == MODE_SCANNED) deleteCurrent();
    else bleSend("ERR MODE");
    return;
  }

  /* v111: ручной выбор фона. BG=N (0..4) — ручной режим (авто отключается),
     BG NEXT — следующий по кругу, BG AUTO — вернуть авто-логику */
  if (s.startsWith("BG=")) {
    String a = s.substring(3); a.trim();
    if (a == "NEXT") {
      bgSelect((bgIndex + 1) % 5);
    } else {
      int n = a.toInt();
      if (n < 0 || n > 4) { bleSend("ERR BG"); return; }
      bgManual = true;              // ручной выбор отключает авто
      bgSelect(n);
    }
    prefs.begin("fm", false);
    prefs.putUChar("bg", bgIndex);
    prefs.end();
    bleSend("OK BG " + String(bgIndex));
    return;
  }

  if (s == "BG?") {
    bleSend(String("BG=") + bgIndex + (bgManual ? " MANUAL" : " AUTO"));
    return;
  }

  if (s == "BG AUTO") {
    bgManual = false;
    bleSend("OK BG AUTO");
    return;
  }

  /* Ответы GET: длинные пакеты при узком канале разбиваются на короткие,
     токен-парсер понимает оба варианта. */
  if (s == "GET") {
    int lim = bleChunkLen();
    String p1 = String("MODE=") + modeName(mode) + " FREQ=" + currentFreq;
    String p2 = String("VOL=") + volume + " LIST=" + nStations + " SCAN=" + nScan;
    if ((int)p1.length() <= lim) bleSend(p1);
    else { bleSend(String("MODE=") + modeName(mode));
           bleSend(String("FREQ=") + currentFreq); }
    if ((int)p2.length() <= lim) bleSend(p2);
    else { bleSend(String("VOL=") + volume + " LIST=" + nStations);
           bleSend(String("SCAN=") + nScan); }
    return;
  }

  if (s.startsWith("TIME=")) {              // TIME=YYYY-MM-DD HH:MM:SS (местное)
    int y, mo, d, h, mi, se;
    if (sscanf(s.substring(5).c_str(), "%d-%d-%d %d:%d:%d", &y, &mo, &d, &h, &mi, &se) == 6
        && y >= 2000 && y <= 2099 && mo >= 1 && mo <= 12 && d >= 1 && d <= 31
        && h <= 23 && mi <= 59 && se <= 59) {
      int64_t days = daysFromCivil(y, mo, d);
      timeEpoch  = (uint32_t)(days * 86400LL + h * 3600LL + mi * 60LL + se);
      timeBaseMs = millis();
      timeValid  = true;
      timeSrc    = 1;
      bleSend("OK TIME");
    } else {
      bleSend("ERR TIME");
    }
    return;
  }

  if (s == "RDS?") {
    String ps;
    for (int i = 0; i < 8; i++) ps += rdsPS[i];
    ps.trim();
    String rt(rdsRT); rt.trim();
    bleSend("RDS=NAME=" + ps + "|TEXT=" + rt);
    return;
  }

  if (s == "LIST?") {
    bleSendList("LIST", stations, nStations);
    return;
  }

  if (s == "SCAN?") {
    if (!scanning) bleSend("SCAN IDLE");     // скан не идёт — список финален
    bleSendList("SCAN", scanStations, nScan);
    return;
  }

  if (s == "LISTS?") {
    bleSendList("LIST", stations, nStations);
    bleSendList("SCAN", scanStations, nScan);
    return;
  }

  bleSend("ERR UNKNOWN");
}

void bleSetup() {
  BLEDevice::init(BLE_NAME);
  BLEDevice::setMTU(517);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new BleServerCB());

  BLEService* svc = bleServer->createService(BLE_SVC_UUID);

  bleTx = svc->createCharacteristic(BLE_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
#if ESP_ARDUINO_VERSION_MAJOR < 3
  bleTx->addDescriptor(new BLE2902());   // CCCD для подписки на notify (core 2.x)
#endif

  BLECharacteristic* rx = svc->createCharacteristic(
      BLE_RX_UUID, BLECharacteristic::PROPERTY_WRITE);
  rx->setCallbacks(new BleRxCB());

  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(BLE_SVC_UUID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("[BLE] реклама: " BLE_NAME);
}

/* ================= RDS ================= */

char rdsChar(uint8_t c) {                 // символ по таблице G0 стандарта RDS
  if (c == 0x0A || c == 0x0D) return 0;   // маркер конца строки
  if (c >= 0x20 && c <= 0x7D) return c;
  return ' ';
}

void rdsReset() {
  for (uint8_t i = 0; i < 8;  i++) rdsPS[i] = ' ';
  for (uint8_t i = 0; i < 65; i++) rdsRT[i] = 0;
  for (uint8_t i = 0; i < 65; i++) rdsRTNew[i] = 0;
  rdsPS[8] = 0;
  psSeen = 0;
  rdsRTRcvd = 0;
  rdsRTAb = 0;                            // сброс AB-флага при перестройке
  rdsRTLastMs = 0;
}

void rtCommit() {                        // приёмный буфер -> экран и BLE
  if (strncmp(rdsRTNew, rdsRT, 64) != 0) {
    strcpy(rdsRT, rdsRTNew);
    rdsRTDirty = true;
  }
  rdsRTRcvd = 0;
}

void applyRDSCt(uint16_t B, uint16_t C, uint16_t D) {  // группа 4A: Clock Time
  if (bleConnected) return;                     // подключено приложение — время от него
  if (ctOnce && millis() - ctLastMs < 60000) return;

  uint32_t mjd = ((uint32_t)(B & 0x0003) << 15) | (C >> 1);
  uint8_t  hh  = ((C & 0x0001) << 4) | ((D >> 12) & 0x0F);
  uint8_t  mm  = (D >> 6) & 0x3F;
  int      off = (D & 0x1F) * 30;
  if (D & 0x0020) off = -off;

  if (hh > 23 || mm > 59) return;
  if (mjd < 58844 || mjd > 64000) return;       // здравые пределы: 2020..2093

  ctOnce = true; ctLastMs = millis();
  int64_t sec = (int64_t)(mjd - 40587) * 86400LL + hh * 3600LL + mm * 60LL;
  sec += off * 60;                              // UTC + смещение = местное время
  timeEpoch  = (uint32_t)sec;
  timeBaseMs = millis();
  timeValid  = true;
  timeSrc    = 2;
}

void pollRDS() {
  uint16_t r[5];
  if (!tefRead(MOD_FM, 130, r, 5)) return;
  if (!(r[0] & 0x8000)) return;           // RDS не синхронизирован

  uint16_t B = r[2], C = r[3], D = r[4];
  uint8_t grp = (B >> 12) & 0x0F;
  uint8_t ver = (B >> 11) & 0x01;

  // группа 0A: PS — название станции. Флаг перерисовки — только при смене
  // символов, иначе экран перерисовывался каждые 100 мс и мерцал.
  if (grp == 0 && ver == 0) {
    uint8_t i = (B & 0x03) * 2;
    char c1 = rdsChar(D >> 8), c2 = rdsChar(D & 0xFF);
    bool ch = false;
    if (c1 && rdsPS[i] != c1)     { rdsPS[i] = c1;     ch = true; }
    if (c2 && rdsPS[i + 1] != c2) { rdsPS[i + 1] = c2; ch = true; }
    psSeen |= 1 << (i / 2);
    if (ch) rdsPSDirty = true;
  }

  // группа 2A: RadioText. Сегменты копим в rdsRTNew, на экран выводим только
  // завершённый текст. Конец текста — по завершению цикла (сегмент 0 пришёл
  // повторно) или по таймауту 3 с. Маркеры 0x0A/0x0D внутри текста НЕ рвут
  // его (многие станции ставят перенос строки в середине) — превращаем в
  // пробел. Иначе получали «то полное, то кусок».
  if (grp == 2 && ver == 0) {
    uint8_t i  = (B & 0x0F) * 4;
    uint8_t ab = (B >> 4) & 0x01;           // text AB flag группы 2A
    if (ab != rdsRTAb) {                    // новая версия текста — буфер заново
      for (uint8_t j = 0; j < 65; j++) rdsRTNew[j] = 0;
      rdsRTRcvd = 0;
      rdsRTAb = ab;
    }

    /* Цикл замкнулся: сегмент 0 уже был в этой маске — весь текст пройден */
    if (i == 0 && (rdsRTRcvd & 0x01)) rtCommit();

    char c[4] = { rdsChar(C >> 8), rdsChar(C & 0xFF),
                  rdsChar(D >> 8), rdsChar(D & 0xFF) };
    for (uint8_t j = 0; j < 4; j++)
      if (c[j] == 0) c[j] = ' ';            // перенос строки -> пробел
    memcpy(&rdsRTNew[i], c, 4);
    rdsRTRcvd |= 1 << (i / 4);
    rdsRTLastMs = millis();
  }

  // группа 4A: Clock Time — станция передаёт её раз в минуту
  if (grp == 4 && ver == 0) applyRDSCt(B, C, D);
}

// ================= TEF6686: низкий уровень =================

bool tefWrite(uint8_t module, uint8_t cmd, const uint16_t *params, uint8_t n) {
  Wire.beginTransmission(TEF_ADDR);
  Wire.write(module); Wire.write(cmd); Wire.write(0x01);
  for (uint8_t i = 0; i < n; i++) {
    Wire.write(params[i] >> 8);
    Wire.write(params[i] & 0xFF);
  }
  return Wire.endTransmission() == 0;
}

bool tefRead(uint8_t module, uint8_t cmd, uint16_t *data, uint8_t n) {
  Wire.beginTransmission(TEF_ADDR);
  Wire.write(module); Wire.write(cmd); Wire.write(0x01);
  if (Wire.endTransmission(false) != 0) return false;
  delayMicroseconds(60);
  if (Wire.requestFrom((int)TEF_ADDR, (int)(2 * n)) != 2 * n) return false;
  for (uint8_t i = 0; i < n; i++)
    data[i] = ((uint16_t)Wire.read() << 8) | Wire.read();
  if (data[0] >= 0xFFF8) return false;
  return true;
}

bool tefGetStereo() {
  uint16_t s;
  if (!tefRead(MOD_FM, 133, &s, 1)) return false;
  return (s & 0x8000);
}

uint16_t opStatus() {
  uint16_t s = 0xFFFF;
  tefRead(MOD_APPL, 128, &s, 1);
  return s;
}

void waitStatus(uint16_t want, const char *label) {
  uint32_t t0 = millis();
  while (millis() - t0 < 2000) {
    if (opStatus() == want) return;
    delay(10);
  }
  Serial.printf("[TEF] статус %u не дождались (%s)\n", want, label);
}

void tefTune(int freq10kHz) {
  uint16_t p[2] = {1, (uint16_t)freq10kHz};
  tefWrite(MOD_FM, 1, p, 2);
  lastTuneCmd = millis();
}

void tefInit() {
  bool present = false;
  for (uint32_t t0 = millis(); millis() - t0 < 2000; delay(10)) {
    Wire.beginTransmission(TEF_ADDR);
    if (Wire.endTransmission() == 0) { present = true; break; }
  }
  if (!present) { Serial.println("[FAIL] TEF6686 нет на шине"); while (1) delay(1000); }

  Wire.beginTransmission(TEF_ADDR);
  Wire.write(0x14); Wire.write(0x00); Wire.write(0x01);
  Wire.endTransmission();
  waitStatus(1, "idle");

  uint16_t rc[3] = {140, 40960, 0};
  tefWrite(MOD_APPL, 4, rc, 3);

  uint16_t one = 1;
  tefWrite(MOD_APPL, 5, &one, 1);
  waitStatus(2, "standby");

  uint16_t zero = 0;
  tefWrite(MOD_AUDIO, 11, &zero, 1);   // Mute off
  tefTune(currentFreq);
  waitStatus(3, "FM");
}

// ================= Валкодер =================

volatile int32_t encoderPos = 0;
volatile int8_t  encState = 0;
volatile int8_t  encAccum = 0;

const int8_t ENC_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

__attribute__((section(".iram1.0")))
void encoderISR() {
  uint8_t now = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  int8_t step = ENC_TABLE[(encState << 2) | now];
  encState = now;
  if (step) {
    encAccum += step;
    if (encAccum >= 4)       { encoderPos = encoderPos + 1; encAccum = 0; }
    else if (encAccum <= -4) { encoderPos = encoderPos - 1; encAccum = 0; }
  }
}

// ================= v120: видеоплеер =================
// Ролики встроены в прошивку (board_build.embed_files) и декодируются
// прямо из flash: openRAM не нужен, RAM не тратится. videoTick()
// декодирует максимум один кадр за проход loop() — BLE не блокируется.

JPEGDEC jpeg;

const uint32_t FRAME_MS = 83;          // 12 fps
uint32_t lastFrameMs = 0;
const uint8_t* vidData = nullptr;
uint32_t vidSize = 0, vidPos = 0;
int32_t  videoStartPos = 0;            // позиция валкодера на старте ролика

int JPEGDraw(JPEGDRAW *p) {
  uint16_t *px = p->pPixels;
  int n = p->iWidth * p->iHeight;
  for (int i = 0; i < n; i++) {        // свап R/B под дисплей
    uint16_t v = px[i];
    px[i] = ((v & 0x001F) << 11) | (v & 0x07E0) | (v >> 11);
  }
  tft.startWrite();
  tft.setAddrWindow(p->x, p->y, p->iWidth, p->iHeight);
  tft.writePixels(px, n, true);        // быстрый SPI-вывод Adafruit
  tft.endWrite();
  return 1;
}

void videoStart() {
  const uint8_t* d = (vidWhich == 0) ? t1_vid_start : t2_vid_start;
  const uint8_t* e = (vidWhich == 0) ? t1_vid_end   : t2_vid_end;
  vidWhich ^= 1;                       // следующий запуск — другой ролик
  if (d == e || d == nullptr) return;
  vidData = d; vidSize = (uint32_t)(e - d); vidPos = 0;
  videoActive = true;
  noInterrupts(); videoStartPos = encoderPos; interrupts();
  lastFrameMs = millis() - FRAME_MS;   // первый кадр — сразу
}

void videoStop() {
  videoActive = false;
  bgApplyAll();                        // вернуть обычную индикацию целиком
}

// один кадр за проход loop()
void videoTick() {
  if (!videoActive) {
    // минута тишины валкодера (и не идёт скан) — запускаем ролик
    if (lastEncMoveMs && !scanning &&
        millis() - lastEncMoveMs >= 60000UL) videoStart();
    return;
  }
  // прерывание: валкодер сдвинулся с позиции старта ролика
  int32_t pos;
  noInterrupts(); pos = encoderPos; interrupts();
  if (pos != videoStartPos) { videoStop(); return; }

  uint32_t now = millis();
  if (now - lastFrameMs < FRAME_MS) return;      // ещё рано за следующим кадром
  lastFrameMs = now;

  if (vidPos + 4 > vidSize) vidPos = 0;          // конец файла — зациклить
  uint32_t len;
  memcpy(&len, vidData + vidPos, 4);
  vidPos += 4;
  if (len == 0 || len > 64000) { videoStop(); return; }   // страховка от битого
  jpeg.openFLASH((uint8_t*)(vidData + vidPos), (int)len, JPEGDraw);
  if (jpeg.decode(0, 0, 0) != JPEG_SUCCESS) { videoStop(); return; }
  jpeg.close();
  vidPos += len;
}

// ================= Дисплей: цвет WAM =================

uint16_t wamColor() {
  if (wamState == WAM_BAD) return ST77XX_RED;
  if (wamState == WAM_OK)  return COL_SKYBLUE;
  return ST77XX_YELLOW;
}

/* RDS-пуш в приложение и отрисовка — флаги захватываются ДО сброса */
void updateRdsDisplay() {
  /* Таймаут: сегменты шли, цикл не замкнулся за 3 с — показываем накопленное.
     Без него RT у станций без повторов «зависает» пустым. */
  if (rdsRTRcvd && millis() - rdsRTLastMs > 3000) rtCommit();

  bool psDirty = rdsPSDirty, rtDirty = rdsRTDirty;
  rdsPSDirty = false;
  rdsRTDirty = false;

  if (psDirty) {
    if (msgUntil == 0 || (int32_t)(millis() - msgUntil) >= 0) drawPS();
  }
  if (rtDirty) {
    bool msgActive = msgUntil && (int32_t)(millis() - msgUntil) < 0;
    if (!msgActive) drawRT();            // не рисуем RT поверх showMsg
  }

  static uint32_t lastRdsPush = 0;
  if (bleConnected && millis() - lastRdsPush > 1000 && (psDirty || rtDirty)) {
    lastRdsPush = millis();
    String ps; for (int i = 0; i < 8; i++) ps += rdsPS[i]; ps.trim();
    String rt(rdsRT); rt.trim();
    String line = "RDS=NAME=" + ps + "|TEXT=" + rt;
    int lim = bleChunkLen();
    if ((int)line.length() > lim) {              // не влезает в один notify:
      String head = "RDS=NAME=" + ps + "|TEXT="; // ужимаем TEXT, имя не режем
      if ((int)head.length() < lim)
        line = head + rt.substring(0, lim - head.length());
      else
        line = "RDS=NAME=" + ps;                 // канал совсем узкий — только имя
    }
    bleSend(line);
  }
}

void setup() {
  Serial.begin(921600);
  Serial.setTxTimeoutMs(0);   // печать в отключённый порт не блокирует loop

  while (!Serial && millis() < 4000);

  // SPI: SCK/MOSI на выбранные пины, MISO не нужен
  SPI.begin(TFT_SCK, -1, TFT_MOSI);

  tft.init(240, 320);
  tft.invertDisplay(false);
  tft.setRotation(1);

  uint8_t madctl = ST77XX_MADCTL_MX | ST77XX_MADCTL_MV | ST77XX_MADCTL_MY;
  tft.sendCommand(ST77XX_MADCTL, &madctl, 1);

  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);         // подсветка ON

  Wire.begin();
  Wire.setClock(400000);
  delay(200);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);

  encState = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encoderISR, CHANGE);

  prefs.begin("fm", true);
  currentFreq = prefs.getInt("cur", currentFreq);
  mode = (ReceiverMode)prefs.getUChar("mode", (uint8_t)MODE_FREE);
  if (mode > MODE_VOLUME) mode = MODE_FREE;          // защита от мусора в NVS
  bgIndex = prefs.getUChar("bg", 0);                 // восстановить выбранный фон
  if (bgIndex > 4) bgIndex = 0;
  prefs.end();

  tefInit();
  tefSetMphSuppression(mphSuppression);

  loadList();
  if (listIndex >= nStations) listIndex = 0;
  loadScan();
  if (scanIndex >= nScan) scanIndex = 0;

  if (mode == MODE_LIST && nStations) {
    if (listIndex >= nStations) listIndex = 0;
    currentFreq = stations[listIndex];
  } else if (mode == MODE_SCANNED && nScan) {
    if (scanIndex >= nScan) scanIndex = 0;
    currentFreq = scanStations[scanIndex];
  }

  uint16_t rdsP[3] = { 1, 2, 2 };   // RDS: вкл. декодер, рестарт после перестройки
  tefWrite(MOD_FM, 81, rdsP, 3);

  rdsReset();

  bgTuneAt = millis();              // старт: отсчёт авто-фона с загрузки
  bgStage3At = 0;
  bgApplyAll();                     // полный вывод текущего фона и всех слоёв
  lastEncMoveMs = millis();         // v120: отсчёт минуты тишины с загрузки
  bleSetup();
  vTaskPrioritySet(NULL, 3);        // loopTask: 1 -> 3
}

void loop() {
  uint32_t itStart = micros();      // v119: замер длительности итерации

  // --- Отложенная запись частоты в NVS (безопасно к переполнению millis) ---
  if (stateSaveAt && (int32_t)(millis() - stateSaveAt) >= 0) {
    stateSaveAt = 0;
    prefs.begin("fm", false);
    prefs.putInt("cur", currentFreq);
    prefs.end();
  }

  // --- Возврат частоты в поле после показа режима + перерисовка часов ---
  if (freqRestoreAt && (int32_t)(millis() - freqRestoreAt) >= 0) {
    freqRestoreAt = 0;
    drawFreq(currentFreq);            // drawFreq перерисует и поле stereo
    clockLastHM = -1;                 // если часы всё же затёрты — рисуем заново
    drawTime();
  }

  // --- BT BLE: исполнение накопленных команд из очереди ---
  while (bleCmdTail != bleCmdHead) {
    char local[BLE_CMD_SZ];
    portENTER_CRITICAL(&bleMux);
    strcpy(local, bleCmdQ[bleCmdTail]);
    bleCmdTail = (bleCmdTail + 1) % BLE_CMD_Q;
    portEXIT_CRITICAL(&bleMux);
    bleExecCommand(local);
  }

  // --- v120: плеер роликов — один кадр за проход, BLE не блокируется ---
  videoTick();

  // --- Валкодер -> частота/громкость/список ---
  static int32_t lastPos = 0;
  static uint32_t lastTuneMs = 0;
  static bool freqDirty = false;

  /* v110: состояние BLE-пуша частоты при вращении валкодера */
  static uint32_t lastFreqPushMs = 0;   // момент последнего пуша
  static bool     bleFreqPending = false;

  int32_t pos;
  noInterrupts(); pos = encoderPos; interrupts();
  int32_t delta = pos - lastPos;

  if (delta != 0) {
    noInterrupts(); lastPos = encoderPos; interrupts();
    perfEncSteps += (delta > 0) ? delta : -delta;   // v119: счёт шагов
    lastEncMoveMs = millis();         // v120: любое движение — тишина заново
    // движение валкодера и гасит ролик: videoTick() на следующем проходе
    // увидит pos != videoStartPos и вызовет videoStop()

    if (scanning) {
      // во время скана валкодер не трогает тюнер
    } else if (mode == MODE_VOLUME) {
      tefSetVolume(volume + delta * VOL_STEP);
    } else if (mode == MODE_LIST || mode == MODE_SCANNED) {
      int* idx = curIdx();
      int n = *curN();
      if (n > 0) {
        *idx += delta * ENC_INVERT;
        if (*idx < 0) *idx = n - 1;
        if (*idx >= n) *idx = 0;
        currentFreq = curList()[*idx];
        tefTune(currentFreq);
        rdsReset();
        drawPS();                        // PS и RT обновить сразу: буферы пусты,
        drawRT();                        // на экране не должен висеть старый текст
        drawListCounter();               // счётчик следит за позицией
        freqDirty = true;
        stateSaveAt = millis() + 5000;
        bgTuneAt = millis();             // v111: новая станция — отсчёт заново
        bgStage3At = 0;
        if (bgIndex != 0) bgSelect(0);   // перерисовка только если ушли с bg1
        bleFreqPending = true;           // v110: частота уйдёт в приложение
      }
    } else {                             // free: свободная перестройка
      int newFreq = currentFreq + delta * STEP_100K * ENC_INVERT;
      if (newFreq < FREQ_MIN) newFreq = FREQ_MIN;
      if (newFreq > FREQ_MAX) newFreq = FREQ_MAX;
      if (newFreq != currentFreq) {
        currentFreq = newFreq;
        freqDirty = true;
        stateSaveAt = millis() + 5000;
        if (millis() - lastTuneMs > 30) {
          lastTuneMs = millis();
          tefTune(currentFreq);
        }
        bgTuneAt = millis();             // v111: новая станция — отсчёт заново
        bgStage3At = 0;
        if (bgIndex != 0) bgSelect(0);   // перерисовка только если ушли с bg1
        bleFreqPending = true;           // v110: частота уйдёт в приложение
      }
    }
  }

  // v110: пуш частоты в приложение — не чаще 5 сообщений/с при вращении,
  // плюс финальный пакет через 250 мс тишины: приложение получит
  // последнее положение, а не промежуточное
  if (bleFreqPending) {
    bool canPush = (millis() - lastFreqPushMs > FREQ_PUSH_MIN_MS) ||
                   (millis() - lastEncMoveMs > FREQ_PUSH_IDLE_MS);
    if (canPush) {
      bleFreqPending = false;
      lastFreqPushMs = millis();
      if (mode == MODE_LIST || mode == MODE_SCANNED) {
        bleSend(String("FREQ=") + currentFreq + " " +
                (mode == MODE_LIST ? "LIST=" : "SCAN=") +
                (*curIdx() + 1) + "/" + *curN());
      } else if (mode != MODE_VOLUME) {
        bleSend(String("FREQ=") + currentFreq);
      }
    }
  }

  // Перерисовка частоты не чаще 5 раз в сек (SPI не мешает I2C);
  // пока в поле частоты показан режим — частоту не трогаем
  static uint32_t lastDraw = 0;
  if (freqDirty && millis() - lastDraw > 200 && !modeFieldActive()) {
    lastDraw = millis();
    freqDirty = false;
    drawFreq(currentFreq);
  }

  // --- Кнопка: серия коротких + переключение режимов удержанием ---
  bool raw = digitalRead(ENC_SW);
  if (raw != swStable && millis() - swLastChange > 40) {
    swStable = raw;
    swLastChange = millis();
  }
  uint32_t nowBtn = millis();

  if (swStable != swPrevStable) {
    if (!swStable) {                     // нажата
      swPressTime = nowBtn;
      btnHeldDone = false;
      if (videoActive) videoStop();      // v120: касание кнопки гасит ролик
    } else {                             // отпущена
      if (!btnHeldDone && nowBtn - swPressTime <= SHORT_MAX_MS) {
        pressCount++;
        lastRelease = nowBtn;
      }
      // после удержания частота вернётся через 1 с после отпускания
      if (btnHeldDone) freqRestoreAt = millis() + 1000;
    }
    swPrevStable = swStable;
  }

  // удержание: первая смена режима через 2 с, дальше каждые 2 с, пока держат
  if (!swStable) {
    if (!btnHeldDone && nowBtn - swPressTime >= HOLD_SWITCH_MS) {
      btnHeldDone = true;
      pressCount = 0;
      lastSwitchAt = nowBtn;
      enterMode((ReceiverMode)((mode + 1) % 4));
    } else if (btnHeldDone && nowBtn - lastSwitchAt >= HOLD_SWITCH_MS) {
      lastSwitchAt = nowBtn;
      enterMode((ReceiverMode)((mode + 1) % 4));
    }
  }

  // серия коротких закрыта паузой — разбираем
  if (pressCount > 0 && nowBtn - lastRelease >= SERIES_GAP_MS) {
    dispatchPresses(pressCount);
    pressCount = 0;
  }

  scanStep();                            // шаг сканера, если идёт скан

  if (msgUntil && (int32_t)(millis() - msgUntil) >= 0) { // возврат RT на место
    msgUntil = 0;
    drawRT();
  }

  static uint32_t lastRDS = 0;
  if (millis() - lastRDS > 100) {          // чтение RDS каждые 100 мс
    lastRDS = millis();
    pollRDS();
    updateRdsDisplay();
  }

  // --- Часы: раз в секунду, перерисовка при смене минуты или источника ---
  static uint32_t lastClockChk = 0;
  if (millis() - lastClockChk > 1000) { lastClockChk = millis(); drawTime(); }

  // --- Телеметрия и стерео: обновляем данные раз в 0.5 с ---
  static uint32_t lastStatus = 0;
  if (millis() - lastStatus > 500) {
    lastStatus = millis();
    uint16_t q[7];
    if (tefRead(MOD_FM, 128, q, 7)) {
      level10Disp = (int16_t)q[1];
      wam10 = q[3];

      /* WAM с гистерезисом: цвет не мигает на границах 15%/50% */
      switch (wamState) {
        case WAM_GOOD: if (wam10 > WAM_GOOD_TH + WAM_HYST)          wamState = WAM_OK;  break;
        case WAM_OK:   if (wam10 <= WAM_GOOD_TH - WAM_HYST)         wamState = WAM_GOOD;
                       else if (wam10 > WAM_OK_TH + WAM_HYST)       wamState = WAM_BAD; break;
        case WAM_BAD:  if (wam10 <= WAM_OK_TH - WAM_HYST)           wamState = WAM_OK;  break;
      }

      bool stereoNow = tefGetStereo();

      /* Защёлка стерео с гистерезисом в обе стороны: вход в stereo после
         2 с подтверждения, выход в mono после 5 с устойчивого моно.
         На слабом сигнале приёмник скачет — без гистерезиса строка дёргалась. */
      static uint32_t stereoSeenMs = 0, monoSeenMs = 0;

      if (millis() - lastTuneCmd < 1000) {
        stereoSeenMs = monoSeenMs = 0;    // сразу после перестройки — отсчёт заново
      } else if (stereoNow) {
        monoSeenMs = 0;
        if (stereoSeenMs == 0) stereoSeenMs = millis();
        if (millis() - stereoSeenMs >= STEREO_ON_MS) stereoShown = true;
      } else {
        stereoSeenMs = 0;
        if (monoSeenMs == 0) monoSeenMs = millis();
        if (millis() - monoSeenMs >= STEREO_OFF_MS) stereoShown = false;
      }

      static WamState lastWam = WAM_OK;
      static bool lastStereoTxt = false;
      static int  lastLevel = 0;
      static int  lastVol = 0;

      bool freqNeed   = (wamState != lastWam);                 // перекраска частоты
      bool teleNeed   = (wamState != lastWam) ||               // цвет W зависит от WAM
                        (abs(level10Disp - lastLevel) >= LVL_STEP10) ||
                        (volume != lastVol);
      bool stereoNeed = (stereoShown != lastStereoTxt);

      if (freqNeed && !modeFieldActive()) drawFreq(currentFreq);
      if (teleNeed) drawTelemetry();
      if (stereoNeed) drawStereo();

      lastWam       = wamState;
      lastStereoTxt = stereoShown;
      lastLevel     = level10Disp;
      lastVol       = volume;
    }
  }

  // --- v111: авто-смена фона по качеству приёма, раз в 500 мс ---
  static uint32_t lastBgChk = 0;
  if (millis() - lastBgChk > 500) { lastBgChk = millis(); bgAutoCheck(); }

  // --- v119: отчёт производительности раз в 5 с ---
  if (millis() - perfLastReport > 5000) {
    perfLastReport = millis();
    Serial.printf("[PERF] bg=%lu text=%lu loopMax=%lu enc=%lu\n",
                  (unsigned long)perfBgUs, (unsigned long)perfTextUs,
                  (unsigned long)perfLoopMax, (unsigned long)perfEncSteps);
    perfBgUs = 0;
    perfTextUs = 0;
    perfLoopMax = 0;
    perfEncSteps = 0;
  }

  // --- v119: худшая длительность итерации loop за период ---
  uint32_t itDur = micros() - itStart;
  if (itDur > perfLoopMax) perfLoopMax = itDur;
}