#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Preferences.h>


/* ===== Пины ===== */
#define ENC_A   1
#define ENC_B   3
#define ENC_SW  2

#define TFT_SCK  4
#define TFT_MOSI 6
#define TFT_CS   7
#define TFT_DC   21
#define TFT_RST  20

/* ===== TEF6686 ===== */
const uint8_t TEF_ADDR  = 0x64;
const uint8_t MOD_FM    = 32;
const uint8_t MOD_AUDIO = 48;
const uint8_t MOD_APPL  = 64;

const int FREQ_MIN = 8750;   // 87.5 МГц
const int FREQ_MAX = 10800;  // 108.0 МГц
const int STEP_100K = 10;
#define ENC_INVERT -1        // как договорились: инверсия направления

int currentFreq = 10010;
uint32_t lastTuneCmd = 0;    // момент последней команды перестройки

uint32_t stateSaveAt = 0;


/* ===== Дисплей ===== */
Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);

/* ===== Режимы free/list, список станций, кнопка ===== */

const int MAX_ST = 30;
uint32_t stations[MAX_ST];   // частоты в тех же единицах, что currentFreq (кГц)
int      nStations = 0;
int      listIndex = 0;
bool     listMode  = false;

bool     btnDown = false, btnLongDone = false, savePending = false;
uint32_t btnDownAt = 0, lastRelease = 0;
uint32_t msgUntil = 0;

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

void drawMsg(const char* s) {          // короткое подтверждение вместо RDS-строки
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_RED, ST77XX_BLACK);
  tft.setCursor(20, 156);
  tft.printf("%-12s", s);
  msgUntil = millis() + 1500;
}

void drawMode() {                     // режим + счётчик x/y, по центру верхней строки
  tft.fillRect(0, 0, 320, 12, ST77XX_BLACK);   // очистить всю строку
  char buf[24];
  if (listMode) {
    if (nStations) snprintf(buf, sizeof(buf), "list %d/%d", listIndex + 1, nStations);
    else           snprintf(buf, sizeof(buf), "list empty");
  }
  else snprintf(buf, sizeof(buf), "free");
  int w = strlen(buf) * 6;            // шрифт size 1: символ 6 px
  tft.setTextSize(1);
  tft.setTextColor(listMode ? ST77XX_YELLOW : ST77XX_GREEN);
  tft.setCursor((320 - w) / 2, 2);
  tft.print(buf);
}

void btnLong() {
  listMode = !listMode;
  drawMode();
  rdsReset();
  Serial.printf("[btnLong] mode=%s, станций=%d\n",
                listMode ? "list" : "free", nStations);
  if (listMode && nStations) {
    if (listIndex >= nStations) listIndex = 0;
    currentFreq = stations[listIndex];
    drawMode(); 
    tefTune(currentFreq);
    drawFreq(currentFreq);
  }
}

void btnShort() {                      // сохранить текущую частоту
  if (listMode) return;
  for (int i = 0; i < nStations; i++)
    if (stations[i] == currentFreq) { drawMsg("already"); return; }
  if (nStations >= MAX_ST) { drawMsg("list full"); return; }
  stations[nStations++] = currentFreq;
  saveList();
  drawMsg("saved");
}

void btnDouble() {                     // удалить текущую частоту
  if (listMode) return;
  for (int i = 0; i < nStations; i++) {
    if (stations[i] == currentFreq) {
      for (int k = i; k < nStations - 1; k++) stations[k] = stations[k + 1];
      nStations--;
      if (listIndex >= nStations) listIndex = nStations - 1;
      saveList();
      drawMsg("deleted");
      return;
    }
  }
  drawMsg("not in list");
}


/* ================= RDS ================= */

char    rdsPS[9];        // PS: название станции, 8 символов
char    rdsRT[65];       // RadioText: до 64 символов
uint8_t psSeen = 0;      // маска принятых пар символов PS
bool    rdsPSDirty = false, rdsRTDirty = false;

void rdsReset() {
  for (uint8_t i = 0; i < 8;  i++) rdsPS[i] = ' ';
  for (uint8_t i = 0; i < 65; i++) rdsRT[i] = 0;
  psSeen = 0;
}

char rdsChar(uint8_t c) {                 // символ по таблице G0 стандарта RDS
  if (c == 0x0A || c == 0x0D) return 0;   // маркер конца текста
  if (c >= 0x20 && c <= 0x7D) return c;
  return ' ';
}

void pollRDS() {
  uint16_t r[5];
  if (!tefRead(MOD_FM, 130, r, 5)) return;
  if (!(r[0] & 0x8000)) return;           // RDS не синхронизирован

  uint16_t B = r[2], C = r[3], D = r[4];
  uint8_t grp = (B >> 12) & 0x0F;         // тип группы
  uint8_t ver = (B >> 11) & 0x01;         // 0 = вариант A

  // группа 0A: PS — название станции, 4 пары символов из блока D
  if (grp == 0 && ver == 0) {
    uint8_t i = (B & 0x03) * 2;
    char c1 = rdsChar(D >> 8), c2 = rdsChar(D & 0xFF);
    if (c1) rdsPS[i]     = c1;
    if (c2) rdsPS[i + 1] = c2;
    psSeen |= 1 << (i / 2);
    if (psSeen == 0x0F) rdsPSDirty = true;   // собраны все 8 символов
  }

  // группа 2A: RadioText — 4 символа на сегмент (2 из C, 2 из D)
  if (grp == 2 && ver == 0) {
    uint8_t i = (B & 0x0F) * 4;
    char c[4] = { rdsChar(C >> 8), rdsChar(C & 0xFF),
                  rdsChar(D >> 8), rdsChar(D & 0xFF) };
    for (uint8_t k = 0; k < 4 && c[k]; k++) rdsRT[i + k] = c[k];
    rdsRTDirty = true;
  }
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
  return (s & 0x8000);        // бит 15 — стерео, бит 14 — цифровой канал (6688/6689)
}


uint16_t opStatus() {
  uint16_t s = 0xFFFF;
  tefRead(MOD_APPL, 128, &s, 1);
  return s;
}

void waitStatus(uint16_t want, const char *label) {
  uint32_t t0 = millis();
  while (millis() - t0 < 2000) {
    if (opStatus() == want) {
      Serial.printf("[OK] %s (status=%u)\n", label, want);
      return;
    }
    delay(10);
  }
  Serial.printf("[FAIL] Не дождались %s (status=%u)\n", label, opStatus());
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
volatile int8_t  encAccum = 0;   // накопитель переходов внутри одного детента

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



// ================= Дисплей =================

void drawFreq(int freq10kHz) {
  tft.fillRect(0, 20, 240, 80, ST77XX_BLACK);
  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(6);
  tft.setCursor(20, 20);
  tft.printf("%2d.%02d", freq10kHz / 100, freq10kHz % 100);
  tft.setTextSize(4);
  tft.setCursor(240, 36);
  tft.print("MHz");
}


void drawLevel(int level10, bool stereo) {
  static int  last10 = INT16_MIN;
  static bool lastSt = false;

  // выход, если ничего не изменилось
  if (level10 == last10 && stereo == lastSt) return;
  last10 = level10; lastSt = stereo;

  // шкала: перерисовываем только изменившуюся часть
  static int lastW = -1;
  int w = constrain(level10, 0, 1000) * 220 / 1000;
  if (w != lastW) {
    if (w > lastW) tft.fillRect(20 + lastW, 100, w - lastW, 20,
                                stereo ? ST77XX_GREEN : ST77XX_ORANGE);
    else           tft.fillRect(20 + w, 100, lastW - w, 20, ST77XX_BLACK);
    lastW = w;
  }

  // текст: печать с фоном затирает прежнюю строку без общего fillRect
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.setCursor(20, 125);
  tft.printf("level %d.%d dB   %-6s",
             level10 / 10, abs(level10) % 10,
             stereo ? "stereo" : "mono");
}


void drawRDS() {
  if (rdsPSDirty) {
    rdsPSDirty = false;
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
    tft.setCursor(20, 78);
    tft.print(rdsPS);
  }
  if (rdsRTDirty) {
    rdsRTDirty = false;
    const char* p = rdsRT;
    while (*p == ' ') p++;                 // отступ от ведущих пробелов
    char line[19]; uint8_t n = 0;
    while (*p && n < 18) line[n++] = *p++;
    line[n] = 0;
    tft.setTextSize(2);
    tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    tft.setCursor(20, 178);
    tft.print(line);
    for (uint8_t i = 0; i < 18 - n; i++) tft.print(' ');  // затираем хвост
  }
}


// ================= Кнопка =================

uint32_t swLastChange = 0;
bool swStable = true, swPrevStable = true;
uint32_t swPressTime = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000);

  // SPI: SCK/MOSI на выбранные пины, MISO не нужен
  SPI.begin(TFT_SCK, -1, TFT_MOSI);

  tft.init(240, 320);
  tft.invertDisplay(false);
  tft.setRotation(1);  // Поворот на 90 градусов
  
  // Итоговая ориентация: вариант 7 из теста — MX|MV|MY (0xE0)
  uint8_t madctl = ST77XX_MADCTL_MX | ST77XX_MADCTL_MV | ST77XX_MADCTL_MY;
  tft.sendCommand(ST77XX_MADCTL, &madctl, 1);
  
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(2);
  tft.setCursor(20, 210);  // Корректируем положение текста
  tft.print("FM Tuner NXP TEF6686");

  Wire.begin();
  Wire.setClock(100000);
  delay(200);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);

  encState = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encoderISR, CHANGE);

  prefs.begin("fm", true);
  currentFreq = prefs.getInt("cur", currentFreq);
  prefs.end();

  tefInit();
  
  loadList();
  if (listIndex >= nStations) listIndex = 0;

  uint16_t rdsP[3] = { 1, 2, 2 };   // RDS: вкл. декодер, рестарт после перестройки
  tefWrite(MOD_FM, 81, rdsP, 3);
  
  rdsReset();
  
  drawFreq(currentFreq);
  drawMode();     // ← вот эта строка, последней в setup()

}

void loop() {
  // --- Отложенная запись частоты в NVS (не чаще раза в 5 с после остановки) ---
  if (stateSaveAt && millis() > stateSaveAt) {
    stateSaveAt = 0;
    prefs.begin("fm", false);
    prefs.putInt("cur", currentFreq);
    prefs.end();
  }

  // --- Валкодер -> частота ---
  static int32_t lastPos = 0;
  static uint32_t lastTuneMs = 0;
  static bool freqDirty = false;

  int32_t pos;
  noInterrupts(); pos = encoderPos; interrupts();
  int32_t delta = pos - lastPos;

  if (delta != 0) {
    noInterrupts(); lastPos = encoderPos; interrupts();

    if (listMode) {
      if (nStations > 0) {                 // листаем список
        listIndex += delta * ENC_INVERT;
        if (listIndex < 0)          listIndex = nStations - 1;
        if (listIndex >= nStations) listIndex = 0;
        currentFreq = stations[listIndex];
        drawMode();                        // обновить счётчик x/y
        tefTune(currentFreq);
        rdsReset();
        freqDirty = true;
        stateSaveAt = millis() + 5000;     // запомнить выбранную станцию
        Serial.printf("[list] idx=%d f=%u\n", listIndex, currentFreq);
      }
      // пустой список — щелчки просто игнорируются
    } else {                               // свободная перестройка
      int newFreq = currentFreq + delta * STEP_100K * ENC_INVERT;
      if (newFreq < FREQ_MIN) newFreq = FREQ_MIN;
      if (newFreq > FREQ_MAX) newFreq = FREQ_MAX;
      if (newFreq != currentFreq) {
        currentFreq = newFreq;
        freqDirty = true;
        stateSaveAt = millis() + 5000;     // запомнить частоту
        if (millis() - lastTuneMs > 30) {
          lastTuneMs = millis();
          tefTune(currentFreq);
        }
      }
    }
  }

  // Перерисовка частоты не чаще 5 раз в сек (SPI не мешает I2C)
  static uint32_t lastDraw = 0;
  if (freqDirty && millis() - lastDraw > 200) {
    lastDraw = millis();
    freqDirty = false;
    drawFreq(currentFreq);
  }

  // --- Кнопка: длинное = смена режима, короткое = сохранить, двойное = удалить ---
  bool raw = digitalRead(ENC_SW);
  if (raw != swStable && millis() - swLastChange > 40) {
    swStable = raw;
    swLastChange = millis();
  }
  if (swStable != swPrevStable) {
    if (!swStable) {                     // нажата
      swPressTime = millis();
      btnLongDone = false;
    } else {                             // отпущена
      uint32_t hold = millis() - swPressTime;
      if (hold >= 800) {                 // длинное — смена free/list
        btnLongDone = true;
        btnLong();
      } else {                           // короткое
        if (savePending && millis() - lastRelease < 400) {
          savePending = false;
          btnDouble();                   // два коротких подряд — удалить
        } else {
          savePending = true;            // ждём возможное второе
        }
        lastRelease = millis();
      }
    }
    swPrevStable = swStable;
  }
  if (savePending && millis() - lastRelease >= 400) {
    savePending = false;
    btnShort();                          // одиночное короткое — сохранить
  }
  if (msgUntil && millis() > msgUntil) { // стереть сообщение о действии
    msgUntil = 0;
    tft.fillRect(20, 150, 148, 26, ST77XX_BLACK);
  }

  static uint32_t lastRDS = 0;
  if (millis() - lastRDS > 100) {          // чтение RDS каждые 100 мс
    lastRDS = millis();
    pollRDS();
  }

  // --- Статус и уровень: обновляем экран раз в 0.5 с ---
  static uint32_t lastStatus = 0;
  if (millis() - lastStatus > 500) {
    lastStatus = millis();
    uint16_t q[7];
    if (tefRead(MOD_FM, 128, q, 7)) {
      int      level10 = (int16_t)q[1];
      uint16_t s       = 0;
      bool     okS     = tefRead(MOD_FM, 133, &s, 1);
      bool     stereoNow = okS && (s & 0x8000);   // было (s & 0x0001)
      Serial.printf("[st] q0=0x%04X lvl=%d ok133=%d s=0x%04X st=%d\n",
                    q[0], level10, okS, s, stereoNow);

      // --- Защёлка стерео: показываем только после 2 с непрерывного подтверждения ---
      static bool     stereoShown  = false;
      static uint32_t stereoSeenMs = 0;   // с какого момента чип непрерывно видит стерео

      if (millis() - lastTuneCmd < 1000) {
        stereoSeenMs = 0;                 // сразу после перестройки — отсчёт заново
      } else if (stereoNow) {
        if (stereoSeenMs == 0) stereoSeenMs = millis();
        if (millis() - stereoSeenMs >= 2000) stereoShown = true;
      } else {
        stereoSeenMs = 0;
        stereoShown = false;              // моно показываем сразу, без задержки
      }

      drawLevel(level10, stereoShown);
      drawRDS();
//    drawTime();
    }
  }
}
