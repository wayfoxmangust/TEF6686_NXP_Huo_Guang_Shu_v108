#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <Preferences.h>

#include <BLEDevice.h>
#include <BLEServer.h>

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

int      pressCount = 0;            // накопленные короткие нажатия
uint32_t lastRelease = 0;
bool     btnHeldDone = false;       // удержание уже переключило режим
uint32_t lastSwitchAt = 0;
bool     swStable = true, swPrevStable = true;
uint32_t swLastChange = 0, swPressTime = 0;

/* Сканер 88–108 МГц */
const int SCAN_MIN  = 8800;   // 88.0 МГц (те же единицы, что currentFreq)
const int SCAN_MAX  = 10800;  // 108.0 МГц
const int SCAN_STEP = 10;     // шаг 100 кГц
const int SCAN_MIN_LEVEL = 400;      // порог сигнала: >= 40 дБ (значение в 0.1 дБ)
const uint32_t SCAN_SETTLE_MS = 100; // время на успокоение АГС после перестройки
bool     scanning = false;
int      scanPos = SCAN_MIN;
uint32_t scanNextAt = 0;

/* Громкость: AUDIO cmd 10, значение в 0.1 дБ, диапазон -600..+240, 0 = дефолт */
const int16_t VOL_MIN = -600;
const int16_t VOL_MAX = 240;
const int16_t VOL_STEP = 20;   // 2 дБ на щелчок валкодера
const int16_t VOL_DEFAULT = 0; // дефолт для одиночного нажатия в volume
int16_t volume = 0;

/* iMS: подавление многолучёвки. Регистр write-only, статус держим в ESP */
bool mphSuppression = true;            // NXP советует 'on' по умолчанию

/* WAM: порог статуса "многолучёвка обнаружена", единицы 0.1% (300 = 30%).
   Подбирается по месту: у слабого сигнала WAM даже без отражений бывает 20-40% */
const uint16_t WAM_ACTIVE_TH = 300;

/* ===== Раскладка экрана v3 (макет screen_mock_v10) ===== */
const int FREQ_FIELD_Y  = 20;    // верх поля частоты (шапка 5..19, зазор 1 px)
const int FREQ_FIELD_H  = 74;    // поле частоты: y 20..93
const int FREQ_CURSOR_Y = 30;    // глиф size 7 (56 px): y 30..79
const int CLOCK_Y  = 96;         // часы size 4 (32 px): y 96..127
const int INFO_Y   = 136;        // инфострока size 2: 136..151
const int PS_Y     = 158;        // PS и сообщения saved/deleted: 158..165
const int RT_Y     = 186;        // RadioText: 186..193
const int RT_MAXCH = 53;         // 320 / 6 px на символ (size 1)

/* WAM: три состояния цвета частоты */
enum WamState : uint8_t { WAM_GOOD, WAM_OK, WAM_BAD };
const uint16_t WAM_GOOD_TH = 150;   // <= 15% — отлично (жёлтый)
const uint16_t WAM_OK_TH   = 500;   // <= 50% — нормально (голубой), выше — плохо (красный)
const uint16_t COL_SKYBLUE = 0x65BF;   // голубой: чистый ST77XX_BLUE слишком тёмный
WamState wamState = WAM_OK;
uint16_t wam10    = 0;
int      level10Disp = 0;          // уровень для инфостроки, 0.1 дБ
bool     stereoShown = false;      // защёлка стерео (заполняется в loop)

uint32_t msgUntil = 0;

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


/* Сообщение в строку PS: зачистка поля, красный текст, возврат PS по таймеру */
void showMsg(const char* s) {
  tft.fillRect(0, PS_Y, 320, 26, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_RED, ST77XX_BLACK);
  tft.setCursor(20, PS_Y);
  tft.print(s);
  msgUntil = millis() + 1500;
}

void drawMode() {
  tft.fillRect(0, 5, 320, 16, ST77XX_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK);
  tft.setCursor(2, 5);
  tft.print(modeName(mode));

  char buf[34];                              // запас под теоретически длинные числа
  bool have = true;
  switch (mode) {
    case MODE_LIST:
      snprintf(buf, sizeof(buf), "list %d/%d", listIndex + 1, nStations);
      break;
    case MODE_SCANNED:
      if (scanning) snprintf(buf, sizeof(buf), "scan %d/%d", nScan, MAX_ST);
      else          snprintf(buf, sizeof(buf), "scanned %d/%d", scanIndex + 1, nScan);
      break;
    case MODE_VOLUME:
      snprintf(buf, sizeof(buf), "vol %d.%d dB", volume / 10, abs(volume % 10));
      break;
    default:
      have = false;                            // free: центр пуст
  }
  if (have) {
    int w = strlen(buf) * 12;
    tft.setTextColor(ST77XX_MAGENTA, ST77XX_BLACK);
    tft.setCursor(160 - w / 2, 5);
    tft.print(buf);
  }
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

  drawMode();
  rdsReset();
  drawPS();
  drawRT();
  if (m == MODE_LIST && nStations) {
    if (listIndex >= nStations) listIndex = 0;
    currentFreq = stations[listIndex];
    tefTune(currentFreq);
    drawFreq(currentFreq);
  } else if (m == MODE_SCANNED && nScan) {
    if (scanIndex >= nScan) scanIndex = 0;
    currentFreq = scanStations[scanIndex];
    tefTune(currentFreq);
    drawFreq(currentFreq);
  } else if (m == MODE_VOLUME) {
    tefSetVolume(volume);                            // зафиксировать известное состояние
  }
}

void saveStation() {                     // одиночное короткое в free — как раньше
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
  if (mode == MODE_LIST) saveList(); else saveScan();
  if (*curN()) {
    currentFreq = curList()[*idx];
    tefTune(currentFreq);
    rdsReset();
    drawFreq(currentFreq);
  }
  drawMode();
  showMsg("deleted");
}

void clearList() {                       // пять коротких в list/scanned
  *curN() = 0;
  *curIdx() = 0;
  if (mode == MODE_LIST) saveList(); else saveScan();
  drawMode();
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
      /* MODE_FREE: двойное не распознаётся */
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
  tefWrite(MOD_AUDIO, 10, &p, 1);        // AUDIO cmd 10 Set_Volume, значение в 0.1 дБ
  volume = v;
  drawMode();
  drawInfoRow();
}

void tefSetMphSuppression(bool on) {
  uint16_t m = on ? 1 : 0;
  tefWrite(MOD_FM, 20, &m, 1);           // FM cmd 20 Set_MphSuppression: 0=off, 1=on
  mphSuppression = on;
}

void startScan() {
  nScan = 0;                             // список не пуст — очищаем и пишем заново
  saveScan();
  scanIndex = 0;
  scanPos = SCAN_MIN;
  scanning = true;
  uint16_t mute = 1;
  tefWrite(MOD_AUDIO, 11, &mute, 1);     // mute на время скана
  tefTune(scanPos);
  scanNextAt = millis() + SCAN_SETTLE_MS + 200;
  drawMode();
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
      bool dup = false;                  // защита от дублей по соседним шагам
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
    if (nScan) {
      currentFreq = scanStations[0];
      tefTune(currentFreq);
      rdsReset();
      drawFreq(currentFreq);
    }
    drawMode();
  } else {
    tefTune(scanPos);
    scanNextAt = now + SCAN_SETTLE_MS;
    drawMode();                          // прогресс scan x/50
  }
}

// ================= BT BLE =================

#define BLE_NAME     "TEF6686-HGS-V108"
#define BLE_SVC_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_TX_UUID  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"   // notify -> телефон
#define BLE_RX_UUID  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"   // write  <- телефон

/* ===== RDS: буферы объявлены здесь, выше bleExecCommand ===== */
char    rdsPS[9];        // PS: название станции, 8 символов
char    rdsRT[65];       // RadioText: до 64 символов
uint8_t psSeen = 0;      // маска принятых пар символов PS
bool    rdsPSDirty = false, rdsRTDirty = false;

/* ===== Часы: источник — приложение (BLE) или RDS CT ===== */
uint32_t timeEpoch  = 0;      // секунд с 1970-01-01 (местное время)
uint32_t timeBaseMs = 0;      // millis() в момент установки timeEpoch
bool     timeValid  = false;
uint8_t  timeSrc    = 0;      // 1 = приложение, 2 = RDS CT
bool     ctOnce     = false;  // первый принятый CT применяем сразу
uint32_t ctLastMs   = 0;

BLEServer*         bleServer = nullptr;
BLECharacteristic* bleTx     = nullptr;
bool               bleConnected = false;

/* Команды из BLE-таски: кольцевая очередь вместо одного буфера,
   чтобы вторая команда не затирала первую (GET vs RDS?) */
#define BLE_CMD_Q  8
#define BLE_CMD_SZ 64
char    bleCmdQ[BLE_CMD_Q][BLE_CMD_SZ];
volatile uint8_t bleCmdHead = 0, bleCmdTail = 0;
portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;

void bleSend(const String& s) {                   // ответ телефону (notify)
  if (bleTx && bleConnected) {
    bleTx->setValue((uint8_t*)s.c_str(), s.length());
    bleTx->notify();
    delay(10);
  }
  Serial.printf("[BLE->] %s\n", s.c_str());
}

void bleSendList(const char* tag, uint32_t* arr, int n) {  // список частот по запросу
  if (!n) { bleSend(String(tag) + "=EMPTY"); return; }
  bleSend(String(tag) + "=N:" + n);          // шапка: количество станций
  String part = String(tag) + "=D:";
  bool first = true;
  for (int i = 0; i < n; i++) {
    String item = String(arr[i]);
    int add = item.length() + (first ? 0 : 1);
    if (part.length() + add > 60) {          // порция не длиннее 60 байт (запас под MTU 23)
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
  bleSend(String(tag) + "=E");               // маркер конца списка
}

class BleServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    bleConnected = true;
    Serial.println("[BLE] подключено");
  }
  void onDisconnect(BLEServer*) override {
    bleConnected = false;
    BLEDevice::startAdvertising();                // снова быть на виду
    Serial.println("[BLE] отключено, реклама пошла");
  }
};

class BleRxCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* ch) override {
    String v = ch->getValue();
    if (!v.length()) return;
    portENTER_CRITICAL(&bleMux);
    uint8_t next = (bleCmdHead + 1) % BLE_CMD_Q;
    if (next != bleCmdTail) {                    // очередь не переполнилась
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
    bleSend(String("OK ") + modeName(m));
    return;
  }

  if (s.startsWith("VOL")) {
    String a = s.substring(3); a.trim();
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
    currentFreq = f;
    tefTune(currentFreq);
    rdsReset();
    stateSaveAt = millis() + 5000;
    drawFreq(currentFreq);
    bleSend(String("OK FREQ ") + f);
    return;
  }

  // === ПРАВКА 2: GOTO — тап по станции из приложения ===
  if (s.startsWith("GOTO ")) {
    int f = s.substring(5).toInt();
    if (f < FREQ_MIN || f > FREQ_MAX) { bleSend("ERR FREQ"); return; }
    if (scanning) { bleSend("BUSY SCAN"); return; }
    if (mode == MODE_LIST || mode == MODE_SCANNED) {
      int n = *curN();                          // синхронизировать индекс, чтобы
      for (int i = 0; i < n; i++)               // валкодер продолжил с этой станции
        if (curList()[i] == (uint32_t)f) { *curIdx() = i; break; }
      drawMode();
    }
    currentFreq = f;
    tefTune(currentFreq);
    rdsReset();
    stateSaveAt = millis() + 5000;
    drawFreq(currentFreq);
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
      currentFreq = curList()[*idx];
      drawMode(); tefTune(currentFreq); rdsReset(); drawFreq(currentFreq);
      bleSend(String("OK ") + modeName(mode) + " " + (*idx + 1) + "/" + n);
    } else {
      int nf = currentFreq + d * STEP_100K;
      if (nf < FREQ_MIN) nf = FREQ_MIN;
      if (nf > FREQ_MAX) nf = FREQ_MAX;
      currentFreq = nf;
      tefTune(currentFreq); rdsReset();
      stateSaveAt = millis() + 5000;
      drawFreq(currentFreq);
      bleSend(String("OK FREQ ") + currentFreq);
    }
    return;
  }

  // === ПРАВКА 1: SAVE из любого режима, ответ в формате LIST= ===
  if (s == "SAVE") {
    saveStation();                              // было: только из MODE_FREE
    bleSend(String("LIST=") + nStations);
    return;
  }

  if (s == "DEL") {
    if (mode == MODE_LIST || mode == MODE_SCANNED) deleteCurrent();
    else bleSend("ERR MODE");
    return;
  }

  if (s == "GET") {
    // два коротких пакета: каждый влезает в минимальный MTU (20 байт полезной нагрузки)
    bleSend(String("MODE=") + modeName(mode) + " FREQ=" + currentFreq);
    bleSend(String("VOL=") + volume + " LIST=" + nStations + " SCAN=" + nScan);
    return;
  }

  if (s.startsWith("TIME=")) {              // TIME=YYYY-MM-DD HH:MM:SS (местное время телефона)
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

  if (s == "RDS?") {                              // ответ по запросу приложения
    String ps;
    for (int i = 0; i < 8; i++) ps += rdsPS[i];
    ps.trim();
    String rt(rdsRT); rt.trim();
    bleSend("RDS=NAME=" + ps + "|TEXT=" + rt);
    return;
  }

  if (s == "LIST?") {                             // содержимое списка list
    bleSendList("LIST", stations, nStations);
    return;
  }

  if (s == "SCAN?") {                             // содержимое списка scanned
    bleSendList("SCAN", scanStations, nScan);
    return;
  }

  if (s == "LISTS?") {                            // оба списка подряд: LIST, затем SCAN
    bleSendList("LIST", stations, nStations);
    bleSendList("SCAN", scanStations, nScan);
    return;
  }

  bleSend("ERR UNKNOWN");
}

void bleSetup() {
  BLEDevice::init(BLE_NAME);
  BLEDevice::setMTU(517);              // локальный MTU ESP: без этого остаются 23 байта
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new BleServerCB());

  BLEService* svc = bleServer->createService(BLE_SVC_UUID);

  bleTx = svc->createCharacteristic(BLE_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);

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
  if (c == 0x0A || c == 0x0D) return 0;   // маркер конца текста
  if (c >= 0x20 && c <= 0x7D) return c;
  return ' ';
}

void rdsReset() {
  for (uint8_t i = 0; i < 8;  i++) rdsPS[i] = ' ';
  for (uint8_t i = 0; i < 65; i++) rdsRT[i] = 0;
  rdsPS[8] = 0;                           // страховка: терминатор за 8-м символом
  psSeen = 0;
}

void applyRDSCt(uint16_t B, uint16_t C, uint16_t D) {  // группа 4A: Clock Time
  if (bleConnected) return;                     // подключено приложение — время от него
  if (ctOnce && millis() - ctLastMs < 60000) return;  // не чаще раза в минуту

  uint32_t mjd = ((uint32_t)(B & 0x0003) << 15) | (C >> 1);   // 2 бита из B + 15 из C
  uint8_t  hh  = ((C & 0x0001) << 4) | ((D >> 12) & 0x0F);    // 1 бит из C + 4 из D
  uint8_t  mm  = (D >> 6) & 0x3F;                             // 6 бит минут
  int      off = (D & 0x1F) * 30;                // смещение, минуты; бит 5 — знак
  if (D & 0x0020) off = -off;

  if (hh > 23 || mm > 59) return;
  if (mjd < 58844 || mjd > 64000) return;       // здравые пределы: 2020..2093

  ctOnce = true; ctLastMs = millis();
  int64_t sec = (int64_t)(mjd - 40587) * 86400LL + hh * 3600LL + mm * 60LL; // UTC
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
      return;
    }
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

uint16_t wamColor() {
  if (wamState == WAM_BAD) return ST77XX_RED;
  if (wamState == WAM_OK)  return COL_SKYBLUE;
  return ST77XX_YELLOW;
}

/* --- частота size 7, по центру по фактической ширине текста --- */
void drawFreq(int freq10kHz) {
  tft.fillRect(0, FREQ_FIELD_Y, 320, FREQ_FIELD_H, ST77XX_BLACK);
  char buf[16];
  snprintf(buf, sizeof(buf), "%d.%02d", freq10kHz / 100, freq10kHz % 100);
  int w = strlen(buf) * 42;              // size 7: ячейка 42x56
  tft.setTextSize(7);
  tft.setTextColor(wamColor(), ST77XX_BLACK);
  tft.setCursor((320 - w) / 2, FREQ_CURSOR_Y);
  tft.print(buf);
}

/* --- часы size 4 под частотой, по центру --- */
void drawTime() {
  if (!timeValid) return;
  uint32_t e = timeEpoch + (millis() - timeBaseMs) / 1000;
  int h = (e / 3600) % 24;
  int m = (e / 60) % 60;
  static int     lastHM  = -1;
  static uint8_t lastSrc = 0;
  if (h * 100 + m == lastHM && timeSrc == lastSrc) return;  // смена минуты ИЛИ источника
  lastHM  = h * 100 + m;
  lastSrc = timeSrc;

  tft.fillRect(88, CLOCK_Y - 2, 144, 38, ST77XX_BLACK);
  tft.setTextSize(4);
  tft.setTextColor(timeSrc == 1 ? ST77XX_GREEN : ST77XX_YELLOW, ST77XX_BLACK);
  tft.setCursor(100, CLOCK_Y);           // 5 символов * 24 px = 120, центр экрана
  tft.printf("%02d:%02d", h, m);

  if (timeSrc == 2) {                    // индекс источника: RDS CT
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    tft.setCursor(88, CLOCK_Y + 26);
    tft.print("ct");
  }
}

/* --- инфострока size 2, отцентрирована по суммарной ширине сегментов --- */
void drawInfoRow() {
  tft.fillRect(0, INFO_Y, 320, 16, ST77XX_BLACK);
  tft.setTextSize(2);

  const char* stStr = stereoShown ? "stereo" : "mono";

  int a = abs(level10Disp);
  char sL[20];
  snprintf(sL, sizeof(sL), " L%s%d.%d",
           level10Disp < 0 ? "-" : "", a / 10, a % 10);

  char sW[20];
  snprintf(sW, sizeof(sW), " W%d.%d", wam10 / 10, wam10 % 10);

  int av = abs(volume);
  char sV[20];
  snprintf(sV, sizeof(sV), " V%s%d.%d",
           volume < 0 ? "-" : "", av / 10, av % 10);

  int total = strlen(stStr) + strlen(sL) + strlen(sW) + strlen(sV);
  total *= 12;
  int x = (320 - total) / 2;             // центр всей строки
  if (x < 0) x = 0;                      // страховка от вылета за край

  tft.setCursor(x, INFO_Y);
  tft.setTextColor(stereoShown ? ST77XX_GREEN : ST77XX_ORANGE, ST77XX_BLACK);
  tft.print(stStr);

  tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
  tft.print(sL);

  tft.setTextColor(wamColor(), ST77XX_BLACK);
  tft.print(sW);

  tft.setTextColor(ST77XX_MAGENTA, ST77XX_BLACK);
  tft.print(sV);
}

/* --- PS: голубой, size 1, y = 158 --- */
void drawPS() {
  tft.fillRect(0, PS_Y, 320, 26, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
  tft.setCursor(20, PS_Y);
  tft.print(rdsPS);
}

/* --- RadioText: жёлтый, size 1, обрезка по ширине --- */
void drawRT() {
  tft.fillRect(0, RT_Y, 320, 12, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
  tft.setCursor(20, RT_Y);
  const char* p = rdsRT;
  while (*p == ' ') p++;                 // отступ от ведущих пробелов
  size_t n = strlen(p);
  if (n > RT_MAXCH) n = RT_MAXCH;
  char line[RT_MAXCH + 1];
  memcpy(line, p, n);
  line[n] = 0;
  tft.print(line);
}

void updateRdsDisplay() {
  if (rdsPSDirty) {
    rdsPSDirty = false;
    if (msgUntil <= millis()) drawPS();  // не перекрывать сообщение saved/deleted
  }
  if (rdsRTDirty) {
    rdsRTDirty = false;
    drawRT();
  }

  // === ПРАВКА 3: RDS-пуш в приложение, троттлинг раз в секунду ===
  static uint32_t lastRdsPush = 0;
  if (bleConnected && millis() - lastRdsPush > 1000 && (rdsPSDirty || rdsRTDirty)) {
    lastRdsPush = millis();
    String ps; for (int i = 0; i < 8; i++) ps += rdsPS[i]; ps.trim();
    String rt(rdsRT); rt.trim();
    bleSend("RDS=NAME=" + ps + "|TEXT=" + rt);
  }
}


void setup() {
  Serial.begin(921600);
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

  prefs.end();

  tefInit();
  tefSetMphSuppression(mphSuppression);              // iMS: применить сохранённое состояние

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

  drawFreq(currentFreq);
  drawMode();         // шапка: режим + счётчик (часы появятся, когда придёт время)
  drawInfoRow();      // инфострока: stereo/mono | L | W | V
  drawPS();
  drawRT();
  bleSetup();
  vTaskPrioritySet(NULL, 3);   // loopTask: 1 -> 3

}

void loop() {
  // --- Отложенная запись частоты в NVS (не чаще раза в 5 с после остановки) ---
  if (stateSaveAt && millis() > stateSaveAt) {
    stateSaveAt = 0;
    prefs.begin("fm", false);
    prefs.putInt("cur", currentFreq);
    prefs.end();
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

  // --- Валкодер -> частота ---
  static int32_t lastPos = 0;
  static uint32_t lastTuneMs = 0;
  static bool freqDirty = false;

  int32_t pos;
  noInterrupts(); pos = encoderPos; interrupts();
  int32_t delta = pos - lastPos;

  if (delta != 0) {
    noInterrupts(); lastPos = encoderPos; interrupts();

    if (scanning) {
      // во время скана валкодер не трогает тюнер
    } else if (mode == MODE_VOLUME) {
      tefSetVolume(volume + delta * VOL_STEP);
    } else if (mode == MODE_LIST || mode == MODE_SCANNED) {
      int* idx = curIdx();
      int n = *curN();
      if (n > 0) {                       // листаем активный список
        *idx += delta * ENC_INVERT;
        if (*idx < 0) *idx = n - 1;
        if (*idx >= n) *idx = 0;
        currentFreq = curList()[*idx];
        drawMode();                      // обновить счётчик x/y
        tefTune(currentFreq);
        rdsReset();
        drawPS();
        drawRT();
        freqDirty = true;
        stateSaveAt = millis() + 5000;   // запомнить выбранную станцию
        Serial.printf("[list] idx=%d f=%u\n", *idx, currentFreq);
      }
    } else {                             // free: свободная перестройка — как было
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
    } else {                             // отпущена
      if (!btnHeldDone && nowBtn - swPressTime <= SHORT_MAX_MS) {
        pressCount++;                    // короткое нажатие в серию
        lastRelease = nowBtn;
      }
      // нажатие длиннее SHORT_MAX_MS, но короче HOLD_SWITCH_MS — игнорируется
    }
    swPrevStable = swStable;
  }

  // удержание: первая смена режима через 2 с, дальше каждые 2 с, пока держат
  if (!swStable) {
    if (!btnHeldDone && nowBtn - swPressTime >= HOLD_SWITCH_MS) {
      btnHeldDone = true;
      pressCount = 0;                    // это уже жест удержания, серию сбрасываем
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

  if (msgUntil && millis() > msgUntil) { // возврат PS после saved/deleted
    msgUntil = 0;
    drawPS();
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

  // --- Статус и уровень: обновляем экран раз в 0.5 с ---
  static uint32_t lastStatus = 0;
  if (millis() - lastStatus > 500) {
    lastStatus = millis();
    uint16_t q[7];
    if (tefRead(MOD_FM, 128, q, 7)) {
      level10Disp = (int16_t)q[1];
      wam10 = q[3];
      wamState = (wam10 <= WAM_GOOD_TH) ? WAM_GOOD
               : (wam10 <= WAM_OK_TH)   ? WAM_OK
               : WAM_BAD;

      bool stereoNow = tefGetStereo();   // читаем через общую функцию

      // --- Защёлка стерео: показываем только после 2 с непрерывного подтверждения ---
      static uint32_t stereoSeenMs = 0;

      if (millis() - lastTuneCmd < 1000) {
        stereoSeenMs = 0;                 // сразу после перестройки — отсчёт заново
      } else if (stereoNow) {
        if (stereoSeenMs == 0) stereoSeenMs = millis();
        if (millis() - stereoSeenMs >= 2000) stereoShown = true;
      } else {
        stereoSeenMs = 0;
        stereoShown = false;              // моно показываем сразу, без задержки
      }

      static WamState lastWam = WAM_OK;
      static bool lastStereoTxt = false;
      static int  lastLevel = 0;
      static int  lastVol = 0;
      if (wamState != lastWam || stereoShown != lastStereoTxt ||
          level10Disp != lastLevel || volume != lastVol) {
        lastWam = wamState;
        lastStereoTxt = stereoShown;
        lastLevel = level10Disp;
        lastVol = volume;
        drawFreq(currentFreq);           // перекрасить частоту под новое WAM
        drawInfoRow();
      }
    }
  }

}
