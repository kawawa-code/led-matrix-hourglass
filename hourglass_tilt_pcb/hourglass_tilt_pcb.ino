// HT16K33 + 8x8マトリクス2枚 + LSM6DSV16X 砂時計（傾き検知・スイッチなし） PCB版
//
// 置き方（基板を45度回して DS1 を上にした状態が「A が上」）
//
//          A(0,0)
//            ◇  マトリクスA（DS1）
//          A(7,7)
//          B(0,0)           ← くびれ
//            ◇  マトリクスB（DS2）
//          B(7,7)
//
// 配線（基板 J1）
//   HT16K33    SDA → ESP32 21, SCL → ESP32 22  （Wire）
//   LSM6DSV16X SDA → ESP32 16, SCL → ESP32 17  （Wire1）
//
// 動作
//   ・起動した瞬間の傾きを調べ、上になっている側に砂をすべて入れて、すぐ落ち始める
//   ・落ちている途中でも、ひっくり返すと上下が入れ替わり、反対側へ落ちる
//   ・横倒し付近では砂は止まる
//   ・落ち終わったら 5 回点滅し、その後は点灯したまま
//     （そこからひっくり返すと、また落ち始める）
//
// センサーの向き合わせ（最初に一度だけ確認）
//   シリアルモニタ（115200）に ax / ay / az が出る。
//   A（DS1）を真上にして立てたときの ax, ay, az の値を UP_VEC にそのまま書けばよい。
//   tilt が 0 度付近になれば正しい（B を真上にすると 180 度付近）。

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <Adafruit_GFX.h>
#include <Adafruit_LEDBackpack.h>

// =====================================
// 表示（HT16K33）
// =====================================
#define LED_SDA_PIN 21
#define LED_SCL_PIN 22

Adafruit_LEDBackpack leds = Adafruit_LEDBackpack();

const int MATRIX_A = 0;
const int MATRIX_B = 1;

// 取り付け向きの補正（PCB版：基板を45度回して立てる配置に合わせて 1）
const uint8_t ROTATE[2] = {1, 1};

// 配線対応表（PCB のネットと一致）
//   ANODE_ROW[マトリクス][行0〜7]   = つないだ HT16K33 の A 番号（A0〜A15）
//   CATHODE_COM[マトリクス][列0〜7] = つないだ HT16K33 の C 番号（C0〜C7）
const uint8_t ANODE_ROW[2][8] = {
  {0, 1, 2, 3, 4, 5, 6, 7},        // A（DS1）
  {8, 9, 10, 11, 12, 13, 14, 15},  // B（DS2）
};
const uint8_t CATHODE_COM[2][8] = {
  {0, 1, 2, 3, 4, 5, 6, 7},        // A（DS1）
  {0, 1, 2, 3, 4, 5, 6, 7},        // B（DS2）
};

// =====================================
// 加速度センサー（LSM6DSV16X）
// =====================================
#define SENSOR_SDA_PIN 16
#define SENSOR_SCL_PIN 17

#define I2C_CLOCK 400000

#define ADDR_6A 0x6A
#define ADDR_6B 0x6B

#define REG_WHO_AM_I 0x0F
#define REG_CTRL1    0x10
#define REG_CTRL2    0x11
#define REG_CTRL6    0x15
#define REG_CTRL8    0x17
#define REG_OUTX_L_A 0x28

TwoWire& sensorWire = Wire1;
uint8_t sensorAddress = 0;

// ±8g 設定時の感度（g / LSB）
const float ACCEL_SCALE = 0.000244;

// A（DS1）を真上にしたときのセンサーの向き（ax, ay, az）
// 基板を45度回して立てるので、センサーの X と Y の斜め方向が「上」になる想定。
// 実機で A を真上にしたときの ax, ay, az に書き換える（大きさは自動で 1 にそろえる）。
float UP_VEC[3] = {0.707, 0.707, 0.0};

// 上下を入れ替える角度（90より大きくする。差がヒステリシスになる）
const float FLIP_THRESHOLD_DEG = 115.0;

// 砂を止める横倒しの範囲（90度 ± この値）
const float LYING_RANGE_DEG = 25.0;

const float FILTER_ALPHA = 0.3;
const unsigned long SENSOR_INTERVAL_MS = 30;
const unsigned long PRINT_INTERVAL_MS = 500;

float accel[3] = {0, 0, 0};   // フィルター後（g）
bool filterInitialized = false;
float tiltDeg = 0.0;          // 0 = A が上, 180 = B が上

// =====================================
// 砂時計
// =====================================
const int SAND_COUNT = 64;
const unsigned long DROP_INTERVAL_MS = 1000;
const int FALL_STEP_MS = 60;

// 落ち終わったあとの点滅
const int FINISH_BLINK_COUNT = 5;
const unsigned long FINISH_BLINK_MS = 300;   // 消灯・点灯それぞれの時間

// 積もる順番（A の座標で表す。くびれ = (7,7)。B は (7-r, 7-c) に変換して使う）
int nearNeckRow[64], nearNeckCol[64];   // くびれに近い順（上の部屋の砂）
int farFirstRow[64], farFirstCol[64];   // くびれから遠い順（下の部屋の砂）

int sand[2] = {SAND_COUNT, 0};   // 各マトリクスの砂の数
int topMatrix = MATRIX_A;

enum State { RUNNING, FINISH_BLINK, DONE };
State state = RUNNING;

unsigned long lastDropTime = 0;
unsigned long lastSensorTime = 0;
unsigned long lastPrintTime = 0;

int blinkStep = 0;               // 点滅の何回目の切り替えか
unsigned long blinkTime = 0;



// =====================================
// 1ドット書き込み
// =====================================

void setDot(int matrix, int r, int c, bool on) {

  int pr = r;
  int pc = c;

  switch (ROTATE[matrix]) {
    case 1: pr = c;     pc = 7 - r; break;
    case 2: pr = 7 - r; pc = 7 - c; break;
    case 3: pr = 7 - c; pc = r;     break;
  }

  // 行 → A番号(ビット)、列 → C番号(displaybufferの添字)
  uint16_t bit = 1 << ANODE_ROW[matrix][pr];

  if (on) {
    leds.displaybuffer[CATHODE_COM[matrix][pc]] |= bit;
  } else {
    leds.displaybuffer[CATHODE_COM[matrix][pc]] &= ~bit;
  }
}

// くびれ基準の座標で書き込む（A はそのまま、B は 180度回して使う）
void setSand(int matrix, int r, int c, bool on) {

  if (matrix == MATRIX_B) {
    r = 7 - r;
    c = 7 - c;
  }

  setDot(matrix, r, c, on);
}



// =====================================
// 積もる順番生成
// =====================================

// r+c を sumFrom から sumTo まで step ずつ、各段は中央に近い順
void buildOrder(int sumFrom, int sumTo, int step, int* outRow, int* outCol) {

  int index = 0;

  for (int sum = sumFrom; sum != sumTo + step; sum += step) {

    int rows[8];
    int n = 0;
    for (int r = 0; r < 8; r++) {
      int c = sum - r;
      if (c >= 0 && c < 8) {
        rows[n++] = r;
      }
    }

    for (int i = 1; i < n; i++) {
      int key = rows[i];
      int j = i - 1;
      while (j >= 0 && abs(2 * rows[j] - sum) > abs(2 * key - sum)) {
        rows[j + 1] = rows[j];
        j--;
      }
      rows[j + 1] = key;
    }

    for (int i = 0; i < n; i++) {
      outRow[index] = rows[i];
      outCol[index] = sum - rows[i];
      index++;
    }
  }
}



// =====================================
// 砂を描き直す
// =====================================

void redraw() {

  int bottomMatrix = 1 - topMatrix;

  leds.clear();

  // 上の部屋：くびれ側に溜まっている
  for (int i = 0; i < sand[topMatrix]; i++) {
    setSand(topMatrix, nearNeckRow[i], nearNeckCol[i], true);
  }

  // 下の部屋：遠い側（底）から積もっている
  for (int i = 0; i < sand[bottomMatrix]; i++) {
    setSand(bottomMatrix, farFirstRow[i], farFirstCol[i], true);
  }

  leds.writeDisplay();
}



// =====================================
// 砂を1粒落とす（上の部屋 → 下の部屋）
// =====================================

void dropOneSand() {

  int bottomMatrix = 1 - topMatrix;

  // 上の部屋の一番上の砂を取る
  int topIndex = sand[topMatrix] - 1;
  setSand(topMatrix, nearNeckRow[topIndex], nearNeckCol[topIndex], false);
  sand[topMatrix]--;
  leds.writeDisplay();

  // 下の部屋の着地点
  int targetRow = farFirstRow[sand[bottomMatrix]];
  int targetCol = farFirstCol[sand[bottomMatrix]];
  int distance = 14 - (targetRow + targetCol);   // くびれからの段数

  // くびれ (7,7) から中心線を通って落ちる
  for (int i = 0; 2 * i < distance; i++) {
    setSand(bottomMatrix, 7 - i, 7 - i, true);
    leds.writeDisplay();
    delay(FALL_STEP_MS);
    setSand(bottomMatrix, 7 - i, 7 - i, false);
  }

  // 着地
  setSand(bottomMatrix, targetRow, targetCol, true);
  sand[bottomMatrix]++;
  leds.writeDisplay();
}



// =====================================
// 落ち終わり → 5回点滅 → 点灯
// =====================================

void startFinishBlink() {
  state = FINISH_BLINK;
  blinkStep = 0;
  blinkTime = millis();
  leds.clear();             // 1回目の消灯から始める
  leds.writeDisplay();
  Serial.println("落ち終わり");
}

void updateFinishBlink() {

  if (millis() - blinkTime < FINISH_BLINK_MS) {
    return;
  }
  blinkTime = millis();
  blinkStep++;

  // 偶数ステップ = 消灯、奇数ステップ = 点灯。消灯→点灯 を 5 回
  if (blinkStep >= FINISH_BLINK_COUNT * 2) {
    redraw();
    state = DONE;           // 以降は点灯したまま
    return;
  }

  if (blinkStep % 2 == 1) {
    redraw();
  } else {
    leds.clear();
    leds.writeDisplay();
  }
}



// =====================================
// センサー：レジスタ読み書き
// =====================================

bool writeReg(uint8_t reg, uint8_t value) {

  sensorWire.beginTransmission(sensorAddress);
  sensorWire.write(reg);
  sensorWire.write(value);

  return sensorWire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t* buf, uint8_t len) {

  sensorWire.beginTransmission(sensorAddress);
  sensorWire.write(reg);

  if (sensorWire.endTransmission(false) != 0) {
    return false;
  }

  if (sensorWire.requestFrom(sensorAddress, len) != len) {
    while (sensorWire.available()) {
      sensorWire.read();
    }
    return false;
  }

  for (int i = 0; i < len; i++) {
    buf[i] = sensorWire.read();
  }

  return true;
}



// =====================================
// センサー：検出・初期化
// =====================================

bool detectSensor() {

  sensorWire.beginTransmission(ADDR_6A);
  if (sensorWire.endTransmission() == 0) {
    sensorAddress = ADDR_6A;
    return true;
  }

  sensorWire.beginTransmission(ADDR_6B);
  if (sensorWire.endTransmission() == 0) {
    sensorAddress = ADDR_6B;
    return true;
  }

  return false;
}

bool initSensor() {

  uint8_t who = 0;

  if (!readRegs(REG_WHO_AM_I, &who, 1)) {
    return false;
  }

  if (who != 0x70) {
    return false;
  }

  // 秋月電子サンプルと同じ設定（加速度 ±8g）
  if (!writeReg(REG_CTRL1, 0b00001001)) return false;
  if (!writeReg(REG_CTRL2, 0b00001001)) return false;
  if (!writeReg(REG_CTRL6, 0b00000100)) return false;
  if (!writeReg(REG_CTRL8, 0b10000010)) return false;

  delay(100);

  return true;
}



// =====================================
// センサー：傾き角を求める
// =====================================

bool readTilt() {

  uint8_t buf[6];

  if (!readRegs(REG_OUTX_L_A, buf, 6)) {
    return false;
  }

  for (int i = 0; i < 3; i++) {

    int16_t raw = (int16_t)(((uint16_t)buf[i * 2 + 1] << 8) | buf[i * 2]);
    float g = raw * ACCEL_SCALE;

    // 角度ではなく加速度をフィルターする（角度だと ±180度の境目で飛ぶため）
    if (!filterInitialized) {
      accel[i] = g;
    } else {
      accel[i] += FILTER_ALPHA * (g - accel[i]);
    }
  }

  filterInitialized = true;

  float norm = sqrt(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
  if (norm < 0.1) {
    return false;
  }

  // 砂時計の縦軸（UP_VEC）と「上向き」のなす角
  float dot = accel[0] * UP_VEC[0] + accel[1] * UP_VEC[1] + accel[2] * UP_VEC[2];
  float cosTilt = constrain(dot / norm, -1.0f, 1.0f);
  tiltDeg = acos(cosTilt) * 180.0 / PI;

  return true;
}

// 横倒し付近は砂を止める
bool isLyingDown() {
  return fabs(tiltDeg - 90.0) < LYING_RANGE_DEG;
}

void normalizeUpVec() {
  float n = sqrt(UP_VEC[0] * UP_VEC[0] + UP_VEC[1] * UP_VEC[1] + UP_VEC[2] * UP_VEC[2]);
  if (n > 0.0001) {
    for (int i = 0; i < 3; i++) UP_VEC[i] /= n;
  }
}



// =====================================
// 上下の入れ替え
// =====================================

void updateOrientation() {

  int newTop = topMatrix;

  if (topMatrix == MATRIX_A && tiltDeg >= FLIP_THRESHOLD_DEG) {
    newTop = MATRIX_B;
  } else if (topMatrix == MATRIX_B && tiltDeg <= 180.0 - FLIP_THRESHOLD_DEG) {
    newTop = MATRIX_A;
  }

  if (newTop == topMatrix) {
    return;
  }

  topMatrix = newTop;
  Serial.println(topMatrix == MATRIX_A ? "反転：A が上" : "反転：B が上");

  // 上下が変わったので、それぞれの部屋の砂を反対側の端へ寄せて描き直す
  redraw();

  // ひっくり返したら残りの砂が落ち始める（点滅中・点灯中でも再開）
  if (sand[topMatrix] > 0) {
    state = RUNNING;
    lastDropTime = millis();
  } else {
    state = DONE;
  }
}



// =====================================
// setup
// =====================================

void setup() {

  Serial.begin(115200);
  delay(500);

  // 表示
  Wire.begin(LED_SDA_PIN, LED_SCL_PIN);

  if (!leds.begin(0x70, &Wire)) {
    Serial.println("ERROR: HT16K33 not found!");
    while (true) delay(1000);
  }

  leds.setBrightness(5);
  leds.blinkRate(HT16K33_BLINK_OFF);
  leds.clear();
  leds.writeDisplay();

  // センサー
  sensorWire.begin(SENSOR_SDA_PIN, SENSOR_SCL_PIN);
  sensorWire.setClock(I2C_CLOCK);

  if (!detectSensor() || !initSensor()) {
    Serial.println("ERROR: LSM6DSV16X not found / init failed!");
    while (true) delay(1000);
  }

  normalizeUpVec();

  // 砂の並び
  buildOrder(14, 0, -1, nearNeckRow, nearNeckCol);
  buildOrder(0, 14, 1, farFirstRow, farFirstCol);

  // 起動した瞬間の向きを調べる（数回読んで安定させる）
  for (int i = 0; i < 10; i++) {
    readTilt();
    delay(10);
  }
  topMatrix = (tiltDeg > 90.0) ? MATRIX_B : MATRIX_A;

  // 上になっている側に砂をすべて入れて、すぐ落ち始める
  sand[topMatrix] = SAND_COUNT;
  sand[1 - topMatrix] = 0;
  redraw();

  state = RUNNING;
  lastDropTime = millis();

  Serial.printf("Ready! tilt %.0f deg  top %c\n", tiltDeg, topMatrix == MATRIX_A ? 'A' : 'B');
}



// =====================================
// loop
// =====================================

void loop() {

  unsigned long now = millis();

  // 傾き
  if (now - lastSensorTime >= SENSOR_INTERVAL_MS) {

    lastSensorTime = now;

    if (readTilt()) {
      updateOrientation();
    } else {
      Serial.println("Sensor read error!");
    }
  }

  // 調整用の表示
  if (now - lastPrintTime >= PRINT_INTERVAL_MS) {

    lastPrintTime = now;

    Serial.printf(
      "ax %.2f  ay %.2f  az %.2f [g]  tilt %.0f deg  top %c  A %d  B %d\n",
      accel[0], accel[1], accel[2], tiltDeg,
      topMatrix == MATRIX_A ? 'A' : 'B', sand[MATRIX_A], sand[MATRIX_B]
    );
  }

  // 砂を落とす（横倒し中は止める）
  if (state == RUNNING) {

    if (isLyingDown()) {
      lastDropTime = millis();   // 起こしたときに1秒待ってから落ちる
    } else if (millis() - lastDropTime >= DROP_INTERVAL_MS) {

      lastDropTime = millis();

      dropOneSand();

      if (sand[topMatrix] == 0) {
        startFinishBlink();
      }
    }
  }

  // 落ち終わりの点滅
  if (state == FINISH_BLINK) {
    updateFinishBlink();
  }
}
