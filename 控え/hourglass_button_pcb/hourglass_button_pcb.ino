// LED砂時計 PCB版（スイッチ式）  hourglass_button_pcb.ino
//
// 対象：LED_horeglass 基板（KiCad: LED_horeglass.kicad_pcb）
//   U1  AE-HT16K33（I2C アドレス 0x70、アドレスジャンパーなし）
//   DS1 KEM-12088BW  マトリクスA（上）
//   DS2 KEM-12088BW  マトリクスB（下）
//   R1〜R16 100Ω（各 ROW 線に直列）
//   U2  AE-LSM6DSV16X（このスケッチでは使わない）
//   J1  ESP32 配線パッド
//
// ESP32 との配線（J1）
//   J1-1 5V    → ESP32 5V（VIN）
//   J1-2 3V3   → ESP32 3V3
//   J1-3 SDA21 → ESP32 GPIO21   （HT16K33 用 Wire）
//   J1-4 SCL22 → ESP32 GPIO22
//   J1-5 SDA16 → ESP32 GPIO16   （IMU 用。このスケッチでは未使用）
//   J1-6 SCL17 → ESP32 GPIO17
//   J1-7 GND   → ESP32 GND
//
// スイッチ
//   基板上にスイッチの穴はないので、ESP32 の GPIO4 と GND の間に直接つなぐ。
//   （内部プルアップを使用。抵抗は不要）
//
// 置き方
//   基板を反時計回りに 45 度回し、DS1 が真上、DS2 が真下に来るように立てる。
//   DS1 の左下の角と DS2 の右上の角が「くびれ」になる。
//
//          A(0,0)           ← 上の角（DS1 の右上の角）
//            ◇  マトリクスA（DS1）
//          A(7,7)           ← DS1 の左下の角
//          B(0,0)           ← DS2 の右上の角（くびれ）
//            ◇  マトリクスB（DS2）
//          B(7,7)           ← 下の角（DS2 の左下の角）
//
//   この座標では「r + c」が大きいほど下にある。砂は r + c の大きいところから積もる。
//
// 操作
//   待機中に押す   → スタート（1秒に1粒ずつ A → B へ落ちる）
//   動作中に押す   → 一時停止 / 再開
//   終了後に押す   → リセット（砂がAに戻る）
//
// 確認モード
//   スイッチを押したまま電源を入れる（またはリセットする）と確認モードになる。
//   全点灯 → A だけ → B だけ → 向き確認（下の説明）を繰り返す。スイッチを押すと通常動作へ。
//
// 必要なライブラリ
//   Adafruit LED Backpack / Adafruit GFX

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_LEDBackpack.h>

// =======================
// ピン
// =======================

const int LED_SDA_PIN = 21;  // J1-3
const int LED_SCL_PIN = 22;  // J1-4
const int BUTTON_PIN  = 4;   // ESP32 に直接配線（GPIO4 — GND）

const uint8_t HT16K33_ADDR = 0x70;

Adafruit_LEDBackpack leds = Adafruit_LEDBackpack();

const int MATRIX_A = 0;  // 上（DS1）
const int MATRIX_B = 1;  // 下（DS2）

// =======================
// 配線対応表（基板のネットから確認済み）
// =======================
//
// KEM-12088BW のピン → 基板のネット
//   ROW1=9番  ROW2=14番 ROW3=8番  ROW4=12番 ROW5=1番  ROW6=7番  ROW7=2番  ROW8=5番
//   COL1=13番 COL2=3番  COL3=4番  COL4=10番 COL5=6番  COL6=11番 COL7=15番 COL8=16番
//
//   DS1 ROW1〜8 → R1〜R8  → HT16K33 A0〜A7
//   DS2 ROW1〜8 → R9〜R16 → HT16K33 A8〜A15
//   DS1/DS2 COL1〜8（共通） → HT16K33 C0〜C7
//
//   ANODE_ROW[マトリクス][行0〜7]   = HT16K33 の A 番号
//   CATHODE_COM[マトリクス][列0〜7] = HT16K33 の C 番号
const uint8_t ANODE_ROW[2][8] = {
  {0, 1, 2, 3, 4, 5, 6, 7},        // A（DS1）
  {8, 9, 10, 11, 12, 13, 14, 15},  // B（DS2）
};
const uint8_t CATHODE_COM[2][8] = {
  {0, 1, 2, 3, 4, 5, 6, 7},        // A（DS1）
  {0, 1, 2, 3, 4, 5, 6, 7},        // B（DS2）
};

// =======================
// 取り付け向きの補正（0〜3 = 時計回りに 0/90/180/270 度）
// =======================
//
// 基板上では DS1・DS2 とも「1番ピンが左下」の向き（ROW1 が上、COL1 が左）で置かれている。
// 基板を 45 度回して立てると、上の角は各マトリクスの「ROW1・COL8」になるので 1 にする。
// 確認モードで上下が逆に見えたら 3 にする。
const uint8_t ROTATE[2] = {1, 1};

// =======================
// 砂時計の設定
// =======================

const int SAND_COUNT = 64;                   // 砂の数（1〜64）
const unsigned long DROP_INTERVAL_MS = 1000; // 1粒落ちる間隔
const int FALL_STEP_MS = 60;                 // 落下アニメーションの速さ
const uint8_t BRIGHTNESS = 5;                // 明るさ 0〜15

// 積もる順番（下から順）。A への積み方と B への積み方は同じ並びを使う
int orderRow[64];
int orderCol[64];

enum State { IDLE, RUNNING, PAUSED, DONE };
State state = IDLE;

int movedCount = 0;             // B に移った砂の数
unsigned long lastDropTime = 0;



// =======================
// 1ドット書き込み
// =======================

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

void fillMatrix(int matrix, bool on) {
  for (int r = 0; r < 8; r++) {
    for (int c = 0; c < 8; c++) {
      setDot(matrix, r, c, on);
    }
  }
}



// =======================
// 積もる順番生成
// =======================

void buildSandOrder() {

  int index = 0;

  // 下の角 (r+c=14) から上の角 (r+c=0) へ、ひし形の横一列ずつ
  for (int sum = 14; sum >= 0; sum--) {

    // この段に並ぶ行番号を集める
    int rows[8];
    int n = 0;
    for (int r = 0; r < 8; r++) {
      int c = sum - r;
      if (c >= 0 && c < 8) {
        rows[n++] = r;
      }
    }

    // 段の中央に近い順に並べ替え（山なりに積もる）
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
      orderRow[index] = rows[i];
      orderCol[index] = sum - rows[i];
      index++;
    }
  }
}



// =======================
// リセット（砂をすべて A に戻す）
// =======================

void resetHourglass() {

  leds.clear();

  for (int i = 0; i < SAND_COUNT; i++) {
    setDot(MATRIX_A, orderRow[i], orderCol[i], true);
  }

  leds.blinkRate(HT16K33_BLINK_OFF);
  leds.writeDisplay();

  movedCount = 0;
  state = IDLE;
}



// =======================
// 砂を1粒落とす
// =======================

void dropOneSand() {

  // A の一番上の砂を取る（積んだ順の逆）
  int topIndex = SAND_COUNT - 1 - movedCount;
  setDot(MATRIX_A, orderRow[topIndex], orderCol[topIndex], false);
  leds.writeDisplay();

  // B の着地点（空いている一番下）
  int targetRow = orderRow[movedCount];
  int targetCol = orderCol[movedCount];
  int targetSum = targetRow + targetCol;

  // くびれ B(0,0) から中心線 (i,i) を通って落ちる
  // 中心線上で着地点より上の段 (2i < targetSum) はまだ空いている
  for (int i = 0; 2 * i < targetSum; i++) {
    setDot(MATRIX_B, i, i, true);
    leds.writeDisplay();
    delay(FALL_STEP_MS);
    setDot(MATRIX_B, i, i, false);
  }

  // 着地
  setDot(MATRIX_B, targetRow, targetCol, true);
  leds.writeDisplay();

  movedCount++;
}



// =======================
// スイッチ（押した瞬間だけ true）
// =======================

bool buttonPressed() {

  static bool lastReading = HIGH;
  static bool stableState = HIGH;
  static unsigned long changedTime = 0;

  bool reading = digitalRead(BUTTON_PIN);

  if (reading != lastReading) {
    lastReading = reading;
    changedTime = millis();
  }

  // 30ms 変化がなければ確定（チャタリング対策）
  if (millis() - changedTime > 30 && reading != stableState) {
    stableState = reading;
    if (stableState == LOW) {
      return true;
    }
  }

  return false;
}

// 指定時間待つ。途中でスイッチが押されたら true
bool waitOrPressed(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    if (buttonPressed()) return true;
    delay(5);
  }
  return false;
}



// =======================
// 確認モード（スイッチを押したまま起動）
// =======================
//
// 向き確認の見え方（正しい場合）
//   ・A の (0,0) と B の (7,7) が点滅 → 砂時計のいちばん上の角といちばん下の角
//   ・A と B の中心線 (i,i) が点灯   → 上から下まで縦一直線
// 縦一直線にならない・上下が逆なら ROTATE を見直す。

void diagnosticMode() {

  Serial.println("確認モード（スイッチを押すと通常動作へ）");

  // 起動時に押していたスイッチを離すまで待つ
  while (digitalRead(BUTTON_PIN) == LOW) delay(10);
  delay(50);

  while (true) {

    Serial.println("[1] 全点灯");
    leds.clear();
    fillMatrix(MATRIX_A, true);
    fillMatrix(MATRIX_B, true);
    leds.writeDisplay();
    if (waitOrPressed(1500)) break;

    Serial.println("[2] A(DS1, 上)だけ");
    leds.clear();
    fillMatrix(MATRIX_A, true);
    leds.writeDisplay();
    if (waitOrPressed(1000)) break;

    Serial.println("[3] B(DS2, 下)だけ");
    leds.clear();
    fillMatrix(MATRIX_B, true);
    leds.writeDisplay();
    if (waitOrPressed(1000)) break;

    Serial.println("[4] 向き確認：中心線が縦一直線、点滅が上端と下端");
    bool stop = false;
    for (int k = 0; k < 6 && !stop; k++) {
      leds.clear();
      for (int i = 0; i < 8; i++) {
        setDot(MATRIX_A, i, i, true);
        setDot(MATRIX_B, i, i, true);
      }
      if (k % 2 == 0) {
        setDot(MATRIX_A, 0, 0, false);
        setDot(MATRIX_B, 7, 7, false);
      }
      leds.writeDisplay();
      stop = waitOrPressed(400);
    }
    if (stop) break;
  }

  leds.clear();
  leds.writeDisplay();
}



// =======================
// 初期化
// =======================

void setup() {

  Serial.begin(115200);
  delay(200);

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  Wire.begin(LED_SDA_PIN, LED_SCL_PIN);

  // HT16K33 が見つかるまで 1 秒ごとに再試行
  while (!leds.begin(HT16K33_ADDR, &Wire)) {
    Serial.println("HT16K33 が見つかりません。J1 の SDA21/SCL22/5V/GND の配線とはんだを確認してください。");
    delay(1000);
  }

  leds.setBrightness(BRIGHTNESS);
  leds.clear();
  leds.writeDisplay();

  buildSandOrder();

  // スイッチを押したまま起動 → 確認モード
  delay(20);
  if (digitalRead(BUTTON_PIN) == LOW) {
    diagnosticMode();
  }

  resetHourglass();
  Serial.println("準備完了：スイッチでスタート");
}



// =======================
// メイン
// =======================

void loop() {

  if (buttonPressed()) {

    switch (state) {
      case IDLE:
        state = RUNNING;
        lastDropTime = millis() - DROP_INTERVAL_MS;  // すぐ1粒目を落とす
        Serial.println("スタート");
        break;

      case RUNNING:
        state = PAUSED;
        Serial.println("一時停止");
        break;

      case PAUSED:
        state = RUNNING;
        lastDropTime = millis();
        Serial.println("再開");
        break;

      case DONE:
        resetHourglass();
        Serial.println("リセット");
        break;
    }
  }

  if (state == RUNNING && millis() - lastDropTime >= DROP_INTERVAL_MS) {

    lastDropTime = millis();

    dropOneSand();

    if (movedCount >= SAND_COUNT) {
      state = DONE;
      leds.blinkRate(HT16K33_BLINK_1HZ);  // 終了したら点滅
      Serial.println("終了");
    }
  }
}
