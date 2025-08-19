#include <M5Atom.h>
#include "M5CEC.h"

// ===== 設定 =====
#define CEC_PIN 26               // M5AtomのCECドライブGPIO
#define MY_LOGICAL_ADDR 0x04     // Playback Device 1
#define TV_LOGICAL_ADDR 0x00     // TV

M5CEC cec(CEC_PIN);

// ----- LED管理 -----
unsigned long lastBlink = 0;
bool led0On = false;

bool led1Active = false;
unsigned long led1OffAt = 0;     // LED1消灯予定時刻（ms）

// ----- CEC 電源状態問合せ（非ブロッキング） -----
unsigned long lastQueryAt = 0;
const unsigned long QUERY_INTERVAL = 300;  // 300msおきに問い合わせ開始
bool psPending = false;                    // 問い合わせ中フラグ

void setup() {
  M5.begin(true, false, true);   // Serial=ON, I2C=OFF, NeoPixel=ON（Serialは使わなくてもOK）
  FastLED.clear(true);

  // CEC初期化（論理アドレス設定 & オープンドレイン初期化）
  cec.init(MY_LOGICAL_ADDR);
}

void loop() {
  unsigned long now = millis();

  // ===== LED0: 緑 0.5秒点滅 =====
  if (now - lastBlink >= 500) {
    lastBlink = now;
    led0On = !led0On;
    M5.dis.drawpix(0, led0On ? CRGB::Green : CRGB::Black);
  }

  // ===== LED1: 消灯タイマー（1秒で消す） =====
  if (led1Active && (long)(now - led1OffAt) >= 0) {
    M5.dis.drawpix(1, CRGB::Black);
    led1Active = false;
  }

  // ===== CEC: 電源状態問い合わせを周期的に開始（非ブロッキング）=====
  if (!psPending && (now - lastQueryAt >= QUERY_INTERVAL)) {
    lastQueryAt = now;
    cec.beginPowerStatus(TV_LOGICAL_ADDR, 300); // 300msタイムアウト
    psPending = true;
  }

  // ===== CEC: 受信ポーリング =====
  if (psPending) {
    uint8_t status = 0xFF;
    int r = cec.pollPowerStatus(&status); // 1=完了, 0=待ち, -1=タイムアウト, -2=未開始
    if (r == 1) {
      psPending = false;
      // 0x00=ON, 0x01=STANDBY, 0x02=遷移中(S->ON), 0x03=遷移中(ON->S)
      if (status == 0x01) {
        // スタンバイ → 起動シーケンス
        cec.sendImageViewOn();           // <Image View On>
        // 任意: 入力を自機に切替えたい場合は <Active Source> も追加
        // cec.sendActiveSource(0x1000); // 例: 物理アドレス 1.0.0.0

        // LED1 を赤で 1 秒点灯
        M5.dis.drawpix(1, CRGB::Red);
        led1Active = true;
        led1OffAt = now + 1000;
      }
    } else if (r == -1) {
      // タイムアウト → 次の周期でリトライ
      psPending = false;
    }
    // r==0（待ち）は何もしない
  }

  // ※ delay() なし（ノンブロッキング）
}
