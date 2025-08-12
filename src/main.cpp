#include <M5Atom.h>
#include "M5CEC.h"

#define CEC_PIN 26

M5CEC cec(CEC_PIN);

unsigned long lastBlink = 0;
bool led0State = false;

unsigned long lastCECcheck = 0;
const unsigned long CEC_CHECK_INTERVAL = 100; // 100ms周期でチェック

unsigned long led1OnTime = 0;
bool led1Active = false;

void setup() {
  M5.begin(true, false, true); // Serial, I2C, Display
  FastLED.clear(true);

  cec.init(0x04); // 自機アドレス: Playback1
}

void loop() {
  unsigned long now = millis();

  // LED0点滅（0.5秒ごと）
  if (now - lastBlink >= 500) {
    lastBlink = now;
    led0State = !led0State;
    if (led0State) {
      M5.dis.drawpix(0, 0x00FF00); // 緑
    } else {
      M5.dis.drawpix(0, 0x000000); // 消灯
    }
  }

  // CECスタンバイ監視（100ms周期）
  if (now - lastCECcheck >= CEC_CHECK_INTERVAL) {
    lastCECcheck = now;
    if (cec.isStandby()) {
      cec.sendImageViewOn();
      M5.dis.drawpix(1, 0xFF0000); // LED1 赤点灯
      led1OnTime = now;
      led1Active = true;
    }
  }

  // LED1消灯タイマー（1秒後）
  if (led1Active && (now - led1OnTime >= 1000)) {
    M5.dis.drawpix(1, 0x000000); // 消灯
    led1Active = false;
  }

  // 他の処理があればここに
}
