#pragma once
#include <Arduino.h>

#define M5CEC_MAX_OPERANDS 14

class M5CEC {
public:
  explicit M5CEC(int pin);

  // 初期化（論理アドレス設定＋オープンドレイン初期化）
  void init(uint8_t logicalAddr);

  // 任意フレーム送信：dest=宛先論理アドレス（0x0FはBroadcast）
  // data[0]=opcode, data[1..]=operands, lenはdataの総バイト数
  bool sendFrame(uint8_t dest, const uint8_t* data, size_t len);

  // ユーティリティ送信
  bool sendImageViewOn();                     // TVに<Image View On> (0x04)
  bool sendTextViewOn();                      // TVに<Text View On>  (0x0D)
  bool sendActiveSource(uint16_t physAddr);   // Broadcastに<Active Source>(0x82)+PA
  bool sendGiveDevicePowerStatus();           // TVに<Give Device Power Status>(0x8F)

  // 受信：新規フレームが入ったか
  bool checkReceived();

  // 受信フレームを取り出す（trueで取得成功）
  bool getReceived(uint8_t* src, uint8_t* dst, uint8_t* opcode,
                   uint8_t* operands, uint8_t* len);

  // タイミング微調整
  void setTimings(uint16_t tBitUs = 2400, uint16_t tSampleUs = 1050,
                  uint16_t t1LowUs = 600, uint16_t t0LowUs = 1500,
                  uint16_t tStartLowUs = 3700, uint16_t tStartTotalUs = 4500);

  // ブロッキング版（既存互換）
  bool isStandby(uint8_t targetLogical = 0x00, uint32_t timeoutMs = 500, uint8_t* outStatus = nullptr);

  // ★ 非ブロッキング版：問い合わせ開始／ポーリング
  void beginPowerStatus(uint8_t target = 0x00, uint32_t timeoutMs = 500);
  int  pollPowerStatus(uint8_t* outStatus = nullptr); // 1:完了, 0:待ち, -1:TO, -2:未開始

private:
  // 低レベル送信
  void idleHigh();
  void startBit();
  void sendBit(bool one);
  void sendByte(uint8_t b);
  void sendBlock(uint8_t b, bool eom); // 8bit + EOM + ACK(=1)
  void sftIdle(int bits);

  // 受信（ポーリング）
  bool tryReceiveFrame();
  bool readBit(bool* bitVal, uint32_t* nowUs);
  bool readByte(uint8_t* out, uint32_t* nowUs);
  bool readEomAck(bool* eom, uint32_t* nowUs);

private:
  int _pin;
  uint8_t _la;

  // タイミング（µs）
  uint16_t T_BIT;
  uint16_t T_SAMPLE;
  uint16_t T1_LOW;
  uint16_t T0_LOW;
  uint16_t T_START_LOW;
  uint16_t T_START_TOT;

  // 受信バッファ（最後に受けた1フレーム）
  volatile bool _hasFrame;
  uint8_t _rxSrc;
  uint8_t _rxDst;
  uint8_t _rxOpcode;
  uint8_t _rxOperands[M5CEC_MAX_OPERANDS];
  uint8_t _rxLen;

  // ★ 非ブロッキング用内部状態
  bool     _psPending  = false;
  uint8_t  _psTarget   = 0x00;
  uint32_t _psDeadline = 0;
};
