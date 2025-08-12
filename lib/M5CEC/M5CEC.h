#pragma once
#include <Arduino.h>

// 簡易CECフレーム（最大16ブロック想定：ヘッダ + 15 データブロック）
#define M5CEC_MAX_OPERANDS 14

class M5CEC {
public:
  explicit M5CEC(int pin);

  // 初期化：CECラインをオープンドレインHigh（アイドル）に設定。自機の論理アドレス（0..0x0E, 0x0F=Unregistered）
  void init(uint8_t logicalAddr);

  // 任意フレーム送信：dest=宛先論理アドレス（0x0FはBroadcast）
  // data[0]=opcode, data[1..]=operands, lenはdataの総バイト数
  bool sendFrame(uint8_t dest, const uint8_t* data, size_t len);

  // よく使うユーティリティ
  bool sendImageViewOn();                     // TVに< Image View On >(0x04)
  bool sendTextViewOn();                      // TVに< Text View On >(0x0D)
  bool sendActiveSource(uint16_t physAddr);   // Broadcastに< Active Source >(0x82) + 物理アドレス2B
  bool sendGiveDevicePowerStatus();           // TVに< Give Device Power Status >(0x8F)

  // 受信：新規フレームが入ったか
  bool checkReceived();

  // 受信フレームを取り出す
  // 返り値trueなら、src,dst,opcode,operands,lenに格納（lenはoperandsの長さ）
  bool getReceived(uint8_t* src, uint8_t* dst, uint8_t* opcode,
                   uint8_t* operands, uint8_t* len);

  // 設定：サンプリング/トレランス微調整（必要に応じて）
  void setTimings(uint16_t tBitUs = 2400, uint16_t tSampleUs = 1050,
                  uint16_t t1LowUs = 600, uint16_t t0LowUs = 1500,
                  uint16_t tStartLowUs = 3700, uint16_t tStartTotalUs = 4500);

  // ---- 追加 ----
  // TV(既定: 論理アドレス0x00)の電源状態を問い合わせ、Standbyならtrueを返す。
  // outStatusが非NULLなら受け取ったstatus値(0x00..0x03)を格納。timeoutMsは待ち時間。
  bool isStandby(uint8_t targetLogical = 0x00, uint32_t timeoutMs = 500, uint8_t* outStatus = nullptr);

private:
  // 低レベル送信
  void idleHigh();
  void startBit();
  void sendBit(bool one);
  void sendByte(uint8_t b);
  void sendBlock(uint8_t b, bool eom); // 情報8bit + EOM + ACK(=1)

  // Signal Free Time（名目bit数分待機）
  void sftIdle(int bits);

  // 受信（ポーリング）：フレームが取れたらtrue
  bool tryReceiveFrame();

  // 1ビット読み取り（現在位置から1bit分を読みサンプル値を返す）
  bool readBit(bool* bitVal, uint32_t* nowUs);

  // 8ビット読み取り（MSB→LSB）
  bool readByte(uint8_t* out, uint32_t* nowUs);

  // EOM/ACKの2ビット読み（ACKは無視して時刻だけ進める）
  bool readEomAck(bool* eom, uint32_t* nowUs);

private:
  int _pin;
  uint8_t _la;

  // タイミング（µs）
  uint16_t T_BIT;        // 1bit総長さ（名目 2400us）
  uint16_t T_SAMPLE;     // サンプル時点（名目 1050us）
  uint16_t T1_LOW;       // 論理1のLow長（名目 600us）
  uint16_t T0_LOW;       // 論理0のLow長（名目 1500us）
  uint16_t T_START_LOW;  // スタートビットLow（名目 3700us）
  uint16_t T_START_TOT;  // スタートビット総長（名目 4500us）

  // 受信バッファ（最後に受けた1フレーム）
  volatile bool   _hasFrame;
  uint8_t _rxSrc;
  uint8_t _rxDst;
  uint8_t _rxOpcode;
  uint8_t _rxOperands[M5CEC_MAX_OPERANDS];
  uint8_t _rxLen;
};
