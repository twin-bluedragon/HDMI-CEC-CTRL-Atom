#include "M5CEC.h"
#include <string.h>

// ===== 内部ユーティリティ =====
static inline void usDelay(uint32_t us) { delayMicroseconds(us); }
static inline uint32_t usNow() { return micros(); }

// 許容レンジ（±pct%）
static bool inRange(uint32_t val, uint32_t target, uint32_t pct = 20) {
  uint32_t lo = (uint32_t)((uint64_t)target * (100 - pct) / 100);
  uint32_t hi = (uint32_t)((uint64_t)target * (100 + pct) / 100);
  return (val >= lo && val <= hi);
}

// ===== コンストラクタ／デフォルトタイミング =====
M5CEC::M5CEC(int pin)
: _pin(pin), _la(0x0F),
  T_BIT(2400), T_SAMPLE(1050),
  T1_LOW(600), T0_LOW(1500),
  T_START_LOW(3700), T_START_TOT(4500),
  _hasFrame(false), _rxSrc(0), _rxDst(0), _rxOpcode(0), _rxLen(0),
  _psPending(false), _psTarget(0), _psDeadline(0) {
  memset(_rxOperands, 0, sizeof(_rxOperands));
}

void M5CEC::setTimings(uint16_t tBitUs, uint16_t tSampleUs,
                       uint16_t t1LowUs, uint16_t t0LowUs,
                       uint16_t tStartLowUs, uint16_t tStartTotalUs) {
  T_BIT = tBitUs;
  T_SAMPLE = tSampleUs;
  T1_LOW = t1LowUs;
  T0_LOW = t0LowUs;
  T_START_LOW = tStartLowUs;
  T_START_TOT = tStartTotalUs;
}

// ===== 物理初期化 =====
void M5CEC::idleHigh() {
  pinMode(_pin, OUTPUT_OPEN_DRAIN);   // ESP32: 疑似OD出力
  digitalWrite(_pin, HIGH);           // アイドル＝High（外部プルアップ必須）
}

void M5CEC::init(uint8_t logicalAddr) {
  _la = logicalAddr & 0x0F;
  idleHigh();
}

// ===== 送信 =====
void M5CEC::startBit() {
  // Low(T_START_LOW) → High(残り) = T_START_TOT
  digitalWrite(_pin, LOW);
  usDelay(T_START_LOW);
  digitalWrite(_pin, HIGH);
  if (T_START_TOT > T_START_LOW) usDelay(T_START_TOT - T_START_LOW);
}

void M5CEC::sendBit(bool one) {
  if (one) {
    // 1: Low T1_LOW, High (T_BIT - T1_LOW)
    digitalWrite(_pin, LOW);
    usDelay(T1_LOW);
    digitalWrite(_pin, HIGH);
    if (T_BIT > T1_LOW) usDelay(T_BIT - T1_LOW);
  } else {
    // 0: Low T0_LOW, High (T_BIT - T0_LOW)
    digitalWrite(_pin, LOW);
    usDelay(T0_LOW);
    digitalWrite(_pin, HIGH);
    if (T_BIT > T0_LOW) usDelay(T_BIT - T0_LOW);
  }
}

void M5CEC::sendByte(uint8_t b) {
  for (int i = 7; i >= 0; --i) sendBit((b >> i) & 1);
}

// 8bit + EOM + ACK位置（ここでは常に1送信。ACK観測は実装簡略）
void M5CEC::sendBlock(uint8_t b, bool eom) {
  sendByte(b);
  sendBit(eom ? 1 : 0); // EOM
  sendBit(1);           // ACKスロット（フォロワが0を引く想定）
}

void M5CEC::sftIdle(int bits) {
  usDelay((uint32_t)T_BIT * (uint32_t)bits);
}

bool M5CEC::sendFrame(uint8_t dest, const uint8_t* data, size_t len) {
  // 新規送信者のSFT: 5ビット以上
  sftIdle(5);

  // Start
  startBit();

  // Header（initiator|dest）
  uint8_t header = ((_la & 0x0F) << 4) | (dest & 0x0F);
  // ヘッダのEOMは、データブロックがないときのみ1
  sendBlock(header, (len == 0));

  // データブロック（opcode + operands）
  for (size_t i = 0; i < len; ++i) {
    bool isLast = (i == len - 1);
    sendBlock(data[i], isLast /*EOM*/);
  }

  // 次を続けるなら7ビットSFT、他者へ譲るなら5ビットSFT（ここでは7）
  sftIdle(7);
  return true;
}

bool M5CEC::sendImageViewOn() {
  uint8_t opcode = 0x04;          // <Image View On>
  return sendFrame(0x00, &opcode, 1);
}

bool M5CEC::sendTextViewOn() {
  uint8_t opcode = 0x0D;          // <Text View On>
  return sendFrame(0x00, &opcode, 1);
}

bool M5CEC::sendActiveSource(uint16_t physAddr) {
  uint8_t payload[3];
  payload[0] = 0x82;              // <Active Source>
  payload[1] = (physAddr >> 8) & 0xFF;
  payload[2] = (physAddr) & 0xFF;
  return sendFrame(0x0F, payload, 3); // Broadcast
}

bool M5CEC::sendGiveDevicePowerStatus() {
  uint8_t opcode = 0x8F;          // <Give Device Power Status>
  return sendFrame(0x00, &opcode, 1);
}

// ===== 受信（簡易ポーリング） =====
// 1ビット読み：現在bit開始と見なし、T_SAMPLE後に読んだ値で判定
bool M5CEC::readBit(bool* bitVal, uint32_t* nowUs) {
  usDelay(T_SAMPLE);
  int v = digitalRead(_pin); // High=1, Low=0
  *bitVal = (v != 0);
  if (T_BIT > T_SAMPLE) usDelay(T_BIT - T_SAMPLE);
  *nowUs = usNow();
  return true;
}

bool M5CEC::readByte(uint8_t* out, uint32_t* nowUs) {
  uint8_t b = 0;
  for (int i = 7; i >= 0; --i) {
    bool bit;
    if (!readBit(&bit, nowUs)) return false;
    if (bit) b |= (1u << i);
  }
  *out = b;
  return true;
}

bool M5CEC::readEomAck(bool* eom, uint32_t* nowUs) {
  bool e, ack;
  if (!readBit(&e, nowUs)) return false;   // EOM
  if (!readBit(&ack, nowUs)) return false; // ACK（未使用）
  *eom = e;
  (void)ack;
  return true;
}

bool M5CEC::tryReceiveFrame() {
  // ラインがLowになったら「スタートビット候補」
  if (digitalRead(_pin) == HIGH) return false;

  // Start Bit の Low幅測定
  uint32_t t0 = usNow();
  while (digitalRead(_pin) == LOW) {
    if ((usNow() - t0) > (T_START_TOT * 2)) { // 異常に長いLow
      return false;
    }
  }
  uint32_t lowDur = usNow() - t0;

  // 目安：Start Low ≈ 3700us
  if (!inRange(lowDur, T_START_LOW, 25)) {
    // Startビットでなさそう
    return false;
  }

  // 残り（Startトータルまで）を待つ：ゆるく合わせる
  uint32_t totalWait = (T_START_TOT > lowDur) ? (T_START_TOT - lowDur) : 0;
  usDelay(totalWait);

  // ここから Header ブロック
  uint32_t now = usNow();
  uint8_t header;
  if (!readByte(&header, &now)) return false;

  bool eom;
  if (!readEomAck(&eom, &now)) return false;

  uint8_t initiator = (header >> 4) & 0x0F;
  uint8_t dest      = (header     ) & 0x0F;

  // データブロックが無い場合（EOM=1）→ ヘッダのみ（ポーリングなど）
  uint8_t opcode = 0;
  uint8_t ops[M5CEC_MAX_OPERANDS];
  uint8_t len = 0;

  if (!eom) {
    // 最初は opcode
    if (!readByte(&opcode, &now)) return false;
    if (!readEomAck(&eom, &now)) return false;

    // オペランド（EOM=1 になるまで）
    while (!eom) {
      if (len >= M5CEC_MAX_OPERANDS) {
        // 受信あふれ→破棄
        return false;
      }
      uint8_t ob;
      if (!readByte(&ob, &now)) return false;
      if (!readEomAck(&eom, &now)) return false;
      ops[len++] = ob;
    }
  }

  // 受信フレームを保存
  _rxSrc     = initiator;
  _rxDst     = dest;
  _rxOpcode  = opcode;
  _rxLen     = len;
  if (len) memcpy(_rxOperands, ops, len);
  _hasFrame = true;

  return true;
}

bool M5CEC::checkReceived() {
  if (_hasFrame) return true; // 既に未取得フレームあり
  return tryReceiveFrame();
}

bool M5CEC::getReceived(uint8_t* src, uint8_t* dst, uint8_t* opcode,
                        uint8_t* operands, uint8_t* len) {
  if (!_hasFrame) return false;
  if (src)     *src    = _rxSrc;
  if (dst)     *dst    = _rxDst;
  if (opcode)  *opcode = _rxOpcode;
  if (len)     *len    = _rxLen;
  if (operands && _rxLen) memcpy(operands, _rxOperands, _rxLen);
  _hasFrame = false;
  return true;
}

// ===== ブロッキング版（互換） =====
bool M5CEC::isStandby(uint8_t targetLogical, uint32_t timeoutMs, uint8_t* outStatus) {
  // <Give Device Power Status> を送信
  uint8_t op = 0x8F;
  sendFrame(targetLogical & 0x0F, &op, 1);

  unsigned long start = millis();
  while ((millis() - start) < timeoutMs) {
    if (checkReceived()) {
      uint8_t src, dst, opcode, args[M5CEC_MAX_OPERANDS], n = 0;
      if (getReceived(&src, &dst, &opcode, args, &n)) {
        if (opcode == 0x90 && n >= 1) {   // <Report Power Status>
          if (outStatus) *outStatus = args[0];
          return (args[0] == 0x01);      // 0x01 = Standby
        }
      }
    }
    delay(2);
  }
  if (outStatus) *outStatus = 0xFF; // タイムアウト
  return false;
}

// ===== 非ブロッキングAPI =====
void M5CEC::beginPowerStatus(uint8_t target, uint32_t timeoutMs) {
  uint8_t op = 0x8F;                          // <Give Device Power Status>
  sendFrame(target & 0x0F, &op, 1);
  _psPending  = true;
  _psTarget   = target & 0x0F;
  _psDeadline = millis() + timeoutMs;
}

int M5CEC::pollPowerStatus(uint8_t* outStatus) {
  if (!_psPending) return -2;

  // 受信前進
  if (checkReceived()) {
    uint8_t src, dst, opcode, args[M5CEC_MAX_OPERANDS], n = 0;
    if (getReceived(&src, &dst, &opcode, args, &n)) {
      if (opcode == 0x90 && n >= 1) {         // <Report Power Status>
        if ((src & 0x0F) == _psTarget) {
          if (outStatus) *outStatus = args[0]; // 0x00..0x03
          _psPending = false;
          return 1; // 完了
        }
      }
    }
  }

  // タイムアウト
  if ((int32_t)(millis() - _psDeadline) >= 0) {
    _psPending = false;
    return -1;
  }

  return 0; // 待ち
}
