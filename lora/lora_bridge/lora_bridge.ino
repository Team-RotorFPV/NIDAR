/*
 * RescueSwarm LoRa bridge for Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262).
 * Flash the exact same sketch onto all 4 boards (1 GCS + 3 drones).
 *
 * Matches shared/lora_link.py byte-for-byte:
 *   - 115200 baud USB Serial
 *   - COBS framing terminated by 0x00 in both directions
 *   - Max 255 bytes per packet, NO debug text on Serial
 *
 * Requires RadioLib (https://github.com/jgromes/RadioLib).
 * Always attach the antenna before powering TX.
 */

#include <RadioLib.h>

// Heltec WiFi LoRa 32 V3 internal SX1262 SPI pins (GPIO 9 SCK, 10 MOSI, 11 MISO)
static constexpr int PIN_NSS  = 8;
static constexpr int PIN_DIO1 = 14;
static constexpr int PIN_RST  = 12;
static constexpr int PIN_BUSY = 13;
static constexpr int PIN_LED  = 35;

// Identical radio settings on all 4 boards (India IN865 band, 865-867 MHz)
static constexpr float    LORA_FREQ_MHZ     = 866.0f;
static constexpr float    LORA_BW_KHZ       = 125.0f;
static constexpr uint8_t  LORA_SF           = 7;
static constexpr uint8_t  LORA_CR           = 5;     // 4/5
static constexpr uint8_t  LORA_SYNC_WORD    = 0x12;  // private sync word (not LoRaWAN 0x34)
// SX1262 max is 22 dBm. Lower to 14 dBm if operating under the 25 mW ERP SRD rule.
static constexpr int8_t   LORA_TX_POWER_DBM = 20;
static constexpr uint16_t LORA_PREAMBLE     = 8;
static constexpr float    LORA_TCXO_V       = 1.8f;

static constexpr uint32_t USB_BAUD    = 115200;
static constexpr size_t   MAX_PAYLOAD = 255;
static constexpr size_t   MAX_ENCODED = 258;  // 255 + up to 2 overhead bytes + trailing 0x00
static constexpr size_t   TX_SLOTS    = 4;

SX1262 radio = new Module(PIN_NSS, PIN_DIO1, PIN_RST, PIN_BUSY);

volatile bool rxFlag = false;
volatile bool transmitting = false;
bool receiving = false;
// Inspect counters via debugger. The USB stream must stay binary.
volatile uint32_t queueDrops = 0, txErrors = 0, rxErrors = 0;

uint8_t usbBuf[MAX_ENCODED];
size_t  usbLen = 0;
bool    usbOverflow = false;

uint8_t txQueue[TX_SLOTS][MAX_PAYLOAD];
size_t  txLen[TX_SLOTS];
size_t  txHead = 0;
size_t  txTail = 0;
size_t  txCount = 0;

void IRAM_ATTR onDio1() {
  if (!transmitting) {
    rxFlag = true;
  }
}

size_t cobsEncode(const uint8_t* src, size_t len, uint8_t* dst) {
  size_t readIdx = 0;
  size_t writeIdx = 1;
  size_t codeIdx = 0;
  uint8_t code = 1;

  while (readIdx < len) {
    if (src[readIdx] == 0) {
      dst[codeIdx] = code;
      codeIdx = writeIdx++;
      code = 1;
    } else {
      dst[writeIdx++] = src[readIdx];
      code++;
      if (code == 0xFF) {
        dst[codeIdx] = code;
        codeIdx = writeIdx++;
        code = 1;
      }
    }
    readIdx++;
  }
  dst[codeIdx] = code;
  dst[writeIdx++] = 0x00;  // frame delimiter
  return writeIdx;
}

size_t cobsDecode(const uint8_t* src, size_t len, uint8_t* dst, size_t dstCap) {
  size_t i = 0;
  size_t out = 0;
  while (i < len) {
    uint8_t code = src[i];
    if (code == 0 || i + code > len) {
      return 0;
    }
    size_t copyLen = code - 1;
    if (out + copyLen > dstCap) {
      return 0;
    }
    for (size_t j = 1; j < code; j++) {
      dst[out++] = src[i + j];
    }
    i += code;
    if (code < 0xFF && i < len) {
      if (out >= dstCap) {
        return 0;
      }
      dst[out++] = 0x00;
    }
  }
  return out;
}

void enqueueTx(const uint8_t* data, size_t len) {
  if (txCount >= TX_SLOTS) {
    queueDrops++;
    return;
  }
  if (len == 0 || len > MAX_PAYLOAD) {
    return;
  }
  memcpy(txQueue[txHead], data, len);
  txLen[txHead] = len;
  txHead = (txHead + 1) % TX_SLOTS;
  txCount++;
}

void startRx() {
  rxFlag = false;
  transmitting = false;
  receiving = radio.startReceive() == RADIOLIB_ERR_NONE;
  if (!receiving) rxErrors++;
}

void readUsb() {
  while (Serial.available() > 0) {
    uint8_t b = static_cast<uint8_t>(Serial.read());
    if (b == 0x00) {
      if (!usbOverflow && usbLen > 0) {
        uint8_t decoded[MAX_PAYLOAD];
        size_t decLen = cobsDecode(usbBuf, usbLen, decoded, MAX_PAYLOAD);
        if (decLen > 0) {
          enqueueTx(decoded, decLen);
        }
      }
      usbLen = 0;
      usbOverflow = false;
    } else if (usbLen < MAX_ENCODED) {
      usbBuf[usbLen++] = b;
    } else {
      usbOverflow = true;
    }
  }
}

void handleRx() {
  if (!rxFlag) {
    return;
  }
  rxFlag = false;

  uint8_t rxBuf[MAX_PAYLOAD];
  uint8_t encBuf[MAX_ENCODED];
  size_t len = radio.getPacketLength();
  if (len >= 1 && len <= MAX_PAYLOAD) {
    int state = radio.readData(rxBuf, len);
    if (state == RADIOLIB_ERR_NONE) {
      digitalWrite(PIN_LED, HIGH);
      size_t encLen = cobsEncode(rxBuf, len, encBuf);
      Serial.write(encBuf, encLen);
      digitalWrite(PIN_LED, LOW);
    }
  }
  startRx();
}

void handleTx() {
  if (txCount == 0) {
    return;
  }
  digitalWrite(PIN_LED, HIGH);
  transmitting = true;
  // Retries belong to Links, outside the current radio turn.
  if (radio.transmit(txQueue[txTail], txLen[txTail]) != RADIOLIB_ERR_NONE) {
    txErrors++;
  }
  txTail = (txTail + 1) % TX_SLOTS;
  txCount--;
  digitalWrite(PIN_LED, LOW);
  startRx();
}

void setup() {
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  Serial.setRxBufferSize(1024);
  Serial.begin(USB_BAUD);

  int state = radio.begin(
      LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR,
      LORA_SYNC_WORD, LORA_TX_POWER_DBM, LORA_PREAMBLE, LORA_TCXO_V);
  if (state == RADIOLIB_ERR_NONE) {
    radio.setCRC(true);
    radio.setDio2AsRfSwitch(true);
    radio.setDio1Action(onDio1);
    startRx();
  } else {
    // Fast blink forever: never print debug text onto the binary COBS Serial line.
    while (true) {
      digitalWrite(PIN_LED, HIGH);
      delay(120);
      digitalWrite(PIN_LED, LOW);
      delay(120);
    }
  }
}

void loop() {
  if (!receiving) {
    delay(5);
    startRx();
  }
  readUsb();
  handleRx();
  handleTx();
}
