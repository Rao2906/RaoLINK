/*
  ==============================================================================
  RAKSHAMESH V4 - UNIFIED HANDHELD + SERIAL BRIDGE (.ino)
  Target:   ESP32 DevKit 30-pin (ESP-WROOM-32)
  Hardware: SX1278 433 MHz LoRa, NEO-6M GPS, INA219, SSD1306 128x64 OLED,
            PCF8574 LCD Backpack + 4x4 Matrix Keypad (C4 on GPIO32), Buzzer

  Complete Updated Build:
    - LORA_PREAMBLE_SOS = 8 (matches LORA_PREAMBLE_NORM for reliable SOS RX)
    - SOS bursts use enqueueTx(req, true) to jump ahead of normal traffic
    - Headless Gateway support (skips INA219/OLED polling when not connected)
    - Auto-beacon on first GPS fix and when switching to MODE_ACTIVE
    - BEACON_INTERVAL_S = 60s for faster map updates during testing
  ==============================================================================
*/

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <RadioLib.h>
#include <TinyGPSPlus.h>
#include <Adafruit_INA219.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>

#include <mbedtls/gcm.h>
#include <mbedtls/md.h>
#include <mbedtls/pkcs5.h>
#include <mbedtls/version.h>

#include <esp_sleep.h>
#include <driver/rtc_io.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <freertos/queue.h>

// ==================== NODE & NETWORK CONFIGURATION ====================
// Set 1 for Laptop/Near Node (Gateway), 11 for Middle Node, 12 for Faraway Node
#define NODE_ADDR              12
#define GATEWAY_ADDR           1
#define BROADCAST_ADDR         65535

// Hardware flags: automatically skip OLED/INA219 when NODE_ADDR == GATEWAY_ADDR
// Set to 1 manually if your Gateway DOES have them attached
#define HAS_OLED               (NODE_ADDR != GATEWAY_ADDR)
#define HAS_INA219             (NODE_ADDR != GATEWAY_ADDR)

// Frozen Pin Map (30-pin ESP32 DevKit WROOM)
#define PIN_LORA_SCK           18
#define PIN_LORA_MISO          19
#define PIN_LORA_MOSI          23
#define PIN_LORA_NSS           5
#define PIN_LORA_RST           4
#define PIN_LORA_DIO0          35
#define PIN_LORA_DIO1          34

#define PIN_SDA                21
#define PIN_SCL                22

#define PIN_GPS_RX             16
#define PIN_GPS_SW             27

#define PIN_BUZZER             13
#define PIN_KEY_C4             32

// I2C Addresses
#define ADDR_INA219_DEFAULT    0x40
#define ADDR_OLED_PRIMARY      0x3C
#define ADDR_OLED_ALT          0x3D
#define ADDR_PCF_PRIMARY       0x27
#define ADDR_PCF_ALT           0x3F

// SX1278 LoRa Radio Settings
#define LORA_FREQ_MHZ          433.0f
#define LORA_FREQ_HZ           433000000UL
#define LORA_BW_KHZ            125.0f
#define LORA_BW_HZ             125000UL
#define LORA_HOME_SF           9
#define LORA_CR                5
#define LORA_SYNC_WORD         0x12
#define LORA_TX_POWER_DBM      10
#define LORA_PREAMBLE_NORM     8
#define LORA_PREAMBLE_SOS      8

// Protocol & Timing Constants
#define MAX_CONTACTS           10
#define MAX_INBOX              8
#define MAX_TEXT_LEN           80
#define MAX_PAYLOAD_LEN        100
#define DUP_CACHE_SIZE         32

#define DEFAULT_TTL            3
#define SOS_TTL                5
#define ACK_MAX_RETRIES        3

#define BEACON_INTERVAL_S      60   // 60s for testing (change to 300 for battery saving)
#define SOS_REPEAT_MS          30000
#define EXT0_WAKE_STAY_MS      30000
#define OLED_DIM_TIMEOUT_MS    45000
#define OLED_HEALTH_CHECK_MS   10000
#define GPS_STALE_TIMEOUT_MS   15000
#define PBKDF2_ITERATIONS      5000

static const uint8_t NET_KEY[32] = {
  0x71,0xA2,0x19,0xC4,0x35,0xE8,0x52,0x0B,
  0xD6,0x93,0x47,0xFA,0x21,0x6C,0x88,0xBE,
  0x04,0xD1,0x7F,0x39,0xA5,0x62,0xCB,0x10,
  0x9E,0x53,0xF0,0x2A,0xB7,0x44,0x8D,0x16
};

static const char DEFAULT_GW_PASSKEY[] = "RAKSHA2026GW";

// ==================== PACKET FORMAT (LITTLE-ENDIAN) ====================

enum PacketType : uint8_t {
  PKT_TEXT   = 0x01,
  PKT_ACK    = 0x02,
  PKT_SOS    = 0x03,
  PKT_BEACON = 0x04,
  PKT_CANNED = 0x05,
  PKT_CMD    = 0x06,
  PKT_PING   = 0x07
};

enum PacketFlags : uint8_t {
  FLAG_SF_REQ  = 0x01,
  FLAG_ACK_REQ = 0x10
};

enum PowerMode : uint8_t {
  MODE_ACTIVE  = 0,
  MODE_STANDBY = 1,
  MODE_DEEP    = 2
};

enum ReplayResult : uint8_t {
  REPLAY_OLD   = 0,
  REPLAY_FRESH = 1,
  REPLAY_RETRY = 2
};

struct __attribute__((packed)) PacketHeader {
  uint16_t dst;
  uint16_t src;
  uint8_t  msgId;
  uint8_t  ttl;
  uint8_t  type;
  uint8_t  flags;
  int8_t   link;
  uint32_t counter;
  uint8_t  len;
};

struct __attribute__((packed)) BeaconPayload {
  int32_t  latE6;
  int32_t  lonE6;
  uint8_t  batPct;
  uint16_t vbat_mV;
  int16_t  current_mA;
  int8_t   rssi;
  int8_t   snr;
  uint8_t  sats;
  uint8_t  mode;
  uint32_t uptimeSec;
};

struct __attribute__((packed)) SosPayload {
  int32_t  latE6;
  int32_t  lonE6;
  uint8_t  batPct;
  uint8_t  sosFlags; // bit 0: has any fix (live or cached), bit 1: live GPS fix
};

struct __attribute__((packed)) AckPayload {
  uint8_t  ackedMsgId;
  uint8_t  status;
};

static_assert(sizeof(PacketHeader)  == 14, "PacketHeader must be 14 bytes");
static_assert(sizeof(BeaconPayload) == 21, "BeaconPayload must be 21 bytes");
static_assert(sizeof(SosPayload)    == 10, "SosPayload must be 10 bytes");
static_assert(sizeof(AckPayload)    ==  2, "AckPayload must be 2 bytes");

#define GCM_TAG_LEN 8
#define NET_TAG_LEN 4
#define MAX_WIRE_PACKET (sizeof(PacketHeader) + MAX_PAYLOAD_LEN + GCM_TAG_LEN + NET_TAG_LEN)

// ==================== DATA STRUCTURES ====================

struct Contact {
  uint16_t addr;
  char     name[13];
  uint8_t  key[16];
  uint32_t lastRxCounter;
  bool     emergency;
};

struct InboxItem {
  uint16_t src;
  uint8_t  type;
  int8_t   rssi;
  char     text[MAX_TEXT_LEN + 1];
};

struct DupEntry {
  uint16_t src;
  uint8_t  msgId;
  uint32_t seenAtMs;
  bool     used;
};

struct TxRequest {
  uint16_t dst;
  uint8_t  type;
  uint8_t  ttl;
  uint8_t  flags;
  int8_t   linkSnrQ4;
  uint8_t  payload[MAX_PAYLOAD_LEN];
  uint8_t  payloadLen;
  bool     expectAck;
  bool     useSosPreamble;
  uint32_t txToken;
};

struct RelayPacket {
  uint8_t  raw[MAX_WIRE_PACKET];
  size_t   len;
  uint32_t sendAtMs;
};

static const char* CANNED_MSGS[4] = {
  "need water",
  "injured",
  "safe",
  "coming"
};

// ==================== RTC PERSISTED STATE ====================

RTC_DATA_ATTR int32_t rtcLastLatE6 = 0;
RTC_DATA_ATTR int32_t rtcLastLonE6 = 0;
RTC_DATA_ATTR bool    rtcHasFix    = false;
RTC_DATA_ATTR uint8_t rtcMsgId     = 1;

// ==================== HARDWARE & RTOS OBJECTS ====================

SX1278 radio = new Module(PIN_LORA_NSS, PIN_LORA_DIO0, PIN_LORA_RST, PIN_LORA_DIO1);
Adafruit_SSD1306 display(128, 64, &Wire, -1);
Adafruit_INA219 ina219(ADDR_INA219_DEFAULT);
TinyGPSPlus gps;
HardwareSerial GPSserial(2);

SemaphoreHandle_t i2cMutex   = nullptr;
SemaphoreHandle_t stateMutex = nullptr;
SemaphoreHandle_t radioMutex = nullptr;
QueueHandle_t     txQueue    = nullptr;

volatile bool loraIrqFlag      = false;
volatile bool loraTransmitting = false;

uint8_t  oledAddr       = ADDR_OLED_PRIMARY;
uint8_t  pcfAddr        = ADDR_PCF_PRIMARY;
bool     oledReady      = false;
bool     oledAwake      = true;
uint32_t oledAckFails   = 0;
uint32_t oledRecoveries = 0;
bool     inaReady       = false;
bool     pcfReady       = false;
bool     loraReady      = false;
uint8_t  i2cFoundCount  = 0;
uint8_t  i2cFoundAddrs[12];

Contact   contacts[MAX_CONTACTS];
uint8_t   contactCount    = 0;
uint8_t   gwKey[16];
uint32_t  gwLastRxCounter = 0;

uint32_t  txCounter        = 1;
uint32_t  txCounterCeiling = 100;

InboxItem inbox[MAX_INBOX];
uint8_t   inboxCount = 0;
uint8_t   inboxHead  = 0;

DupEntry  dupCache[DUP_CACHE_SIZE];
uint8_t   dupIdx = 0;

int32_t   gpsLatE6               = 0;
int32_t   gpsLonE6               = 0;
bool      gpsHasFix              = false;
uint8_t   gpsSats                = 0;
uint32_t  gpsCharsRx             = 0;
uint32_t  gpsLastFixMs           = 0;
volatile bool firstGpsFixBeaconSent = false;

uint16_t  batMv  = 0;
int16_t   batMa  = 0;
uint8_t   batPct = 0;

volatile uint8_t currentSF       = LORA_HOME_SF;
volatile uint8_t requestedSF     = LORA_HOME_SF;
int8_t           lastRssi        = 0;
int8_t           lastSnr         = 0;
uint32_t         lastGwContactMs = 0;
uint32_t         rxPackets       = 0;
uint32_t         txPackets       = 0;
uint32_t         fwdPackets      = 0;

volatile PowerMode powerMode         = MODE_ACTIVE;
volatile bool      requestDeepSleep  = false;
volatile bool      radioSleepReady   = false;
volatile bool      sosActive         = false;
volatile bool      sosAckedByGw      = false;
volatile uint8_t   sosMsgId          = 0;
volatile bool      sosMsgIdValid     = false;
uint32_t           lastSosSendMs     = 0;

enum DeliveryState : uint8_t { DELIV_NONE, DELIV_SENT, DELIV_ACKED, DELIV_FAILED };
volatile DeliveryState lastDelivery      = DELIV_NONE;
volatile uint32_t      lastDeliveryToken = 0;
volatile uint32_t      nextTxToken       = 1;

volatile bool     wokeFromExt0       = false;
volatile uint32_t lastUserActivityMs = 0;

// ==================== SF-SCALED TIMING HELPERS ====================

uint32_t getAckTimeoutMs(uint8_t sf) {
  if (sf <= 7)  return 1500;
  if (sf <= 9)  return 2500;
  if (sf <= 10) return 4000;
  return 8000;
}

uint32_t getDupExpireMs(uint8_t sf) {
  if (sf <= 7)  return 1000;
  if (sf <= 9)  return 1500;
  if (sf <= 10) return 2500;
  return 5000;
}

// ==================== 4x4 MATRIX KEYPAD WIRING & CONTROLS ====================
static const uint8_t PCF_IDLE_MASK = 0xFF;

static const char KEY_MAP[4][4] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};

#define KEY_NAV_UP_CHAR        '2'
#define KEY_NAV_DOWN_CHAR      '8'
#define KEY_NAV_LEFT_CHAR      '4'
#define KEY_NAV_RIGHT_CHAR     '6'

#define NAV_HOLD_MS            500
#define NAV_REPEAT_MS          350
#define CANCEL_HOLD_MS         1000

static const char KEY_UP     = 0x81;
static const char KEY_DOWN   = 0x82;
static const char KEY_LEFT   = 0x83;
static const char KEY_RIGHT  = 0x84;
static const char KEY_CANCEL = 0x85;

// ==================== BUZZER SEQUENCER (NON-BLOCKING) ====================

enum BuzzPattern : uint8_t { BUZZ_NONE, BUZZ_CLICK, BUZZ_ACK, BUZZ_MSG, BUZZ_SOS };

struct BuzzStep {
  bool     on;
  uint16_t durMs;
};

static const BuzzStep PAT_CLICK[] = { {true, 20}, {false, 0} };
static const BuzzStep PAT_ACK[]   = { {true, 100}, {false, 0} };
static const BuzzStep PAT_MSG[]   = { {true, 90}, {false, 90}, {true, 90}, {false, 0} };
static const BuzzStep PAT_SOS[]   = {
  {true, 100}, {false, 100}, {true, 100}, {false, 100}, {true, 100}, {false, 200},
  {true, 300}, {false, 100}, {true, 300}, {false, 100}, {true, 300}, {false, 200},
  {true, 100}, {false, 100}, {true, 100}, {false, 100}, {true, 100}, {false, 0}
};

volatile BuzzPattern pendingBuzz = BUZZ_NONE;
const BuzzStep*      activeBuzz  = nullptr;
uint8_t              buzzIdx     = 0;
uint32_t             buzzNextMs  = 0;

void triggerBuzzer(BuzzPattern pat);
void updateBuzzer();

void triggerBuzzer(BuzzPattern pat) {
  pendingBuzz = pat;
}

void updateBuzzer() {
  uint32_t now = millis();
  if (pendingBuzz != BUZZ_NONE) {
    BuzzPattern p = pendingBuzz;
    pendingBuzz = BUZZ_NONE;
    if      (p == BUZZ_CLICK) activeBuzz = PAT_CLICK;
    else if (p == BUZZ_ACK)   activeBuzz = PAT_ACK;
    else if (p == BUZZ_MSG)   activeBuzz = PAT_MSG;
    else if (p == BUZZ_SOS)   activeBuzz = PAT_SOS;
    buzzIdx = 0;
    digitalWrite(PIN_BUZZER, activeBuzz[0].on ? HIGH : LOW);
    buzzNextMs = now + activeBuzz[0].durMs;
    return;
  }
  if (!activeBuzz) return;
  if ((int32_t)(now - buzzNextMs) >= 0) {
    if (activeBuzz[buzzIdx].durMs == 0) {
      digitalWrite(PIN_BUZZER, LOW);
      activeBuzz = nullptr;
      return;
    }
    buzzIdx++;
    digitalWrite(PIN_BUZZER, activeBuzz[buzzIdx].on ? HIGH : LOW);
    if (activeBuzz[buzzIdx].durMs == 0) {
      activeBuzz = nullptr;
    } else {
      buzzNextMs = now + activeBuzz[buzzIdx].durMs;
    }
  }
}

// ==================== CRYPTO (PBKDF2 + AES-128-GCM + HMAC-SHA256) ====================

bool derivePairKey(const char* passkey, uint16_t addrA, uint16_t addrB, uint8_t outKey[16]) {
  size_t passLen = strlen(passkey);
  if (passLen < 10) return false;

  uint16_t lo = (addrA < addrB) ? addrA : addrB;
  uint16_t hi = (addrA < addrB) ? addrB : addrA;
  uint8_t salt[4];
  memcpy(salt, &lo, 2);
  memcpy(salt + 2, &hi, 2);

  int rc = -1;
#if defined(MBEDTLS_VERSION_MAJOR) && (MBEDTLS_VERSION_MAJOR >= 3)
  rc = mbedtls_pkcs5_pbkdf2_hmac_ext(
    MBEDTLS_MD_SHA256,
    (const unsigned char*)passkey, passLen,
    salt, sizeof(salt),
    PBKDF2_ITERATIONS,
    16, outKey
  );
#else
  mbedtls_md_context_t mdCtx;
  mbedtls_md_init(&mdCtx);
  const mbedtls_md_info_t* mdInfo = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  if (mdInfo && mbedtls_md_setup(&mdCtx, mdInfo, 1) == 0) {
    rc = mbedtls_pkcs5_pbkdf2_hmac(
      &mdCtx,
      (const unsigned char*)passkey, passLen,
      salt, sizeof(salt),
      PBKDF2_ITERATIONS,
      16, outKey
    );
  }
  mbedtls_md_free(&mdCtx);
#endif
  return (rc == 0);
}

void computeNetTag(const uint8_t* data, size_t len, uint8_t outTag[NET_TAG_LEN]) {
  uint8_t fullMac[32];
  const mbedtls_md_info_t* mdInfo = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  mbedtls_md_hmac(mdInfo, NET_KEY, sizeof(NET_KEY), data, len, fullMac);
  memcpy(outTag, fullMac, NET_TAG_LEN);
}

bool verifyNetTag(const uint8_t* packet, size_t totalLen) {
  if (totalLen < sizeof(PacketHeader) + GCM_TAG_LEN + NET_TAG_LEN) return false;
  uint8_t expected[NET_TAG_LEN];
  computeNetTag(packet, totalLen - NET_TAG_LEN, expected);
  uint8_t diff = 0;
  for (size_t i = 0; i < NET_TAG_LEN; i++) {
    diff |= expected[i] ^ packet[totalLen - NET_TAG_LEN + i];
  }
  return diff == 0;
}

void buildNonce(uint16_t src, uint32_t counter, uint8_t nonce[12]) {
  memset(nonce, 0, 12);
  memcpy(nonce, &src, 2);
  memcpy(nonce + 2, &counter, 4);
}

bool encryptPacket(const uint8_t key[16], const PacketHeader& hdr,
                   const uint8_t* plain, uint8_t* outWire, size_t& outLen) {
  if (hdr.len > MAX_PAYLOAD_LEN) return false;
  memcpy(outWire, &hdr, sizeof(PacketHeader));

  uint8_t aad[sizeof(PacketHeader)];
  memcpy(aad, &hdr, sizeof(PacketHeader));
  aad[5] = 0;

  uint8_t nonce[12];
  buildNonce(hdr.src, hdr.counter, nonce);

  uint8_t* cipherDst = outWire + sizeof(PacketHeader);
  uint8_t* gcmTagDst = cipherDst + hdr.len;

  mbedtls_gcm_context ctx;
  mbedtls_gcm_init(&ctx);
  int rc = mbedtls_gcm_setkey(&ctx, MBEDTLS_CIPHER_ID_AES, key, 128);
  if (rc == 0) {
    rc = mbedtls_gcm_crypt_and_tag(
      &ctx, MBEDTLS_GCM_ENCRYPT,
      hdr.len,
      nonce, sizeof(nonce),
      aad, sizeof(aad),
      plain, cipherDst,
      GCM_TAG_LEN, gcmTagDst
    );
  }
  mbedtls_gcm_free(&ctx);
  if (rc != 0) return false;

  size_t netCovered = sizeof(PacketHeader) + hdr.len + GCM_TAG_LEN;
  computeNetTag(outWire, netCovered, outWire + netCovered);
  outLen = netCovered + NET_TAG_LEN;
  return true;
}

bool decryptPacket(const uint8_t key[16], const uint8_t* wire, size_t wireLen,
                   PacketHeader& hdrOut, uint8_t* plainOut) {
  if (wireLen < sizeof(PacketHeader) + GCM_TAG_LEN + NET_TAG_LEN) return false;
  memcpy(&hdrOut, wire, sizeof(PacketHeader));
  if (hdrOut.len > MAX_PAYLOAD_LEN) return false;
  if (wireLen != sizeof(PacketHeader) + hdrOut.len + GCM_TAG_LEN + NET_TAG_LEN) return false;

  uint8_t aad[sizeof(PacketHeader)];
  memcpy(aad, wire, sizeof(PacketHeader));
  aad[5] = 0;

  uint8_t nonce[12];
  buildNonce(hdrOut.src, hdrOut.counter, nonce);

  const uint8_t* cipherSrc = wire + sizeof(PacketHeader);
  const uint8_t* gcmTagSrc = cipherSrc + hdrOut.len;

  mbedtls_gcm_context ctx;
  mbedtls_gcm_init(&ctx);
  int rc = mbedtls_gcm_setkey(&ctx, MBEDTLS_CIPHER_ID_AES, key, 128);
  if (rc == 0) {
    rc = mbedtls_gcm_auth_decrypt(
      &ctx, hdrOut.len,
      nonce, sizeof(nonce),
      aad, sizeof(aad),
      gcmTagSrc, GCM_TAG_LEN,
      cipherSrc, plainOut
    );
  }
  mbedtls_gcm_free(&ctx);
  return (rc == 0);
}

// ==================== NVS STORAGE & COUNTERS ====================

void initCountersFromNVS() {
  Preferences p;
  p.begin("rm4_sec", false);
  uint32_t savedCeil = p.getUInt("txCeil", 1);
  txCounter        = savedCeil;
  txCounterCeiling = savedCeil + 100;
  p.putUInt("txCeil", txCounterCeiling);
  p.end();
}

uint32_t nextTxCounter() {
  uint32_t c = txCounter++;
  if (txCounter >= txCounterCeiling) {
    txCounterCeiling += 100;
    Preferences p;
    p.begin("rm4_sec", false);
    p.putUInt("txCeil", txCounterCeiling);
    p.end();
  }
  return c;
}

uint32_t computeGwCfgTag() {
  uint8_t buf[2 + sizeof(DEFAULT_GW_PASSKEY)];
  uint16_t addr = NODE_ADDR;
  memcpy(buf, &addr, 2);
  memcpy(buf + 2, DEFAULT_GW_PASSKEY, sizeof(DEFAULT_GW_PASSKEY));
  uint8_t tag[NET_TAG_LEN];
  computeNetTag(buf, sizeof(buf), tag);
  uint32_t out = 0;
  memcpy(&out, tag, 4);
  return out;
}

void saveGwRxCounterNVS(uint32_t ctr) {
  Preferences p;
  p.begin("rm4_sec", false);
  p.putUInt("gwRxCtr", ctr);
  p.end();
}

void initGatewayKey() {
  Preferences p;
  p.begin("rm4_sec", false);
  uint32_t expectedTag = computeGwCfgTag();
  uint32_t savedTag    = p.getUInt("gwCfgTag", 0);
  uint16_t savedAddr   = p.getUShort("nodeAddr", 0);

  if (p.getBytesLength("gwKey") == 16 && savedTag == expectedTag) {
    p.getBytes("gwKey", gwKey, 16);
    gwLastRxCounter = p.getUInt("gwRxCtr", 0);
  } else {
    derivePairKey(DEFAULT_GW_PASSKEY, NODE_ADDR, GATEWAY_ADDR, gwKey);
    p.putBytes("gwKey", gwKey, 16);
    p.putUInt("gwCfgTag", expectedTag);
    if (savedAddr != NODE_ADDR) {
      p.putUShort("nodeAddr", NODE_ADDR);
      gwLastRxCounter = 0;
      p.putUInt("gwRxCtr", 0);
    } else {
      gwLastRxCounter = p.getUInt("gwRxCtr", 0);
    }
  }
  p.end();
}

void saveContactsNVSUnlocked() {
  Preferences p;
  p.begin("rm4_cfg", false);
  p.putUChar("cCount", contactCount);
  if (contactCount > 0) {
    p.putBytes("contacts", contacts, sizeof(Contact) * contactCount);
  }
  p.end();
}

void loadContactsNVS() {
  memset(contacts, 0, sizeof(contacts));
  Preferences p;
  p.begin("rm4_cfg", true);
  contactCount = p.getUChar("cCount", 0);
  if (contactCount > MAX_CONTACTS) contactCount = 0;
  if (contactCount > 0) {
    size_t expected = sizeof(Contact) * contactCount;
    if (p.getBytes("contacts", contacts, expected) != expected) {
      contactCount = 0;
    }
  }
  p.end();
}

int findContactIdx(uint16_t addr) {
  for (uint8_t i = 0; i < contactCount; i++) {
    if (contacts[i].addr == addr) return i;
  }
  return -1;
}

bool getKeyForPeer(uint16_t addr, uint8_t keyOut[16]) {
  if (addr == GATEWAY_ADDR && NODE_ADDR != GATEWAY_ADDR) {
    memcpy(keyOut, gwKey, 16);
    return true;
  }
  int idx = findContactIdx(addr);
  if (idx < 0) return false;
  memcpy(keyOut, contacts[idx].key, 16);
  return true;
}

ReplayResult checkAndUpdateReplayUnlocked(uint16_t src, uint32_t counter,
                                          bool& needSaveGw, uint32_t& newGwCtr,
                                          bool& needSaveContacts, uint32_t& lastKnownCtr) {
  needSaveGw       = false;
  needSaveContacts = false;
  lastKnownCtr     = 0;

  if (src == GATEWAY_ADDR && NODE_ADDR != GATEWAY_ADDR) {
    lastKnownCtr = gwLastRxCounter;
    if (counter < gwLastRxCounter) return REPLAY_OLD;
    if (counter == gwLastRxCounter && gwLastRxCounter > 0) return REPLAY_RETRY;
    gwLastRxCounter = counter;
    needSaveGw      = true;
    newGwCtr        = counter;
    return REPLAY_FRESH;
  }

  int idx = findContactIdx(src);
  if (idx < 0) return REPLAY_OLD;
  lastKnownCtr = contacts[idx].lastRxCounter;
  if (counter < contacts[idx].lastRxCounter) return REPLAY_OLD;
  if (counter == contacts[idx].lastRxCounter && contacts[idx].lastRxCounter > 0) return REPLAY_RETRY;
  contacts[idx].lastRxCounter = counter;
  needSaveContacts = true;
  return REPLAY_FRESH;
}

bool addContactEntry(uint16_t addr, const char* name, const char* passkey, bool emergency) {
  if (addr == 0 || addr == NODE_ADDR || addr == GATEWAY_ADDR || addr == BROADCAST_ADDR) return false;
  if (strlen(passkey) < 10) return false;

  xSemaphoreTake(stateMutex, portMAX_DELAY);
  bool existsOrFull = (findContactIdx(addr) >= 0 || contactCount >= MAX_CONTACTS);
  xSemaphoreGive(stateMutex);
  if (existsOrFull) return false;

  Contact c;
  memset(&c, 0, sizeof(c));
  c.addr = addr;
  strncpy(c.name, name, sizeof(c.name) - 1);
  c.emergency = emergency;
  c.lastRxCounter = 0;

  if (!derivePairKey(passkey, NODE_ADDR, addr, c.key)) return false;

  xSemaphoreTake(stateMutex, portMAX_DELAY);
  if (findContactIdx(addr) >= 0 || contactCount >= MAX_CONTACTS) {
    xSemaphoreGive(stateMutex);
    return false;
  }
  contacts[contactCount++] = c;
  saveContactsNVSUnlocked();
  xSemaphoreGive(stateMutex);
  return true;
}

void deleteContactEntry(uint8_t idx) {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  if (idx < contactCount) {
    for (uint8_t i = idx; i + 1 < contactCount; i++) {
      contacts[i] = contacts[i + 1];
    }
    contactCount--;
    saveContactsNVSUnlocked();
  }
  xSemaphoreGive(stateMutex);
}

bool resetReplayCounterForPeer(uint16_t addr) {
  if (addr == GATEWAY_ADDR && NODE_ADDR != GATEWAY_ADDR) {
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    gwLastRxCounter = 0;
    xSemaphoreGive(stateMutex);
    saveGwRxCounterNVS(0);
    return true;
  }
  bool ok = false;
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  int idx = findContactIdx(addr);
  if (idx >= 0) {
    contacts[idx].lastRxCounter = 0;
    saveContactsNVSUnlocked();
    ok = true;
  }
  xSemaphoreGive(stateMutex);
  return ok;
}

void pushInbox(uint16_t src, uint8_t type, int8_t rssi, const char* msg) {
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  InboxItem& slot = inbox[inboxHead];
  slot.src  = src;
  slot.type = type;
  slot.rssi = rssi;
  strncpy(slot.text, msg, MAX_TEXT_LEN);
  slot.text[MAX_TEXT_LEN] = '\0';
  inboxHead = (inboxHead + 1) % MAX_INBOX;
  if (inboxCount < MAX_INBOX) inboxCount++;
  xSemaphoreGive(stateMutex);
}

// ==================== DUPLICATE CACHE (WITH EXPIRATION) ====================

bool isDuplicatePacket(uint16_t src, uint8_t msgId) {
  uint32_t now   = millis();
  uint32_t ttlMs = getDupExpireMs(currentSF);
  int freeSlot   = -1;

  for (uint8_t i = 0; i < DUP_CACHE_SIZE; i++) {
    if (dupCache[i].used && (now - dupCache[i].seenAtMs >= ttlMs)) {
      dupCache[i].used = false;
    }
    if (dupCache[i].used && dupCache[i].src == src && dupCache[i].msgId == msgId) {
      return true;
    }
    if (!dupCache[i].used && freeSlot < 0) {
      freeSlot = i;
    }
  }

  uint8_t slot = (freeSlot >= 0) ? (uint8_t)freeSlot : dupIdx;
  dupCache[slot].src      = src;
  dupCache[slot].msgId    = msgId;
  dupCache[slot].seenAtMs = now;
  dupCache[slot].used     = true;
  if (freeSlot < 0) dupIdx = (dupIdx + 1) % DUP_CACHE_SIZE;
  return false;
}

// ==================== I2C SCAN & OLED INTERFACING CHECK ====================

bool i2cProbeUnlocked(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

void scanI2CBusUnlocked() {
  i2cFoundCount = 0;
  Serial.println(F("\n[I2C] Scanning SDA=GPIO21, SCL=GPIO22 ..."));
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    if (i2cProbeUnlocked(addr)) {
      if (i2cFoundCount < 12) i2cFoundAddrs[i2cFoundCount++] = addr;
      Serial.printf("  - Found 0x%02X", addr);
      if      (addr == 0x3C || addr == 0x3D) Serial.print(F(" (SSD1306 OLED)"));
      else if (addr == 0x40)                 Serial.print(F(" (INA219 Current Sensor)"));
      else if (addr >= 0x20 && addr <= 0x3F) Serial.print(F(" (PCF8574/PCF8574A Keypad Expander)"));
      Serial.println();
    }
  }
  if (i2cFoundCount == 0) {
    Serial.println(F("  ! INFO: No I2C devices ACKed."));
  }
}

bool initAndCheckOledUnlocked(bool showSplash = true) {
#if !HAS_OLED
  oledReady = false;
  return false;
#else
  if (i2cProbeUnlocked(ADDR_OLED_PRIMARY)) {
    oledAddr = ADDR_OLED_PRIMARY;
  } else if (i2cProbeUnlocked(ADDR_OLED_ALT)) {
    oledAddr = ADDR_OLED_ALT;
  } else {
    oledReady = false;
    Serial.println(F("[OLED] FAIL: No SSD1306 ACK at 0x3C or 0x3D."));
    return false;
  }

  if (!display.begin(SSD1306_SWITCHCAPVCC, oledAddr)) {
    oledReady = false;
    Serial.printf("[OLED] FAIL: display.begin() failed at 0x%02X.\n", oledAddr);
    return false;
  }

  if (!i2cProbeUnlocked(oledAddr)) {
    oledReady = false;
    oledAckFails++;
    Serial.printf("[OLED] FAIL: Lost I2C ACK after begin() at 0x%02X.\n", oledAddr);
    return false;
  }

  oledReady = true;
  oledAwake = true;

  if (showSplash) {
    display.clearDisplay();
    display.drawRect(0, 0, 128, 64, SSD1306_WHITE);
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(12, 8);
    display.println(F("RAKSHAMESH V4"));
    display.setCursor(12, 20);
    display.printf("OLED OK @ 0x%02X", oledAddr);
    display.setCursor(12, 32);
    display.printf("PCF:%s INA:%s", pcfReady ? "OK" : "--", inaReady ? "OK" : "--");
    display.setCursor(12, 44);
    display.printf("LoRa:%s Node:%u", loraReady ? "OK" : "NO", NODE_ADDR);
    display.display();
  }

  Serial.printf("[OLED] PASS: SSD1306 128x64 verified at 0x%02X.\n", oledAddr);
  return true;
#endif
}

bool checkOledHealth() {
#if !HAS_OLED
  return false;
#else
  bool ok = false;
  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(150)) == pdTRUE) {
    if (oledReady) {
      ok = i2cProbeUnlocked(oledAddr);
      if (!ok) {
        oledAckFails++;
        if (initAndCheckOledUnlocked(false)) {
          oledRecoveries++;
          ok = true;
        }
      }
    } else if (i2cProbeUnlocked(ADDR_OLED_PRIMARY) || i2cProbeUnlocked(ADDR_OLED_ALT)) {
      if (initAndCheckOledUnlocked(false)) {
        oledRecoveries++;
        ok = true;
      }
    }
    xSemaphoreGive(i2cMutex);
  }
  return ok;
#endif
}

// ==================== PCF8574 BACKPACK + C4 MATRIX KEYPAD ====================

bool pcfWriteUnlocked(uint8_t val) {
  Wire.beginTransmission(pcfAddr);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

int pcfReadUnlocked() {
  if (Wire.requestFrom(pcfAddr, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

char scanKeypadRaw(uint8_t* outRow = nullptr, uint8_t* outCol = nullptr, uint8_t* outRawByte = nullptr) {
  if (!pcfReady) return 0;
  char found = 0;

  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(150)) == pdTRUE) {
    for (uint8_t r = 0; r < 4 && !found; r++) {
      uint8_t out = (uint8_t)(0xFF & ~(1U << (4 + r)));
      if (!pcfWriteUnlocked(out)) break;
      delayMicroseconds(50);
      int val = pcfReadUnlocked();

      if (val >= 0) {
        for (uint8_t c = 0; c < 3; c++) {
          if (!(val & (1U << c))) {
            found = KEY_MAP[r][c];
            if (outRow)     *outRow     = r + 1;
            if (outCol)     *outCol     = c + 1;
            if (outRawByte) *outRawByte = (uint8_t)val;
            break;
          }
        }
      }
      if (!found && digitalRead(PIN_KEY_C4) == LOW) {
        found = KEY_MAP[r][3];
        if (outRow)     *outRow     = r + 1;
        if (outCol)     *outCol     = 4;
        if (outRawByte) *outRawByte = (val >= 0) ? (uint8_t)val : 0xFF;
      }
    }
    pcfWriteUnlocked(PCF_IDLE_MASK);
    xSemaphoreGive(i2cMutex);
  }
  return found;
}

void oledPower(bool on) {
  if (!oledReady || oledAwake == on) return;
  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    display.ssd1306_command(on ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF);
    oledAwake = on;
    xSemaphoreGive(i2cMutex);
  }
}

void oledShowLines(const String& header,
                   const String& l1 = "",
                   const String& l2 = "",
                   const String& l3 = "",
                   const String& l4 = "",
                   const String& footer = "") {
  if (!oledReady || !oledAwake || powerMode == MODE_STANDBY) return;
  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println(header.substring(0, 21));
    display.drawFastHLine(0, 9, 128, SSD1306_WHITE);

    display.setCursor(0, 13);
    display.println(l1.substring(0, 21));
    display.println(l2.substring(0, 21));
    display.println(l3.substring(0, 21));
    display.println(l4.substring(0, 21));

    if (footer.length() > 0) {
      display.drawFastHLine(0, 53, 128, SSD1306_WHITE);
      display.setCursor(0, 56);
      display.print(footer.substring(0, 21));
    }
    display.display();
    xSemaphoreGive(i2cMutex);
  }
}

// ==================== BATTERY & DEEP SLEEP ====================

uint8_t estimate18650Pct(uint16_t mv) {
  if (mv >= 4180) return 100;
  if (mv <= 3200) return 0;
  return (uint8_t)(((uint32_t)(mv - 3200) * 100) / (4180 - 3200));
}

void readBatteryTelemetry() {
#if !HAS_INA219
  return;
#else
  if (!inaReady) return;
  float busV = 0.0f, curMa = 0.0f;
  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    busV  = ina219.getBusVoltage_V();
    curMa = ina219.getCurrent_mA();
    xSemaphoreGive(i2cMutex);
  }
  uint16_t mv = (busV > 0.0f) ? (uint16_t)(busV * 1000.0f) : 0;
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  batMv  = mv;
  batMa  = (int16_t)curMa;
  batPct = estimate18650Pct(mv);
  xSemaphoreGive(stateMutex);
#endif
}

void enterDeepSleepNow(uint32_t seconds, bool radioAlreadySleeping) {
  if (!radioAlreadySleeping) {
    powerMode = MODE_DEEP;
    uint32_t maxWaitMs = getAckTimeoutMs(currentSF) + 1500;
    uint32_t t0 = millis();
    while (!radioSleepReady && (millis() - t0 < maxWaitMs)) {
      vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (!radioSleepReady && loraReady) {
      if (xSemaphoreTake(radioMutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
        radio.sleep();
        xSemaphoreGive(radioMutex);
      }
    }
  }

  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    if (oledReady) display.ssd1306_command(SSD1306_DISPLAYOFF);
    if (inaReady)  ina219.powerSave(true);
    if (pcfReady)  pcfWriteUnlocked(PCF_IDLE_MASK);
    xSemaphoreGive(i2cMutex);
  }

  digitalWrite(PIN_BUZZER, LOW);

  rtc_gpio_init((gpio_num_t)PIN_GPS_SW);
  rtc_gpio_set_direction((gpio_num_t)PIN_GPS_SW, RTC_GPIO_MODE_OUTPUT_ONLY);
  rtc_gpio_set_level((gpio_num_t)PIN_GPS_SW, 1);
  rtc_gpio_hold_en((gpio_num_t)PIN_GPS_SW);

  rtc_gpio_pullup_en((gpio_num_t)PIN_KEY_C4);
  rtc_gpio_pulldown_dis((gpio_num_t)PIN_KEY_C4);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)PIN_KEY_C4, 0);
  esp_sleep_enable_timer_wakeup((uint64_t)seconds * 1000000ULL);
  esp_deep_sleep_start();
}

// ==================== RADIO LAYER ====================

void IRAM_ATTR onLoraDio0() {
  if (!loraTransmitting) {
    loraIrqFlag = true;
  }
}

bool initRadio() {
  SPI.begin(PIN_LORA_SCK, PIN_LORA_MISO, PIN_LORA_MOSI, PIN_LORA_NSS);
  int st = RADIOLIB_ERR_UNKNOWN;

#if defined(RADIOLIB_VERSION_MAJOR) && (RADIOLIB_VERSION_MAJOR >= 8)
  ConfigLoRa_t cfg;
  cfg.frequency       = LORA_FREQ_HZ;
  cfg.bandwidth       = LORA_BW_HZ;
  cfg.spreadingFactor = LORA_HOME_SF;
  cfg.codingRate      = LORA_CR;
  cfg.syncWord        = LORA_SYNC_WORD;
  cfg.power           = LORA_TX_POWER_DBM;
  cfg.preambleLength  = LORA_PREAMBLE_NORM;
  radio.gain          = 0;
  st = radio.begin(cfg);
#else
  st = radio.begin(
    LORA_FREQ_MHZ,
    LORA_BW_KHZ,
    LORA_HOME_SF,
    LORA_CR,
    LORA_SYNC_WORD,
    LORA_TX_POWER_DBM,
    LORA_PREAMBLE_NORM,
    0
  );
#endif

  if (st != RADIOLIB_ERR_NONE) {
    Serial.printf("[LoRa] FAIL: SX1278 init error %d\n", st);
    return false;
  }

  radio.setCRC(true);
  radio.explicitHeader();

#if defined(RADIOLIB_VERSION_MAJOR) && (RADIOLIB_VERSION_MAJOR >= 8)
  radio.setDio0Action(onLoraDio0, RISING);
#else
  radio.setPacketReceivedAction(onLoraDio0);
#endif

  radio.startReceive();
  Serial.println(F("[LoRa] PASS: SX1278 433.0 MHz SF9 BW125 ready."));
  return true;
}

bool radioTransmitWithCAD(const uint8_t* data, size_t len, bool sosPreamble) {
  if (!loraReady) return false;
  xSemaphoreTake(radioMutex, portMAX_DELAY);
  loraTransmitting = true;

  for (uint8_t attempt = 0; attempt < 6; attempt++) {
    int cad = radio.scanChannel();
    if (cad == RADIOLIB_CHANNEL_FREE) break;
    vTaskDelay(pdMS_TO_TICKS(50 + random(0, 201)));
  }

  if (sosPreamble && LORA_PREAMBLE_SOS != LORA_PREAMBLE_NORM) {
    radio.setPreambleLength(LORA_PREAMBLE_SOS);
  }
  int st = radio.transmit(const_cast<uint8_t*>(data), len);
  if (sosPreamble && LORA_PREAMBLE_SOS != LORA_PREAMBLE_NORM) {
    radio.setPreambleLength(LORA_PREAMBLE_NORM);
  }

  loraIrqFlag      = false;
  loraTransmitting = false;
  radio.startReceive();
  xSemaphoreGive(radioMutex);

  if (st == RADIOLIB_ERR_NONE) {
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    txPackets++;
    xSemaphoreGive(stateMutex);
    return true;
  }
  return false;
}

bool enqueueTx(const TxRequest& req, bool front = false) {
  if (!txQueue) return false;
  return (front ? xQueueSendToFront(txQueue, &req, pdMS_TO_TICKS(100))
                : xQueueSend(txQueue, &req, pdMS_TO_TICKS(100))) == pdTRUE;
}

void queueBeacon(PowerMode reportMode) {
  if (NODE_ADDR == GATEWAY_ADDR) return;

  BeaconPayload bp;
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  bp.latE6      = gpsHasFix ? gpsLatE6 : (rtcHasFix ? rtcLastLatE6 : 0);
  bp.lonE6      = gpsHasFix ? gpsLonE6 : (rtcHasFix ? rtcLastLonE6 : 0);
  bp.batPct     = batPct;
  bp.vbat_mV    = batMv;
  bp.current_mA = batMa;
  bp.rssi       = lastRssi;
  bp.snr        = lastSnr;
  bp.sats       = gpsHasFix ? gpsSats : 0;
  bp.mode       = (uint8_t)reportMode;
  bp.uptimeSec  = millis() / 1000;
  xSemaphoreGive(stateMutex);

  TxRequest req;
  memset(&req, 0, sizeof(req));
  req.dst        = GATEWAY_ADDR;
  req.type       = PKT_BEACON;
  req.ttl        = DEFAULT_TTL;
  req.payloadLen = sizeof(BeaconPayload);
  memcpy(req.payload, &bp, sizeof(BeaconPayload));
  enqueueTx(req);
}

void queueSosBurst() {
  SosPayload sp;
  uint16_t targets[MAX_CONTACTS + 1];
  uint8_t  targetCount = 0;

  xSemaphoreTake(stateMutex, portMAX_DELAY);
  bool liveFix = gpsHasFix;
  bool anyFix  = liveFix || rtcHasFix;
  sp.latE6     = liveFix ? gpsLatE6 : (rtcHasFix ? rtcLastLatE6 : 0);
  sp.lonE6     = liveFix ? gpsLonE6 : (rtcHasFix ? rtcLastLonE6 : 0);
  sp.batPct    = batPct;
  sp.sosFlags  = (anyFix ? 0x01 : 0x00) | (liveFix ? 0x02 : 0x00);

  for (uint8_t i = 0; i < contactCount; i++) {
    if (contacts[i].emergency) targets[targetCount++] = contacts[i].addr;
  }
  if (NODE_ADDR != GATEWAY_ADDR) {
    targets[targetCount++] = GATEWAY_ADDR;
  }
  xSemaphoreGive(stateMutex);

  for (uint8_t i = 0; i < targetCount; i++) {
    TxRequest req;
    memset(&req, 0, sizeof(req));
    req.dst            = targets[i];
    req.type           = PKT_SOS;
    req.ttl            = SOS_TTL;
    req.flags          = FLAG_ACK_REQ;
    req.payloadLen     = sizeof(SosPayload);
    memcpy(req.payload, &sp, sizeof(SosPayload));
    req.expectAck      = (targets[i] == GATEWAY_ADDR);
    req.useSosPreamble = true;
    Serial.printf("[SOS] Queuing SOS to dst=%u (ttl=%u)\n", req.dst, req.ttl);
    enqueueTx(req, true);
  }
}

// ==================== RADIO TASK ====================

static const uint8_t MAX_PENDING_RELAYS = 6;
RelayPacket relayQueue[MAX_PENDING_RELAYS];
bool        relayUsed[MAX_PENDING_RELAYS] = {false};

bool     waitingAck     = false;
uint16_t ackWaitPeer    = 0;
uint8_t  ackWaitMsgId   = 0;
uint8_t  ackWaitType    = 0;
uint32_t ackWaitToken   = 0;
uint8_t  ackRetriesLeft = 0;
uint32_t ackDeadlineMs  = 0;
uint8_t  ackWireCopy[MAX_WIRE_PACKET];
size_t   ackWireLen     = 0;
bool     ackSosPreamble = false;

void scheduleRelay(const uint8_t* raw, size_t len) {
  for (uint8_t i = 0; i < MAX_PENDING_RELAYS; i++) {
    if (!relayUsed[i]) {
      memcpy(relayQueue[i].raw, raw, len);
      relayQueue[i].len      = len;
      relayQueue[i].sendAtMs = millis() + 20 + random(0, 181);
      relayUsed[i]           = true;
      return;
    }
  }
}

void sendAckForHeader(const PacketHeader& decHdr, int8_t snrQ4) {
  if ((decHdr.flags & FLAG_ACK_REQ) && decHdr.type != PKT_ACK) {
    AckPayload ap = { decHdr.msgId, 0 };
    TxRequest ackReq;
    memset(&ackReq, 0, sizeof(ackReq));
    ackReq.dst        = decHdr.src;
    ackReq.type       = PKT_ACK;
    ackReq.ttl        = DEFAULT_TTL;
    ackReq.linkSnrQ4  = snrQ4;
    ackReq.payloadLen = sizeof(AckPayload);
    memcpy(ackReq.payload, &ap, sizeof(AckPayload));
    enqueueTx(ackReq, true);
  }
}

void handleReceivedRaw(const uint8_t* raw, size_t len, float rssiF, float snrF) {
  if (!verifyNetTag(raw, len)) return;

  PacketHeader hdr;
  memcpy(&hdr, raw, sizeof(PacketHeader));
  if (hdr.src == NODE_ADDR) return;
  if (isDuplicatePacket(hdr.src, hdr.msgId)) return;

  int8_t rssi  = (int8_t)constrain((int)rssiF, -128, 0);
  int8_t snrQ4 = (int8_t)constrain((int)roundf(snrF * 4.0f), -128, 127);

  xSemaphoreTake(stateMutex, portMAX_DELAY);
  rxPackets++;
  lastRssi = rssi;
  lastSnr  = (int8_t)constrain((int)roundf(snrF), -128, 127);
  if (hdr.src == GATEWAY_ADDR) lastGwContactMs = millis();
  xSemaphoreGive(stateMutex);

  if (hdr.dst == NODE_ADDR) {
    uint8_t peerKey[16];
    bool hasKey = false;
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    hasKey = getKeyForPeer(hdr.src, peerKey);
    xSemaphoreGive(stateMutex);

    if (!hasKey) {
      Serial.printf("[RX] Unknown peer %u (msgId=%u)\n", hdr.src, hdr.msgId);
      return;
    }

    uint8_t plain[MAX_PAYLOAD_LEN + 1];
    PacketHeader decHdr;
    if (!decryptPacket(peerKey, raw, len, decHdr, plain)) {
      Serial.printf("[RX] Decrypt FAIL from node %u\n", hdr.src);
      return;
    }

    ReplayResult replay   = REPLAY_OLD;
    bool needSaveGw       = false;
    bool needSaveContacts = false;
    uint32_t newGwCtr     = 0;
    uint32_t lastKnownCtr = 0;

    xSemaphoreTake(stateMutex, portMAX_DELAY);
    replay = checkAndUpdateReplayUnlocked(decHdr.src, decHdr.counter,
                                          needSaveGw, newGwCtr, needSaveContacts, lastKnownCtr);
    if (needSaveContacts) {
      saveContactsNVSUnlocked();
    }
    xSemaphoreGive(stateMutex);

    if (needSaveGw) {
      saveGwRxCounterNVS(newGwCtr);
    }

    if (replay == REPLAY_FRESH) {
      plain[decHdr.len] = '\0';

      if (decHdr.type == PKT_ACK && decHdr.len >= sizeof(AckPayload)) {
        AckPayload ap;
        memcpy(&ap, plain, sizeof(AckPayload));
        Serial.printf("[RX] ACK from node %u (ackedMsgId=%u RSSI=%d SNR=%.1f)\n",
                      decHdr.src, ap.ackedMsgId, rssi, snrF);
        if (waitingAck && decHdr.src == ackWaitPeer && ap.ackedMsgId == ackWaitMsgId) {
          waitingAck        = false;
          lastDeliveryToken = ackWaitToken;
          lastDelivery      = DELIV_ACKED;
          triggerBuzzer(BUZZ_ACK);
          Serial.printf("[TX] DELIVERED to node %u (msgId=%u)\n", decHdr.src, ap.ackedMsgId);
        }
        if (decHdr.src == GATEWAY_ADDR && sosActive && sosMsgIdValid && ap.ackedMsgId == sosMsgId) {
          sosAckedByGw  = true;
          sosActive     = false;
          sosMsgIdValid = false;
          triggerBuzzer(BUZZ_ACK);
          Serial.println(F("[SOS] HELP ACKNOWLEDGED BY GATEWAY"));
        }
      } else if (decHdr.type == PKT_TEXT) {
        pushInbox(decHdr.src, PKT_TEXT, rssi, (const char*)plain);
        triggerBuzzer(BUZZ_MSG);
        Serial.printf("[RX] TEXT from %u (RSSI=%d SNR=%.1f): %s\n",
                      decHdr.src, rssi, snrF, (const char*)plain);
      } else if (decHdr.type == PKT_CANNED && decHdr.len >= 1) {
        uint8_t cid = plain[0];
        const char* txt = (cid < 4) ? CANNED_MSGS[cid] : "canned";
        pushInbox(decHdr.src, PKT_CANNED, rssi, txt);
        triggerBuzzer(BUZZ_MSG);
        Serial.printf("[RX] CANNED from %u (RSSI=%d): %s\n", decHdr.src, rssi, txt);
      } else if (decHdr.type == PKT_PING) {
        triggerBuzzer(BUZZ_CLICK);
        Serial.printf("[RX] PING from %u (RSSI=%d SNR=%.1f)\n", decHdr.src, rssi, snrF);
      } else if (decHdr.type == PKT_SOS && decHdr.len >= sizeof(SosPayload)) {
        SosPayload sp;
        memcpy(&sp, plain, sizeof(SosPayload));
        bool liveFix = (sp.sosFlags & 0x02) != 0;
        bool anyFix  = (sp.sosFlags & 0x01) != 0;
        char buf[MAX_TEXT_LEN + 1];
        snprintf(buf, sizeof(buf), "SOS %.5f,%.5f B:%u%%",
                 sp.latE6 / 1e6, sp.lonE6 / 1e6, sp.batPct);
        pushInbox(decHdr.src, PKT_SOS, rssi, buf);
        triggerBuzzer(BUZZ_SOS);
        Serial.printf("[RX] !!! SOS from %u lat=%.5f lon=%.5f bat=%u%% fix=%s RSSI=%d\n",
                      decHdr.src, sp.latE6 / 1e6, sp.lonE6 / 1e6, sp.batPct,
                      liveFix ? "LIVE" : (anyFix ? "CACHED" : "NONE"), rssi);
      } else if (decHdr.type == PKT_BEACON && decHdr.len >= sizeof(BeaconPayload)) {
        BeaconPayload bp;
        memcpy(&bp, plain, sizeof(BeaconPayload));
        Serial.printf("[RX] BEACON from %u lat=%.5f lon=%.5f bat=%u%% (%umV %dmA) sats=%u mode=%u RSSI=%d\n",
                      decHdr.src, bp.latE6 / 1e6, bp.lonE6 / 1e6,
                      bp.batPct, bp.vbat_mV, bp.current_mA, bp.sats, bp.mode, rssi);
      }

      sendAckForHeader(decHdr, snrQ4);
    } else if (replay == REPLAY_RETRY) {
      Serial.printf("[RX] Retry from %u (msgId=%u ctr=%lu) -> re-ACK\n",
                    decHdr.src, decHdr.msgId, (unsigned long)decHdr.counter);
      sendAckForHeader(decHdr, snrQ4);
    } else {
      Serial.printf("[RX] Replay drop from %u (got=%lu <= last=%lu) - run RESETCTR %u if reflashed\n",
                    decHdr.src, (unsigned long)decHdr.counter, (unsigned long)lastKnownCtr, decHdr.src);
    }
    return;
  }

  if (hdr.ttl > 1 && powerMode != MODE_DEEP) {
    uint8_t fwd[MAX_WIRE_PACKET];
    memcpy(fwd, raw, len);
    fwd[5] = hdr.ttl - 1;
    size_t netCovered = len - NET_TAG_LEN;
    computeNetTag(fwd, netCovered, fwd + netCovered);
    scheduleRelay(fwd, len);
    Serial.printf("[RELAY] Scheduled src=%u -> dst=%u msgId=%u ttl=%u\n",
                  hdr.src, hdr.dst, hdr.msgId, hdr.ttl - 1);
  }
}

void processTxRequest(const TxRequest& req, uint8_t* txBuf, bool allowAckTracking) {
  uint8_t peerKey[16];
  bool hasKey = false;
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  hasKey = getKeyForPeer(req.dst, peerKey);
  xSemaphoreGive(stateMutex);

  if (!hasKey) {
    Serial.printf("[TX] FAIL: No key for dst=%u (use ADDCONTACT first)\n", req.dst);
    if (allowAckTracking && req.expectAck) {
      lastDeliveryToken = req.txToken;
      lastDelivery      = DELIV_FAILED;
    }
    return;
  }

  PacketHeader hdr;
  hdr.dst     = req.dst;
  hdr.src     = NODE_ADDR;
  hdr.msgId   = rtcMsgId++;
  hdr.ttl     = req.ttl;
  hdr.type    = req.type;
  hdr.flags   = req.flags;
  hdr.link    = req.linkSnrQ4;
  hdr.counter = nextTxCounter();
  hdr.len     = req.payloadLen;

  if (hdr.type == PKT_SOS && hdr.dst == GATEWAY_ADDR) {
    sosMsgId      = hdr.msgId;
    sosMsgIdValid = true;
  }

  size_t wireLen = 0;
  if (encryptPacket(peerKey, hdr, req.payload, txBuf, wireLen)) {
    isDuplicatePacket(hdr.src, hdr.msgId);
    bool ok = radioTransmitWithCAD(txBuf, wireLen, req.useSosPreamble);
    if (allowAckTracking && req.expectAck) {
      if (ok) {
        if (waitingAck && req.type == PKT_SOS && ackWaitType != PKT_SOS) {
          lastDeliveryToken = ackWaitToken;
          lastDelivery      = DELIV_FAILED;
        }
        lastDeliveryToken = req.txToken;
        lastDelivery      = DELIV_SENT;
        waitingAck        = true;
        ackWaitPeer       = hdr.dst;
        ackWaitMsgId      = hdr.msgId;
        ackWaitType       = hdr.type;
        ackWaitToken      = req.txToken;
        ackRetriesLeft    = ACK_MAX_RETRIES;
        ackWireLen        = wireLen;
        ackSosPreamble    = req.useSosPreamble;
        memcpy(ackWireCopy, txBuf, wireLen);
        ackDeadlineMs     = millis() + getAckTimeoutMs(currentSF) + random(0, 501);
      } else {
        Serial.printf("[TX] Radio TX failed for dst=%u\n", hdr.dst);
        lastDeliveryToken = req.txToken;
        lastDelivery      = DELIV_FAILED;
      }
    }
  } else if (allowAckTracking && req.expectAck) {
    lastDeliveryToken = req.txToken;
    lastDelivery      = DELIV_FAILED;
  }
}

bool flushDueRelays() {
  uint32_t now = millis();
  bool anyPending = false;
  for (uint8_t i = 0; i < MAX_PENDING_RELAYS; i++) {
    if (relayUsed[i]) {
      if ((int32_t)(now - relayQueue[i].sendAtMs) >= 0) {
        if (radioTransmitWithCAD(relayQueue[i].raw, relayQueue[i].len, false)) {
          xSemaphoreTake(stateMutex, portMAX_DELAY);
          fwdPackets++;
          xSemaphoreGive(stateMutex);
        }
        relayUsed[i] = false;
      } else {
        anyPending = true;
      }
    }
  }
  return anyPending;
}

void radioTask(void* pvParameters) {
  uint8_t rxBuf[MAX_WIRE_PACKET];
  uint8_t txBuf[MAX_WIRE_PACKET];
  TxRequest req;

  while (true) {
    if (powerMode == MODE_DEEP) {
      if (loraReady) {
        xSemaphoreTake(radioMutex, portMAX_DELAY);
        radio.sleep();
        xSemaphoreGive(radioMutex);
      }
      radioSleepReady = true;
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    if (requestedSF != currentSF && loraReady) {
      xSemaphoreTake(radioMutex, portMAX_DELAY);
      loraTransmitting = true;
      radio.setSpreadingFactor(requestedSF);
      currentSF        = requestedSF;
      loraIrqFlag      = false;
      loraTransmitting = false;
      radio.startReceive();
      xSemaphoreGive(radioMutex);
      Serial.printf("[LoRa] Spreading Factor set to SF%u\n", currentSF);
    }

    if (loraIrqFlag) {
      loraIrqFlag = false;
      int    st     = RADIOLIB_ERR_UNKNOWN;
      size_t pktLen = 0;
      float  rssi   = 0.0f;
      float  snr    = 0.0f;

      xSemaphoreTake(radioMutex, portMAX_DELAY);
      pktLen = radio.getPacketLength();
      if (pktLen > 0 && pktLen <= MAX_WIRE_PACKET) {
        st   = radio.readData(rxBuf, pktLen);
        rssi = radio.getRSSI();
        snr  = radio.getSNR();
      }
      radio.startReceive();
      xSemaphoreGive(radioMutex);

      if (st == RADIOLIB_ERR_NONE && pktLen > 0) {
        handleReceivedRaw(rxBuf, pktLen, rssi, snr);
      }
    }

    flushDueRelays();

    uint32_t now = millis();
    if (waitingAck && (int32_t)(now - ackDeadlineMs) >= 0) {
      if (ackRetriesLeft > 0) {
        ackRetriesLeft--;
        Serial.printf("[TX] Retry -> node %u (msgId=%u, left=%u)\n",
                      ackWaitPeer, ackWaitMsgId, ackRetriesLeft);
        radioTransmitWithCAD(ackWireCopy, ackWireLen, ackSosPreamble);
        ackDeadlineMs = millis() + getAckTimeoutMs(currentSF) + random(0, 501);
      } else {
        Serial.printf("[TX] ACK TIMEOUT for node %u (msgId=%u)\n", ackWaitPeer, ackWaitMsgId);
        waitingAck        = false;
        lastDeliveryToken = ackWaitToken;
        lastDelivery      = DELIV_FAILED;
      }
    }

    if (xQueuePeek(txQueue, &req, 0) == pdTRUE) {
      bool canSend = !waitingAck ||
                     (req.type == PKT_ACK) ||
                     (req.type == PKT_SOS && !req.expectAck) ||
                     (req.type == PKT_SOS && ackWaitType != PKT_SOS);
      if (canSend) {
        xQueueReceive(txQueue, &req, 0);
        processTxRequest(req, txBuf, true);
      }
    }

    if (sosActive && !sosAckedByGw &&
        !(waitingAck && ackWaitType == PKT_SOS) &&
        (millis() - lastSosSendMs >= SOS_REPEAT_MS)) {
      lastSosSendMs = millis();
      queueSosBurst();
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ==================== GPS TASK ====================

void gpsTask(void* pvParameters) {
  while (true) {
    while (GPSserial.available() > 0) {
      gps.encode(GPSserial.read());
      gpsCharsRx++;
    }
    if (gps.location.isValid() && gps.location.age() < 5000) {
      int32_t lat = (int32_t)round(gps.location.lat() * 1e6);
      int32_t lon = (int32_t)round(gps.location.lng() * 1e6);
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      gpsLatE6     = lat;
      gpsLonE6     = lon;
      gpsHasFix    = true;
      gpsSats      = (uint8_t)gps.satellites.value();
      gpsLastFixMs = millis();
      xSemaphoreGive(stateMutex);

      rtcLastLatE6 = lat;
      rtcLastLonE6 = lon;
      rtcHasFix    = true;

      if (!firstGpsFixBeaconSent && NODE_ADDR != GATEWAY_ADDR) {
        firstGpsFixBeaconSent = true;
        queueBeacon(powerMode);
        Serial.println(F("[GPS] First fix acquired -> Beacon queued for map"));
      }
    } else {
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      if (gpsHasFix && (millis() - gpsLastFixMs > GPS_STALE_TIMEOUT_MS)) {
        gpsHasFix = false;
      }
      if (gps.satellites.isUpdated()) {
        gpsSats = (uint8_t)gps.satellites.value();
      }
      xSemaphoreGive(stateMutex);
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ==================== SERIAL MONITOR TX/RX & DIAGNOSTICS ====================

void printSerialHelp() {
  Serial.println(F("Commands:"));
  Serial.println(F("  MSG <dst> <text>                        - Send encrypted text"));
  Serial.println(F("  CANNED <dst> <0-3>                      - 0:water 1:injured 2:safe 3:coming"));
  Serial.println(F("  PING <dst>                              - Send encrypted ping"));
  Serial.println(F("  ADDCONTACT <addr> <name> <pass10+> [0|1]- Add contact (1=emergency)"));
  Serial.println(F("  CONTACTS                                - List saved contacts & counters"));
  Serial.println(F("  RESETCTR <addr>                         - Reset replay counter for node"));
  Serial.println(F("  SF <7|9|10|12>                          - Set spreading factor"));
  Serial.println(F("  BEACON | SOS | STOP | STATUS | OLED | I2C | HELP"));
}

void handleSerialDiagnostics() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (!cmd.length()) return;

  String upper = cmd;
  upper.toUpperCase();

  if (upper == "HELP" || upper == "?") {
    printSerialHelp();
  } else if (upper.startsWith("MSG ")) {
    int s1 = cmd.indexOf(' ');
    int s2 = cmd.indexOf(' ', s1 + 1);
    if (s1 < 0 || s2 < 0) { Serial.println(F("Usage: MSG <dst> <text>")); return; }
    long rawDst = cmd.substring(s1 + 1, s2).toInt();
    String body = cmd.substring(s2 + 1);
    body.trim();
    if (!body.length() || rawDst < 1 || rawDst > 65534 || rawDst == NODE_ADDR) {
      Serial.println(F("Invalid dst or empty message."));
      return;
    }
    TxRequest req;
    memset(&req, 0, sizeof(req));
    req.dst        = (uint16_t)rawDst;
    req.type       = PKT_TEXT;
    req.ttl        = DEFAULT_TTL;
    req.flags      = FLAG_ACK_REQ;
    req.payloadLen = (uint8_t)min((size_t)MAX_TEXT_LEN, (size_t)body.length());
    memcpy(req.payload, body.c_str(), req.payloadLen);
    req.expectAck  = true;
    req.txToken    = ++nextTxToken;
    enqueueTx(req);
    Serial.printf("[TX] Queued MSG -> %u: %s\n", req.dst, body.c_str());
  } else if (upper.startsWith("CANNED ")) {
    int s1 = cmd.indexOf(' ');
    int s2 = cmd.indexOf(' ', s1 + 1);
    if (s1 < 0 || s2 < 0) { Serial.println(F("Usage: CANNED <dst> <0-3>")); return; }
    long rawDst = cmd.substring(s1 + 1, s2).toInt();
    int  cid    = cmd.substring(s2 + 1).toInt();
    if (cid < 0 || cid > 3 || rawDst < 1 || rawDst > 65534 || rawDst == NODE_ADDR) {
      Serial.println(F("Invalid dst or cid (0-3)."));
      return;
    }
    TxRequest req;
    memset(&req, 0, sizeof(req));
    req.dst        = (uint16_t)rawDst;
    req.type       = PKT_CANNED;
    req.ttl        = DEFAULT_TTL;
    req.flags      = FLAG_ACK_REQ;
    req.payload[0] = (uint8_t)cid;
    req.payloadLen = 1;
    req.expectAck  = true;
    req.txToken    = ++nextTxToken;
    enqueueTx(req);
    Serial.printf("[TX] Queued CANNED(%d: %s) -> %u\n", cid, CANNED_MSGS[cid], req.dst);
  } else if (upper.startsWith("PING ")) {
    long rawDst = cmd.substring(5).toInt();
    if (rawDst < 1 || rawDst > 65534 || rawDst == NODE_ADDR) {
      Serial.println(F("Usage: PING <dst>"));
      return;
    }
    TxRequest req;
    memset(&req, 0, sizeof(req));
    req.dst       = (uint16_t)rawDst;
    req.type      = PKT_PING;
    req.ttl       = DEFAULT_TTL;
    req.flags     = FLAG_ACK_REQ;
    req.expectAck = true;
    req.txToken   = ++nextTxToken;
    enqueueTx(req);
    Serial.printf("[TX] Queued PING -> %u\n", req.dst);
  } else if (upper.startsWith("ADDCONTACT ")) {
    int s1 = cmd.indexOf(' ');
    int s2 = cmd.indexOf(' ', s1 + 1);
    int s3 = cmd.indexOf(' ', s2 + 1);
    if (s1 < 0 || s2 < 0 || s3 < 0) {
      Serial.println(F("Usage: ADDCONTACT <addr> <name> <passkey10+> [0|1]"));
      return;
    }
    int s4 = cmd.indexOf(' ', s3 + 1);
    long rawDst = cmd.substring(s1 + 1, s2).toInt();
    String name = cmd.substring(s2 + 1, s3);
    String pass = (s4 > 0) ? cmd.substring(s3 + 1, s4) : cmd.substring(s3 + 1);
    bool emerg  = (s4 > 0) ? (cmd.substring(s4 + 1).toInt() != 0) : false;
    name.trim();
    pass.trim();
    if (rawDst < 2 || rawDst > 65534 || rawDst == NODE_ADDR) {
      Serial.println(F("Invalid addr (2-65534, != self)."));
      return;
    }
    if (addContactEntry((uint16_t)rawDst, name.c_str(), pass.c_str(), emerg)) {
      Serial.printf("[CFG] Added contact %s (%ld) emerg=%d\n", name.c_str(), rawDst, emerg ? 1 : 0);
    } else {
      Serial.println(F("[CFG] Add failed (duplicate, full, or passkey < 10 chars)."));
    }
  } else if (upper == "CONTACTS") {
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    if (NODE_ADDR != GATEWAY_ADDR) {
      Serial.printf("  Gateway (1) lastRxCtr=%lu\n", (unsigned long)gwLastRxCounter);
    }
    for (uint8_t i = 0; i < contactCount; i++) {
      Serial.printf("  [%u] %s (%u) emerg=%d lastRxCtr=%lu\n",
                    i, contacts[i].name, contacts[i].addr,
                    contacts[i].emergency ? 1 : 0,
                    (unsigned long)contacts[i].lastRxCounter);
    }
    xSemaphoreGive(stateMutex);
  } else if (upper.startsWith("RESETCTR ")) {
    long rawDst = cmd.substring(9).toInt();
    if (rawDst >= 1 && rawDst <= 65534 && resetReplayCounterForPeer((uint16_t)rawDst)) {
      Serial.printf("[CFG] Replay counter reset for node %ld\n", rawDst);
    } else {
      Serial.println(F("[CFG] Node not found in contacts/gateway."));
    }
  } else if (upper.startsWith("SF ")) {
    int sf = cmd.substring(3).toInt();
    if (sf == 7 || sf == 9 || sf == 10 || sf == 12) {
      requestedSF = (uint8_t)sf;
    } else {
      Serial.println(F("Usage: SF <7|9|10|12>"));
    }
  } else if (upper == "OLED") {
    bool ok = checkOledHealth();
    if (ok) {
      oledPower(true);
      oledShowLines("OLED SERIAL TEST",
                    "Addr : 0x" + String(oledAddr, HEX),
                    "Fails: " + String(oledAckFails),
                    "Recov: " + String(oledRecoveries),
                    "Interface: PASS",
                    "I2C SDA=21 SCL=22");
    }
    Serial.printf("[OLED] Check=%s Addr=0x%02X Fails=%lu Recoveries=%lu\n",
                  ok ? "PASS" : "FAIL", oledAddr,
                  (unsigned long)oledAckFails, (unsigned long)oledRecoveries);
  } else if (upper == "I2C" || upper == "CHECK") {
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
      scanI2CBusUnlocked();
      xSemaphoreGive(i2cMutex);
    }
    Serial.printf("HW -> OLED:%s(0x%02X) PCF:%s(0x%02X) INA:%s LoRa:%s GPS_bytes:%lu C4_GPIO32:%d\n",
                  oledReady ? "OK" : "NO", oledAddr,
                  pcfReady  ? "OK" : "NO", pcfAddr,
                  inaReady  ? "OK" : "NO",
                  loraReady ? "OK" : "NO",
                  (unsigned long)gpsCharsRx,
                  digitalRead(PIN_KEY_C4));
  } else if (upper == "STATUS") {
    Serial.printf("NODE=%u BAT=%u%%(%umV %dmA) GPS=%d(%u sats) SF=%u RX=%lu TX=%lu FWD=%lu RSSI=%d SNR=%d\n",
                  NODE_ADDR, batPct, batMv, batMa, gpsHasFix, gpsSats, currentSF,
                  (unsigned long)rxPackets, (unsigned long)txPackets, (unsigned long)fwdPackets,
                  lastRssi, lastSnr);
  } else if (upper == "BEACON") {
    if (NODE_ADDR == GATEWAY_ADDR) {
      Serial.println(F("This node IS the Gateway (addr 1); beacon skipped."));
    } else {
      queueBeacon(powerMode);
      Serial.println(F("Beacon queued."));
    }
  } else if (upper == "SOS") {
    sosMsgIdValid = false;
    sosAckedByGw  = false;
    sosActive     = true;
    lastSosSendMs = millis();
    queueSosBurst();
    Serial.println(F("SOS burst queued."));
  } else if (upper == "STOP") {
    sosActive     = false;
    sosMsgIdValid = false;
    Serial.println(F("SOS stopped."));
  } else {
    Serial.println(F("Unknown command. Type HELP for list."));
  }
}

void powerTask(void* pvParameters) {
  uint32_t lastBatReadMs   = 0;
  uint32_t lastOledCheckMs = 0;
  uint32_t nextBeaconMs    = millis() + 15000UL;

  while (true) {
    uint32_t now = millis();
    handleSerialDiagnostics();

    if (now - lastBatReadMs >= 5000UL) {
      lastBatReadMs = now;
      if (inaReady) readBatteryTelemetry();
    }

    if (now - lastOledCheckMs >= OLED_HEALTH_CHECK_MS) {
      lastOledCheckMs = now;
      if (powerMode == MODE_ACTIVE && oledReady) {
        checkOledHealth();
      }
    }

    if (NODE_ADDR != GATEWAY_ADDR && (int32_t)(millis() - nextBeaconMs) >= 0) {
      queueBeacon(powerMode);
      nextBeaconMs = millis() + (BEACON_INTERVAL_S * 1000UL) + (uint32_t)random(0, 10000);
    }

    {
      uint32_t last = lastUserActivityMs;
      uint32_t idle = millis() - last;
      if (powerMode == MODE_ACTIVE && oledReady && oledAwake && !sosActive && (idle > OLED_DIM_TIMEOUT_MS)) {
        oledPower(false);
      }
    }

    if (requestDeepSleep) {
      requestDeepSleep = false;
      enterDeepSleepNow(BEACON_INTERVAL_S + random(0, 30), false);
    }

    {
      uint32_t last = lastUserActivityMs;
      uint32_t idle = millis() - last;
      if (wokeFromExt0 && !sosActive && (idle > EXT0_WAKE_STAY_MS)) {
        enterDeepSleepNow(BEACON_INTERVAL_S + random(0, 30), false);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ==================== KEYPAD EVENT ENGINE (10 ms POLL) ====================

static bool isNavHoldKey(char k) {
  return (k == KEY_NAV_UP_CHAR || k == KEY_NAV_DOWN_CHAR ||
          k == KEY_NAV_LEFT_CHAR || k == KEY_NAV_RIGHT_CHAR);
}

static char navCodeForKey(char k) {
  if (k == KEY_NAV_UP_CHAR)    return KEY_UP;
  if (k == KEY_NAV_DOWN_CHAR)  return KEY_DOWN;
  if (k == KEY_NAV_LEFT_CHAR)  return KEY_LEFT;
  if (k == KEY_NAV_RIGHT_CHAR) return KEY_RIGHT;
  return 0;
}

char pollKeyEvent(bool navInstant = true) {
  static char     heldKey      = 0;
  static uint32_t pressMs      = 0;
  static uint32_t lastRepeatMs = 0;
  static bool     holdEmitted  = false;
  static bool     shortEmitted = false;

  char raw     = scanKeypadRaw();
  uint32_t now = millis();

  if (raw != 0) {
    lastUserActivityMs = now;

    if (oledReady && !oledAwake && powerMode == MODE_ACTIVE && raw != 'D') {
      oledPower(true);
      heldKey      = raw;
      pressMs      = now;
      holdEmitted  = true;
      shortEmitted = true;
      return 0;
    }

    if (raw != heldKey) {
      heldKey      = raw;
      pressMs      = now;
      lastRepeatMs = now;
      holdEmitted  = false;
      shortEmitted = false;
      return 0;
    }

    uint32_t dur = now - pressMs;

    if (isNavHoldKey(heldKey)) {
      if (navInstant) {
        if (!shortEmitted && dur >= 30) {
          shortEmitted = true;
          return navCodeForKey(heldKey);
        }
      } else {
        if (!holdEmitted && dur >= NAV_HOLD_MS) {
          holdEmitted  = true;
          lastRepeatMs = now;
          triggerBuzzer(BUZZ_CLICK);
          return navCodeForKey(heldKey);
        } else if (holdEmitted && (now - lastRepeatMs >= NAV_REPEAT_MS)) {
          lastRepeatMs = now;
          return navCodeForKey(heldKey);
        }
      }
    } else if (heldKey == '*') {
      if (!holdEmitted && dur >= CANCEL_HOLD_MS) {
        holdEmitted = true;
        triggerBuzzer(BUZZ_CLICK);
        return KEY_CANCEL;
      }
    } else if (!shortEmitted && dur >= 30) {
      shortEmitted = true;
      return heldKey;
    }
  } else if (heldKey != 0) {
    char released = heldKey;
    uint32_t dur  = now - pressMs;
    bool wasHold  = holdEmitted;
    heldKey = 0;

    if (!navInstant && isNavHoldKey(released) && !wasHold && dur >= 30) {
      return released;
    }
    if (released == '*' && !wasHold && dur >= 30) {
      return released;
    }
  }
  return 0;
}

// ==================== UI HELPERS & GLOBAL MODE / SOS HANDLERS ====================

char waitKeyUI(uint32_t timeoutMs = 0, bool navInstant = true) {
  uint32_t start = millis();
  while (true) {
    updateBuzzer();
    char k = pollKeyEvent(navInstant);
    if (k != 0) return k;
    if (timeoutMs > 0 && (millis() - start >= timeoutMs)) return 0;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void runSosFlow();
void confirmDeepSleepMode();
void enterStandbyMode();

void activateActiveMode() {
  wokeFromExt0 = false;
  powerMode = MODE_ACTIVE;
  digitalWrite(PIN_GPS_SW, LOW);
  oledPower(true);
  if (NODE_ADDR != GATEWAY_ADDR) {
    queueBeacon(MODE_ACTIVE); // Immediately updates Gateway map
  }
  oledShowLines("MODE: ACTIVE",
                "OLED & GPS: ON",
                "LoRa Mesh: ON  SF" + String(currentSF),
                "Bat: " + String(batPct) + "%  " + String(batMv) + "mV");
  vTaskDelay(pdMS_TO_TICKS(650));
}

void confirmDeepSleepMode() {
  oledPower(true);
  for (int sec = 2; sec > 0; sec--) {
    oledShowLines("MODE: DEEP SLEEP",
                  "Sleeping in " + String(sec) + "s...",
                  "Wake: A, B, C or D",
                  "Timer beacon: " + String(BEACON_INTERVAL_S) + "s",
                  "",
                  "*:Cancel   D:SOS");
    uint32_t t0 = millis();
    while (millis() - t0 < 1000) {
      updateBuzzer();
      char k = pollKeyEvent(true);
      if (k == '*' || k == KEY_CANCEL || k == 'A') {
        wokeFromExt0 = false;
        oledShowLines("SLEEP CANCELLED", "Mode: Active");
        vTaskDelay(pdMS_TO_TICKS(600));
        return;
      }
      if (k == 'D') {
        runSosFlow();
        return;
      }
      vTaskDelay(pdMS_TO_TICKS(10));
    }
  }
  oledShowLines("DEEP SLEEPING...", "Wake: A, B, C or D", "Timer beacon: " + String(BEACON_INTERVAL_S) + "s");
  vTaskDelay(pdMS_TO_TICKS(500));
  requestDeepSleep = true;
}

void enterStandbyMode() {
  wokeFromExt0 = false;
  oledPower(true);
  oledShowLines("MODE: STANDBY RELAY",
                "LoRa Relay: ON",
                "OLED & GPS: OFF",
                "A:Active  C:Sleep",
                "D:SOS");
  vTaskDelay(pdMS_TO_TICKS(900));

  powerMode = MODE_STANDBY;
  oledPower(false);
  digitalWrite(PIN_GPS_SW, HIGH);

  xSemaphoreTake(stateMutex, portMAX_DELAY);
  gpsHasFix = false;
  gpsSats   = 0;
  xSemaphoreGive(stateMutex);

  while (powerMode == MODE_STANDBY) {
    updateBuzzer();
    char wk = pollKeyEvent(true);
    if (wk == 'A') {
      activateActiveMode();
      return;
    } else if (wk == 'C') {
      powerMode = MODE_ACTIVE;
      oledPower(true);
      confirmDeepSleepMode();
      if (!requestDeepSleep) {
        digitalWrite(PIN_GPS_SW, LOW);
      }
      return;
    } else if (wk == 'D') {
      powerMode = MODE_ACTIVE;
      digitalWrite(PIN_GPS_SW, LOW);
      oledPower(true);
      runSosFlow();
      return;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void runSosFlow() {
  wokeFromExt0 = false;
  powerMode = MODE_ACTIVE;
  digitalWrite(PIN_GPS_SW, LOW);
  oledPower(true);
  triggerBuzzer(BUZZ_SOS);

  for (int sec = 5; sec > 0; sec--) {
    oledShowLines("!!! SOS COUNTDOWN !!!",
                  "Sending in " + String(sec) + "s",
                  "",
                  "Press * to CANCEL",
                  "",
                  "*:Cancel");
    uint32_t t0 = millis();
    while (millis() - t0 < 1000) {
      updateBuzzer();
      char k = pollKeyEvent(true);
      if (k == '*' || k == KEY_CANCEL) {
        oledShowLines("SOS CANCELLED", "No alert sent.");
        vTaskDelay(pdMS_TO_TICKS(800));
        return;
      }
      vTaskDelay(pdMS_TO_TICKS(10));
    }
  }

  sosMsgIdValid = false;
  sosAckedByGw  = false;
  sosActive     = true;
  lastSosSendMs = millis();
  queueSosBurst();
  triggerBuzzer(BUZZ_SOS);

  while (sosActive) {
    oledShowLines("SOS ACTIVE",
                  "Repeating every 30s",
                  gpsHasFix ? ("Lat:" + String(gpsLatE6 / 1e6, 5)) : "GPS: Last/No Fix",
                  "Waiting GW ACK...",
                  "",
                  "*:Stop SOS");
    char k = waitKeyUI(500, true);
    if (k == '*' || k == KEY_CANCEL) {
      sosActive     = false;
      sosMsgIdValid = false;
      oledShowLines("SOS STOPPED");
      vTaskDelay(pdMS_TO_TICKS(800));
      return;
    }
  }

  if (sosAckedByGw) {
    oledShowLines("HELP ACKNOWLEDGED",
                  "Gateway confirmed",
                  "your SOS alert.",
                  "",
                  "",
                  "#:OK  *:Back");
    while (true) {
      char k = waitKeyUI(0, true);
      if (k == '#' || k == '*' || k == KEY_CANCEL) break;
    }
  }
}

bool handleGlobalKeys(char k) {
  if (k == 'A') { activateActiveMode();   return true; }
  if (k == 'B') { enterStandbyMode();     return true; }
  if (k == 'C') { confirmDeepSleepMode(); return true; }
  if (k == 'D') { runSosFlow();           return true; }
  return false;
}

// ==================== LOWERCASE-ONLY, ZERO-PUNCTUATION T9 ====================

String multiTapInput(const String& title, uint8_t maxLen, bool digitsOnly = false) {
  static const char* LOWER_T9[10] = {
    " 0", "1", "abc2", "def3", "ghi4",
    "jkl5", "mno6", "pqrs7", "tuv8", "wxyz9"
  };

  bool     digitMode = digitsOnly;
  String   text      = "";
  uint8_t  cursorPos = 0;
  char     lastDigit = 0;
  uint8_t  cycle     = 0;
  uint32_t lastTapMs = 0;

  while (true) {
    String hdr = title + (digitMode ? " [123] " : " [abc] ") +
                 String(text.length()) + "/" + String(maxLen);
    String view = text.substring(0, cursorPos) + "|" + text.substring(cursorPos);

    oledShowLines(hdr,
                  view.substring(0, 21),
                  view.length() > 21 ? view.substring(21, 42) : "",
                  view.length() > 42 ? view.substring(42, 63) : "",
                  view.length() > 63 ? view.substring(63, 84) : "",
                  "*:Del #:OK H2/8:123");

    char k = waitKeyUI(200, false);
    if (lastDigit && (millis() - lastTapMs > 750)) lastDigit = 0;
    if (!k) continue;

    if (handleGlobalKeys(k)) {
      if (requestDeepSleep) return "";
      continue;
    }

    if (k == KEY_CANCEL) return "";
    if (k == '#')        return text;

    if (k == '*') {
      if (cursorPos > 0) {
        text.remove(cursorPos - 1, 1);
        cursorPos--;
      }
      lastDigit = 0;
    } else if (k == KEY_LEFT) {
      if (cursorPos > 0) cursorPos--;
      lastDigit = 0;
    } else if (k == KEY_RIGHT) {
      if (cursorPos < text.length()) cursorPos++;
      lastDigit = 0;
    } else if ((k == KEY_UP || k == KEY_DOWN) && !digitsOnly) {
      digitMode = !digitMode;
      lastDigit = 0;
    } else if (k >= '0' && k <= '9') {
      if (digitMode) {
        if (text.length() < maxLen) {
          text = text.substring(0, cursorPos) + String(k) + text.substring(cursorPos);
          cursorPos++;
        }
        lastDigit = 0;
      } else {
        const char* grp = LOWER_T9[k - '0'];
        uint8_t gLen = strlen(grp);
        if (lastDigit == k && (millis() - lastTapMs < 750) && cursorPos > 0) {
          cycle = (cycle + 1) % gLen;
          text.setCharAt(cursorPos - 1, grp[cycle]);
        } else {
          cycle = 0;
          if (text.length() < maxLen) {
            text = text.substring(0, cursorPos) + String(grp[0]) + text.substring(cursorPos);
            cursorPos++;
          }
        }
        lastDigit = k;
        lastTapMs = millis();
      }
    }
  }
}

// ==================== UI SCREENS (INSTANT 2/8/4/6 NAV) ====================

void uiInbox() {
  uint8_t count;
  xSemaphoreTake(stateMutex, portMAX_DELAY);
  count = inboxCount;
  xSemaphoreGive(stateMutex);

  if (count == 0) {
    oledShowLines("INBOX", "No messages yet.", "", "", "", "*:Back  D:SOS");
    while (true) {
      char k = waitKeyUI(0, true);
      if (handleGlobalKeys(k)) {
        if (requestDeepSleep) return;
        continue;
      }
      if (k == '*' || k == KEY_CANCEL || k == KEY_LEFT || k == '#') return;
    }
  }

  uint8_t viewIdx = 0;
  while (true) {
    InboxItem item;
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    int realIdx = ((int)inboxHead - 1 - (int)viewIdx + MAX_INBOX) % MAX_INBOX;
    item = inbox[realIdx];
    xSemaphoreGive(stateMutex);

    String body(item.text);
    oledShowLines("INBOX " + String(viewIdx + 1) + "/" + String(count),
                  "From:" + String(item.src) + " RSSI:" + String(item.rssi),
                  body.substring(0, 21),
                  body.length() > 21 ? body.substring(21, 42) : "",
                  body.length() > 42 ? body.substring(42, 63) : "",
                  "2/8/4/6:Nav  *:Back");

    char k = waitKeyUI(0, true);
    if (handleGlobalKeys(k)) {
      if (requestDeepSleep) return;
      continue;
    }
    if (k == '*' || k == KEY_CANCEL) return;
    if (k == KEY_UP   || k == KEY_LEFT)  viewIdx = (viewIdx + count - 1) % count;
    if (k == KEY_DOWN || k == KEY_RIGHT) viewIdx = (viewIdx + 1) % count;
  }
}

bool waitDeliveryForToken(uint32_t token) {
  uint32_t maxWaitMs = (getAckTimeoutMs(currentSF) + 600UL) * (ACK_MAX_RETRIES + 1) + 1000UL;
  uint32_t t0 = millis();
  while (millis() - t0 < maxWaitMs) {
    updateBuzzer();
    if (lastDeliveryToken == token &&
        (lastDelivery == DELIV_ACKED || lastDelivery == DELIV_FAILED)) {
      return (lastDelivery == DELIV_ACKED);
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
  return (lastDeliveryToken == token && lastDelivery == DELIV_ACKED);
}

void uiCompose() {
  uint16_t addrs[MAX_CONTACTS + 1];
  String   names[MAX_CONTACTS + 1];
  uint8_t  total = 0;

  if (NODE_ADDR != GATEWAY_ADDR) {
    addrs[total] = GATEWAY_ADDR;
    names[total] = "gateway (1)";
    total++;
  }

  xSemaphoreTake(stateMutex, portMAX_DELAY);
  for (uint8_t i = 0; i < contactCount; i++) {
    addrs[total] = contacts[i].addr;
    names[total] = String(contacts[i].name) + " (" + String(contacts[i].addr) + ")";
    total++;
  }
  xSemaphoreGive(stateMutex);

  if (total == 0) {
    oledShowLines("NO CONTACTS", "Add via Contacts or", "Serial ADDCONTACT");
    vTaskDelay(pdMS_TO_TICKS(1500));
    return;
  }

  uint8_t sel = 0;
  while (true) {
    oledShowLines("COMPOSE - SELECT TO",
                  "> " + names[sel],
                  "1:water   3:safe",
                  "5:injured 7:coming",
                  "",
                  "2/8:Sel #:Type *:Bk");
    char k = waitKeyUI(0, true);
    if (handleGlobalKeys(k)) {
      if (requestDeepSleep) return;
      continue;
    }
    if (k == '*' || k == KEY_CANCEL || k == KEY_LEFT) return;
    if (k == KEY_UP)   sel = (sel + total - 1) % total;
    if (k == KEY_DOWN) sel = (sel + 1) % total;

    int8_t cid = -1;
    if      (k == '1') cid = 0;
    else if (k == '5') cid = 1;
    else if (k == '3') cid = 2;
    else if (k == '7') cid = 3;

    if (cid >= 0) {
      uint32_t myToken = ++nextTxToken;
      TxRequest req;
      memset(&req, 0, sizeof(req));
      req.dst        = addrs[sel];
      req.type       = PKT_CANNED;
      req.ttl        = DEFAULT_TTL;
      req.flags      = FLAG_ACK_REQ;
      req.payload[0] = (uint8_t)cid;
      req.payloadLen = 1;
      req.expectAck  = true;
      req.txToken    = myToken;
      enqueueTx(req);

      oledShowLines("SENDING CANNED", CANNED_MSGS[cid], "To: " + names[sel], "Waiting ACK...");
      bool acked = waitDeliveryForToken(myToken);
      oledShowLines("DELIVERY STATUS",
                    acked ? "Delivered (ACK OK)" : "Sent (No ACK)",
                    CANNED_MSGS[cid]);
      vTaskDelay(pdMS_TO_TICKS(1400));
      return;
    }

    if (k == '#') break;
  }

  String msg = multiTapInput("msg", MAX_TEXT_LEN, false);
  if (msg.length() == 0 || requestDeepSleep) return;

  uint32_t myToken = ++nextTxToken;
  TxRequest req;
  memset(&req, 0, sizeof(req));
  req.dst        = addrs[sel];
  req.type       = PKT_TEXT;
  req.ttl        = DEFAULT_TTL;
  req.flags      = FLAG_ACK_REQ;
  req.payloadLen = (uint8_t)min((size_t)MAX_TEXT_LEN, (size_t)msg.length());
  memcpy(req.payload, msg.c_str(), req.payloadLen);
  req.expectAck  = true;
  req.txToken    = myToken;
  enqueueTx(req);

  oledShowLines("MESSAGE SENT", "To: " + names[sel], "Waiting ACK...");
  bool acked = waitDeliveryForToken(myToken);
  oledShowLines("MESSAGE STATUS",
                acked ? "Delivered (ACK OK)" : "No ACK received",
                "To: " + names[sel]);
  vTaskDelay(pdMS_TO_TICKS(1400));
}

void uiAddContact() {
  String addrStr = multiTapInput("addr", 5, true);
  if (addrStr.length() == 0 || requestDeepSleep) return;
  long rawAddr = addrStr.toInt();
  if (rawAddr < 2 || rawAddr > 65534) {
    oledShowLines("INVALID ADDRESS", "Range: 2 - 65534");
    vTaskDelay(pdMS_TO_TICKS(1300));
    return;
  }
  uint16_t addr = (uint16_t)rawAddr;

  String pass = multiTapInput("pass10+", 24, false);
  if (requestDeepSleep) return;
  if (pass.length() < 10) {
    oledShowLines("PASSKEY TOO SHORT", "Minimum 10 chars", "required (lowercase).");
    vTaskDelay(pdMS_TO_TICKS(1400));
    return;
  }

  String name = multiTapInput("name", 12, false);
  if (requestDeepSleep) return;
  if (name.length() == 0) name = "node" + String(addr);

  oledShowLines("EMERGENCY CONTACT?", "Include in SOS?", "", "", "", "#:Yes  *:No");
  bool emerg = false;
  while (true) {
    char k = waitKeyUI(0, true);
    if (handleGlobalKeys(k)) {
      if (requestDeepSleep) return;
      oledShowLines("EMERGENCY CONTACT?", "Include in SOS?", "", "", "", "#:Yes  *:No");
      continue;
    }
    if (k == '#') { emerg = true;  break; }
    if (k == '*' || k == KEY_CANCEL) { emerg = false; break; }
  }

  oledShowLines("DERIVING KEY...", "PBKDF2-HMAC-SHA256", "Please wait...");
  bool ok = addContactEntry(addr, name.c_str(), pass.c_str(), emerg);
  oledShowLines(ok ? "CONTACT SAVED" : "ADD FAILED",
                ok ? (name + " (" + String(addr) + ")") : "Invalid/Dup/Full");
  vTaskDelay(pdMS_TO_TICKS(1300));
}

void uiContacts() {
  uint8_t sel = 0;
  while (true) {
    uint8_t cnt;
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    cnt = contactCount;
    xSemaphoreGive(stateMutex);

    if (sel > cnt) sel = 0;

    if (sel == 0) {
      oledShowLines("CONTACTS (" + String(cnt) + "/" + String(MAX_CONTACTS) + ")",
                    "> + add contact",
                    "",
                    "",
                    "",
                    "2/8:Nav #:Add *:Bk");
    } else {
      Contact c;
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      c = contacts[sel - 1];
      xSemaphoreGive(stateMutex);
      oledShowLines("CONTACT " + String(sel) + "/" + String(cnt),
                    String(c.name) + " (" + String(c.addr) + ")",
                    c.emergency ? "Emergency: YES" : "Emergency: NO",
                    "#:Toggle Emergency",
                    "*:Delete   4:Back",
                    "2/8:Nav");
    }

    char k = waitKeyUI(0, true);
    if (handleGlobalKeys(k)) {
      if (requestDeepSleep) return;
      continue;
    }
    if (k == KEY_LEFT || k == KEY_CANCEL) return;
    if (sel == 0 && k == '*') return;

    if (k == KEY_UP)   sel = (sel + cnt) % (cnt + 1);
    if (k == KEY_DOWN) sel = (sel + 1) % (cnt + 1);

    if (sel == 0 && k == '#') {
      uiAddContact();
      if (requestDeepSleep) return;
    } else if (sel > 0 && k == '*') {
      deleteContactEntry(sel - 1);
      if (sel > 0) sel--;
    } else if (sel > 0 && k == '#') {
      xSemaphoreTake(stateMutex, portMAX_DELAY);
      if (sel - 1 < contactCount) {
        contacts[sel - 1].emergency = !contacts[sel - 1].emergency;
        saveContactsNVSUnlocked();
      }
      xSemaphoreGive(stateMutex);
    }
  }
}

void uiStatus() {
  while (true) {
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    uint8_t  bPct = batPct;
    uint16_t bMv  = batMv;
    int16_t  bMa  = batMa;
    bool     fix  = gpsHasFix;
    uint8_t  sats = gpsSats;
    int8_t   rssi = lastRssi;
    int8_t   snr  = lastSnr;
    uint8_t  sf   = currentSF;
    uint32_t gwMs = lastGwContactMs;
    xSemaphoreGive(stateMutex);

    String gwStr = (NODE_ADDR == GATEWAY_ADDR)
                   ? "Role: GATEWAY (USB)"
                   : ((gwMs == 0) ? "GW: Never" : ("GW: " + String((millis() - gwMs) / 1000) + "s ago"));
    oledShowLines("STATUS NODE " + String(NODE_ADDR),
                  "Bat:" + String(bPct) + "% " + String(bMv) + "mV " + String(bMa) + "mA",
                  "GPS:" + String(fix ? "FIX" : "NO") + " Sats:" + String(sats),
                  "RSSI:" + String(rssi) + " SNR:" + String(snr) + " SF" + String(sf),
                  gwStr,
                  "A/B/C:Mod D:SOS *:Bk");

    char k = waitKeyUI(1000, true);
    if (!k) continue;
    if (handleGlobalKeys(k)) {
      if (requestDeepSleep) return;
      continue;
    }
    if (k == '*' || k == KEY_CANCEL || k == KEY_LEFT) return;
  }
}

void uiRadioSettings() {
  static const uint8_t SFS[4] = { 7, 9, 10, 12 };
  const char* items[2] = {
    "Range Profile (SF)",
    "Send Beacon Now"
  };

  uint8_t sel = 0;
  while (true) {
    oledShowLines("RADIO & BEACON",
                  String(sel == 0 ? "> " : "  ") + items[0] + ": SF" + String(currentSF),
                  String(sel == 1 ? "> " : "  ") + items[1],
                  "4/6:Change SF",
                  "A:Act B:Stby C:Slp",
                  "2/8:Sel  #:OK  *:Bk");

    char k = waitKeyUI(0, true);
    if (handleGlobalKeys(k)) {
      if (requestDeepSleep) return;
      continue;
    }
    if (k == '*' || k == KEY_CANCEL) return;
    if (k == KEY_UP || k == KEY_DOWN) sel = (sel + 1) % 2;

    if (sel == 0 && (k == KEY_LEFT || k == KEY_RIGHT || k == '#')) {
      uint8_t idx = 1;
      for (uint8_t i = 0; i < 4; i++) if (SFS[i] == currentSF) idx = i;
      if (k == KEY_LEFT) idx = (idx + 3) % 4;
      else               idx = (idx + 1) % 4;
      requestedSF = SFS[idx];
      oledShowLines("RANGE PROFILE SET", "Spreading Factor:", "SF" + String(requestedSF));
      vTaskDelay(pdMS_TO_TICKS(700));
    } else if (sel == 1 && k == '#') {
      queueBeacon(powerMode);
      oledShowLines("BEACON QUEUED", "Sent to Gateway (1)");
      vTaskDelay(pdMS_TO_TICKS(800));
      return;
    }
  }
}

void uiHardwareCheck() {
  uint8_t page = 0;

  while (true) {
    if (page == 0) {
      String addrs = "";
      for (uint8_t i = 0; i < i2cFoundCount; i++) {
        char buf[6];
        snprintf(buf, sizeof(buf), "%02X ", i2cFoundAddrs[i]);
        addrs += buf;
      }
      oledShowLines("OLED & I2C CHECK 1/3",
                    "OLED:" + String(oledReady ? "OK" : "NO") + " 0x" + String(oledAddr, HEX) + " F:" + String(oledAckFails),
                    "PCF :" + String(pcfReady  ? "OK" : "NO") + " 0x" + String(pcfAddr, HEX),
                    "INA :" + String(inaReady  ? "OK" : "NO") + " LoRa:" + String(loraReady ? "OK" : "NO"),
                    "Bus :" + addrs,
                    "4/6:Pg #:Scan *:Bk");

      char k = waitKeyUI(500, true);
      if (!k) continue;
      if (handleGlobalKeys(k)) {
        if (requestDeepSleep) return;
        continue;
      }
      if (k == '*' || k == KEY_CANCEL) return;
      if (k == KEY_LEFT  || k == KEY_UP)   page = 2;
      if (k == KEY_RIGHT || k == KEY_DOWN) page = 1;
      if (k == '#') {
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
          scanI2CBusUnlocked();
          initAndCheckOledUnlocked(false);
          xSemaphoreGive(i2cMutex);
        }
        triggerBuzzer(BUZZ_CLICK);
      }
    } else if (page == 1) {
      char     lastKey     = '-';
      uint8_t  lastRow     = 0;
      uint8_t  lastCol     = 0;
      uint8_t  lastRawVal  = 0xFF;
      uint32_t starHoldMs  = 0;
      uint32_t leftHoldMs  = 0;
      uint32_t rightHoldMs = 0;

      while (page == 1) {
        uint8_t r = 0, c = 0, rawByte = 0xFF;
        char raw = scanKeypadRaw(&r, &c, &rawByte);
        uint32_t now = millis();

        if (raw != 0) {
          lastUserActivityMs = now;
          lastKey    = raw;
          lastRow    = r;
          lastCol    = c;
          lastRawVal = rawByte;

          if (raw == '*') {
            if (starHoldMs == 0) starHoldMs = now;
            if (now - starHoldMs >= 1500) return;
          } else {
            starHoldMs = 0;
          }

          if (raw == KEY_NAV_LEFT_CHAR) {
            if (leftHoldMs == 0) leftHoldMs = now;
            if (now - leftHoldMs >= 1500) { page = 0; break; }
          } else {
            leftHoldMs = 0;
          }

          if (raw == KEY_NAV_RIGHT_CHAR) {
            if (rightHoldMs == 0) rightHoldMs = now;
            if (now - rightHoldMs >= 1500) { page = 2; break; }
          } else {
            rightHoldMs = 0;
          }
        } else {
          starHoldMs  = 0;
          leftHoldMs  = 0;
          rightHoldMs = 0;
        }

        char hexBuf[6];
        snprintf(hexBuf, sizeof(hexBuf), "0x%02X", lastRawVal);
        oledShowLines("KEYPAD TEST (2/3)",
                      "Key: [" + String(lastKey) + "]  R" + String(lastRow) + " C" + String(lastCol),
                      "PCF Byte: " + String(hexBuf),
                      "C4 GPIO32: " + String(digitalRead(PIN_KEY_C4)),
                      "Test all 16 keys!",
                      "H4/6:Pg  Hold *:Exit");
        vTaskDelay(pdMS_TO_TICKS(50));
      }
    } else {
      uint8_t pattern = 0;
      while (page == 2) {
        if (oledReady && xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(150)) == pdTRUE) {
          display.invertDisplay(pattern == 1);
          display.clearDisplay();
          if (pattern == 2) {
            display.fillScreen(SSD1306_WHITE);
            display.setTextColor(SSD1306_BLACK);
            display.setCursor(16, 26);
            display.println(F("ALL PIXELS ON"));
          } else if (pattern == 3) {
            for (int x = 0; x < 128; x += 8) display.drawFastVLine(x, 0, 64, SSD1306_WHITE);
            for (int y = 0; y < 64; y += 8) display.drawFastHLine(0, y, 128, SSD1306_WHITE);
          } else {
            display.drawRect(0, 0, 128, 64, SSD1306_WHITE);
            display.drawRect(3, 3, 122, 58, SSD1306_WHITE);
            display.setTextSize(1);
            display.setTextColor(SSD1306_WHITE);
            display.setCursor(10, 10);
            display.println(F("OLED PIXEL TEST 3/3"));
            display.setCursor(10, 24);
            display.printf("Addr:0x%02X Mode:%u", oledAddr, pattern);
            display.setCursor(10, 38);
            display.println(F("#:Next Pattern"));
            display.setCursor(10, 50);
            display.println(F("4/6:Page   *:Exit"));
          }
          display.display();
          xSemaphoreGive(i2cMutex);
        }

        char k = waitKeyUI(0, true);
        if (handleGlobalKeys(k)) {
          if (oledReady && xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            display.invertDisplay(false);
            xSemaphoreGive(i2cMutex);
          }
          if (requestDeepSleep) return;
          continue;
        }
        if (k == '*' || k == KEY_CANCEL) {
          if (oledReady && xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            display.invertDisplay(false);
            xSemaphoreGive(i2cMutex);
          }
          return;
        }
        if (k == '#') pattern = (pattern + 1) % 4;
        if (k == KEY_LEFT || k == KEY_UP) {
          if (oledReady && xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            display.invertDisplay(false);
            xSemaphoreGive(i2cMutex);
          }
          page = 1;
        }
        if (k == KEY_RIGHT || k == KEY_DOWN) {
          if (oledReady && xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            display.invertDisplay(false);
            xSemaphoreGive(i2cMutex);
          }
          page = 0;
        }
      }
    }
  }
}

void uiTask(void* pvParameters) {
  static const char* MENU_ITEMS[6] = {
    "Inbox",
    "Compose",
    "Contacts",
    "Status",
    "Radio & Beacon",
    "OLED & HW Check"
  };

  if (wokeFromExt0) {
    oledShowLines("WOKE FROM SLEEP",
                  "Mode: Active",
                  "D:SOS  C:Sleep",
                  "Auto-sleep in 30s");
    uint32_t t0 = millis();
    while (millis() - t0 < 2500) {
      updateBuzzer();
      char k = pollKeyEvent(true);
      if (k == 'D') { runSosFlow(); break; }
      if (k != 0) {
        wokeFromExt0 = false;
        break;
      }
      vTaskDelay(pdMS_TO_TICKS(10));
    }
  }

  uint8_t sel = 0;
  while (true) {
    xSemaphoreTake(stateMutex, portMAX_DELAY);
    uint8_t bPct = batPct;
    uint8_t inb  = inboxCount;
    bool    fix  = gpsHasFix;
    xSemaphoreGive(stateMutex);

    oledShowLines("N" + String(NODE_ADDR) + " B:" + String(bPct) + "% " + (fix ? "GPS" : "---") + " SF" + String(currentSF),
                  "> " + String(MENU_ITEMS[sel]),
                  "Inbox:" + String(inb) + "  TX:" + String(txPackets),
                  "A:Act B:Stby C:Slp",
                  "D:SOS",
                  "2/8:Mv  #:OK  *:Bk");

    char k = waitKeyUI(1000, true);
    if (!k) continue;
    wokeFromExt0 = false;

    if (handleGlobalKeys(k)) continue;

    if (k == KEY_UP)        sel = (sel + 5) % 6;
    else if (k == KEY_DOWN) sel = (sel + 1) % 6;
    else if (k == '#') {
      switch (sel) {
        case 0: uiInbox();         break;
        case 1: uiCompose();       break;
        case 2: uiContacts();      break;
        case 3: uiStatus();        break;
        case 4: uiRadioSettings(); break;
        case 5: uiHardwareCheck(); break;
      }
    }
  }
}

void handleTimerWakeup() {
  if (inaReady) readBatteryTelemetry();

  if (NODE_ADDR != GATEWAY_ADDR) {
    BeaconPayload bp;
    bp.latE6      = rtcHasFix ? rtcLastLatE6 : 0;
    bp.lonE6      = rtcHasFix ? rtcLastLonE6 : 0;
    bp.batPct     = batPct;
    bp.vbat_mV    = batMv;
    bp.current_mA = batMa;
    bp.rssi       = 0;
    bp.snr        = 0;
    bp.sats       = 0;
    bp.mode       = (uint8_t)MODE_DEEP;
    bp.uptimeSec  = millis() / 1000;

    PacketHeader hdr;
    hdr.dst     = GATEWAY_ADDR;
    hdr.src     = NODE_ADDR;
    hdr.msgId   = rtcMsgId++;
    hdr.ttl     = DEFAULT_TTL;
    hdr.type    = PKT_BEACON;
    hdr.flags   = 0;
    hdr.link    = 0;
    hdr.counter = nextTxCounter();
    hdr.len     = sizeof(BeaconPayload);

    uint8_t wire[MAX_WIRE_PACKET];
    size_t  wireLen = 0;
    if (encryptPacket(gwKey, hdr, (const uint8_t*)&bp, wire, wireLen)) {
      radioTransmitWithCAD(wire, wireLen, false);
    }
  }

  uint8_t inboxBefore = inboxCount;
  uint32_t listenStart = millis();
  uint8_t rxBuf[MAX_WIRE_PACKET];
  uint8_t txBuf[MAX_WIRE_PACKET];
  TxRequest req;

  while (millis() - listenStart < 2000) {
    if (loraIrqFlag) {
      loraIrqFlag = false;
      size_t len = radio.getPacketLength();
      if (len > 0 && len <= MAX_WIRE_PACKET && radio.readData(rxBuf, len) == RADIOLIB_ERR_NONE) {
        handleReceivedRaw(rxBuf, len, radio.getRSSI(), radio.getSNR());
      }
      radio.startReceive();
    }

    while (xQueueReceive(txQueue, &req, 0) == pdTRUE) {
      processTxRequest(req, txBuf, false);
    }
    flushDueRelays();
    delay(10);
  }

  uint32_t drainStart = millis();
  while (millis() - drainStart < 350) {
    while (xQueueReceive(txQueue, &req, 0) == pdTRUE) {
      processTxRequest(req, txBuf, false);
    }
    if (!flushDueRelays()) break;
    delay(10);
  }

  if (inboxCount > inboxBefore) {
    digitalWrite(PIN_GPS_SW, LOW);
    return;
  }

  radio.sleep();
  enterDeepSleepNow(BEACON_INTERVAL_S + random(0, 30), true);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  delay(120);
  randomSeed((uint32_t)esp_random());

  rtc_gpio_hold_dis((gpio_num_t)PIN_GPS_SW);
  rtc_gpio_deinit((gpio_num_t)PIN_GPS_SW);
  rtc_gpio_deinit((gpio_num_t)PIN_KEY_C4);

  pinMode(PIN_KEY_C4, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_GPS_SW, OUTPUT);

  esp_sleep_wakeup_cause_t wakeCause = esp_sleep_get_wakeup_cause();
  bool isTimerWake   = (wakeCause == ESP_SLEEP_WAKEUP_TIMER);
  wokeFromExt0       = (wakeCause == ESP_SLEEP_WAKEUP_EXT0);
  lastUserActivityMs = millis();

  digitalWrite(PIN_GPS_SW, isTimerWake ? HIGH : LOW);

  i2cMutex   = xSemaphoreCreateMutex();
  stateMutex = xSemaphoreCreateMutex();
  radioMutex = xSemaphoreCreateMutex();
  txQueue    = xQueueCreate(12, sizeof(TxRequest));

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);

  if (!isTimerWake) {
    scanI2CBusUnlocked();
  }

#if HAS_INA219
  inaReady = ina219.begin();
  if (inaReady) ina219.powerSave(false);
#else
  inaReady = false;
#endif

  // Auto-detect PCF8574/PCF8574A across 0x20-0x3F
  pcfReady = false;
  for (uint8_t a = 0x20; a <= 0x3F; a++) {
    if (a == ADDR_OLED_PRIMARY || a == ADDR_OLED_ALT || a == ADDR_INA219_DEFAULT) continue;
    if (i2cProbeUnlocked(a)) {
      pcfAddr  = a;
      pcfReady = true;
      break;
    }
  }
  if (pcfReady) pcfWriteUnlocked(PCF_IDLE_MASK);

  initCountersFromNVS();
  initGatewayKey();
  loadContactsNVS();

  if (NODE_ADDR == GATEWAY_ADDR) {
    if (findContactIdx(11) < 0) addContactEntry(11, "node11", DEFAULT_GW_PASSKEY, false);
    if (findContactIdx(12) < 0) addContactEntry(12, "node12", DEFAULT_GW_PASSKEY, false);
    if (findContactIdx(13) < 0) addContactEntry(13, "node13", DEFAULT_GW_PASSKEY, false);
  }

  loraReady = initRadio();

  if (isTimerWake) {
    handleTimerWakeup();
  }

#if HAS_OLED
  oledReady = initAndCheckOledUnlocked(true);
#else
  oledReady = false;
#endif

  GPSserial.begin(9600, SERIAL_8N1, PIN_GPS_RX, -1);

  Serial.printf("\n=== RAKSHAMESH V4 (Node %u%s) ===\n",
                NODE_ADDR, (NODE_ADDR == GATEWAY_ADDR) ? " - GATEWAY" : " - HANDHELD");
  Serial.printf("OLED:%s(0x%02X) PCF:%s(0x%02X) INA219:%s LoRa:%s Contacts:%u\n",
                oledReady ? "OK" : "NO", oledAddr,
                pcfReady  ? "OK" : "NO", pcfAddr,
                inaReady  ? "OK" : "NO",
                loraReady ? "OK" : "NO",
                contactCount);
  printSerialHelp();

  delay(900);

  xTaskCreatePinnedToCore(radioTask, "radioTask", 6144, nullptr, 3, nullptr, 1);
  if (oledReady || pcfReady) {
    xTaskCreatePinnedToCore(uiTask,  "uiTask",    6144, nullptr, 2, nullptr, 1);
  }
  xTaskCreatePinnedToCore(gpsTask,   "gpsTask",   3072, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(powerTask, "powerTask", 6144, nullptr, 1, nullptr, 0);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
