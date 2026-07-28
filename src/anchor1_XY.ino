// ============================================================
//  ANCHOR 1 (LEFT) — Master Receiver & Coordinator
//  Features: Dual-Core OLED Offloading, ESP-NOW
//  Protocol: Double-Sided Two-Way Ranging (DS-TWR)
// ============================================================

#include <Arduino.h>
#include <SPI.h>
#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ── Hardware Configuration ──────────────────────────────────
#define ANCHOR_ID          1

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

#define RST_PIN           27
#define CHIP_SELECT_PIN    4
#define LED_PIN            2

// ── Timeout & Recovery Limits ───────────────────────────────
#define WAIT_FOR_FINAL_MS    50
#define WAIT_FOR_RTINFO_MS   50
#define CONSECUTIVE_REBOOT_LIMIT  4

// ── ESP-NOW Data Fusion Setup ───────────────────────────────
typedef struct AnchorPacket {
    uint32_t packetID;
    float distance;
    uint32_t timestamp;
} AnchorPacket;

AnchorPacket espData;

// Distance trackers
float latest_d1 = -1.0;
unsigned long last_d1_time = 0;

float latest_d2 = -1.0;
unsigned long last_d2_time = 0;

// Coordinate trackers
float last_x = 0.0;
float last_y = 0.0;
bool has_lkp = false;            // Has Last Known Position
unsigned long last_print_time = 0;

// Async communication flags
volatile bool new_esp_now_data = false;
unsigned long esp_now_recv_time = 0;
volatile uint32_t a2_packet_timestamp = 0;

// ============================================================
// [DUAL CORE SETUP] FreeRTOS Task variables
// ============================================================
TaskHandle_t OledTaskHandle;
volatile bool trigger_oled_update = false;

// Core 0 Task: Handles the slow I2C OLED drawing so it doesn't 
// block the highly time-sensitive UWB SPI radio interrupts on Core 1.
void oledTask(void *pvParameters) {
    for (;;) {
        if (trigger_oled_update) {
            display.display();
            trigger_oled_update = false;
        }
        // Yield to Core 0's Watchdog Timer to prevent kernel panics
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
// ============================================================

// ESP-NOW Receive Callback: Extracts distance from Anchor 2
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingDataPtr, int len) {
    if (len == sizeof(AnchorPacket)) {
        AnchorPacket inc;
        memcpy(&inc, incomingDataPtr, sizeof(inc));
        latest_d2 = inc.distance;
        last_d2_time = millis();
        esp_now_recv_time = millis();
        a2_packet_timestamp = inc.timestamp;
        new_esp_now_data = true;
    }
}

// ── DW3000 Register Constants ───────────────────────────────
#define FCS_LEN                    2
#define STDRD_SYS_CONFIG        0x188
#define SYS_STATUS_FRAME_RX_SUCC 0x2000
#define SYS_STATUS_RX_ERR     0x4279000
#define SYS_STATUS_FRAME_TX_SUCC   0x80
#define SPIRDY_MASK             0x80
#define RCINIT_MASK            0x100
#define BIAS_CTRL_BIAS_MASK     0x1F
#define PMSC_STATE_IDLE          0x3
#define NO_OFFSET                0x0

// Ranging conversion constants
#define PS_UNIT    15.6500400641025641
#define SPEED_OF_LIGHT 0.029979245800
#define CLOCK_OFFSET_CHAN_5_CONSTANT -0.5731e-3f
#define CLOCK_OFFSET_CHAN_9_CONSTANT -0.1252e-3f

// Base Addresses
#define GEN_CFG_AES_LOW_REG  0x00
#define GEN_CFG_AES_HIGH_REG 0x01
#define STS_CFG_REG          0x02
#define RX_TUNE_REG          0x03
#define EXT_SYNC_REG         0x04
#define DRX_REG              0x06
#define RF_CONF_REG          0x07
#define FS_CTRL_REG          0x09
#define AON_REG              0x0A
#define OTP_IF_REG           0x0B
#define PMSC_REG             0x11
#define RX_BUFFER_0_REG      0x12
#define TX_BUFFER_REG        0x14

static int ANTENNA_DELAY = 16350;

// Configuration Array: Channel, Preamble, TX/RX Codes, etc.
int config[] = { 0x0, 5, 9, 0x00, 0x1, 0x0, 0x0 };

// State machine tracking
static int consecutive_timeouts  = 0;
int destination = 0;
int sender      = 0;
static int rx_status  = 0;
static int curr_stage = 0;

// Timestamp tracking for DS-TWR
static long long t2_rx = 0;
static long long t3_tx = 0;
static long long t6_rx = 0;

static int t_roundB = 0;
static int t_replyB = 0;
static unsigned long stage_timer = 0;

// ── DWM3000 Hardware Abstraction Layer (HAL) ────────────────
class DWM3000Class {
public:
    static void spiSelect(uint8_t cs);
    static void begin();
    static void init();
    static void writeSysConfig();
    static void configureAsTX();
    static void setupGPIO();
    static void ds_sendFrame(int stage);
    static int  ds_getStage();
    static bool ds_isErrorFrame();
    static void ds_sendErrorFrame();
    static int  ds_processRTInfo(int tRoundA, int tReplyA, int tRoundB, int tReplyB, int clkOffset);
    static void setMode(int mode);
    static void setFrameLength(int frameLen);
    static void setTXAntennaDelay(int delay);
    static void setSenderID(int senderID);
    static void setDestinationID(int destID);
    static int  receivedFrameSucc();
    static int  sentFrameSucc();
    static int  getSenderID();
    static int  getDestinationID();
    static bool checkForIDLE();
    static bool checkSPI();
    static int  getRawClockOffset();
    static long double getClockOffset(int32_t ext_clk);
    static double convertToCM(int ps_units);
    static unsigned long long readRXTimestamp();
    static unsigned long long readTXTimestamp();
    static uint32_t write(int base, int sub, uint32_t data, int data_len);
    static uint32_t write(int base, int sub, uint32_t data);
    static uint32_t read(int base, int sub);
    static uint8_t  read8bit(int base, int sub);
    static uint32_t readOTP(uint8_t addr);
    static void standardRX();
    static void standardTX();
    static void TXInstantRX();
    static void softReset();
    static void hardReset();
    static void clearSystemStatus();
private:
    static void setBit(int reg_addr, int sub_addr, int shift, bool b);
    static void setBitHigh(int reg_addr, int sub_addr, int shift);
    static void writeFastCommand(int cmd);
    static uint32_t readOrWriteFullAddress(uint32_t base, uint32_t sub, uint32_t data, uint32_t data_len, uint32_t rw);
    static uint32_t sendBytes(int b[], int lenB, int recLen);
    static void clearAONConfig();
    static unsigned int countBits(unsigned int number);
    static int checkForDevID();
};

DWM3000Class DWM3000;

void DWM3000Class::spiSelect(uint8_t cs) { pinMode(cs, OUTPUT); digitalWrite(cs, HIGH); delay(5); }

void DWM3000Class::begin() { 
    delay(5); 
    pinMode(CHIP_SELECT_PIN, OUTPUT); 
    SPI.begin(); 
    delay(5); 
    spiSelect(CHIP_SELECT_PIN);
    Serial.println("[INFO] SPI ready"); 
}

void DWM3000Class::init() {
    if (!checkForDevID()) { Serial.println("[ERROR] Dev ID wrong!"); return; }
    
    // Wake up sequence
    setBitHigh(GEN_CFG_AES_LOW_REG, 0x10, 4);
    while (!checkForIDLE()) delay(100);
    softReset(); delay(200);
    while (!checkForIDLE()) delay(100);
    
    // Read OTP calibration values for LDO and Bias Tuning
    uint32_t ldo_low = readOTP(0x04);
    uint32_t ldo_high = readOTP(0x05); 
    uint32_t bias_tune = readOTP(0x0A);
    bias_tune = (bias_tune >> 16) & BIAS_CTRL_BIAS_MASK;
    
    if (ldo_low != 0 && ldo_high != 0 && bias_tune != 0) { 
        write(0x11, 0x1F, bias_tune); 
        write(0x0B, 0x08, 0x0100);
    }
    
    // XTAL trim calibration
    int xtrim = readOTP(0x1E); 
    xtrim = xtrim == 0 ? 0x2E : xtrim; 
    write(FS_CTRL_REG, 0x14, xtrim);
    
    // Apply standard system configurations
    writeSysConfig();
    write(0x00, 0x3C, 0xFFFFFFFF); 
    write(0x00, 0x40, 0xFFFF); 
    write(0x0A, 0x00, 0x000900, 3);
    
    // RX Demodulator filter tuning parameters
    write(0x3, 0x1C, 0x10000240); write(0x3, 0x20, 0x1B6DA489); 
    write(0x3, 0x38, 0x0001C0FD); write(0x3, 0x3C, 0x0001C43E);
    write(0x3, 0x40, 0x0001C6BE); write(0x3, 0x44, 0x0001C77E); 
    write(0x3, 0x48, 0x0001CF36); write(0x3, 0x4C, 0x0001CFB5);
    write(0x3, 0x50, 0x0001CFF5); write(0x3, 0x18, 0xE5E5); 
    
    read(0x4, 0x20); 
    write(0x6, 0x0, 0x81101C);
    
    // TX Power and RF configurations
    write(0x07, 0x34, 0x4); 
    write(0x07, 0x48, 0x14); 
    write(0x07, 0x1A, 0x0E); 
    write(0x07, 0x1C, 0x1C071134);
    write(0x09, 0x00, 0x1F3C); 
    write(0x09, 0x80, 0x81); 
    write(0x11, 0x04, 0xB40200); 
    write(0x11, 0x08, 0x80030738);
}

void DWM3000Class::writeSysConfig() {
    int usr_cfg = (STDRD_SYS_CONFIG & 0xFFF) | (config[5] << 3) | (config[6] << 4);
    write(GEN_CFG_AES_LOW_REG, 0x10, usr_cfg);
    
    int otp_write = 0x1400; 
    write(OTP_IF_REG, 0x08, otp_write); 
    write(DRX_REG, 0x00, 0x00, 1); 
    write(DRX_REG, 0x00, config[3]);
    write(STS_CFG_REG, 0x00, 64 / 8 - 1); 
    write(GEN_CFG_AES_LOW_REG, 0x29, 0x00, 1); 
    write(DRX_REG, 0x0C, 0xAF5F584C);
    
    // Channel Control Mapping
    int chan_ctrl_val = read(GEN_CFG_AES_HIGH_REG, 0x14);
    chan_ctrl_val &= (~0x1FFF); 
    chan_ctrl_val |= config[0];
    chan_ctrl_val |= 0x1F00 & (config[2] << 8); 
    chan_ctrl_val |= 0xF8 & (config[2] << 3);
    chan_ctrl_val |= 0x06 & (0x01 << 1);
    write(GEN_CFG_AES_HIGH_REG, 0x14, chan_ctrl_val);
    
    // Frame Control & Data Rate Mapping
    int tx_fctrl_val = read(GEN_CFG_AES_LOW_REG, 0x24); 
    tx_fctrl_val |= (config[1] << 12);
    tx_fctrl_val |= (config[4] << 10);
    write(GEN_CFG_AES_LOW_REG, 0x24, tx_fctrl_val); 
    
    write(DRX_REG, 0x02, 0x81);
    write(RF_CONF_REG, 0x1C, 0x1C071134); 
    write(FS_CTRL_REG, 0x00, 0x0F3C); 
    write(RF_CONF_REG, 0x51, 0x14);
    write(RF_CONF_REG, 0x1A, 0x0E); 
    write(FS_CTRL_REG, 0x08, 0x81); 
    write(GEN_CFG_AES_LOW_REG, 0x44, 0x02);
    write(PMSC_REG, 0x04, 0x300200); 
    write(PMSC_REG, 0x08, 0x0138);
    
    // Wait for PLL Lock
    for (int i = 0; i < 100; i++) { 
        if (read(GEN_CFG_AES_LOW_REG, 0x0) & 0x2) break;
    }
    
    // RX Calibration trigger
    int otp_val = read(OTP_IF_REG, 0x08); 
    otp_val |= 0x40; 
    write(OTP_IF_REG, 0x08, otp_val); 
    write(RX_TUNE_REG, 0x19, 0xF0);
    
    int ldo_ctrl_val = read(RF_CONF_REG, 0x48); 
    write(RF_CONF_REG, 0x48, (0x105 | 0x100 | 0x4 | 0x1));
    write(EXT_SYNC_REG, 0x0C, 0x020000); 
    read(0x04, 0x0C); 
    delay(20);
    
    write(EXT_SYNC_REG, 0x0C, 0x11);
    for (int i = 0; i < 100; i++) { 
        if (read(EXT_SYNC_REG, 0x20)) break; delay(10);
    }
    
    write(EXT_SYNC_REG, 0x0C, 0x00); 
    write(EXT_SYNC_REG, 0x20, 0x01); 
    write(RF_CONF_REG, 0x48, ldo_ctrl_val);
    write(0x0E, 0x02, 0x01); 
    
    // Apply empirical delay to baseline range
    setTXAntennaDelay(ANTENNA_DELAY);
}

void DWM3000Class::configureAsTX() { 
    write(RF_CONF_REG, 0x1C, 0x34); 
    write(GEN_CFG_AES_HIGH_REG, 0x0C, 0xFDFDFDFD); 
}

void DWM3000Class::setupGPIO() { 
    write(0x05, 0x08, 0xF0);
}

// Packages the UWB MAC frame structure before sending
void DWM3000Class::ds_sendFrame(int stage) {
    setMode(1); 
    write(0x14, 0x01, sender & 0xFF); 
    write(0x14, 0x02, destination & 0xFF);
    write(0x14, 0x03, stage & 0x7);
    setFrameLength(4); 
    TXInstantRX(); // Send, then immediately flip to RX to wait for response
    for (int i = 0; i < 100; i++) { 
        if (sentFrameSucc()) break;
        delayMicroseconds(200); 
    }
}

int  DWM3000Class::ds_getStage()    { return read(RX_BUFFER_0_REG, 0x03) & 0b111; }
bool DWM3000Class::ds_isErrorFrame(){ return ((read(RX_BUFFER_0_REG, 0x00) & 0x7) == 7); }
void DWM3000Class::ds_sendErrorFrame() { setMode(7); setFrameLength(3); writeFastCommand(0x01); }

// Executes the DS-TWR mathematical formula to eliminate Crystal Frequency Offset (CFO)
int DWM3000Class::ds_processRTInfo(int tRoundA, int tReplyA, int tRoundB, int tReplyB, int clkOffset) {
    int reply_diff = tReplyA - tReplyB;
    long double co = getClockOffset(clkOffset);
    long double clock_offset = (tReplyA > tReplyB) ? (1.0L + co) : (1.0L - co);
    
    int first_rt  = tRoundA - tReplyB;
    int second_rt = tRoundB - tReplyA;
    
    int combined  = (first_rt + second_rt - (int)(reply_diff - reply_diff * clock_offset)) / 2;
    return combined / 2;
}

long double DWM3000Class::getClockOffset(int32_t ext_clk) { return (long double)ext_clk * CLOCK_OFFSET_CHAN_5_CONSTANT / 1000000.0L; }
int DWM3000Class::getRawClockOffset() { 
    int raw = read(0x06, 0x29) & 0x1FFFFF;
    if (raw & (1 << 20)) raw |= ~((1 << 21) - 1); 
    return raw;
}
double DWM3000Class::convertToCM(int ps_units) { return (double)ps_units * PS_UNIT * SPEED_OF_LIGHT; }
void DWM3000Class::setMode(int mode) { write(0x14, 0x00, mode & 0x7); }
void DWM3000Class::setFrameLength(int frameLen) { 
    frameLen += FCS_LEN; 
    int c = read(GEN_CFG_AES_LOW_REG, 0x24); 
    write(GEN_CFG_AES_LOW_REG, 0x24, (c & 0xFFFFFC00) | frameLen);
}
void DWM3000Class::setTXAntennaDelay(int delay) { ANTENNA_DELAY = delay; write(0x01, 0x04, delay); }
void DWM3000Class::setSenderID(int senderID)   { sender      = senderID; }
void DWM3000Class::setDestinationID(int destID){ destination = destID; }

int DWM3000Class::receivedFrameSucc() { 
    int s = read(GEN_CFG_AES_LOW_REG, 0x44); 
    if (s & SYS_STATUS_FRAME_RX_SUCC) return 1;
    if (s & SYS_STATUS_RX_ERR) return 2; 
    return 0; 
}
int DWM3000Class::sentFrameSucc() { 
    return (read(GEN_CFG_AES_LOW_REG, 0x44) & SYS_STATUS_FRAME_TX_SUCC) ? 1 : 0; 
}
int DWM3000Class::getSenderID()      { return read(RX_BUFFER_0_REG, 0x01) & 0xFF; }
int DWM3000Class::getDestinationID() { return read(RX_BUFFER_0_REG, 0x02) & 0xFF; }
bool DWM3000Class::checkForIDLE()     { 
    return ((read(0x0F, 0x30) >> 16 & PMSC_STATE_IDLE) == PMSC_STATE_IDLE) ||
           ((read(0x00, 0x44) >> 16 & (SPIRDY_MASK | RCINIT_MASK)) == (SPIRDY_MASK | RCINIT_MASK));
}
bool DWM3000Class::checkSPI() { return checkForDevID(); }

unsigned long long DWM3000Class::readRXTimestamp() { 
    uint32_t l = read(0x0C, 0x00); 
    unsigned long long h = read(0x0C, 0x04) & 0xFF;
    return (h << 32) | l; 
}
unsigned long long DWM3000Class::readTXTimestamp() { 
    unsigned long long l = read(0x00, 0x74);
    unsigned long long h = read(0x00, 0x78) & 0xFF; 
    return (h << 32) + l; 
}

void DWM3000Class::standardTX()  { writeFastCommand(0x01); }
void DWM3000Class::standardRX()  { writeFastCommand(0x02); }
void DWM3000Class::TXInstantRX() { writeFastCommand(0x0C); }

void DWM3000Class::softReset() { 
    clearAONConfig(); 
    write(PMSC_REG, 0x04, 0x1);
    write(PMSC_REG, 0x00, 0x00, 2); delay(100);
    write(PMSC_REG, 0x00, 0xFFFF); 
    write(PMSC_REG, 0x04, 0x00, 1); 
}

void DWM3000Class::hardReset() { 
    pinMode(RST_PIN, OUTPUT);
    digitalWrite(RST_PIN, LOW); 
    delay(10); 
    pinMode(RST_PIN, INPUT); 
}

void DWM3000Class::clearSystemStatus() { write(GEN_CFG_AES_LOW_REG, 0x44, 0x3F7FFFFF); }

void DWM3000Class::setBit(int r, int s, int sh, bool b) { 
    uint8_t t = read8bit(r, s);
    if (b) bitSet(t, sh);
    else bitClear(t, sh); 
    write(r, s, t);
}
void DWM3000Class::setBitHigh(int r, int s, int sh) { setBit(r, s, sh, 1); }
void DWM3000Class::writeFastCommand(int cmd) { 
    int h = 0x81 | ((cmd & 0x1F) << 1); 
    int a[] = {h};
    sendBytes(a, 1, 0); 
}

uint32_t DWM3000Class::write(int b, int s, uint32_t d, int l) { return readOrWriteFullAddress(b, s, d, l, 1); }
uint32_t DWM3000Class::write(int b, int s, uint32_t d)        { return readOrWriteFullAddress(b, s, d, 0, 1); }
uint32_t DWM3000Class::read(int b, int s)                     { return readOrWriteFullAddress(b, s, 0, 0, 0); }
uint8_t  DWM3000Class::read8bit(int b, int s)                 { return (uint8_t)(read(b, s) >> 24); }

uint32_t DWM3000Class::readOTP(uint8_t addr) { 
    write(OTP_IF_REG, 0x04, addr); 
    write(OTP_IF_REG, 0x08, 0x02); 
    return read(OTP_IF_REG, 0x10);
}

uint32_t DWM3000Class::readOrWriteFullAddress(uint32_t base, uint32_t sub, uint32_t data, uint32_t dataLen, uint32_t rw) {
    uint32_t header = 0x00;
    if (rw) header |= 0x80; 
    header |= ((base & 0x1F) << 1);
    
    if (sub > 0) { 
        header |= 0x40;
        header = (header << 8) | ((sub & 0x7F) << 2);
    }
    uint32_t hdr_sz = (header > 0xFF) ? 2 : 1;
    
    if (!rw) { 
        int arr[2];
        if (hdr_sz == 1) arr[0] = header; 
        else { 
            arr[0] = (header & 0xFF00) >> 8;
            arr[1] = header & 0xFF; 
        } 
        return sendBytes(arr, hdr_sz, 4); 
    }
    
    uint32_t pb = 0;
    if (dataLen == 0) { 
        if (data > 0) { 
            uint32_t bits = countBits(data); 
            pb = bits / 8;
            if (bits % 8) pb++; 
        } else pb = 1; 
    } else pb = dataLen;
    
    int payload[hdr_sz + pb];
    if (hdr_sz == 1) payload[0] = header; 
    else { 
        payload[0] = (header & 0xFF00) >> 8;
        payload[1] = header & 0xFF; 
    }
    for (uint32_t i = 0; i < pb; i++) payload[hdr_sz + i] = (data >> (i * 8)) & 0xFF;
    return sendBytes(payload, hdr_sz + pb, 0);
}

uint32_t DWM3000Class::sendBytes(int b[], int lenB, int recLen) {
    digitalWrite(CHIP_SELECT_PIN, LOW);
    for (int i = 0; i < lenB; i++) SPI.transfer(b[i]);
    uint32_t val = 0;
    for (int i = 0; i < recLen; i++) { 
        uint32_t t = SPI.transfer(0x00);
        val |= (t << (8 * i)); 
    }
    digitalWrite(CHIP_SELECT_PIN, HIGH); 
    return val;
}

void DWM3000Class::clearAONConfig() { 
    write(AON_REG, NO_OFFSET, 0x00, 2); 
    write(AON_REG, 0x14, 0x00, 1); 
    write(AON_REG, 0x04, 0x00, 1); 
    write(AON_REG, 0x04, 0x02); 
    delay(1);
}
unsigned int DWM3000Class::countBits(unsigned int n) { return (int)log2(n) + 1; }
int DWM3000Class::checkForDevID() { 
    int r = read(GEN_CFG_AES_LOW_REG, NO_OFFSET);
    return (r == 0xDECA0302 || r == 0xDECA0312) ? 1 : 0; 
}

// ── State Machine Resets ────────────────────────────────────
void resetToRX() {
    DWM3000.clearSystemStatus();
    DWM3000.configureAsTX();
    DWM3000.standardRX();
    curr_stage  = 0;
    stage_timer = millis();
}

bool isNewPollForUs() {
    return (DWM3000.getDestinationID() == ANCHOR_ID &&
            DWM3000.ds_getStage()      == 1         &&
            !DWM3000.ds_isErrorFrame());
}

// ============================================================
// SYSTEM SETUP
// ============================================================
void setup() {
    Serial.begin(115200);
    delay(100);

    // ── Wi-Fi Coexistence & ESP-NOW Setup ──
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    
    // Disable modem sleep to prevent Wi-Fi tasks from starving the UWB interrupts
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_max_tx_power(34);
    delay(250);
    
    Serial.println("\n=======================================================");
    Serial.print(">>> ANCHOR 1 MAC ADDRESS: ");
    Serial.println(WiFi.macAddress());
    Serial.println(">>> (Verify this matches c1Address inside anchor2_XY.ino!) <<<");
    Serial.println("=======================================================\n");
    
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);
    
    if (esp_now_init() != ESP_OK) {
        Serial.println("ESP-NOW Init Failed");
    }
    esp_now_register_recv_cb(OnDataRecv);

    // ── OLED Setup ──
    Wire.begin(21, 22);
    Wire.setClock(800000);
    if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
        Serial.println(F("SSD1306 allocation failed"));
    } else {
        display.setRotation(2);
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(0, 0);
        display.println("A1 RECEIVER READY");
        display.display();
    }

    // ============================================================
    // [DUAL CORE SETUP] Launch the OLED FreeRTOS task on Core 0
    // ============================================================
    xTaskCreatePinnedToCore(
        oledTask,           // Task function
        "OLED_Task",        // Name of task
        4096,               // Stack size (bytes)
        NULL,               // Task input parameter
        1,                  // Priority
        &OledTaskHandle,    // Task handle
        0                   // Core to run on (Core 0)
    );

    // ── UWB Radio Initialization ──
    DWM3000.begin();
    DWM3000.hardReset();
    delay(200);
    if (!DWM3000.checkSPI()) { Serial.println("[ERROR] SPI failed!"); while (1); }
    while (!DWM3000.checkForIDLE()) delay(100);
    DWM3000.softReset(); delay(200);
    while (!DWM3000.checkForIDLE()) delay(100);
    
    DWM3000.init();
    DWM3000.setupGPIO();
    DWM3000.configureAsTX();
    DWM3000.setTXAntennaDelay(ANTENNA_DELAY);
    DWM3000.setSenderID(ANCHOR_ID);
    DWM3000.clearSystemStatus();
    DWM3000.standardRX();

    pinMode(LED_PIN, OUTPUT);
    stage_timer = millis();
    Serial.println("> ANCHOR 1 (RECEIVER) — Ready <");
}

// ============================================================
// MAIN LOOP: DS-TWR STATE MACHINE & MATH
// ============================================================
void loop() {
    // --- 1 Hz OLED PREPARATION & COORDINATE CALCULATION ---
    // Note: This block formats the text rapidly; Core 0 handles the physical drawing later.
    if (millis() - last_print_time >= 1000) {
        last_print_time = millis();
        bool a1_active = (millis() - last_d1_time < 1500) && (latest_d1 > 0);
        bool a2_active = (millis() - last_d2_time < 1500) && (latest_d2 > 0);

        // --- Calculate XY Coordinates (Trilateration) ---
        // Assumes anchors are placed at (-1.05, 0) and (+1.05, 0) resulting in a 2.10m baseline
        if (a1_active && a2_active) {
            float x = (latest_d1 * latest_d1 - latest_d2 * latest_d2) / 4.2;
            float y_sq = latest_d1 * latest_d1 - (x + 1.05) * (x + 1.05);
            float y = (y_sq > 0) ? sqrt(y_sq) : 0;
            
            last_x = x; 
            last_y = y;
            has_lkp = true;
        }

        // Clean Display Buffer (Instantaneous Memory Operation)
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(0, 0);

        // UI Logic: Handle signal loss or display coordinates
        if (!a1_active && !a2_active) {
            Serial.print("=== [1Hz UPDATE] SIGNAL LOST! LKP -> X: ");
            if (last_x >= 0) Serial.print("+");
            Serial.print(last_x, 2);
            Serial.print(" Y: "); Serial.println(last_y, 2);

            display.print("A1: LOST   A2: LOST\n");
            display.setCursor(0, 16);
            display.print("!! SIGNAL LOST !!");

            if (has_lkp) {
                display.setTextSize(2);
                display.setCursor(0, 28); display.printf("X: %+.2f", last_x);
                display.setCursor(0, 48); display.printf("Y: %.2f", last_y);
            }

        } else {
            Serial.print("=== [1Hz UPDATE] A1: ");
            if (a1_active) Serial.print(latest_d1, 2); else Serial.print("LOST");
            Serial.print("m | A2: "); 
            if (a2_active) Serial.print(latest_d2, 2); else Serial.print("LOST");
            Serial.print("m -> X: ");
            if (last_x >= 0) Serial.print("+");
            Serial.print(last_x, 2);
            Serial.print(" Y: "); Serial.println(last_y, 2);

            // Prepare OLED data Buffer
            if (a1_active) display.printf("A1: %.2fm   ", latest_d1);
            else display.print("A1: LOST   ");
            
            if (a2_active) display.printf("A2: %.2fm\n", latest_d2); 
            else display.print("A2: LOST\n");
            
            display.setTextSize(2);
            display.setCursor(0, 28); display.printf("X: %+.2f", last_x);
            display.setCursor(0, 48); display.printf("Y: %.2f", last_y);
        }
        
        // [TRIGGER CORE 0] Tell Core 0's FreeRTOS task to safely push to the physical screen!
        trigger_oled_update = true;
    }

    // --- UWB RANGING STATE MACHINE ---
    switch (curr_stage) {

    // STAGE 0: Listening for a Poll from the Tag
    case 0:
        rx_status = DWM3000.receivedFrameSucc();
        if (rx_status == 1) {
            if (DWM3000.getDestinationID() == ANCHOR_ID &&
                DWM3000.ds_getStage()      == 1         &&
                !DWM3000.ds_isErrorFrame()) {
                
                t2_rx = DWM3000.readRXTimestamp();
                DWM3000.clearSystemStatus();
                destination = DWM3000.getSenderID();
                DWM3000.setDestinationID(destination);
                
                curr_stage  = 1;
                stage_timer = millis();
            } else {
                DWM3000.clearSystemStatus();
                DWM3000.standardRX();
            }
        } else if (rx_status == 2) {
            DWM3000.clearSystemStatus();
            DWM3000.standardRX();
        }
        break;

    // STAGE 1: Sending Response back to the Tag
    case 1:
        DWM3000.ds_sendFrame(2);
        t3_tx    = DWM3000.readTXTimestamp();
        t_replyB = (int)(t3_tx - t2_rx); // Anchor's reply turnaround time
        
        DWM3000.clearSystemStatus();
        curr_stage  = 2;
        stage_timer = millis();
        break;

    // STAGE 2: Waiting for Final frame from the Tag
    case 2:
        if (millis() - stage_timer > WAIT_FOR_FINAL_MS) {
            digitalWrite(LED_PIN, LOW);
            resetToRX();
            break;
        }

        rx_status = DWM3000.receivedFrameSucc();
        if (rx_status == 1) {
            if (isNewPollForUs()) {
                t2_rx = DWM3000.readRXTimestamp();
                DWM3000.clearSystemStatus();
                destination = DWM3000.getSenderID();
                DWM3000.setDestinationID(destination);
                curr_stage  = 1;
                stage_timer = millis();
                break;
            }
            if (DWM3000.ds_getStage() == 3 && !DWM3000.ds_isErrorFrame()) {
                t6_rx    = DWM3000.readRXTimestamp();
                t_roundB = (int)(t6_rx - t3_tx); // Anchor's round trip time
                
                DWM3000.clearSystemStatus();
                DWM3000.standardRX();
                curr_stage  = 3;
                stage_timer = millis();
            } else {
                DWM3000.clearSystemStatus();
                DWM3000.standardRX();
            }
        } else if (rx_status == 2) {
            DWM3000.clearSystemStatus();
            DWM3000.standardRX();
        }
        break;

    // STAGE 3: Waiting for RTInfo (Tag's timing data) and Computing Distance
    case 3:
        if (millis() - stage_timer > WAIT_FOR_RTINFO_MS) {
            digitalWrite(LED_PIN, LOW);
            resetToRX();
            break;
        }

        rx_status = DWM3000.receivedFrameSucc();
        if (rx_status == 1) {
            if (isNewPollForUs()) {
                t2_rx = DWM3000.readRXTimestamp();
                DWM3000.clearSystemStatus();
                destination = DWM3000.getSenderID();
                DWM3000.setDestinationID(destination);
                curr_stage  = 1;
                stage_timer = millis();
                break;
            }
            
            // If we receive Stage 4 (RTInfo), we have all 4 timestamps to complete DS-TWR
            if (DWM3000.ds_getStage() == 4) {
                uint32_t tRoundA = DWM3000.read(RX_BUFFER_0_REG, 0x04);
                uint32_t tReplyA = DWM3000.read(RX_BUFFER_0_REG, 0x08);
                int clkOff = DWM3000.getRawClockOffset();
                DWM3000.clearSystemStatus();
                
                // Process the timestamps into physical time of flight
                int    ranging_time = DWM3000.ds_processRTInfo((int)tRoundA, (int)tReplyA, t_roundB, t_replyB, clkOff);
                double dist_cm      = DWM3000.convertToCM(ranging_time);
                
                // Physical boundary filter (0 to 45 metres) avoids timer wrap overflow artefacts
                if (ranging_time >= 0 && dist_cm >= 0.0 && dist_cm <= 4500.0) {
                    float raw_m = (float)(dist_cm / 100.0);
                    digitalWrite(LED_PIN, HIGH);
                    
                    // Store latest A1 distance securely
                    latest_d1 = raw_m;
                    last_d1_time = millis();
                    
                    // Print matching pair IMMEDIATELY to serial for logging
                    Serial.print("[Time: ");
                    Serial.print(millis() / 1000.0, 2);
                    Serial.print("s] A1: ");
                    Serial.print(latest_d1, 2);
                    Serial.print("m | A2 (ESP-NOW): ");
                    if (millis() - last_d2_time < 1000) {
                        Serial.print(latest_d2, 2);
                        Serial.println("m");
                    } else {
                        Serial.println("LOST");
                    }
                }
            } else {
                DWM3000.clearSystemStatus();
            }
            resetToRX();
            
        } else if (rx_status == 2) {
            DWM3000.clearSystemStatus();
            DWM3000.standardRX();
        }
        break;

    default:
        resetToRX();
        break;
    }

    // Yield back to the ESP32 WiFi stack to prevent watchdog starvation and radio freezing
    yield();
}