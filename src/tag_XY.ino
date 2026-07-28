// ============================================================
//  TAG — Multi-Anchor Round-Robin Beacon
//  Full speed, no blocking delays, fixed reconnection logic
// ============================================================

#include <SPI.h>

// ── Pin definitions ─────────────────────────────────────────
#define RST_PIN           27
#define CHIP_SELECT_PIN    4
#define LED_PIN            2

// ── IDs ─────────────────────────────────────────────────────
#define TAG_ID            10
#define NUM_ANCHORS        2

// ── Timing ──────────────────────────────────────────────────
#define RX_TIMEOUT_MS        150
#define FAIL_RETRY_GAP_MS     25

// Lowered to 3 to instantly switch anchors if one misses a packet (e.g. due to WiFi ESP-NOW interrupts)
#define ANCHOR_FAIL_THRESHOLD   3   
// Lowered to 20 (~3 seconds of dead air) to auto-recover quickly instead of waiting 15+ seconds
#define GLOBAL_REBOOT_THRESHOLD 20

// ── DS-TWR / register constants ──────────────────────────────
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
#define PS_UNIT    15.6500400641025641
#define SPEED_OF_LIGHT 0.029979245800
#define CLOCK_OFFSET_CHAN_5_CONSTANT -0.5731e-3f

// Base Addresses for DW3000 Registers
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

static int ANTENNA_DELAY = 16350; // Calibrated baseline zero

// Configuration Array: Channel, Preamble, TX/RX Codes, PAC Size, Data Rate
int config[] = { 0x0, 5, 9, 0x00, 0x1, 0x0, 0x0 };

// ── Round-robin state ─────────────────────────────────────────
int target_anchors[NUM_ANCHORS] = {1, 2};
int current_anchor_idx = 0;

int destination = 0;
int sender      = 0;
static int rx_status  = 0;
static int curr_stage = 0;

// Per-anchor failure counters + global streak
static int anchor_lost[NUM_ANCHORS] = {0, 0};
static int global_loss_streak       = 0;

// Timestamps for DS-TWR math
static long long t_poll_tx  = 0;
static long long t_resp_rx  = 0;
static long long t_final_tx = 0;
static int       t_roundA   = 0;
static int       t_replyA   = 0;

// Non-blocking timers
static unsigned long last_rx_time  = 0;
static unsigned long fail_gap_time = 0;
static bool      in_fail_gap       = false;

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
    static void ds_sendRTInfo(int tRoundA, int tReplyA);
    static int  ds_getStage();
    static bool ds_isErrorFrame();
    static void ds_sendErrorFrame();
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

// Full initialization sequence based on Qorvo application notes
void DWM3000Class::init() {
    if (!checkForDevID()) { Serial.println("[ERROR] Dev ID wrong!"); return; }
    
    // Wake up from sleep to IDLE_PLL
    setBitHigh(GEN_CFG_AES_LOW_REG, 0x10, 4);
    while (!checkForIDLE()) delay(100);
    softReset(); delay(200);
    while (!checkForIDLE()) delay(100);
    
    // Read One-Time Programmable (OTP) calibration values
    uint32_t ldo_low = readOTP(0x04);
    uint32_t ldo_high = readOTP(0x05); 
    uint32_t bias_tune = readOTP(0x0A);
    bias_tune = (bias_tune >> 16) & BIAS_CTRL_BIAS_MASK;
    
    // Apply factory LDO and Bias tuning if available
    if (ldo_low != 0 && ldo_high != 0 && bias_tune != 0) { 
        write(0x11, 0x1F, bias_tune); 
        write(0x0B, 0x08, 0x0100);
    }
    
    // Apply Crystal (XTAL) trim for frequency accuracy
    int xtrim = readOTP(0x1E); 
    xtrim = xtrim == 0 ? 0x2E : xtrim; 
    write(FS_CTRL_REG, 0x14, xtrim);
    
    writeSysConfig();
    
    // Clear flags and prepare RX/TX paths
    write(0x00, 0x3C, 0xFFFFFFFF); 
    write(0x00, 0x40, 0xFFFF); 
    write(0x0A, 0x00, 0x000900, 3);
    
    // RX Demodulator Tuning (6.8 Mbps Specific)
    write(0x3, 0x1C, 0x10000240); write(0x3, 0x20, 0x1B6DA489); write(0x3, 0x38, 0x0001C0FD);
    write(0x3, 0x3C, 0x0001C43E); write(0x3, 0x40, 0x0001C6BE); write(0x3, 0x44, 0x0001C77E); 
    write(0x3, 0x48, 0x0001CF36); write(0x3, 0x4C, 0x0001CFB5); write(0x3, 0x50, 0x0001CFF5);
    write(0x3, 0x18, 0xE5E5); 
    read(0x4, 0x20); 
    write(0x6, 0x0, 0x81101C);
    
    // TX Power Configuration (Reduced to prevent ESP32 brownouts)
    write(0x07, 0x34, 0x4); write(0x07, 0x48, 0x14); write(0x07, 0x1A, 0x0E); write(0x07, 0x1C, 0x1C071134);
    write(0x09, 0x00, 0x1F3C); write(0x09, 0x80, 0x81); write(0x11, 0x04, 0xB40200); write(0x11, 0x08, 0x80030738);
    Serial.println("[INFO] DWM3000 init done.");
}

// Configures PHY/MAC registers for specific Channel and Preamble codes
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
    
    int chan_ctrl_val = read(GEN_CFG_AES_HIGH_REG, 0x14);
    chan_ctrl_val &= (~0x1FFF); 
    chan_ctrl_val |= config[0];
    chan_ctrl_val |= 0x1F00 & (config[2] << 8); 
    chan_ctrl_val |= 0xF8 & (config[2] << 3);
    chan_ctrl_val |= 0x06 & (0x01 << 1);
    write(GEN_CFG_AES_HIGH_REG, 0x14, chan_ctrl_val);
    
    int tx_fctrl_val = read(GEN_CFG_AES_LOW_REG, 0x24); 
    tx_fctrl_val |= (config[1] << 12);
    tx_fctrl_val |= (config[4] << 10);
    write(GEN_CFG_AES_LOW_REG, 0x24, tx_fctrl_val); 
    write(DRX_REG, 0x02, 0x81);
    
    write(RF_CONF_REG, 0x1C, 0x1C071134); write(FS_CTRL_REG, 0x00, 0x0F3C); write(RF_CONF_REG, 0x51, 0x14);
    write(RF_CONF_REG, 0x1A, 0x0E); write(FS_CTRL_REG, 0x08, 0x81); write(GEN_CFG_AES_LOW_REG, 0x44, 0x02);
    write(PMSC_REG, 0x04, 0x300200); write(PMSC_REG, 0x08, 0x0138);
    
    // Wait for PLL Lock
    for (int i = 0; i < 100; i++) { 
        if (read(GEN_CFG_AES_LOW_REG, 0x0) & 0x2) break;
    }
    
    // Calibrate Demodulator
    int otp_val = read(OTP_IF_REG, 0x08); 
    otp_val |= 0x40; 
    write(OTP_IF_REG, 0x08, otp_val); 
    write(RX_TUNE_REG, 0x19, 0xF0);
    
    int ldo_ctrl_val = read(RF_CONF_REG, 0x48); 
    write(RF_CONF_REG, 0x48, (0x105 | 0x100 | 0x4 | 0x1));
    write(EXT_SYNC_REG, 0x0C, 0x020000); 
    read(0x04, 0x0C); delay(20);
    write(EXT_SYNC_REG, 0x0C, 0x11);
    
    for (int i = 0; i < 100; i++) { 
        if (read(EXT_SYNC_REG, 0x20)) break; delay(10);
    }
    
    write(EXT_SYNC_REG, 0x0C, 0x00); 
    write(EXT_SYNC_REG, 0x20, 0x01); 
    write(RF_CONF_REG, 0x48, ldo_ctrl_val);
    write(0x0E, 0x02, 0x01); 
    
    setTXAntennaDelay(ANTENNA_DELAY);
}

void DWM3000Class::configureAsTX() { 
    write(RF_CONF_REG, 0x1C, 0x34); 
    write(GEN_CFG_AES_HIGH_REG, 0x0C, 0xFDFDFDFD); 
}
void DWM3000Class::setupGPIO() { 
    write(0x05, 0x08, 0xF0);
}

// Packages and transmits a standard 4-byte UWB control frame
void DWM3000Class::ds_sendFrame(int stage) {
    setMode(1);
    write(0x14, 0x01, sender      & 0xFF);
    write(0x14, 0x02, destination & 0xFF);
    write(0x14, 0x03, stage       & 0x7);
    setFrameLength(4);
    
    // If sending the Final frame (Stage 3), just TX. Otherwise, TX and immediately RX.
    if (stage == 3) {
        standardTX();
    } else {
        TXInstantRX();
    }
    for (int i = 0; i < 100; i++) { 
        if (sentFrameSucc()) break; delayMicroseconds(200);
    }
}

// Packages and transmits the 12-byte RTInfo payload containing the DS-TWR timing data
void DWM3000Class::ds_sendRTInfo(int tRoundA, int tReplyA) {
    setMode(1);
    write(0x14, 0x01, destination & 0xFF);
    write(0x14, 0x02, sender      & 0xFF);
    write(0x14, 0x03, 4);
    // Serialize timestamps into the payload buffer
    write(0x14, 0x04, (uint32_t)tRoundA, 4);
    write(0x14, 0x08, (uint32_t)tReplyA, 4);
    setFrameLength(12);
    standardTX();
    
    for (int i = 0; i < 100; i++) { 
        if (sentFrameSucc()) break; delayMicroseconds(200);
    }
}

int  DWM3000Class::ds_getStage()    { return read(RX_BUFFER_0_REG, 0x03) & 0b111;}
bool DWM3000Class::ds_isErrorFrame(){ return ((read(RX_BUFFER_0_REG, 0x00) & 0x7) == 7); }
void DWM3000Class::ds_sendErrorFrame() { setMode(7); setFrameLength(3); writeFastCommand(0x01);}
void DWM3000Class::setMode(int mode) { write(0x14, 0x00, mode & 0x7); }
void DWM3000Class::setFrameLength(int frameLen) {
    frameLen += FCS_LEN;
    int curr_cfg = read(GEN_CFG_AES_LOW_REG, 0x24);
    write(GEN_CFG_AES_LOW_REG, 0x24, (curr_cfg & 0xFFFFFC00) | frameLen);
}
void DWM3000Class::setTXAntennaDelay(int delay) { ANTENNA_DELAY = delay; write(0x01, 0x04, delay); }
void DWM3000Class::setSenderID(int senderID)  { sender      = senderID;}
void DWM3000Class::setDestinationID(int destID){ destination = destID; }

// Check System Status Register for Frame Reception flags
int DWM3000Class::receivedFrameSucc() { 
    int s = read(GEN_CFG_AES_LOW_REG, 0x44);
    if (s & SYS_STATUS_FRAME_RX_SUCC) return 1; 
    if (s & SYS_STATUS_RX_ERR) return 2; 
    return 0;
}
int  DWM3000Class::sentFrameSucc()    { return (read(GEN_CFG_AES_LOW_REG, 0x44) & SYS_STATUS_FRAME_TX_SUCC) ? 1 : 0;}
int  DWM3000Class::getSenderID()      { return read(RX_BUFFER_0_REG, 0x01) & 0xFF;}
int  DWM3000Class::getDestinationID() { return read(RX_BUFFER_0_REG, 0x02) & 0xFF; }
bool DWM3000Class::checkForIDLE()     { return ((read(0x0F, 0x30) >> 16 & PMSC_STATE_IDLE) == PMSC_STATE_IDLE) ||
                                       ((read(0x00, 0x44) >> 16 & (SPIRDY_MASK | RCINIT_MASK)) == (SPIRDY_MASK | RCINIT_MASK));}
bool DWM3000Class::checkSPI()         { return checkForDevID();}

// Extracts full 40-bit timestamps from RX/TX timestamp registers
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

void DWM3000Class::standardTX()  { writeFastCommand(0x01);}
void DWM3000Class::standardRX()  { writeFastCommand(0x02); }
void DWM3000Class::TXInstantRX() { writeFastCommand(0x0C); }

void DWM3000Class::softReset()   { 
    clearAONConfig(); 
    write(PMSC_REG, 0x04, 0x1);
    write(PMSC_REG, 0x00, 0x00, 2); delay(100); 
    write(PMSC_REG, 0x00, 0xFFFF); 
    write(PMSC_REG, 0x04, 0x00, 1); 
}

void DWM3000Class::hardReset()   { 
    pinMode(RST_PIN, OUTPUT);
    digitalWrite(RST_PIN, LOW); delay(10); 
    pinMode(RST_PIN, INPUT); 
}

void DWM3000Class::clearSystemStatus() { write(GEN_CFG_AES_LOW_REG, 0x44, 0x3F7FFFFF);}

// Utility functions for register manipulation
void DWM3000Class::setBit(int r, int s, int sh, bool b) { 
    uint8_t t = read8bit(r, s); 
    if (b) bitSet(t, sh); else bitClear(t, sh); 
    write(r, s, t); 
}
void DWM3000Class::setBitHigh(int r, int s, int sh) { setBit(r, s, sh, 1);}
void DWM3000Class::writeFastCommand(int cmd) { 
    int h = 0x81 | ((cmd & 0x1F) << 1); 
    int a[] = {h};
    sendBytes(a, 1, 0); 
}

uint32_t DWM3000Class::write(int b, int s, uint32_t d, int l) { return readOrWriteFullAddress(b, s, d, l, 1);}
uint32_t DWM3000Class::write(int b, int s, uint32_t d)        { return readOrWriteFullAddress(b, s, d, 0, 1);}
uint32_t DWM3000Class::read(int b, int s)                     { return readOrWriteFullAddress(b, s, 0, 0, 0);}
uint8_t  DWM3000Class::read8bit(int b, int s)                 { return (uint8_t)(read(b, s) >> 24);}

uint32_t DWM3000Class::readOTP(uint8_t addr) { 
    write(OTP_IF_REG, 0x04, addr); 
    write(OTP_IF_REG, 0x08, 0x02); 
    return read(OTP_IF_REG, 0x10);
}

// Low-level SPI Transaction Manager 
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


// ============================================================
// SYSTEM SETUP
// ============================================================
void setup() {
    Serial.begin(115200);
    delay(100);
    
    // Initialize SPI and Hardware 
    DWM3000.begin();
    DWM3000.hardReset();
    delay(200);
    pinMode(LED_PIN, OUTPUT);
    
    if (!DWM3000.checkSPI()) { Serial.println("[ERROR] SPI failed!"); while (1); }
    while (!DWM3000.checkForIDLE()) delay(100);
    DWM3000.softReset(); delay(200);
    while (!DWM3000.checkForIDLE()) delay(100);
    
    // Configure UWB registers
    DWM3000.init();
    DWM3000.setupGPIO();
    DWM3000.configureAsTX();
    DWM3000.setTXAntennaDelay(ANTENNA_DELAY);
    DWM3000.setSenderID(TAG_ID);
    DWM3000.clearSystemStatus();
    
    Serial.println("> TAG XY — Ready <");
    Serial.print("Polling A1 and A2 at max speed. RX_TIMEOUT=");
    Serial.print(RX_TIMEOUT_MS); Serial.println(" ms");
}

// ============================================================
// MAIN LOOP: DS-TWR STATE MACHINE (ROUND ROBIN)
// ============================================================
void loop() {

    // Non-blocking wait if we recently failed a poll
    if (in_fail_gap) {
        if (millis() - fail_gap_time < FAIL_RETRY_GAP_MS) return;
        in_fail_gap = false;
    }

    switch (curr_stage) {

    // STAGE 0: Initiate Round-Robin Poll
    case 0: {
        int anc = target_anchors[current_anchor_idx];
        DWM3000.setDestinationID(anc);
        
        // Reset timestamps
        t_roundA = 0; t_replyA = 0; t_poll_tx = 0; t_resp_rx = 0; t_final_tx = 0;
        
        DWM3000.clearSystemStatus();
        DWM3000.ds_sendFrame(1); // Send Stage 1 (Poll)
        
        t_poll_tx    = DWM3000.readTXTimestamp();
        curr_stage   = 1;
        last_rx_time = millis();
        break;
    }

    // STAGE 1: Wait for Anchor Response
    case 1:
        // [TIMEOUT CHECK] Immediately handle NLoS or dropped frames
        if (millis() - last_rx_time > RX_TIMEOUT_MS) {
            digitalWrite(LED_PIN, LOW);
            anchor_lost[current_anchor_idx]++;
            global_loss_streak++;

            Serial.print("[A"); Serial.print(target_anchors[current_anchor_idx]);
            Serial.print("] Timeout #"); Serial.print(anchor_lost[current_anchor_idx]);
            Serial.print(" | streak="); Serial.println(global_loss_streak);
            
            // Auto-switch to next anchor if current one is consistently failing
            if (anchor_lost[current_anchor_idx] >= ANCHOR_FAIL_THRESHOLD) {
                anchor_lost[current_anchor_idx] = 0;
                int prev = current_anchor_idx;
                current_anchor_idx = (current_anchor_idx + 1) % NUM_ANCHORS;
                
                Serial.print("[TAG] A"); Serial.print(target_anchors[prev]);
                Serial.print(" unresponsive → switching to A");
                Serial.println(target_anchors[current_anchor_idx]);
            }

            // UWB Hard Reset Protocol (Total system freeze recovery)
            if (global_loss_streak >= GLOBAL_REBOOT_THRESHOLD) {
                Serial.println("\n[!] ALL ANCHORS LOST. Performing UWB Hard Reset to reconnect...");
                global_loss_streak = 0;
                
                DWM3000.hardReset();
                delay(10);
                
                // Re-initialize the chip from scratch
                DWM3000.init();
                DWM3000.setupGPIO();
                DWM3000.configureAsTX();
                DWM3000.setTXAntennaDelay(ANTENNA_DELAY);
                DWM3000.setSenderID(TAG_ID);
                DWM3000.clearSystemStatus();
            }

            in_fail_gap   = true;
            fail_gap_time = millis();
            curr_stage    = 0;
            break; // Break out immediately to retry!
        }

        rx_status = DWM3000.receivedFrameSucc();
        if (rx_status == 1) {
            // Success: Valid Response (Stage 2) received from Anchor
            if (!DWM3000.ds_isErrorFrame() && DWM3000.ds_getStage() == 2) {
                anchor_lost[current_anchor_idx] = 0;
                global_loss_streak = 0;
                digitalWrite(LED_PIN, HIGH);
                DWM3000.clearSystemStatus();
                curr_stage = 2;
            } else {
                DWM3000.clearSystemStatus();
                DWM3000.standardRX();
            }
        } else if (rx_status == 2) {
            DWM3000.clearSystemStatus();
            DWM3000.standardRX();
        }
        break;

    // STAGE 2: Transmit Final Frame
    case 2:
        t_resp_rx  = DWM3000.readRXTimestamp();
        DWM3000.clearSystemStatus();
        
        DWM3000.ds_sendFrame(3); // Send Stage 3 (Final)
        
        t_final_tx = DWM3000.readTXTimestamp();
        
        // Calculate Tag-side elapsed times for DS-TWR formula
        t_roundA   = (int)(t_resp_rx  - t_poll_tx);
        t_replyA   = (int)(t_final_tx - t_resp_rx);
        
        DWM3000.clearSystemStatus();
        curr_stage = 3;
        break;

    // STAGE 3: Transmit RTInfo and rotate Anchor
    case 3:
        DWM3000.clearSystemStatus();
        
        // Package the calculated timing data and send it to the anchor
        DWM3000.ds_sendRTInfo(t_roundA, t_replyA);
        
        // Rotate to the next anchor in the round-robin sequence
        current_anchor_idx = (current_anchor_idx + 1) % NUM_ANCHORS;
        curr_stage = 0;
        
        delay(25); // Minimal yield buffer
        break;

    default:
        curr_stage = 0;
        break;
    }
    
    // Yield to WiFi stack to prevent WDT (Watchdog Timer) resets
    yield();
}