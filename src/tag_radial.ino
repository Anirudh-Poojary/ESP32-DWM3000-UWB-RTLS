// ============================================================
//  TAG (SINGLE) — High-Speed 1D Beacon
//  Configuration: 6.8 Mbps | Non-blocking DS-TWR
//  Project: UWB Radial Distance Tracking
// ============================================================

#include <SPI.h>

// ── Hardware Configuration ──────────────────────────────────
#define RST_PIN           27
#define CHIP_SELECT_PIN    4
#define LED_PIN            2

#define TAG_ID            10
#define ANCHOR_ID          1

// ── Timeout & Recovery Limits ───────────────────────────────
#define RX_TIMEOUT_MS        150
#define FAIL_RETRY_GAP_MS     25
#define GLOBAL_REBOOT_THRESHOLD 20 // Consecutive failures before triggering hardware reset

// ── DW3000 Register & System Constants ──────────────────────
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

// Math constants for Time-of-Flight (ToF) conversion
#define PS_UNIT    15.6500400641025641
#define SPEED_OF_LIGHT 0.029979245800
#define CLOCK_OFFSET_CHAN_5_CONSTANT -0.5731e-3f

// Base Addresses for DW3000 Internal Memory Map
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

static int ANTENNA_DELAY = 16350; // Calibrated hardware zero-point delay

// ORIGINAL 6.8 Mbps CONFIGURATION
// Array: Channel, Preamble length, TX Code, RX Code, PAC Size, Data Rate
int config[] = { 0x0, 5, 9, 0x00, 0x1, 0x0, 0x0 };

// ── Ranging State Machine Variables ─────────────────────────
int destination = ANCHOR_ID;
int sender      = TAG_ID;
static int rx_status  = 0;
static int curr_stage = 0;
static int global_loss_streak = 0;

// Hardware timestamp registers for DS-TWR math
static long long t_poll_tx  = 0;
static long long t_resp_rx  = 0;
static long long t_final_tx = 0;
static int       t_roundA   = 0;
static int       t_replyA   = 0;

// Non-blocking timeout trackers
static unsigned long last_rx_time  = 0;
static unsigned long fail_gap_time = 0;
static bool      in_fail_gap       = false;

// ── DWM3000 Hardware Abstraction Layer (HAL) ────────────────
// This class encapsulates all SPI communications, register 
// configurations, and protocol-specific operations required 
// to drive the Qorvo DW3110 UWB transceiver.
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

// Basic SPI selection and initialization
void DWM3000Class::spiSelect(uint8_t cs) { pinMode(cs, OUTPUT); digitalWrite(cs, HIGH); delay(5); }
void DWM3000Class::begin() { delay(5); pinMode(CHIP_SELECT_PIN, OUTPUT); SPI.begin(); delay(5); spiSelect(CHIP_SELECT_PIN); }

// Boot-up sequence: wakes chip, reads OTP calibration, sets standard 6.8 Mbps tuning
void DWM3000Class::init() {
    if (!checkForDevID()) return;
    
    // Wake up to IDLE_PLL state
    setBitHigh(GEN_CFG_AES_LOW_REG, 0x10, 4);
    while (!checkForIDLE()) delay(100);
    softReset(); delay(200);
    while (!checkForIDLE()) delay(100);
    
    // Extract OTP (One-Time Programmable) factory calibration
    uint32_t ldo_low = readOTP(0x04); 
    uint32_t ldo_high = readOTP(0x05); 
    uint32_t bias_tune = readOTP(0x0A);
    bias_tune = (bias_tune >> 16) & BIAS_CTRL_BIAS_MASK;
    
    // Apply Bias and LDO tuning
    if (ldo_low != 0 && ldo_high != 0 && bias_tune != 0) { 
        write(0x11, 0x1F, bias_tune); 
        write(0x0B, 0x08, 0x0100);
    }
    
    // Crystal (XTAL) trim calibration
    int xtrim = readOTP(0x1E); 
    xtrim = xtrim == 0 ? 0x2E : xtrim; 
    write(FS_CTRL_REG, 0x14, xtrim);
    
    // Apply core PHY parameters
    writeSysConfig();
    write(0x00, 0x3C, 0xFFFFFFFF); 
    write(0x00, 0x40, 0xFFFF); 
    write(0x0A, 0x00, 0x000900, 3);
    
    // RX Demodulator Tuning (Standard 6.8 Mbps settings from datasheet)
    write(0x3, 0x1C, 0x10000240); write(0x3, 0x20, 0x1B6DA489); write(0x3, 0x38, 0x0001C0FD);
    write(0x3, 0x3C, 0x0001C43E); write(0x3, 0x40, 0x0001C6BE); write(0x3, 0x44, 0x0001C77E); 
    write(0x3, 0x48, 0x0001CF36); write(0x3, 0x4C, 0x0001CFB5); write(0x3, 0x50, 0x0001CFF5);
    write(0x3, 0x18, 0xE5E5); 
    read(0x4, 0x20); 
    write(0x6, 0x0, 0x81101C);
    
    // TX Power Configuration (Adjusted for stable peak current draw)
    write(0x07, 0x34, 0x4); write(0x07, 0x48, 0x14); write(0x07, 0x1A, 0x0E); write(0x07, 0x1C, 0x1C071134);
    write(0x09, 0x00, 0x1F3C); write(0x09, 0x80, 0x81); write(0x11, 0x04, 0xB40200); write(0x11, 0x08, 0x80030738);
}

// Configures framing, channel, preamble codes, and RX analog calibration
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
    
    // Map Channel configuration
    int chan_ctrl_val = read(GEN_CFG_AES_HIGH_REG, 0x14);
    chan_ctrl_val &= (~0x1FFF); 
    chan_ctrl_val |= config[0];
    chan_ctrl_val |= 0x1F00 & (config[2] << 8); 
    chan_ctrl_val |= 0xF8 & (config[2] << 3);
    chan_ctrl_val |= 0x06 & (0x01 << 1);
    write(GEN_CFG_AES_HIGH_REG, 0x14, chan_ctrl_val);
    
    // Map Data Rate and Preamble Size
    int tx_fctrl_val = read(GEN_CFG_AES_LOW_REG, 0x24); 
    tx_fctrl_val |= (config[1] << 12);
    tx_fctrl_val |= (config[4] << 10);
    write(GEN_CFG_AES_LOW_REG, 0x24, tx_fctrl_val); 
    write(DRX_REG, 0x02, 0x81);
    
    write(RF_CONF_REG, 0x1C, 0x1C071134); write(FS_CTRL_REG, 0x00, 0x0F3C); write(RF_CONF_REG, 0x51, 0x14);
    write(RF_CONF_REG, 0x1A, 0x0E); write(FS_CTRL_REG, 0x08, 0x81); write(GEN_CFG_AES_LOW_REG, 0x44, 0x02); 
    write(PMSC_REG, 0x04, 0x300200); write(PMSC_REG, 0x08, 0x0138);
    
    // Block until PLL locks
    for (int i = 0; i < 100; i++) { if (read(GEN_CFG_AES_LOW_REG, 0x0) & 0x2) break; }
    
    // Trigger RX Analog Calibration
    int otp_val = read(OTP_IF_REG, 0x08); 
    otp_val |= 0x40; 
    write(OTP_IF_REG, 0x08, otp_val); 
    write(RX_TUNE_REG, 0x19, 0xF0);
    
    int ldo_ctrl_val = read(RF_CONF_REG, 0x48); 
    write(RF_CONF_REG, 0x48, (0x105 | 0x100 | 0x4 | 0x1)); 
    write(EXT_SYNC_REG, 0x0C, 0x020000);
    read(0x04, 0x0C); delay(20);
    
    write(EXT_SYNC_REG, 0x0C, 0x11);
    for (int i = 0; i < 100; i++) { if (read(EXT_SYNC_REG, 0x20)) break; delay(10); }
    
    write(EXT_SYNC_REG, 0x0C, 0x00); write(EXT_SYNC_REG, 0x20, 0x01); 
    write(RF_CONF_REG, 0x48, ldo_ctrl_val); write(0x0E, 0x02, 0x01);
    
    setTXAntennaDelay(ANTENNA_DELAY);
}

void DWM3000Class::configureAsTX() { write(RF_CONF_REG, 0x1C, 0x34); write(GEN_CFG_AES_HIGH_REG, 0x0C, 0xFDFDFDFD); }
void DWM3000Class::setupGPIO() { write(0x05, 0x08, 0xF0); }

// Packages and sends MAC frame for DS-TWR protocol (Sender ID, Dest ID, Stage)
void DWM3000Class::ds_sendFrame(int stage) { 
    setMode(1);
    write(0x14, 0x01, sender & 0xFF); 
    write(0x14, 0x02, destination & 0xFF); 
    write(0x14, 0x03, stage & 0x7); 
    setFrameLength(4);
    
    // If sending the Final frame (Stage 3), just TX. Otherwise, TX and immediately RX.
    if (stage == 3) { 
        standardTX(); 
    } else { 
        TXInstantRX();
    } 
    for (int i = 0; i < 100; i++) { if (sentFrameSucc()) break; delayMicroseconds(200); } 
}

// Packages the 12-byte RTInfo payload containing the Tag's TX/RX timestamps
void DWM3000Class::ds_sendRTInfo(int tRoundA, int tReplyA) { 
    setMode(1); 
    write(0x14, 0x01, destination & 0xFF); 
    write(0x14, 0x02, sender & 0xFF);
    write(0x14, 0x03, 4); 
    write(0x14, 0x04, (uint32_t)tRoundA, 4); 
    write(0x14, 0x08, (uint32_t)tReplyA, 4); 
    setFrameLength(12); 
    standardTX();
    
    for (int i = 0; i < 100; i++) { if (sentFrameSucc()) break; delayMicroseconds(200); } 
}

int  DWM3000Class::ds_getStage()    { return read(RX_BUFFER_0_REG, 0x03) & 0b111; }
bool DWM3000Class::ds_isErrorFrame(){ return ((read(RX_BUFFER_0_REG, 0x00) & 0x7) == 7); }
void DWM3000Class::ds_sendErrorFrame() { setMode(7); setFrameLength(3); writeFastCommand(0x01); }
void DWM3000Class::setMode(int mode) { write(0x14, 0x00, mode & 0x7); }

void DWM3000Class::setFrameLength(int frameLen) { 
    frameLen += FCS_LEN;
    int c = read(GEN_CFG_AES_LOW_REG, 0x24); 
    write(GEN_CFG_AES_LOW_REG, 0x24, (c & 0xFFFFFC00) | frameLen); 
}

void DWM3000Class::setTXAntennaDelay(int delay) { ANTENNA_DELAY = delay; write(0x01, 0x04, delay); }
void DWM3000Class::setSenderID(int senderID)  { sender = senderID; }
void DWM3000Class::setDestinationID(int destID){ destination = destID; }

// Check status flags for RX/TX completion
int  DWM3000Class::receivedFrameSucc() { 
    int s = read(GEN_CFG_AES_LOW_REG, 0x44); 
    if (s & SYS_STATUS_FRAME_RX_SUCC) return 1;
    if (s & SYS_STATUS_RX_ERR) return 2; 
    return 0; 
}
int  DWM3000Class::sentFrameSucc()    { return (read(GEN_CFG_AES_LOW_REG, 0x44) & SYS_STATUS_FRAME_TX_SUCC) ? 1 : 0; }
int  DWM3000Class::getSenderID()      { return read(RX_BUFFER_0_REG, 0x01) & 0xFF; }
int  DWM3000Class::getDestinationID() { return read(RX_BUFFER_0_REG, 0x02) & 0xFF; }
bool DWM3000Class::checkForIDLE()     { 
    return ((read(0x0F, 0x30) >> 16 & PMSC_STATE_IDLE) == PMSC_STATE_IDLE) ||
           ((read(0x00, 0x44) >> 16 & (SPIRDY_MASK | RCINIT_MASK)) == (SPIRDY_MASK | RCINIT_MASK));
}
bool DWM3000Class::checkSPI()         { return checkForDevID(); }

// Extract 40-bit internal hardware timestamps 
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

// Fast DWM3000 commands
void DWM3000Class::standardTX()  { writeFastCommand(0x01); }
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
void DWM3000Class::clearSystemStatus() { write(GEN_CFG_AES_LOW_REG, 0x44, 0x3F7FFFFF); }

// Internal SPI bitwise helpers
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

// Low-level SPI frame constructor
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
    
    // Initialize SPI and DWM3000 Hardware
    DWM3000.begin();
    DWM3000.hardReset(); delay(200);
    pinMode(LED_PIN, OUTPUT);
    
    if (!DWM3000.checkSPI()) { Serial.println("[ERROR] SPI failed!"); while (1); }
    while (!DWM3000.checkForIDLE()) delay(100);
    DWM3000.softReset(); delay(200);
    while (!DWM3000.checkForIDLE()) delay(100);
    
    DWM3000.init();
    DWM3000.setupGPIO();
    DWM3000.configureAsTX();
    DWM3000.setTXAntennaDelay(ANTENNA_DELAY);
    DWM3000.setSenderID(TAG_ID);
    DWM3000.clearSystemStatus();
    
    Serial.println("> TAG (6.8 Mbps SINGLE) — Ready <");
}

// ============================================================
// MAIN LOOP: NON-BLOCKING DS-TWR STATE MACHINE
// ============================================================
void loop() {

    // Prevent flooding the network if a recent polling attempt failed
    if (in_fail_gap) {
        if (millis() - fail_gap_time < FAIL_RETRY_GAP_MS) return;
        in_fail_gap = false;
    }

    switch (curr_stage) {

    // STAGE 0: Initiate Poll to the Anchor
    case 0: {
        DWM3000.setDestinationID(ANCHOR_ID);
        
        // Reset timing variables for the new transaction
        t_roundA = 0; t_replyA = 0; t_poll_tx = 0; t_resp_rx = 0; t_final_tx = 0;
        
        DWM3000.clearSystemStatus();
        DWM3000.ds_sendFrame(1); // Send Stage 1 (Poll)
        
        t_poll_tx    = DWM3000.readTXTimestamp();
        curr_stage   = 1;
        last_rx_time = millis();
        break;
    }

    // STAGE 1: Wait for Response from Anchor
    case 1:
        // [TIMEOUT CHECK] If the anchor doesn't reply within the window, log a failure
        if (millis() - last_rx_time > RX_TIMEOUT_MS) {
            digitalWrite(LED_PIN, LOW);
            global_loss_streak++;

            // UWB Hard Reset Protocol (Total system freeze recovery)
            if (global_loss_streak >= GLOBAL_REBOOT_THRESHOLD) {
                Serial.println("\n[!] ALL ANCHORS LOST. Performing UWB Hard Reset to reconnect...");
                global_loss_streak = 0;
                
                // --- FULL HARDWARE REBOOT ---
                DWM3000.hardReset();
                delay(10);
                
                // Re-initialize the chip from scratch
                DWM3000.init();
                DWM3000.setupGPIO();
                DWM3000.configureAsTX();
                DWM3000.setTXAntennaDelay(ANTENNA_DELAY);
                DWM3000.setSenderID(TAG_ID);
                DWM3000.clearSystemStatus();
                // ----------------------------
            }

            in_fail_gap   = true;
            fail_gap_time = millis();
            curr_stage    = 0;
            break;
        }

        rx_status = DWM3000.receivedFrameSucc();
        if (rx_status == 1) {
            // Valid response (Stage 2) received from Anchor
            if (!DWM3000.ds_isErrorFrame() && DWM3000.ds_getStage() == 2) {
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

    // STAGE 2: Transmit Final Frame back to Anchor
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

    // STAGE 3: Transmit RTInfo (Timing Data)
    case 3:
        DWM3000.clearSystemStatus();
        
        // Send the timing data to the anchor so it can calculate distance
        DWM3000.ds_sendRTInfo(t_roundA, t_replyA);
        
        curr_stage = 0;
        delay(25); // Minimal yield buffer before next cycle
        break;

    default:
        curr_stage = 0;
        break;
    }
    
    // Yield to WiFi/RTOS stack to prevent Watchdog Timer (WDT) panics
    yield();
}