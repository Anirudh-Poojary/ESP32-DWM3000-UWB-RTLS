// ============================================================
//  ANCHOR 1 (SINGLE) — Master Receiver & OLED Display
//  6.8 Mbps | Dual-Core OLED Offloading
// ============================================================

#include <Arduino.h>
#include <SPI.h>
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

// Fast timeouts optimized for 6.8 Mbps airtime
#define WAIT_FOR_FINAL_MS    50
#define WAIT_FOR_RTINFO_MS   50

// ── State Variables ─────────────────────────────────────────
float latest_d1 = -1.0;
unsigned long last_d1_time = 0;
unsigned long last_print_time = 0;
bool has_lkp = false;
float last_known_d1 = 0.0;

// ============================================================
// [DUAL CORE SETUP] FreeRTOS Task variables
// ============================================================
TaskHandle_t OledTaskHandle;
volatile bool trigger_oled_update = false;

// Core 0 Task: Handles the slow I2C OLED drawing asynchronously 
// so it doesn't block the highly time-sensitive UWB SPI interrupts on Core 1.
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

static int ANTENNA_DELAY = 16350; // Calibrated hardware delay

// ORIGINAL 6.8 Mbps CONFIGURATION
// Array: Channel, Preamble length, TX Code, RX Code, PAC Size, Data Rate
int config[] = { 0x0, 5, 9, 0x00, 0x1, 0x0, 0x0 };

// Ranging State Machine trackers
int destination = 0;
int sender      = 0;
static int rx_status  = 0;
static int curr_stage = 0;

// Hardware timestamp registers for DS-TWR math
static long long t2_rx = 0;
static long long t3_tx = 0;
static long long t6_rx = 0;

static int t_roundB = 0;
static int t_replyB = 0;
static unsigned long stage_timer = 0;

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

// Basic SPI selection
void DWM3000Class::spiSelect(uint8_t cs) { pinMode(cs, OUTPUT); digitalWrite(cs, HIGH); delay(5); }
void DWM3000Class::begin() { delay(5); pinMode(CHIP_SELECT_PIN, OUTPUT); SPI.begin(); delay(5); spiSelect(CHIP_SELECT_PIN); }

// Boot-up sequence: wakes chip, reads OTP calibration, sets standard 6.8 Mbps tuning
void DWM3000Class::init() {
    if (!checkForDevID()) return;
    
    // Wake up to IDLE_PLL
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
    
    // TX Power Configuration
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
    write(RF_CONF_REG, 0x48, (0x105 | 0x