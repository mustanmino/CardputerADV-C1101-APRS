/**
 * @file APRS_Sender_CardputerAdv.ino
 * @brief Dedicated TX-Only 433.800 MHz APRS Transmitter for M5Stack Cardputer-Adv + Cap CC1101
 *
 * Configuration:
 *   - Callsign  : TB1ZEP
 *   - Location  : None (positionless APRS packet)
 *   - Message   : "TB1ZEP Test 73"
 *   - Frequency : 433.800 MHz (70cm Amateur APRS)
 *   - Mode      : TX-Only (CC1101 stays in IDLE/Standby when not transmitting; RX is never enabled)
 *   - Modulation: 1200 baud Bell 202 CP-AFSK (1200 Hz Mark / 2200 Hz Space) over GFSK/FM via GDO0
 *
 * Hardware Pin Mapping (M5Stack Cardputer-Adv -> Cap CC1101):
 *   - CC1101_CS     : GPIO 5
 *   - CC1101_GDO0   : GPIO 15 (Asynchronous Serial TX Data Input to CC1101)
 *   - CC1101_RF_SW0 : GPIO 13 (HIGH = 1 for 433 MHz band)
 *   - CC1101_GDO2   : Internal RF_SW1 on Cap CC1101 (LOW = 0 for 433 MHz band)
 *   - SPI_SCLK      : GPIO 40
 *   - SPI_MOSI      : GPIO 14
 *   - SPI_MISO      : GPIO 39
 *   - NFC_CS        : GPIO 6  (Held HIGH to keep ST25R3916 deselected on shared SPI)
 *   - SD_CS         : GPIO 12 (Held HIGH to keep MicroSD deselected on shared SPI)
 */

#include <M5Cardputer.h>
#include <SPI.h>
#include <RadioLib.h>
#include <driver/gpio.h>

// ---------------------------------------------------------------------------
// Hardware Pins (Cardputer-Adv + Cap CC1101)
// ---------------------------------------------------------------------------
static constexpr int PIN_POWER_EN      = 3;
static constexpr int PIN_CC1101_CS     = 5;
static constexpr int PIN_CC1101_GDO0   = 15;
static constexpr int PIN_CC1101_RF_SW0 = 13;
static constexpr int PIN_SPI_SCLK      = 40;
static constexpr int PIN_SPI_MOSI      = 14;
static constexpr int PIN_SPI_MISO      = 39;
static constexpr int PIN_NFC_CS        = 6;
static constexpr int PIN_SD_CS         = 12;

// ---------------------------------------------------------------------------
// Fixed APRS Station & RF Parameters
// ---------------------------------------------------------------------------
static constexpr const char* CALLSIGN_STR   = "TB1ZEP";
static constexpr const char* DEST_CALLSIGN  = "APRS";
static constexpr const char* DEFAULT_MSG    = "TB1ZEP Test 73";
static constexpr uint32_t    TX_FREQ_HZ     = 433800000UL; // Exact 433.800 MHz
static constexpr float       TX_FREQ_MHZ    = 433.800f;

// Bell 202 AFSK-over-FM parameters
static constexpr uint32_t AFSK_BAUD         = 1200;
static constexpr uint32_t BELL202_MARK_HZ   = 1200;
static constexpr uint32_t BELL202_SPACE_HZ  = 2200;
static constexpr size_t   PREAMBLE_FLAGS    = 80;   // ~533 ms 0x7E TXDelay so HT battery-save & squelch wake up cleanly!
static constexpr size_t   TAIL_FLAGS        = 6;    // ~40 ms 0x7E postamble

// CC1101 GFSK settings: 9.6 kbps gives ~4.8 kHz Gaussian pulse filter (smooths square edges into clean sine!)
static constexpr uint32_t CC1101_ASYNC_BR   = 9600UL;
static constexpr uint32_t CC1101_FM_DEV_HZ  = 3000UL; // +/-3.0 kHz sweet-spot FM deviation (zero IF clipping on NFM & WFM HTs!)

// Selectable options via Cardputer keyboard
static constexpr int8_t   POWER_PRESETS[]   = { 10, 7, 5, 0, -10 };
static constexpr size_t   NUM_POWER_PRESETS = sizeof(POWER_PRESETS) / sizeof(POWER_PRESETS[0]);

static constexpr uint32_t BEACON_INTERVALS_SEC[] = { 60, 30, 15, 120, 300, 0 }; // 0 = Manual Only
static constexpr size_t   NUM_BEACON_INTERVALS   = sizeof(BEACON_INTERVALS_SEC) / sizeof(BEACON_INTERVALS_SEC[0]);

enum class PacketFormat : uint8_t {
    STATUS   = 0,   // ">TB1ZEP Test 73"                         (Positionless APRS Status report)
    POSITION = 1,   // "!3955.50N/03251.25E>TB1ZEP Test 73"      (Position APRS - required by some HTs like Anytone/UV-K5!)
    BULLETIN = 2    // ":BLN1     :TB1ZEP Test 73"               (Positionless APRS Bulletin message)
};

enum class DigiPathPreset : uint8_t {
    WIDE1_WIDE2 = 0, // WIDE1-1,WIDE2-1
    WIDE1_ONLY  = 1, // WIDE1-1
    DIRECT      = 2  // (no digipeaters)
};

// Pass SPI explicitly so RadioLib's ArduinoHal never overwrites Cardputer SPI pins!
Module cc1101Mod(PIN_CC1101_CS, PIN_CC1101_GDO0, RADIOLIB_NC, RADIOLIB_NC, SPI);
CC1101 radio(&cc1101Mod);

// Runtime state
bool           radioReady       = false;
bool           isTransmitting   = false;
bool           beepEnabled      = true;
bool           editMode         = false;
uint8_t        srcSSID          = 0; // 0 -> "TB1ZEP" (can cycle 0, 7, 9 with [S])
size_t         powerIdx         = 0; // Default 10 dBm
size_t         intervalIdx      = 0; // Default 60s auto-beacon (press [A] to change or set Manual)
PacketFormat   pktFormat        = PacketFormat::STATUS;
DigiPathPreset pathPreset       = DigiPathPreset::WIDE1_WIDE2;

char           messageBuf[68]   = "TB1ZEP Test 73";
char           editBuf[68]      = {0};

uint32_t       txCount          = 0;
uint32_t       lastTxDoneMs     = 0;
uint32_t       nextAutoTxMs     = 0;
uint32_t       lastUiTickMs     = 0;

// Bit buffer for NRZI-encoded HDLC stream (max ~1500 bits)
static constexpr size_t MAX_NRZI_BITS = 2048;
static uint8_t nrziTones[MAX_NRZI_BITS];

// ---------------------------------------------------------------------------
// Cap CC1101 433 MHz Band Switch Lock (RF_SW0 = 1, RF_SW1/GDO2 = 0)
// ---------------------------------------------------------------------------
void lockRfSwitch433MHz() {
    pinMode(PIN_CC1101_RF_SW0, OUTPUT);
    digitalWrite(PIN_CC1101_RF_SW0, HIGH); // RF_SW0 = 1

    // GDO2 drives RF_SW1 on Cap CC1101: HW_TO_0 + NORM drives GDO2 LOW (0) -> 433 MHz path
    radio.setDIOMapping(2, RADIOLIB_CC1101_GDOX_HW_TO_0 | RADIOLIB_CC1101_GDO2_NORM);
}

// ---------------------------------------------------------------------------
// Format Helpers
// ---------------------------------------------------------------------------
void buildAprsInfoString(char* outInfo, size_t maxLen) {
    if (pktFormat == PacketFormat::STATUS) {
        snprintf(outInfo, maxLen, ">%s", messageBuf);
    } else if (pktFormat == PacketFormat::POSITION) {
        snprintf(outInfo, maxLen, "!3955.50N/03251.25E>%s", messageBuf);
    } else {
        snprintf(outInfo, maxLen, ":BLN1     :%s", messageBuf);
    }
}

const char* getPathString() {
    switch (pathPreset) {
        case DigiPathPreset::WIDE1_WIDE2: return "WIDE1-1,WIDE2-1";
        case DigiPathPreset::WIDE1_ONLY:  return "WIDE1-1";
        case DigiPathPreset::DIRECT:      return "DIRECT";
    }
    return "WIDE1-1,WIDE2-1";
}

// ---------------------------------------------------------------------------
// AX.25 UI Frame + HDLC Bit-Stuffing + NRZI Encoder
// ---------------------------------------------------------------------------
size_t buildAx25UiFrame(uint8_t* outFrame, const char* infoStr) {
    size_t pos = 0;

    // 1. Destination Address: "APRS  " (ASCII << 1) + SSID 0 (Command bit C=1 -> 0xE0)
    char dstPadded[6] = { ' ', ' ', ' ', ' ', ' ', ' ' };
    for (size_t i = 0; i < 6 && DEST_CALLSIGN[i] != '\0'; i++) {
        dstPadded[i] = DEST_CALLSIGN[i];
    }
    for (size_t i = 0; i < 6; i++) {
        outFrame[pos++] = (uint8_t)((uint8_t)dstPadded[i] << 1);
    }
    outFrame[pos++] = 0xE0 | ((0 & 0x0F) << 1) | 0x00;

    // 2. Source Address: "TB1ZEP" (ASCII << 1) + srcSSID
    char srcPadded[6] = { ' ', ' ', ' ', ' ', ' ', ' ' };
    for (size_t i = 0; i < 6 && CALLSIGN_STR[i] != '\0'; i++) {
        srcPadded[i] = CALLSIGN_STR[i];
    }
    for (size_t i = 0; i < 6; i++) {
        outFrame[pos++] = (uint8_t)((uint8_t)srcPadded[i] << 1);
    }
    bool noDigis = (pathPreset == DigiPathPreset::DIRECT);
    outFrame[pos++] = 0x60 | ((srcSSID & 0x0F) << 1) | (noDigis ? 0x01 : 0x00);

    // 3. Optional Digipeater Addresses
    if (pathPreset == DigiPathPreset::WIDE1_WIDE2) {
        const char* d1 = "WIDE1 ";
        for (size_t i = 0; i < 6; i++) outFrame[pos++] = (uint8_t)((uint8_t)d1[i] << 1);
        outFrame[pos++] = 0x60 | (1 << 1) | 0x00;

        const char* d2 = "WIDE2 ";
        for (size_t i = 0; i < 6; i++) outFrame[pos++] = (uint8_t)((uint8_t)d2[i] << 1);
        outFrame[pos++] = 0x60 | (1 << 1) | 0x01; // End of address field
    } else if (pathPreset == DigiPathPreset::WIDE1_ONLY) {
        const char* d1 = "WIDE1 ";
        for (size_t i = 0; i < 6; i++) outFrame[pos++] = (uint8_t)((uint8_t)d1[i] << 1);
        outFrame[pos++] = 0x60 | (1 << 1) | 0x01; // End of address field
    }

    // 4. Control (UI = 0x03) & PID (No Layer 3 = 0xF0)
    outFrame[pos++] = 0x03;
    outFrame[pos++] = 0xF0;

    // 5. APRS Information Field (no position, text message)
    size_t infoLen = strlen(infoStr);
    memcpy(outFrame + pos, infoStr, infoLen);
    pos += infoLen;

    // 6. AX.25 Frame Check Sequence (CRC-16/X.25, poly 0x8408, init 0xFFFF, xorout 0xFFFF)
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < pos; i++) {
        crc ^= outFrame[i];
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0x8408;
            } else {
                crc >>= 1;
            }
        }
    }
    crc ^= 0xFFFF;
    outFrame[pos++] = (uint8_t)(crc & 0xFF);        // FCS low byte first
    outFrame[pos++] = (uint8_t)((crc >> 8) & 0xFF); // FCS high byte second

    return pos;
}

size_t encodeHdlcNrziStream(const uint8_t* ax25Frame, size_t frameLen, uint8_t* outTones, size_t maxBits) {
    size_t bitCount = 0;
    uint8_t currentTone = 1; // 1 = Mark (1200 Hz), 0 = Space (2200 Hz)

    auto pushRawBit = [&](uint8_t hdlcBit) {
        if (bitCount >= maxBits) return;
        // NRZI: '0' bit toggles tone, '1' bit keeps tone unchanged
        if (hdlcBit == 0) {
            currentTone ^= 1;
        }
        outTones[bitCount++] = currentTone;
    };

    // 1. Preamble 0x7E flags (sent LSB-first, NO bit-stuffing)
    for (size_t f = 0; f < PREAMBLE_FLAGS; f++) {
        for (uint8_t b = 0; b < 8; b++) {
            pushRawBit((0x7E >> b) & 0x01);
        }
    }

    // 2. Frame bytes (LSB-first, WITH HDLC zero-insertion after five consecutive '1's)
    uint8_t consecutiveOnes = 0;
    for (size_t i = 0; i < frameLen; i++) {
        uint8_t byteVal = ax25Frame[i];
        for (uint8_t b = 0; b < 8; b++) {
            uint8_t bit = (byteVal >> b) & 0x01;
            pushRawBit(bit);
            if (bit == 1) {
                consecutiveOnes++;
                if (consecutiveOnes == 5) {
                    pushRawBit(0); // Stuff a '0' bit
                    consecutiveOnes = 0;
                }
            } else {
                consecutiveOnes = 0;
            }
        }
    }

    // 3. Tail 0x7E flags (LSB-first, NO bit-stuffing)
    for (size_t f = 0; f < TAIL_FLAGS; f++) {
        for (uint8_t b = 0; b < 8; b++) {
            pushRawBit((0x7E >> b) & 0x01);
        }
    }

    return bitCount;
}

// ---------------------------------------------------------------------------
// Zero-Jitter 10 MHz Hardware RMT Continuous-Phase Bell 202 AFSK Modulator
// Immune to ESP32-S3 USB CDC & FreeRTOS 1 ms tick interrupts!
// ---------------------------------------------------------------------------
static constexpr size_t MAX_RMT_SYMBOLS = 2600;
static rmt_data_t rmtTxSymbols[MAX_RMT_SYMBOLS];

void streamBell202AfskOnGdo0(const uint8_t* tones, size_t numBits) {
    uint32_t phase = 0;
    uint8_t prevLevel = 1;
    uint32_t pulseTicks = 0;
    uint64_t totalTicks = ((uint64_t)numBits * 10000000ULL) / (uint64_t)AFSK_BAUD;
    size_t symIdx = 0;
    bool firstHalf = true;

    for (uint64_t tick = 0; tick < totalTicks; tick++) {
        size_t bitIdx = (size_t)((tick * (uint64_t)AFSK_BAUD) / 10000000ULL);
        if (bitIdx >= numBits) bitIdx = numBits - 1;

        // 10 MHz (0.1 us) phase steps: 1200 Hz -> 515396, 2200 Hz -> 944893
        phase += tones[bitIdx] ? 515396UL : 944893UL;
        uint8_t level = (phase < 0x80000000UL) ? 1 : 0;

        if (level == prevLevel && pulseTicks < 30000) {
            pulseTicks++;
        } else {
            if (symIdx < MAX_RMT_SYMBOLS) {
                if (firstHalf) {
                    rmtTxSymbols[symIdx].val = 0;
                    rmtTxSymbols[symIdx].duration0 = pulseTicks;
                    rmtTxSymbols[symIdx].level0 = prevLevel;
                    firstHalf = false;
                } else {
                    rmtTxSymbols[symIdx].duration1 = pulseTicks;
                    rmtTxSymbols[symIdx].level1 = prevLevel;
                    symIdx++;
                    firstHalf = true;
                }
            }
            prevLevel = level;
            pulseTicks = 1;
        }
    }

    if (pulseTicks > 0 && symIdx < MAX_RMT_SYMBOLS) {
        if (firstHalf) {
            rmtTxSymbols[symIdx].val = 0;
            rmtTxSymbols[symIdx].duration0 = pulseTicks;
            rmtTxSymbols[symIdx].level0 = prevLevel;
            rmtTxSymbols[symIdx].duration1 = 10;
            rmtTxSymbols[symIdx].level1 = 0;
            symIdx++;
        } else {
            rmtTxSymbols[symIdx].duration1 = pulseTicks;
            rmtTxSymbols[symIdx].level1 = prevLevel;
            symIdx++;
        }
    }

    if (rmtInit(PIN_CC1101_GDO0, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_2, 10000000)) {
        rmtSetEOT(PIN_CC1101_GDO0, LOW);
        rmtWrite(PIN_CC1101_GDO0, rmtTxSymbols, symIdx, 4000);
        rmtDeinit(PIN_CC1101_GDO0);
    }
    pinMode(PIN_CC1101_GDO0, INPUT);
}

// ---------------------------------------------------------------------------
// Initialize CC1101 in TX-Only Standby Mode (No Receiving)
// ---------------------------------------------------------------------------
bool initRadioTxOnly() {
    ConfigFSK_t cfg;
    cfg.frequency          = TX_FREQ_HZ;
    cfg.bitRate            = CC1101_ASYNC_BR;
    cfg.frequencyDeviation = CC1101_FM_DEV_HZ;
    cfg.receiverBandwidth  = RADIOLIB_UNIT_KILO(58.0f);
    cfg.power              = POWER_PRESETS[powerIdx];
    cfg.preambleLength     = 16;

    int16_t state = radio.begin(cfg);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[CC1101] radio.begin() failed, code: %d\n", state);
        radioReady = false;
        return false;
    }

    // Exact integer Hz carrier (433,800,000 Hz), GFSK Gaussian pulse shaping, SmartRF 433 MHz PA & VCO calibration
    radio.setFrequency(TX_FREQ_HZ);
    radio.setDataShaping(RADIOLIB_SHAPING_0_5);
    radio.setOutputPower(POWER_PRESETS[powerIdx]);

    uint8_t cmdIdle = RADIOLIB_CC1101_CMD_IDLE;
    cc1101Mod.SPItransferStream(&cmdIdle, 1, true, NULL, NULL, 0, false);
    cc1101Mod.SPIwriteRegister(RADIOLIB_CC1101_REG_FSCTRL1, 0x06);
    cc1101Mod.SPIwriteRegister(RADIOLIB_CC1101_REG_FREND0,  0x10);
    cc1101Mod.SPIwriteRegister(RADIOLIB_CC1101_REG_FSCAL3,  0xE9);
    cc1101Mod.SPIwriteRegister(RADIOLIB_CC1101_REG_FSCAL2,  0x2A);
    cc1101Mod.SPIwriteRegister(RADIOLIB_CC1101_REG_FSCAL1,  0x00);
    cc1101Mod.SPIwriteRegister(RADIOLIB_CC1101_REG_FSCAL0,  0x1F);
    if (POWER_PRESETS[powerIdx] == 10) {
        const uint8_t maxPa433[8] = { 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0 };
        cc1101Mod.SPIwriteRegisterBurst(RADIOLIB_CC1101_REG_PATABLE | RADIOLIB_CC1101_CMD_BURST, maxPa433, 8);
    }
    uint8_t cmdCal = RADIOLIB_CC1101_CMD_CAL;
    cc1101Mod.SPItransferStream(&cmdCal, 1, true, NULL, NULL, 0, false);
    delay(2);

    // Lock Cap CC1101 SP3T switch to 433 MHz band and park CC1101 in IDLE/Standby (NO RX!)
    lockRfSwitch433MHz();
    radio.standby();
    lockRfSwitch433MHz();

    pinMode(PIN_CC1101_GDO0, INPUT);

    radioReady = true;
    Serial.printf("[CC1101] Ready (TX-ONLY Standby) @ 433.800 MHz | Power: %d dBm\n",
                  (int)POWER_PRESETS[powerIdx]);
    return true;
}

// ---------------------------------------------------------------------------
// Display UI (240x135 Cardputer-Adv TFT)
// ---------------------------------------------------------------------------
void drawUI() {
    auto& disp = M5Cardputer.Display;
    disp.startWrite();
    disp.fillScreen(TFT_BLACK);

    // Top Header Bar
    uint16_t headerColor = isTransmitting ? disp.color565(180, 20, 20) : disp.color565(15, 55, 95);
    disp.fillRect(0, 0, 240, 22, headerColor);
    disp.setTextSize(1);
    disp.setCursor(5, 3);
    disp.setTextColor(TFT_WHITE);
    disp.print("433.800 MHz");

    disp.setCursor(82, 3);
    disp.setTextColor(TFT_YELLOW);
    disp.print("APRS TX-ONLY");

    disp.setCursor(166, 3);
    if (isTransmitting) {
        disp.setTextColor(TFT_WHITE);
        disp.print("[ON AIR]");
    } else if (!radioReady) {
        disp.setTextColor(TFT_RED);
        disp.print("[RF ERR]");
    } else {
        disp.setTextColor(TFT_GREEN);
        disp.printf("TX#%lu", (unsigned long)txCount);
    }

    // Sub-bar: RF Power + Auto-Beacon Countdown +RX Disabled indicator
    disp.fillRect(0, 22, 240, 14, disp.color565(28, 28, 28));
    disp.setCursor(5, 25);
    disp.setTextColor(TFT_CYAN);
    disp.printf("Pwr:%ddBm", (int)POWER_PRESETS[powerIdx]);

    disp.setCursor(68, 25);
    disp.setTextColor(TFT_LIGHTGREY);
    disp.print("RX:OFF");

    disp.setCursor(116, 25);
    uint32_t intervalSec = BEACON_INTERVALS_SEC[intervalIdx];
    if (intervalSec == 0) {
        disp.setTextColor(TFT_ORANGE);
        disp.print("Beacon:MANUAL");
    } else {
        uint32_t now = millis();
        uint32_t remSec = (nextAutoTxMs > now) ? ((nextAutoTxMs - now + 999) / 1000) : 0;
        disp.setTextColor(TFT_GREENYELLOW);
        disp.printf("Auto:%lus (%lus)", (unsigned long)intervalSec, (unsigned long)remSec);
    }

    if (editMode) {
        // Message Editor Screen
        disp.setCursor(6, 44);
        disp.setTextColor(TFT_YELLOW);
        disp.println("Edit APRS Message (No GPS):");

        disp.drawRect(4, 58, 232, 36, TFT_CYAN);
        disp.setCursor(8, 64);
        disp.setTextColor(TFT_WHITE);
        disp.printf("%s_", editBuf);

        disp.setCursor(6, 102);
        disp.setTextColor(TFT_SILVER);
        disp.print("[ENTER]:Save  [DEL]:Bksp  [`]:Cancel");
    } else {
        // Station / Packet Preview Area
        char infoPreview[84] = {0};
        buildAprsInfoString(infoPreview, sizeof(infoPreview));

        // Callsign & Destination
        disp.setCursor(5, 41);
        disp.setTextColor(TFT_DARKGREY);
        disp.print("Call: ");
        disp.setTextColor(TFT_GREEN);
        if (srcSSID > 0) {
            disp.printf("%s-%u", CALLSIGN_STR, srcSSID);
        } else {
            disp.print(CALLSIGN_STR);
        }
        disp.setTextColor(TFT_DARKGREY);
        disp.print(" > ");
        disp.setTextColor(TFT_CYAN);
        disp.print(DEST_CALLSIGN);

        // Path & Format
        disp.setCursor(5, 54);
        disp.setTextColor(TFT_DARKGREY);
        disp.print("Path: ");
        disp.setTextColor(TFT_SILVER);
        disp.print(getPathString());
        disp.setTextColor(TFT_MAGENTA);
        const char* fmtStr = (pktFormat == PacketFormat::STATUS) ? "STATUS" :
                             ((pktFormat == PacketFormat::POSITION) ? "POS" : "BLN1");
        disp.printf(" [%s]", fmtStr);

        // Positionless indicator + Message Box
        disp.drawRoundRect(4, 67, 232, 34, 3, isTransmitting ? TFT_RED : disp.color565(60, 90, 130));
        disp.setCursor(9, 71);
        disp.setTextColor(TFT_YELLOW);
        disp.print("Payload (No Location):");
        disp.setCursor(9, 84);
        disp.setTextColor(TFT_WHITE);
        disp.printf("%.36s", infoPreview);

        // Last TX status line
        disp.setCursor(5, 106);
        if (isTransmitting) {
            disp.setTextColor(TFT_RED);
            disp.print(">>> TRANSMITTING BELL 202 AFSK... <<<");
        } else if (txCount == 0) {
            disp.setTextColor(TFT_SILVER);
            disp.print("Press [SPACE] / [ENTER] / [T] to TX!");
        } else {
            uint32_t agoSec = (millis() - lastTxDoneMs) / 1000;
            disp.setTextColor(TFT_GREEN);
            disp.printf("Last TX: %lus ago  (Idle/Standby)", (unsigned long)agoSec);
        }
    }

    // Bottom Shortcut Bar
    disp.fillRect(0, 121, 240, 14, disp.color565(20, 20, 42));
    disp.setCursor(4, 124);
    disp.setTextColor(TFT_CYAN);
    disp.print("SPC/T:TX A:Auto P:Pwr D:Path K:Type E:Msg");

    disp.endWrite();
}

// ---------------------------------------------------------------------------
// Transmit APRS Frame (433.800 MHz, Bell 202 1200bd AFSK, TX-Only)
// ---------------------------------------------------------------------------
void transmitAprsNow() {
    if (!radioReady && !initRadioTxOnly()) {
        drawUI();
        return;
    }

    char infoStr[84] = {0};
    buildAprsInfoString(infoStr, sizeof(infoStr));

    uint8_t ax25Frame[160] = {0};
    size_t frameLen = buildAx25UiFrame(ax25Frame, infoStr);
    size_t numBits  = encodeHdlcNrziStream(ax25Frame, frameLen, nrziTones, MAX_NRZI_BITS);

    isTransmitting = true;
    drawUI();

    if (srcSSID > 0) {
        Serial.printf("[APRS TX #%lu] %s-%u>%s", (unsigned long)(txCount + 1), CALLSIGN_STR, srcSSID, DEST_CALLSIGN);
    } else {
        Serial.printf("[APRS TX #%lu] %s>%s", (unsigned long)(txCount + 1), CALLSIGN_STR, DEST_CALLSIGN);
    }
    if (pathPreset != DigiPathPreset::DIRECT) {
        Serial.printf(",%s", getPathString());
    }
    Serial.printf(":%s  (433.800 MHz, %d dBm, %u bits)\n",
                  infoStr, (int)POWER_PRESETS[powerIdx], (unsigned)numBits);

    pinMode(PIN_CC1101_GDO0, INPUT);
    lockRfSwitch433MHz();

    // Enter CC1101 Asynchronous Direct TX Mode (maps GDO0 as Async Serial Input & strobes STX)
    int16_t state = radio.transmitDirectAsync();
    lockRfSwitch433MHz();

    if (state == RADIOLIB_ERR_NONE) {
        uint32_t waitStart = millis();
        while (millis() - waitStart < 10) {
            uint8_t marc = cc1101Mod.SPIreadRegister(RADIOLIB_CC1101_REG_MARCSTATE | RADIOLIB_CC1101_CMD_ACCESS_STATUS_REG) & 0x1F;
            if (marc == RADIOLIB_CC1101_MARC_STATE_TX) break;
        }
        delay(5);
        streamBell202AfskOnGdo0(nrziTones, numBits);
    } else {
        Serial.printf("[CC1101] transmitDirectAsync() failed, code: %d\n", state);
    }

    // Immediately return CC1101 to IDLE/Standby — NEVER enter RX mode!
    pinMode(PIN_CC1101_GDO0, INPUT);
    radio.standby();
    lockRfSwitch433MHz();

    isTransmitting = false;
    if (state == RADIOLIB_ERR_NONE) {
        txCount++;
        lastTxDoneMs = millis();
        if (beepEnabled) {
            M5Cardputer.Speaker.tone(2200, 35);
        }
        Serial.println(F("[APRS TX] Done -> CC1101 returned to IDLE/Standby (RX OFF)."));
    }

    uint32_t intervalSec = BEACON_INTERVALS_SEC[intervalIdx];
    if (intervalSec > 0) {
        nextAutoTxMs = millis() + (intervalSec * 1000UL);
    }
    drawUI();
}

// ---------------------------------------------------------------------------
// Arduino Setup & Main Loop
// ---------------------------------------------------------------------------
void setup() {
    auto cfg = M5.config();
    M5Cardputer.begin(cfg, true);
    Serial.begin(115200);

    M5Cardputer.Display.setRotation(1);
    M5Cardputer.Display.fillScreen(TFT_BLACK);

    // Enable Cap CC1101 3.3V Buck Regulator (POWER_EN on GPIO 3 -> JW5712 EN)
    pinMode(PIN_POWER_EN, OUTPUT);
    digitalWrite(PIN_POWER_EN, HIGH);

    // Deselect other shared SPI peripherals on Cardputer-Adv + Cap CC1101
    pinMode(PIN_NFC_CS, OUTPUT);
    digitalWrite(PIN_NFC_CS, HIGH);
    pinMode(PIN_SD_CS, OUTPUT);
    digitalWrite(PIN_SD_CS, HIGH);
    pinMode(PIN_CC1101_CS, OUTPUT);
    digitalWrite(PIN_CC1101_CS, HIGH);

    // Pre-assert RF_SW0 HIGH for 433 MHz band & allow 3.3V rail + 26 MHz XOSC startup
    pinMode(PIN_CC1101_RF_SW0, OUTPUT);
    digitalWrite(PIN_CC1101_RF_SW0, HIGH);
    delay(50);

    // Initialize shared SPI bus
    SPI.begin(PIN_SPI_SCLK, PIN_SPI_MISO, PIN_SPI_MOSI, -1);

    Serial.println(F("\n=== TB1ZEP Cardputer-Adv + Cap CC1101 433.800 MHz APRS Sender (TX-Only) ==="));
    strncpy(messageBuf, DEFAULT_MSG, sizeof(messageBuf) - 1);

    initRadioTxOnly();

    // First auto-beacon after 4 seconds on boot (gives user visual countdown; press [A] to change)
    nextAutoTxMs = millis() + 4000UL;
    drawUI();
}

void loop() {
    M5Cardputer.update();

    // Physical BtnA ("G0" button on Cardputer-Adv) triggers immediate APRS TX
    if (M5Cardputer.BtnA.wasClicked() && !editMode) {
        transmitAprsNow();
        return;
    }

    // Keyboard input handling
    if (M5Cardputer.Keyboard.isChange() && M5Cardputer.Keyboard.isPressed()) {
        auto keys = M5Cardputer.Keyboard.keysState();

        if (editMode) {
            if (keys.enter) {
                if (strlen(editBuf) > 0) {
                    strncpy(messageBuf, editBuf, sizeof(messageBuf) - 1);
                    messageBuf[sizeof(messageBuf) - 1] = '\0';
                }
                editMode = false;
                drawUI();
                return;
            }
            if (keys.del) {
                size_t len = strlen(editBuf);
                if (len > 0) editBuf[len - 1] = '\0';
                drawUI();
                return;
            }
            for (char c : keys.word) {
                if (c == '`') { // ESC / backtick cancels edit
                    editMode = false;
                    drawUI();
                    return;
                }
                size_t len = strlen(editBuf);
                if (c >= 0x20 && c <= 0x7E && len + 1 < sizeof(editBuf) - 1) {
                    editBuf[len] = c;
                    editBuf[len + 1] = '\0';
                }
            }
            drawUI();
            return;
        }

        // Normal TX-Only Mode Controls
        if (keys.enter || keys.space) {
            transmitAprsNow();
            return;
        }

        for (char c : keys.word) {
            char key = (char)tolower((unsigned char)c);
            switch (key) {
                case ' ':
                case 't': {
                    transmitAprsNow();
                    return;
                }
                case 'a': { // Cycle Auto-Beacon interval: 60s -> 30s -> 15s -> 120s -> 300s -> MANUAL
                    intervalIdx = (intervalIdx + 1) % NUM_BEACON_INTERVALS;
                    uint32_t sec = BEACON_INTERVALS_SEC[intervalIdx];
                    if (sec > 0) {
                        nextAutoTxMs = millis() + (sec * 1000UL);
                    }
                    drawUI();
                    break;
                }
                case 'p': { // Cycle TX Power: 10 -> 7 -> 5 -> 0 -> -10 dBm
                    powerIdx = (powerIdx + 1) % NUM_POWER_PRESETS;
                    if (radioReady) {
                        radio.setOutputPower(POWER_PRESETS[powerIdx]);
                        radio.standby();
                    }
                    drawUI();
                    break;
                }
                case 'd': { // Cycle Digipeater Path: WIDE1-1,WIDE2-1 -> WIDE1-1 -> DIRECT
                    pathPreset = static_cast<DigiPathPreset>((static_cast<uint8_t>(pathPreset) + 1) % 3);
                    drawUI();
                    break;
                }
                case 'k': { // Cycle APRS Packet Kind: STATUS (>msg) -> POSITION (!lat/lon>msg) -> BULLETIN (:BLN1)
                    pktFormat = static_cast<PacketFormat>((static_cast<uint8_t>(pktFormat) + 1) % 3);
                    drawUI();
                    break;
                }
                case 's': { // Cycle Source SSID: 0 (TB1ZEP) -> 7 (TB1ZEP-7 HT) -> 9 (TB1ZEP-9 Mobile)
                    if (srcSSID == 0) srcSSID = 7;
                    else if (srcSSID == 7) srcSSID = 9;
                    else srcSSID = 0;
                    drawUI();
                    break;
                }
                case 'e': { // Edit message text (defaults to "TB1ZEP Test 73")
                    strncpy(editBuf, messageBuf, sizeof(editBuf) - 1);
                    editMode = true;
                    drawUI();
                    break;
                }
                case 'r': { // Reset message to "TB1ZEP Test 73"
                    strncpy(messageBuf, DEFAULT_MSG, sizeof(messageBuf) - 1);
                    drawUI();
                    break;
                }
                case 'm': { // Toggle Speaker TX Beep
                    beepEnabled = !beepEnabled;
                    drawUI();
                    break;
                }
                default:
                    break;
            }
        }
    }

    // Periodic Auto-Beacon check
    uint32_t intervalSec = BEACON_INTERVALS_SEC[intervalIdx];
    if (!editMode && intervalSec > 0 && (int32_t)(millis() - nextAutoTxMs) >= 0) {
        transmitAprsNow();
        return;
    }

    // Refresh countdown timer on UI once per second
    if (!editMode && millis() - lastUiTickMs >= 1000) {
        lastUiTickMs = millis();
        drawUI();
    }
}
