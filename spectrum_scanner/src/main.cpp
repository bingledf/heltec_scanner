#include <Arduino.h>

// ---- Site/operator-specific settings (never committed) ----
#if __has_include("local_config.h")
#include "local_config.h"
#endif
#ifndef MORSE_BEACON_TEXT
#define MORSE_BEACON_TEXT "CQ CQ"
#endif
#ifndef WIFIDEEP_TARGET_OUIS
// Placeholder (all-zero OUI never matches a real frame); override in local_config.h
#define WIFIDEEP_TARGET_OUIS {0x00, 0x00, 0x00}
#endif
#include <SPI.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <BLEClient.h>
#include <BLERemoteService.h>
#include <BLERemoteCharacteristic.h>
#include <BLERemoteDescriptor.h>
#include <map>
#include <RadioLib.h>
#include <SSD1306Wire.h>

// ============================================================================
// RF TRANSMIT SAFETY GATE (Driven by RF_REGION_* in local_config.h; TX blocked when unset)
// Receiving / Scanning is completely unrestricted across all hardware bands.
// ============================================================================
#define ERR_TX_OUT_OF_BAND      -9999
#if defined(RF_REGION_ANZ)
  #define TX_PERMITTED_MIN_MHZ    915.000f
  #define TX_PERMITTED_MAX_MHZ    928.000f
  #define TX_REGION_LABEL         "ANZ 915-928 MHz ISM"
  #define SNIFF_PRIMARY_FREQ_MHZ  919.875f
  #define SNIFF_PRIMARY_BW_KHZ    250.0f
  #define SNIFF_PRIMARY_SF        11
  #define SNIFF_PRIMARY_SYNC      0x2B
  #define SNIFF_SEC_FREQ_MHZ      924.000f
  #define SNIFF_SEC_BW_KHZ        250.0f
  #define SNIFF_SEC_SF            8
  #define SNIFF_SEC_SYNC          0x12
  #define DEFAULT_CAD_START_MHZ   915.0f
  #define DEFAULT_CAD_STOP_MHZ    928.0f
#elif defined(RF_REGION_US)
  #define TX_PERMITTED_MIN_MHZ    902.000f
  #define TX_PERMITTED_MAX_MHZ    928.000f
  #define TX_REGION_LABEL         "US 902-928 MHz ISM"
  #define SNIFF_PRIMARY_FREQ_MHZ  906.875f
  #define SNIFF_PRIMARY_BW_KHZ    250.0f
  #define SNIFF_PRIMARY_SF        11
  #define SNIFF_PRIMARY_SYNC      0x2B
  #define SNIFF_SEC_FREQ_MHZ      914.000f
  #define SNIFF_SEC_BW_KHZ        250.0f
  #define SNIFF_SEC_SF            8
  #define SNIFF_SEC_SYNC          0x12
  #define DEFAULT_CAD_START_MHZ   902.0f
  #define DEFAULT_CAD_STOP_MHZ    928.0f
#elif defined(RF_REGION_EU868)
  #define TX_PERMITTED_MIN_MHZ    863.000f
  #define TX_PERMITTED_MAX_MHZ    870.000f
  #define TX_REGION_LABEL         "EU 863-870 MHz SRD"
  #define SNIFF_PRIMARY_FREQ_MHZ  869.525f
  #define SNIFF_PRIMARY_BW_KHZ    250.0f
  #define SNIFF_PRIMARY_SF        11
  #define SNIFF_PRIMARY_SYNC      0x2B
  #define SNIFF_SEC_FREQ_MHZ      868.100f
  #define SNIFF_SEC_BW_KHZ        125.0f
  #define SNIFF_SEC_SF            7
  #define SNIFF_SEC_SYNC          0x34
  #define DEFAULT_CAD_START_MHZ   863.0f
  #define DEFAULT_CAD_STOP_MHZ    870.0f
#elif defined(RF_REGION_EU433)
  #define TX_PERMITTED_MIN_MHZ    433.050f
  #define TX_PERMITTED_MAX_MHZ    434.790f
  #define TX_REGION_LABEL         "EU 433 MHz SRD"
  #define SNIFF_PRIMARY_FREQ_MHZ  433.875f
  #define SNIFF_PRIMARY_BW_KHZ    250.0f
  #define SNIFF_PRIMARY_SF        11
  #define SNIFF_PRIMARY_SYNC      0x2B
  #define SNIFF_SEC_FREQ_MHZ      433.920f
  #define SNIFF_SEC_BW_KHZ        125.0f
  #define SNIFF_SEC_SF            9
  #define SNIFF_SEC_SYNC          0x12
  #define DEFAULT_CAD_START_MHZ   433.0f
  #define DEFAULT_CAD_STOP_MHZ    435.0f
#elif defined(RF_REGION_JP)
  #define TX_PERMITTED_MIN_MHZ    920.000f
  #define TX_PERMITTED_MAX_MHZ    928.000f
  #define TX_REGION_LABEL         "JP 920-928 MHz AS923"
  #define SNIFF_PRIMARY_FREQ_MHZ  920.800f
  #define SNIFF_PRIMARY_BW_KHZ    125.0f
  #define SNIFF_PRIMARY_SF        11
  #define SNIFF_PRIMARY_SYNC      0x2B
  #define SNIFF_SEC_FREQ_MHZ      922.000f
  #define SNIFF_SEC_BW_KHZ        125.0f
  #define SNIFF_SEC_SF            9
  #define SNIFF_SEC_SYNC          0x12
  #define DEFAULT_CAD_START_MHZ   920.0f
  #define DEFAULT_CAD_STOP_MHZ    928.0f
#else
  // RF_REGION_NONE: TX completely disabled; RX unrestricted
  #define TX_PERMITTED_MIN_MHZ    0.000f
  #define TX_PERMITTED_MAX_MHZ    0.000f
  #define TX_REGION_LABEL         "UNSET (TX disabled)"
  #define SNIFF_PRIMARY_FREQ_MHZ  433.920f
  #define SNIFF_PRIMARY_BW_KHZ    125.0f
  #define SNIFF_PRIMARY_SF        9
  #define SNIFF_PRIMARY_SYNC      0x12
  #define SNIFF_SEC_FREQ_MHZ      869.525f
  #define SNIFF_SEC_BW_KHZ        125.0f
  #define SNIFF_SEC_SF            9
  #define SNIFF_SEC_SYNC          0x12
  #define DEFAULT_CAD_START_MHZ   863.0f
  #define DEFAULT_CAD_STOP_MHZ    928.0f
#endif

static inline bool isTxFrequencyPermitted(float centerMhz, float bwKhz = 250.0f) {
    if (TX_PERMITTED_MAX_MHZ <= TX_PERMITTED_MIN_MHZ) return false;
    float halfBwMhz = (bwKhz / 1000.0f) * 0.5f;
    return ((centerMhz - halfBwMhz) >= TX_PERMITTED_MIN_MHZ) &&
           ((centerMhz + halfBwMhz) <= TX_PERMITTED_MAX_MHZ);
}

class SafeSX1262 : public SX1262 {
public:
    SafeSX1262(Module* mod) : SX1262(mod), _curFreqMhz(TX_PERMITTED_MIN_MHZ), _curBwKhz(250.0f) {}

    int16_t setFrequency(float freq) {
        _curFreqMhz = freq;
        return SX1262::setFrequency(freq);
    }

    int16_t transmit(uint8_t* data, size_t len, uint8_t addr = 0) {
        if (!isTxFrequencyPermitted(_curFreqMhz, _curBwKhz)) {
            Serial.printf("{\"type\":\"tx_blocked\",\"freq\":%.3f,\"reason\":\"TX outside permitted %s band\"}\n", _curFreqMhz, TX_REGION_LABEL);
            return ERR_TX_OUT_OF_BAND;
        }
        return SX1262::transmit(data, len, addr);
    }

    int16_t startTransmit(uint8_t* data, size_t len, uint8_t addr = 0) {
        if (!isTxFrequencyPermitted(_curFreqMhz, _curBwKhz)) {
            Serial.printf("{\"type\":\"tx_blocked\",\"freq\":%.3f,\"reason\":\"TX outside permitted %s band\"}\n", _curFreqMhz, TX_REGION_LABEL);
            return ERR_TX_OUT_OF_BAND;
        }
        return SX1262::startTransmit(data, len, addr);
    }

    int16_t transmitDirect(uint32_t frf = 0) {
        if (!isTxFrequencyPermitted(_curFreqMhz, _curBwKhz)) {
            Serial.printf("{\"type\":\"tx_blocked\",\"freq\":%.3f,\"reason\":\"TX outside permitted %s band\"}\n", _curFreqMhz, TX_REGION_LABEL);
            return ERR_TX_OUT_OF_BAND;
        }
        return SX1262::transmitDirect(frf);
    }

private:
    float _curFreqMhz;
    float _curBwKhz;
};

// Heltec WiFi LoRa 32 V3 Pin Definitions (verified from hardware enumeration)
#define LORA_SCK     9
#define LORA_MISO   11
#define LORA_MOSI   10
#define LORA_CS      8
#define LORA_RST    12
#define LORA_BUSY   13
#define LORA_DIO1   14

#define OLED_SDA    17
#define OLED_SCL    18
#define OLED_RST    21
#define VEXT_PIN    36   // Active LOW: powers OLED display
#define LED_PIN     35
#define PRG_BTN      0

SafeSX1262 radio = new Module(LORA_CS, LORA_DIO1, LORA_RST, LORA_BUSY);
SSD1306Wire display(0x3c, OLED_SDA, OLED_SCL, GEOMETRY_128_64);

// ============================================================================
// RTC NOINIT DOUBLE-TAP RST DETECTION (Survives Hardware RST Pin Press)
// ============================================================================
#define RTC_BOOT_MAGIC_VAL 0xCAFEBEEF
RTC_NOINIT_ATTR uint32_t rtcBootMagic;
RTC_NOINIT_ATTR uint32_t rtcRapidBootFlag;
bool stealthBootActive = false;
bool stealthDimActive  = false;

enum ScannerMode {
    MODE_SWEEP      = 0,
    MODE_SNIFF      = 1,
    MODE_PAUSED     = 2,
    MODE_WIFI_RADAR = 3,
    MODE_BLE_RADAR  = 4
};

ScannerMode currentMode = MODE_SWEEP;

enum OledViewMode {
    VIEW_BAR_GRAPH    = 0,  // 128-column live bar + peak-hold dots (+ Nyan Peak Surfer when nyanMode > 0)
    VIEW_WATERFALL    = 1,  // 128x48 scrolling 1-bit time-frequency waterfall
    VIEW_TOP_PEAKS    = 2,  // Top-4 separated signal peaks table
    VIEW_FOX_HUNT     = 3,  // Large-font peak freq/dBm + Nyan Rainbow RSSI bar
    VIEW_NYAN_SPLIT   = 4,  // Split-Screen: Waving 3-stripe Pop-Tart Nyan Cat + 128-bin Spectrum
    VIEW_NYAN_CLASSIC = 5   // Full-Screen: Classic 4-Line ASCII Nyan Cat + Live Peak MHz/dBm/SNR
};
#define NUM_OLED_VIEWS 6

OledViewMode currentView = VIEW_BAR_GRAPH;

// Nyan Cat OLED Mode (Default 1 = Active across views; 0=OFF, 1=Peak Surfer, 2=FoxHunt Rainbow Bar, 3=Reactive Header, 4=Classic 4-Line ASCII, 5=Split-Screen Nyan Analyzer)
uint8_t nyanMode = 1;
static const char* NYAN_MODE_NAMES[] = {
    "OFF",
    "1:PEAK_SURFER",
    "2:RAINBOW_BAR",
    "3:REACTIVE_HUD",
    "4:CLASSIC_ASCII",
    "5:SPLIT_ANALYZER"
};

struct BandPreset {
    const char* name;
    float startMhz;
    float stopMhz;
    float stepKhz;
    int   samples;
};

static const BandPreset BAND_PRESETS[] = {
#if defined(RF_REGION_ANZ)
    {"ANZ ISM 915-928M",     915.000f, 928.000f,  100.0f, 25},
    {"Mesh Fine 918.5-921.5M", 918.500f, 921.500f, 25.0f, 30},
    {"LPD/ISM 433-435M",     433.000f, 435.000f,   15.0f, 25},
    {"AU UHF CB 476.4-477.5M", 476.400f, 477.500f, 12.5f, 25},
#elif defined(RF_REGION_US)
    {"US ISM 902-928M",      902.000f, 928.000f,  200.0f, 25},
    {"Mesh Fine 902-915M",   902.000f, 915.000f,  100.0f, 25},
    {"LPD/ISM 433-435M",     433.000f, 435.000f,   15.0f, 25},
    {"GMRS/FRS 462-468M",    462.500f, 467.800f,   25.0f, 25},
#elif defined(RF_REGION_EU868)
    {"EU SRD 863-870M",      863.000f, 870.000f,   50.0f, 25},
    {"EU Fine 868-870M",     868.000f, 870.000f,   15.0f, 25},
    {"LPD/ISM 433-435M",     433.000f, 435.000f,   15.0f, 25},
    {"PMR446 446.0-446.2M",  446.000f, 446.200f,  6.25f, 25},
#elif defined(RF_REGION_EU433)
    {"LPD/ISM 433-435M",     433.000f, 435.000f,   15.0f, 25},
    {"EU SRD 863-870M",      863.000f, 870.000f,   50.0f, 25},
    {"PMR446 446.0-446.2M",  446.000f, 446.200f,  6.25f, 25},
    {"UHF 450-470M",         450.000f, 470.000f,  100.0f, 20},
#elif defined(RF_REGION_JP)
    {"JP AS923 920-928M",    920.000f, 928.000f,  100.0f, 25},
    {"JP Fine 920.5-923.5M", 920.500f, 923.500f,   25.0f, 30},
    {"LPD/ISM 433-435M",     433.000f, 435.000f,   15.0f, 25},
    {"UHF 450-470M",         450.000f, 470.000f,  100.0f, 20},
#else
    {"ISM 902-928M",         902.000f, 928.000f,  200.0f, 25},
    {"SRD 863-870M",         863.000f, 870.000f,   50.0f, 25},
    {"LPD/ISM 433-435M",     433.000f, 435.000f,   15.0f, 25},
    {"UHF 450-480M",         450.000f, 480.000f,  150.0f, 20},
#endif
    {"Cell DL 750-960M",     750.000f, 960.000f,  500.0f, 15},
    {"Full Span 150-960M",   150.000f, 960.000f, 1600.0f, 10}
};
#define NUM_BAND_PRESETS (sizeof(BAND_PRESETS) / sizeof(BAND_PRESETS[0]))
int currentPresetIdx = 0;

// 128x48 1-bit waterfall buffer (48 rows x 16 bytes per row)
#define WF_ROWS 48
#define WF_COLS_BYTES 16
uint8_t waterfallBuf[WF_ROWS][WF_COLS_BYTES];

// Standalone Wi-Fi / BLE Radar cached items for paginated OLED browsing
#define MAX_RADAR_ITEMS 16
struct RadarEntry {
    String label;
    String sub;
    int    rssi;
    int    ch;
};
RadarEntry radarItems[MAX_RADAR_ITEMS];
int radarItemCount = 0;
int radarPageIdx   = 0;

// Spectrum sweep parameters (initialized from BAND_PRESETS[0])
float sweepStartMhz = BAND_PRESETS[0].startMhz;
float sweepStopMhz  = BAND_PRESETS[0].stopMhz;
float sweepStepKhz  = BAND_PRESETS[0].stepKhz;
int   samplesPerBin = BAND_PRESETS[0].samples;
float fskRxBwKhz    = 117.3f;

#define MAX_BINS 512
float binFreq[MAX_BINS];
float binAvgDbm[MAX_BINS];
float binPeakDbm[MAX_BINS];
float binHoldDbm[MAX_BINS];
int   numBins = 0;
uint32_t sweepCount = 0;

// LoRa Sniffer parameters (initialized from active RF_REGION_* profile)
float   sniffFreqMhz  = SNIFF_PRIMARY_FREQ_MHZ;
float   sniffBwKhz    = SNIFF_PRIMARY_BW_KHZ;
uint8_t sniffSf       = SNIFF_PRIMARY_SF;
uint8_t sniffCr       = 8;
uint8_t sniffSyncWord = SNIFF_PRIMARY_SYNC; // 0x2B = Meshtastic, 0x34 = LoRaWAN, 0x12 = Private/MeshCore
int     sniffPresetIdx = 0;
uint32_t sniffPktCount = 0;

volatile bool loraPacketReceived = false;
bool oledPowered = true;

// ============================================================================
// NON-BLOCKING HARDWARE PWM LED & ITU MORSE CODE CONTROLLER (GPIO 35)
// ============================================================================
#define LED_PWM_CH      0
#define LED_PWM_FREQ    5000
#define LED_PWM_BITS    8

enum LedControlMode {
    LED_MODE_SWEEP   = 0,  // Default: flashes during RF sweep
    LED_MODE_OFF     = 1,  // Off (0% duty)
    LED_MODE_SOLID   = 2,  // Constant PWM brightness (0-255)
    LED_MODE_BLINK   = 3,  // Custom on_ms / off_ms strobe
    LED_MODE_BREATHE = 4,  // Smooth gamma-corrected breathing wave
    LED_MODE_RSSI    = 5,  // Brightness tracks live RF peak RSSI
    LED_MODE_MORSE   = 6   // Non-blocking ITU Morse code sequencer
};

LedControlMode ledMode = LED_MODE_SWEEP;
uint8_t  ledBrightness = 255;
uint32_t blinkOnMs     = 100;
uint32_t blinkOffMs    = 100;
uint32_t breathePeriodMs = 2000;
float    lastSweepMaxDbm = -110.0f;
float    lastSweepFloorDbm = -115.0f;

#define MAX_MORSE_STEPS 512
struct MorseStep {
    bool     on;
    uint16_t dur_ms;
    char     ch;
};

MorseStep morseSeq[MAX_MORSE_STEPS];
int       morseStepCount = 0;
int       morseCurStep   = 0;
uint32_t  morseStepStartMs = 0;
bool      morseRepeat    = true;
uint16_t  morseWpm       = 15;
String    morseText      = "";
char      morseActiveChar = ' ';

struct MorseLookup {
    char c;
    const char* code;
};

static const MorseLookup MORSE_TABLE[] = {
    {'A', ".-"},   {'B', "-..."}, {'C', "-.-."}, {'D', "-.."},  {'E', "."},
    {'F', "..-."}, {'G', "--."},  {'H', "...."}, {'I', ".."},   {'J', ".---"},
    {'K', "-.-"},  {'L', ".-.."}, {'M', "--"},   {'N', "-."},   {'O', "---"},
    {'P', ".--."}, {'Q', "--.-"}, {'R', ".-."},  {'S', "..."},  {'T', "-"},
    {'U', "..-"},  {'V', "...-"}, {'W', ".--"},  {'X', "-..-"}, {'Y', "-.--"},
    {'Z', "--.."},
    {'0', "-----"}, {'1', ".----"}, {'2', "..---"}, {'3', "...--"}, {'4', "....-"},
    {'5', "....."}, {'6', "-...."}, {'7', "--..."}, {'8', "---.."}, {'9', "----."},
    {'.', ".-.-.-"}, {',', "--..--"}, {'?', "..--.."}, {'/', "-..-."},
    {'-', "-....-"}, {'=', "-...-"},  {'+', ".-.-."},  {'@', ".--.-."},
    {'!', "-.-.--"}
};

static inline void setLedPwm(uint8_t duty) {
    ledcWrite(LED_PWM_CH, duty);
}

const char* lookupMorseCode(char c) {
    if (c >= 'a' && c <= 'z') c = c - 'a' + 'A';
    for (size_t i = 0; i < sizeof(MORSE_TABLE) / sizeof(MORSE_TABLE[0]); i++) {
        if (MORSE_TABLE[i].c == c) return MORSE_TABLE[i].code;
    }
    return NULL;
}

void buildMorseSequence(const String& msg, uint16_t wpm, bool repeat) {
    if (wpm < 3) wpm = 3;
    if (wpm > 50) wpm = 50;
    morseWpm = wpm;
    morseRepeat = repeat;
    morseText = msg;
    morseStepCount = 0;

    uint16_t dit = 1200 / wpm;
    uint16_t dah = dit * 3;

    for (size_t i = 0; i < msg.length() && morseStepCount < (MAX_MORSE_STEPS - 4); i++) {
        char c = msg[i];
        if (c == ' ') {
            morseSeq[morseStepCount++] = {false, (uint16_t)(dit * 7), ' '};
            continue;
        }
        const char* pat = lookupMorseCode(c);
        if (!pat) continue;
        size_t plen = strlen(pat);
        for (size_t p = 0; p < plen && morseStepCount < (MAX_MORSE_STEPS - 2); p++) {
            uint16_t d = (pat[p] == '-') ? dah : dit;
            morseSeq[morseStepCount++] = {true, d, (char)toupper(c)};
            // Intra-character gap (1 dit) between elements, or inter-character gap (3 dits) after last element
            uint16_t gap = (p + 1 < plen) ? dit : (uint16_t)(dit * 3);
            morseSeq[morseStepCount++] = {false, gap, (char)toupper(c)};
        }
    }
    // Add word gap (7 dits) at end of message before repeat
    if (morseStepCount > 0 && morseStepCount < MAX_MORSE_STEPS) {
        morseSeq[morseStepCount++] = {false, (uint16_t)(dit * 7), ' '};
    }
    morseCurStep = 0;
    morseStepStartMs = millis();
    if (morseStepCount > 0) {
        setLedPwm(morseSeq[0].on ? ledBrightness : 0);
        morseActiveChar = morseSeq[0].ch;
    } else {
        setLedPwm(0);
    }
}

void updateLedController() {
    uint32_t now = millis();
    switch (ledMode) {
        case LED_MODE_OFF:
            setLedPwm(0);
            break;
        case LED_MODE_SOLID:
            setLedPwm(ledBrightness);
            break;
        case LED_MODE_BLINK: {
            uint32_t period = blinkOnMs + blinkOffMs;
            if (period == 0) period = 200;
            uint32_t phase = now % period;
            setLedPwm((phase < blinkOnMs) ? ledBrightness : 0);
            break;
        }
        case LED_MODE_BREATHE: {
            if (breathePeriodMs < 100) breathePeriodMs = 100;
            uint32_t phase = now % breathePeriodMs;
            uint32_t half = breathePeriodMs / 2;
            float tri = (phase < half) ? ((float)phase / half) : ((float)(breathePeriodMs - phase) / half);
            // Quadratic gamma curve for natural eye perception
            float gammaVal = tri * tri;
            setLedPwm((uint8_t)(gammaVal * ledBrightness));
            break;
        }
        case LED_MODE_RSSI: {
            float snr = lastSweepMaxDbm - lastSweepFloorDbm;
            if (snr < 2.0f) {
                setLedPwm(0);
            } else {
                float norm = (snr - 2.0f) / 35.0f;
                if (norm > 1.0f) norm = 1.0f;
                setLedPwm((uint8_t)(norm * norm * 255.0f));
            }
            break;
        }
        case LED_MODE_MORSE: {
            if (morseStepCount == 0) {
                setLedPwm(0);
                break;
            }
            if ((now - morseStepStartMs) >= morseSeq[morseCurStep].dur_ms) {
                morseStepStartMs = now;
                morseCurStep++;
                if (morseCurStep >= morseStepCount) {
                    if (morseRepeat) {
                        morseCurStep = 0;
                    } else {
                        morseStepCount = 0;
                        ledMode = LED_MODE_OFF;
                        setLedPwm(0);
                        break;
                    }
                }
                setLedPwm(morseSeq[morseCurStep].on ? ledBrightness : 0);
                morseActiveChar = morseSeq[morseCurStep].ch;
            }
            break;
        }
        case LED_MODE_SWEEP:
        default:
            break;
    }
}

#if defined(ESP8266) || defined(ESP32)
ICACHE_RAM_ATTR
#endif
void onLoraDio1() {
    loraPacketReceived = true;
}

void initOled() {
    pinMode(VEXT_PIN, OUTPUT);
    digitalWrite(VEXT_PIN, LOW); // Enable Vext power
    delay(20);
    pinMode(OLED_RST, OUTPUT);
    digitalWrite(OLED_RST, LOW);
    delay(20);
    digitalWrite(OLED_RST, HIGH);
    delay(20);

    display.init();
    display.flipScreenVertically();
    display.setFont(ArialMT_Plain_10);
    display.clear();
    display.drawString(0, 0, "Heltec V3 RF Scanner");
    display.drawString(0, 14, "Init SX1262 + ESP32-S3...");
    display.display();
    oledPowered = true;
}

void ensureOledAwake() {
    if (!oledPowered) {
        initOled();
    }
}

void parkAndSleepDevice() {
    currentMode = MODE_PAUSED;
    ledMode = LED_MODE_OFF;
    setLedPwm(0);
    WiFi.mode(WIFI_OFF);
    radio.sleep();

    if (oledPowered) {
        display.clear();
        display.drawString(0, 0, "RADIO PARKED / SLEEP");
        display.drawString(0, 16, "SX1262 + WiFi: OFF");
        display.drawString(0, 32, "Safe to unplug USB");
        display.drawString(0, 48, "Send WAKE to resume");
        display.display();
        delay(500);
        display.displayOff();
        digitalWrite(VEXT_PIN, HIGH); // Cut Vext rail power to OLED
        oledPowered = false;
    }
    Serial.println("{\"type\":\"ack\",\"cmd\":\"SHUTDOWN\",\"status\":\"parked_low_power\",\"sx1262\":\"sleep\",\"wifi\":\"off\",\"oled\":\"off\",\"safe_to_unplug\":true}");
}

bool enterFskSweepMode() {
    int state = radio.beginFSK(sweepStartMhz, 4.8, 50.0, fskRxBwKhz, 10, 16, 1.8, false);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("{\"type\":\"error\",\"msg\":\"beginFSK failed\",\"code\":%d}\n", state);
        return false;
    }
    radio.setDio2AsRfSwitch(true);
    radio.setRxBoostedGainMode(true);
    radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF);
    return true;
}

bool enterLoraSniffMode() {
    int state = radio.begin(sniffFreqMhz, sniffBwKhz, sniffSf, sniffCr, sniffSyncWord, 10, 16, 1.8, false);
    if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("{\"type\":\"error\",\"msg\":\"beginLoRa failed\",\"code\":%d}\n", state);
        return false;
    }
    radio.setDio2AsRfSwitch(true);
    radio.setRxBoostedGainMode(true);
    radio.setDio1Action(onLoraDio1);
    loraPacketReceived = false;
    radio.startReceive();
    return true;
}

void resetHoldTrace() {
    for (int i = 0; i < MAX_BINS; i++) {
        binHoldDbm[i] = -140.0f;
    }
    memset(waterfallBuf, 0, sizeof(waterfallBuf));
    sweepCount = 0;
}

void applyBandPreset(int idx, bool showBanner = true) {
    if (idx < 0 || idx >= (int)NUM_BAND_PRESETS) idx = 0;
    currentPresetIdx = idx;
    sweepStartMhz = BAND_PRESETS[idx].startMhz;
    sweepStopMhz  = BAND_PRESETS[idx].stopMhz;
    sweepStepKhz  = BAND_PRESETS[idx].stepKhz;
    samplesPerBin = BAND_PRESETS[idx].samples;
    resetHoldTrace();

    if (showBanner && oledPowered) {
        display.clear();
        display.setFont(ArialMT_Plain_10);
        display.drawString(0, 0, "BAND PRESET [" + String(idx + 1) + "/" + String(NUM_BAND_PRESETS) + "]");
        display.drawString(0, 16, BAND_PRESETS[idx].name);
        char sub[40];
        snprintf(sub, sizeof(sub), "%.1f kHz step | %d smp", sweepStepKhz, samplesPerBin);
        display.drawString(0, 34, sub);
        display.display();
        delay(300);
    }
    if (currentMode == MODE_SWEEP) {
        enterFskSweepMode();
    }
    Serial.printf("{\"type\":\"preset_change\",\"idx\":%d,\"name\":\"%s\",\"f_start\":%.3f,\"f_stop\":%.3f,\"step_khz\":%.1f,\"samples\":%d}\n",
                  currentPresetIdx, BAND_PRESETS[idx].name, sweepStartMhz, sweepStopMhz, sweepStepKhz, samplesPerBin);
}

void drawRadarPageOled() {
    if (!oledPowered) return;
    display.clear();
    display.setFont(ArialMT_Plain_10);
    const char* title = (currentMode == MODE_WIFI_RADAR) ? "Wi-Fi Radar" : "BLE Radar";
    int totalPages = (radarItemCount + 2) / 3;
    if (totalPages < 1) totalPages = 1;
    if (radarPageIdx >= totalPages) radarPageIdx = 0;

    char hdr[40];
    snprintf(hdr, sizeof(hdr), "%s (%d) P%d/%d", title, radarItemCount, radarPageIdx + 1, totalPages);
    display.drawString(0, 0, hdr);

    if (radarItemCount == 0) {
        display.drawString(0, 20, "No devices found.");
        display.drawString(0, 36, "2x Tap PRG: Rescan");
    } else {
        int base = radarPageIdx * 3;
        for (int r = 0; r < 3 && (base + r) < radarItemCount; r++) {
            RadarEntry& e = radarItems[base + r];
            int y = 14 + r * 16;
            char lineBuf[44];
            if (currentMode == MODE_WIFI_RADAR) {
                snprintf(lineBuf, sizeof(lineBuf), "C%02d %ddB %s", e.ch, e.rssi, e.label.substring(0, 13).c_str());
            } else {
                snprintf(lineBuf, sizeof(lineBuf), "%ddB %s", e.rssi, e.label.substring(0, 17).c_str());
            }
            display.drawString(0, y, lineBuf);
        }
    }
    display.display();
}

void drawLoraSniffIdleOled() {
    if (!oledPowered) return;
    display.clear();
    display.setFont(ArialMT_Plain_10);
    if (nyanMode > 0) {
        bool f = (millis() / 300) & 1;
        display.drawString(0, 0, "Sniff " + String(sniffFreqMhz, 3) + "M SF" + String(sniffSf));
        display.drawString(0, 13, f ? "* ~-~-~-+-----+   +" : "+ -~-~-~+-----+ *  ");
        display.drawString(0, 25, f ? "  -~-~-~| . . |/\\_/\\" : "  ~-~-~-|  .  |/\\_/\\");
        display.drawString(0, 37, f ? "+ ~-~-~-| . . (^.^ )" : "* -~-~-~| . . ( ^.^)");
        display.drawString(0, 49, f ? "   \"\"  \"\"  Rx:" + String(sniffPktCount) : "    \"\"  \"\" Rx:" + String(sniffPktCount));
    } else {
        display.drawString(0, 0, "LoRa Sniff " + String(sniffFreqMhz, 3) + "M");
        display.drawString(0, 14, "SF" + String(sniffSf) + " BW" + String(sniffBwKhz, 0) + " SW:0x" + String(sniffSyncWord, HEX));
        display.drawString(0, 30, "Rx Pkts: " + String(sniffPktCount) + " (Waiting)");
        display.drawString(0, 48, "1x PRG: Toggle Freq/SF");
    }
    display.display();
}

void updateWaterfallRow(float noiseFloor) {
    // Shift rows down by 1 (row 47 = oldest, row 0 = newest)
    for (int r = WF_ROWS - 1; r > 0; r--) {
        memcpy(waterfallBuf[r], waterfallBuf[r - 1], WF_COLS_BYTES);
    }
    memset(waterfallBuf[0], 0, WF_COLS_BYTES);
    if (numBins <= 0) return;

    float thresh = noiseFloor + 6.0f;
    for (int x = 0; x < 128; x++) {
        int idx = (x * numBins) / 128;
        if (idx >= numBins) idx = numBins - 1;
        if (binPeakDbm[idx] >= thresh) {
            waterfallBuf[0][x >> 3] |= (1 << (x & 7));
        }
    }
}

void drawSpectrumOled(float maxFreq, float maxDbm, float noiseFloor) {
    if (!oledPowered) return;
    display.clear();
    display.setFont(ArialMT_Plain_10);

    bool animFrame = (sweepCount & 1) != 0;
    float snrPeak = maxDbm - noiseFloor;
    const float minDb = -130.0f;
    const float maxDb = -50.0f;

    // Option 4 / View 5: Full-screen Classic 4-Line ASCII Nyan Cat with live RF Header
    if (nyanMode == 4 || currentView == VIEW_NYAN_CLASSIC) {
        char hdr[44];
        snprintf(hdr, sizeof(hdr), "Pk:%.2fM %.0fdB (%+.0f)", maxFreq, maxDbm, snrPeak);
        display.drawString(0, 0, hdr);
        display.drawString(0, 13, animFrame ? "*  ~-~-~-~-+-----+   +" : "+  -~-~-~-~+-----+ *  ");
        display.drawString(0, 25, animFrame ? "   -~-~-~-~| . . |/\\_/\\" : " * ~-~-~-~-|  .  |/\\_/\\");
        display.drawString(0, 37, animFrame ? " + ~-~-~-~-| . . (^.^ )" : "   -~-~-~-~| . . ( ^.^)");
        display.drawString(0, 49, animFrame ? "    \"\"   \"\"   \"\"   \"\"" : "     \"\"  \"\"   \"\"  \"\"");
        display.display();
        return;
    }

    // Option 5 / View 4: Split-Screen Nyan Spectrum Analyzer (Top = Animated Nyan + RF Rainbow, Bottom = 128-bin Bar Graph)
    if (nyanMode == 5 || currentView == VIEW_NYAN_SPLIT) {
        char hdr[44];
        snprintf(hdr, sizeof(hdr), "%.1fM %+.0fdB", maxFreq, maxDbm);
        display.drawString(0, 0, hdr);
        display.drawString(64, 0, animFrame ? "~=[,,_,,]:3*" : "=-=[,,_,,]:3+");

        // Draw waving 3-stripe rainbow trail modulated by live RF bins on y = 13..31, x = 0..78
        for (int x = 0; x < 76; x += 2) {
            int wave = ((x / 6 + (int)sweepCount) & 1) ? -1 : 1;
            display.setPixel(x, 16 + wave);
            display.setPixel(x, 21 + wave);
            display.setPixel(x, 26 + wave);
        }
        // Compact ASCII Pop-Tart Cat at x = 76
        display.drawString(76, 11, animFrame ? "[::]/\\_/\\" : "[::]/\\_/\\");
        display.drawString(76, 21, animFrame ? " \"\" (^.^)" : "\"\"  ( ^.^)");

        // Bottom half (y = 35..63, height 28 px): Live 128-bin RF Spectrum Bar Graph
        if (numBins > 0) {
            for (int x = 0; x < 128; x++) {
                int idx = (x * numBins) / 128;
                if (idx >= numBins) idx = numBins - 1;
                int barH = (int)((binPeakDbm[idx] - minDb) * 28.0f / (maxDb - minDb));
                if (barH < 1) barH = 1;
                if (barH > 28) barH = 28;
                display.drawVerticalLine(x, 63 - barH, barH);

                int holdH = (int)((binHoldDbm[idx] - minDb) * 28.0f / (maxDb - minDb));
                if (holdH >= 1 && holdH <= 28) {
                    display.setPixel(x, 63 - holdH);
                }
            }
        }
        display.display();
        return;
    }

    // Top Header Bar (Standard vs Option 3 Reactive Nyan HUD — active when nyanMode == 3 or on Waterfall/Peaks when nyanMode > 0)
    char hdr[44];
    if (nyanMode == 3 || (nyanMode > 0 && (currentView == VIEW_WATERFALL || currentView == VIEW_TOP_PEAKS))) {
        const char* face = "[-_-]:3";
        if (snrPeak >= 25.0f) face = "[0_0!]:3";
        else if (snrPeak >= 10.0f) face = "[,,_,,]:3";
        snprintf(hdr, sizeof(hdr), "%s%s %.1fM %.0fdB",
                 (animFrame ? "~=" : "=-"), face, maxFreq, maxDbm);
    } else if (ledMode == LED_MODE_MORSE && morseStepCount > 0) {
        const char* pat = lookupMorseCode(morseActiveChar);
        snprintf(hdr, sizeof(hdr), "CW[%c %s] Pk:%.1fM %.0fdB",
                 morseActiveChar, (pat ? pat : ""), maxFreq, maxDbm);
    } else {
        snprintf(hdr, sizeof(hdr), "%.1f-%.1fM Pk:%.1f@%.0fdB", sweepStartMhz, sweepStopMhz, maxFreq, maxDbm);
    }
    display.drawString(0, 0, hdr);

    if (currentView == VIEW_BAR_GRAPH) {
        int peakX = 64;
        int peakBarH = 10;
        if (numBins > 0) {
            for (int x = 0; x < 128; x++) {
                int idx = (x * numBins) / 128;
                if (idx >= numBins) idx = numBins - 1;

                float pk = binPeakDbm[idx];
                float hold = binHoldDbm[idx];

                int barH = (int)((pk - minDb) * 50.0f / (maxDb - minDb));
                if (barH < 1) barH = 1;
                if (barH > 50) barH = 50;
                display.drawVerticalLine(x, 63 - barH, barH);

                if (barH > peakBarH) {
                    peakBarH = barH;
                    peakX = x;
                }

                int holdH = (int)((hold - minDb) * 50.0f / (maxDb - minDb));
                if (holdH >= 1 && holdH <= 50) {
                    display.setPixel(x, 63 - holdH);
                }
            }
        }
        // Option 1: "Spectrum Peak Surfer" — Micro Nyan Cat surfing right above the highest active RF peak
        if (nyanMode > 0) {
            int spriteW = 46;
            int drawX = peakX - (spriteW / 2);
            if (drawX < 0) drawX = 0;
            if (drawX > (128 - spriteW)) drawX = 128 - spriteW;
            int drawY = 63 - peakBarH - 12;
            if (drawY < 12) drawY = 12;
            if (drawY > 48) drawY = 48;
            display.drawString(drawX, drawY, animFrame ? "~=[=^.^=]" : "=-=[=^.^=]");
        }
    } else if (currentView == VIEW_WATERFALL) {
        // Draw 128x48 waterfall at y = 15..62
        for (int r = 0; r < WF_ROWS; r++) {
            int y = 15 + r;
            if (y > 63) break;
            for (int x = 0; x < 128; x++) {
                if (waterfallBuf[r][x >> 3] & (1 << (x & 7))) {
                    display.setPixel(x, y);
                }
            }
        }
    } else if (currentView == VIEW_TOP_PEAKS) {
        // Find Top-4 separated peaks (separated by at least 2 bins)
        int topIdx[4] = {-1, -1, -1, -1};
        for (int p = 0; p < 4; p++) {
            float bestVal = -999.0f;
            int bestI = -1;
            for (int i = 0; i < numBins; i++) {
                bool tooClose = false;
                for (int k = 0; k < p; k++) {
                    if (topIdx[k] >= 0 && abs(i - topIdx[k]) <= 2) {
                        tooClose = true;
                        break;
                    }
                }
                if (tooClose) continue;
                if (binHoldDbm[i] > bestVal) {
                    bestVal = binHoldDbm[i];
                    bestI = i;
                }
            }
            topIdx[p] = bestI;
        }
        for (int p = 0; p < 4; p++) {
            int idx = topIdx[p];
            if (idx < 0) continue;
            float snr = binPeakDbm[idx] - noiseFloor;
            char row[44];
            snprintf(row, sizeof(row), "%d:%.2fM P:%.0f H:%.0f (%+.0f)",
                     p + 1, binFreq[idx], binPeakDbm[idx], binHoldDbm[idx], snr);
            display.drawString(0, 13 + p * 12, row);
        }
    } else if (currentView == VIEW_FOX_HUNT) {
        // Fox-Hunt Proximity Meter: Large font frequency + dBm + full-width graphical RSSI bar
        display.setFont(ArialMT_Plain_16);
        char bigLine[32];
        snprintf(bigLine, sizeof(bigLine), "%.3f MHz", maxFreq);
        display.drawString(0, 13, bigLine);

        float snr = maxDbm - noiseFloor;
        snprintf(bigLine, sizeof(bigLine), "%.1f dBm (%+.0f)", maxDbm, snr);
        display.drawString(0, 30, bigLine);
        display.setFont(ArialMT_Plain_10);

        if (nyanMode > 0) {
            // Option 2: Nyan RSSI Rainbow Bar — rainbow trail length tracks live RSSI
            int catX = (int)((maxDbm - (-125.0f)) * 90.0f / 65.0f);
            if (catX < 0) catX = 0;
            if (catX > 90) catX = 90;
            for (int x = 0; x < catX; x += 6) {
                bool w = (((x / 6) + (int)sweepCount) & 1) != 0;
                display.drawString(x, w ? 49 : 51, "~");
            }
            display.drawString(catX, 50, animFrame ? "[=^.^=]*" : "[=^o^=]+");
        } else {
            // Standard proximity progress bar at y = 52..62
            display.drawRect(0, 52, 128, 11);
            int fillW = (int)((maxDbm - (-125.0f)) * 124.0f / 65.0f);
            if (fillW < 0) fillW = 0;
            if (fillW > 124) fillW = 124;
            if (fillW > 0) {
                display.fillRect(2, 54, fillW, 7);
            }
        }
    }

    display.display();
}

// Forward declaration so performSweep() can poll button state with sub-millisecond responsiveness
void updateButtonController();

void performSweep() {
    float stepMhz = sweepStepKhz / 1000.0f;
    int count = (int)((sweepStopMhz - sweepStartMhz) / stepMhz) + 1;
    if (count > MAX_BINS) count = MAX_BINS;
    if (count < 1) count = 1;
    numBins = count;

    float maxDbm = -150.0f;
    float maxFreq = sweepStartMhz;
    float sumFloor = 0.0f;

    uint32_t t0 = millis();
    for (int i = 0; i < numBins; i++) {
        float freq = sweepStartMhz + i * stepMhz;
        binFreq[i] = freq;

        radio.setFrequency(freq);
        radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_INF);
        delayMicroseconds(350); // PLL lock & AGC/RSSI filter settle

        float sum = 0.0f;
        float pk  = -150.0f;
        for (int s = 0; s < samplesPerBin; s++) {
            float rssi = radio.getRSSI(false);
            sum += rssi;
            if (rssi > pk) pk = rssi;
        }
        float avg = sum / samplesPerBin;
        binAvgDbm[i] = avg;
        binPeakDbm[i] = pk;
        if (pk > binHoldDbm[i]) {
            binHoldDbm[i] = pk;
        }
        if (pk > maxDbm) {
            maxDbm = pk;
            maxFreq = freq;
        }
        sumFloor += avg;
        updateLedController();
        updateButtonController();
        if (currentMode != MODE_SWEEP) return; // Mode switched mid-sweep via button
    }
    uint32_t elapsedMs = millis() - t0;
    float avgFloor = sumFloor / numBins;
    lastSweepMaxDbm = maxDbm;
    lastSweepFloorDbm = avgFloor;
    sweepCount++;

    updateWaterfallRow(avgFloor);
    drawSpectrumOled(maxFreq, maxDbm, avgFloor);

    Serial.printf("{\"type\":\"sweep\",\"seq\":%lu,\"ms\":%lu,\"f_start\":%.3f,\"f_stop\":%.3f,\"step_khz\":%.1f,\"bins\":%d,\"max_freq\":%.3f,\"max_dbm\":%.1f,\"noise_floor\":%.1f,\"avg\":[",
                  (unsigned long)sweepCount, (unsigned long)elapsedMs, sweepStartMhz, sweepStopMhz, sweepStepKhz, numBins, maxFreq, maxDbm, avgFloor);
    for (int i = 0; i < numBins; i++) {
        Serial.printf("%s%.1f", (i == 0 ? "" : ","), binAvgDbm[i]);
    }
    Serial.print("],\"peak\":[");
    for (int i = 0; i < numBins; i++) {
        Serial.printf("%s%.1f", (i == 0 ? "" : ","), binPeakDbm[i]);
    }
    Serial.print("],\"hold\":[");
    for (int i = 0; i < numBins; i++) {
        Serial.printf("%s%.1f", (i == 0 ? "" : ","), binHoldDbm[i]);
    }
    Serial.println("]}");
}

void performCadScan(float startMhz, float stopMhz, float stepKhz) {
    display.clear();
    display.drawString(0, 0, "LoRa CAD Matrix Scan");
    display.drawString(0, 14, String(startMhz, 2) + "-" + String(stopMhz, 2) + " MHz");
    display.display();

    uint8_t sfs[] = {7, 8, 9, 10, 11, 12};
    float stepMhz = stepKhz / 1000.0f;
    int steps = (int)((stopMhz - startMhz) / stepMhz) + 1;
    if (steps > 64) steps = 64;

    Serial.printf("{\"type\":\"cad_scan_start\",\"f_start\":%.3f,\"f_stop\":%.3f,\"step_khz\":%.1f}\n", startMhz, stopMhz, stepKhz);

    for (int i = 0; i < steps; i++) {
        float freq = startMhz + i * stepMhz;
        for (int s = 0; s < 6; s++) {
            uint8_t sf = sfs[s];
            int st = radio.begin(freq, 250.0, sf, 5, RADIOLIB_SX126X_SYNC_WORD_PRIVATE, 10, 8, 1.8, false);
            if (st == RADIOLIB_ERR_NONE) {
                radio.setDio2AsRfSwitch(true);
                radio.setRxBoostedGainMode(true);
                int cad = radio.scanChannel();
                if (cad == RADIOLIB_LORA_DETECTED) {
                    float rssi = radio.getRSSI(false);
                    Serial.printf("{\"type\":\"cad_hit\",\"freq\":%.3f,\"bw\":250.0,\"sf\":%d,\"rssi\":%.1f}\n", freq, sf, rssi);
                }
            }
        }
    }
    Serial.println("{\"type\":\"cad_scan_done\"}");
    if (currentMode == MODE_SWEEP) {
        enterFskSweepMode();
    } else if (currentMode == MODE_SNIFF) {
        enterLoraSniffMode();
    }
}

void performWifiScan() {
    if (oledPowered) {
        display.clear();
        display.drawString(0, 0, "2.4GHz Wi-Fi Survey");
        display.drawString(0, 14, "Scanning Ch 1-14...");
        display.display();
    }

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    delay(50);

    int n = WiFi.scanNetworks(false, true);
    radarItemCount = 0;
    radarPageIdx = 0;
    Serial.printf("{\"type\":\"wifi_scan\",\"count\":%d,\"networks\":[", n);
    for (int i = 0; i < n; i++) {
        String ssid = WiFi.SSID(i);
        ssid.replace("\"", "\\\"");
        Serial.printf("%s{\"ssid\":\"%s\",\"bssid\":\"%s\",\"ch\":%d,\"rssi\":%d,\"enc\":%d}",
                      (i == 0 ? "" : ","),
                      ssid.c_str(),
                      WiFi.BSSIDstr(i).c_str(),
                      WiFi.channel(i),
                      WiFi.RSSI(i),
                      (int)WiFi.encryptionType(i));
        if (radarItemCount < MAX_RADAR_ITEMS) {
            String dispSsid = WiFi.SSID(i);
            if (dispSsid.length() == 0) dispSsid = WiFi.BSSIDstr(i);
            radarItems[radarItemCount].label = dispSsid;
            radarItems[radarItemCount].sub   = WiFi.BSSIDstr(i);
            radarItems[radarItemCount].rssi  = WiFi.RSSI(i);
            radarItems[radarItemCount].ch    = WiFi.channel(i);
            radarItemCount++;
        }
    }
    Serial.println("]}");

    if (currentMode == MODE_WIFI_RADAR) {
        drawRadarPageOled();
    } else if (oledPowered) {
        display.clear();
        display.drawString(0, 0, "2.4GHz Wi-Fi Survey");
        display.drawString(0, 14, "Found " + String(n) + " APs");
        if (n > 0) {
            display.drawString(0, 28, WiFi.SSID(0).substring(0, 16) + " (" + String(WiFi.RSSI(0)) + "dB)");
        }
        display.display();
    }
    WiFi.scanDelete();
    WiFi.mode(WIFI_OFF);
}

// ============================================================================
// 100% PASSIVE 802.11 PROMISCUOUS FRAME & BEACON INSPECTOR (ZERO TX)
// ============================================================================
#define MAX_TRACKED_BSS     32
#define MAX_RAW_PKT_CAP     40
#define MAX_FRAME_SNAPSHOT 384

struct BssTrack {
    bool     used;
    uint8_t  bssid[6];
    uint32_t beacon_count;
    uint32_t probe_resp_count;
    uint32_t data_count;
    uint32_t other_mgmt_count;
    int32_t  rssi_min;
    int32_t  rssi_max;
    int64_t  rssi_sum;
    int64_t  rssi_sq_sum;
    int64_t  noise_sum;
    uint64_t first_rx_us;
    uint64_t last_rx_us;
    uint64_t first_tsf;
    uint64_t last_tsf;
    uint16_t first_seq;
    uint16_t last_seq;
    uint8_t  sig_mode;
    uint8_t  rate;
    uint8_t  mcs;
    uint8_t  cwb;
    uint8_t  ch;
    uint8_t  sec_ch;
    uint16_t cap_info;
    uint16_t beacon_int;
    uint16_t raw_beacon_len;
    uint8_t  raw_beacon[MAX_FRAME_SNAPSHOT];
    uint16_t raw_proberesp_len;
    uint8_t  raw_proberesp[MAX_FRAME_SNAPSHOT];
};

struct RawFrameCap {
    bool     used;
    uint64_t rx_us;
    int8_t   rssi;
    int8_t   noise_floor;
    uint8_t  sig_mode;
    uint8_t  rate;
    uint8_t  mcs;
    uint8_t  cwb;
    uint8_t  ch;
    uint8_t  pkt_type;
    uint8_t  fc0;
    uint8_t  fc1;
    uint16_t seq_num;
    uint16_t frame_len;
    uint16_t cap_len;
    uint8_t  data[MAX_FRAME_SNAPSHOT];
};

static BssTrack    bssTable[MAX_TRACKED_BSS];
static RawFrameCap rawCapTable[MAX_RAW_PKT_CAP];
static volatile int rawCapCount = 0;
static volatile uint32_t totalPromiscPkts = 0;

// Site-specific target OUIs live in the gitignored local_config.h (see local_config.example.h).
static const uint8_t targetOuis[][3] = { WIFIDEEP_TARGET_OUIS };
static const int targetOuiCount = sizeof(targetOuis) / 3;

static inline bool isTargetMac(const uint8_t* m) {
    for (int i = 0; i < targetOuiCount; i++) {
        if (m[0] == targetOuis[i][0] && m[1] == targetOuis[i][1] && m[2] == targetOuis[i][2]) return true;
    }
    return false;
}

void IRAM_ATTR wifiPromiscuousCb(void* buf, wifi_promiscuous_pkt_type_t type) {
    if (type == WIFI_PKT_MISC) return;
    const wifi_promiscuous_pkt_t* pkt = (const wifi_promiscuous_pkt_t*)buf;
    const wifi_pkt_rx_ctrl_t& ctrl = pkt->rx_ctrl;
    const uint8_t* p = pkt->payload;
    int sigLen = ctrl.sig_len;
    int frameLen = (sigLen > 4) ? (sigLen - 4) : sigLen; // Strip 4-byte FCS
    if (frameLen < 10) return;

    totalPromiscPkts++;
    uint64_t nowUs = (uint64_t)esp_timer_get_time();

    uint8_t fc0 = p[0];
    uint8_t fc1 = p[1];
    uint8_t ftype = (fc0 >> 2) & 0x03;
    uint8_t fsub  = (fc0 >> 4) & 0x0F;
    uint16_t seq_num = 0;
    if (frameLen >= 24) {
        uint16_t seq_ctrl = (uint16_t)p[22] | ((uint16_t)p[23] << 8);
        seq_num = seq_ctrl >> 4;
    }

    // Management frames (Beacon = 0x80, ProbeResp = 0x50, etc.)
    if (ftype == 0 && frameLen >= 24) {
        const uint8_t* bssid = &p[16];
        if (fsub == 8 || fsub == 5) { // Beacon or Probe Response
            int idx = -1;
            for (int i = 0; i < MAX_TRACKED_BSS; i++) {
                if (bssTable[i].used && memcmp(bssTable[i].bssid, bssid, 6) == 0) {
                    idx = i;
                    break;
                }
            }
            if (idx < 0) {
                for (int i = 0; i < MAX_TRACKED_BSS; i++) {
                    if (!bssTable[i].used) {
                        idx = i;
                        memset(&bssTable[idx], 0, sizeof(BssTrack));
                        bssTable[idx].used = true;
                        memcpy(bssTable[idx].bssid, bssid, 6);
                        bssTable[idx].rssi_min = 999;
                        bssTable[idx].rssi_max = -999;
                        break;
                    }
                }
            }
            if (idx >= 0) {
                BssTrack& b = bssTable[idx];
                int32_t rssi = ctrl.rssi;
                if (rssi < b.rssi_min) b.rssi_min = rssi;
                if (rssi > b.rssi_max) b.rssi_max = rssi;
                b.rssi_sum += rssi;
                b.rssi_sq_sum += (rssi * rssi);
                b.noise_sum += ctrl.noise_floor;
                b.sig_mode = ctrl.sig_mode;
                b.rate = ctrl.rate;
                b.mcs = ctrl.mcs;
                b.cwb = ctrl.cwb;
                b.ch = ctrl.channel;
                b.sec_ch = ctrl.secondary_channel;

                if (fsub == 8 && frameLen >= 36) { // Beacon
                    uint64_t tsf = 0;
                    for (int k = 0; k < 8; k++) {
                        tsf |= ((uint64_t)p[24 + k]) << (8 * k);
                    }
                    uint16_t bint = (uint16_t)p[32] | ((uint16_t)p[33] << 8);
                    uint16_t cap  = (uint16_t)p[34] | ((uint16_t)p[35] << 8);
                    if (b.beacon_count == 0) {
                        b.first_rx_us = nowUs;
                        b.first_tsf = tsf;
                        b.first_seq = seq_num;
                        b.beacon_int = bint;
                        b.cap_info = cap;
                        uint16_t cpLen = (frameLen > MAX_FRAME_SNAPSHOT) ? MAX_FRAME_SNAPSHOT : frameLen;
                        memcpy(b.raw_beacon, p, cpLen);
                        b.raw_beacon_len = cpLen;
                    }
                    b.last_rx_us = nowUs;
                    b.last_tsf = tsf;
                    b.last_seq = seq_num;
                    b.beacon_count++;
                } else if (fsub == 5 && frameLen >= 36) { // Probe Response
                    b.probe_resp_count++;
                    if (b.raw_proberesp_len == 0) {
                        uint16_t cpLen = (frameLen > MAX_FRAME_SNAPSHOT) ? MAX_FRAME_SNAPSHOT : frameLen;
                        memcpy(b.raw_proberesp, p, cpLen);
                        b.raw_proberesp_len = cpLen;
                    }
                }
            }
        } else {
            // Other management frame (ProbeReq, Auth, Assoc, Deauth, Action)
            for (int i = 0; i < MAX_TRACKED_BSS; i++) {
                if (bssTable[i].used && (memcmp(bssTable[i].bssid, &p[4], 6) == 0 ||
                                         memcmp(bssTable[i].bssid, &p[10], 6) == 0 ||
                                         memcmp(bssTable[i].bssid, &p[16], 6) == 0)) {
                    bssTable[i].other_mgmt_count++;
                }
            }
        }
    } else if (ftype == 2 && frameLen >= 24) { // Data frame
        for (int i = 0; i < MAX_TRACKED_BSS; i++) {
            if (bssTable[i].used && (memcmp(bssTable[i].bssid, &p[4], 6) == 0 ||
                                     memcmp(bssTable[i].bssid, &p[10], 6) == 0 ||
                                     memcmp(bssTable[i].bssid, &p[16], 6) == 0)) {
                bssTable[i].data_count++;
            }
        }
    }

    // Decide whether to record this individual packet in rawCapTable:
    // Record all frames involving target OUIs (configured in WIFIDEEP_TARGET_OUIS), plus all ProbeResp, ProbeReq, Auth/Assoc/Deauth, and Data frames
    bool matchTarget = false;
    if (frameLen >= 16) {
        matchTarget = isTargetMac(&p[4]) || isTargetMac(&p[10]) || (frameLen >= 22 && isTargetMac(&p[16]));
    }
    bool isInterestingNonBeacon = (ftype == 0 && fsub != 8) || (ftype == 2);
    if ((matchTarget || isInterestingNonBeacon) && rawCapCount < MAX_RAW_PKT_CAP) {
        int slot = rawCapCount++;
        RawFrameCap& rc = rawCapTable[slot];
        rc.used = true;
        rc.rx_us = nowUs;
        rc.rssi = ctrl.rssi;
        rc.noise_floor = ctrl.noise_floor;
        rc.sig_mode = ctrl.sig_mode;
        rc.rate = ctrl.rate;
        rc.mcs = ctrl.mcs;
        rc.cwb = ctrl.cwb;
        rc.ch = ctrl.channel;
        rc.pkt_type = (uint8_t)type;
        rc.fc0 = fc0;
        rc.fc1 = fc1;
        rc.seq_num = seq_num;
        rc.frame_len = (uint16_t)frameLen;
        rc.cap_len = (frameLen > MAX_FRAME_SNAPSHOT) ? MAX_FRAME_SNAPSHOT : (uint16_t)frameLen;
        memcpy(rc.data, p, rc.cap_len);
    }
}

void performWifiDeepScan(int ch, uint32_t durationMs) {
    if (ch < 1 || ch > 14) ch = 6;
    if (durationMs < 500 || durationMs > 30000) durationMs = 8000;

    display.clear();
    display.drawString(0, 0, "802.11 Passive Sniff");
    display.drawString(0, 14, "Ch " + String(ch) + " (" + String(durationMs) + " ms)");
    display.drawString(0, 28, "RX-Only Monitor Mode");
    display.display();

    memset(bssTable, 0, sizeof(bssTable));
    memset(rawCapTable, 0, sizeof(rawCapTable));
    rawCapCount = 0;
    totalPromiscPkts = 0;

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    delay(50);

    wifi_promiscuous_filter_t filt;
    filt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA | WIFI_PROMIS_FILTER_MASK_CTRL;
    esp_wifi_set_promiscuous_filter(&filt);
    esp_wifi_set_promiscuous_rx_cb(&wifiPromiscuousCb);
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);

    Serial.printf("{\"type\":\"wifideep_start\",\"ch\":%d,\"duration_ms\":%lu,\"mode\":\"passive_rx_only\"}\n",
                  ch, (unsigned long)durationMs);

    delay(durationMs);

    esp_wifi_set_promiscuous(false);
    esp_wifi_set_promiscuous_rx_cb(NULL);
    WiFi.mode(WIFI_OFF);

    // Output tracked BSS summaries + full raw beacon/probe-response hex
    for (int i = 0; i < MAX_TRACKED_BSS; i++) {
        if (!bssTable[i].used) continue;
        BssTrack& b = bssTable[i];
        uint32_t totalRx = b.beacon_count + b.probe_resp_count;
        float rssiAvg = (totalRx > 0) ? ((float)b.rssi_sum / totalRx) : 0.0f;
        float noiseAvg = (totalRx > 0) ? ((float)b.noise_sum / totalRx) : -96.0f;
        Serial.printf("{\"type\":\"wifideep_bss\",\"bssid\":\"%02X:%02X:%02X:%02X:%02X:%02X\",\"ch\":%d,\"sec_ch\":%d,\"beacons\":%lu,\"probe_resps\":%lu,\"data_pkts\":%lu,\"other_mgmt\":%lu,\"rssi_min\":%ld,\"rssi_max\":%ld,\"rssi_avg\":%.2f,\"noise_floor\":%.1f,\"sig_mode\":%d,\"rate\":%d,\"mcs\":%d,\"cwb\":%d,\"beacon_int_tu\":%u,\"cap_info\":\"0x%04X\",\"first_rx_us\":%llu,\"last_rx_us\":%llu,\"first_tsf\":%llu,\"last_tsf\":%llu,\"first_seq\":%u,\"last_seq\":%u,\"beacon_hex\":\"",
                      b.bssid[0], b.bssid[1], b.bssid[2], b.bssid[3], b.bssid[4], b.bssid[5],
                      b.ch, b.sec_ch,
                      (unsigned long)b.beacon_count, (unsigned long)b.probe_resp_count,
                      (unsigned long)b.data_count, (unsigned long)b.other_mgmt_count,
                      (long)b.rssi_min, (long)b.rssi_max, rssiAvg, noiseAvg,
                      b.sig_mode, b.rate, b.mcs, b.cwb,
                      b.beacon_int, b.cap_info,
                      (unsigned long long)b.first_rx_us, (unsigned long long)b.last_rx_us,
                      (unsigned long long)b.first_tsf, (unsigned long long)b.last_tsf,
                      b.first_seq, b.last_seq);
        for (int k = 0; k < b.raw_beacon_len; k++) {
            Serial.printf("%02x", b.raw_beacon[k]);
        }
        Serial.print("\",\"proberesp_hex\":\"");
        for (int k = 0; k < b.raw_proberesp_len; k++) {
            Serial.printf("%02x", b.raw_proberesp[k]);
        }
        Serial.println("\"}");
    }

    // Output individual captured frames
    int nCap = rawCapCount;
    for (int i = 0; i < nCap; i++) {
        RawFrameCap& rc = rawCapTable[i];
        if (!rc.used) continue;
        Serial.printf("{\"type\":\"wifideep_pkt\",\"idx\":%d,\"rx_us\":%llu,\"ch\":%d,\"rssi\":%d,\"noise\":%d,\"sig_mode\":%d,\"rate\":%d,\"mcs\":%d,\"cwb\":%d,\"fc0\":\"0x%02X\",\"fc1\":\"0x%02X\",\"seq\":%u,\"frame_len\":%u,\"hex\":\"",
                      i, (unsigned long long)rc.rx_us, rc.ch, rc.rssi, rc.noise_floor,
                      rc.sig_mode, rc.rate, rc.mcs, rc.cwb, rc.fc0, rc.fc1, rc.seq_num, rc.frame_len);
        for (int k = 0; k < rc.cap_len; k++) {
            Serial.printf("%02x", rc.data[k]);
        }
        Serial.println("\"}");
    }

    Serial.printf("{\"type\":\"wifideep_done\",\"ch\":%d,\"total_promisc_pkts\":%lu,\"captured_pkts\":%d}\n",
                  ch, (unsigned long)totalPromiscPkts, nCap);

    if (currentMode == MODE_SWEEP) {
        enterFskSweepMode();
    } else if (currentMode == MODE_SNIFF) {
        enterLoraSniffMode();
    }
}

// ============================================================================
// BLUETOOTH LOW ENERGY (BLE) PASSIVE/ACTIVE SCANNER & DEEP GATT ENUMERATOR
// ============================================================================
static inline void printEscapedAscii(const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; i++) {
        uint8_t b = data[i];
        if (b == '\"') Serial.print("\\\"");
        else if (b == '\\') Serial.print("\\\\");
        else if (b >= 32 && b <= 126) Serial.printf("%c", (char)b);
        else Serial.print(".");
    }
}

struct BleRawAdvEntry {
    bool used;
    char mac[18];
    int addrType;
    uint32_t advPkts;
    int32_t rssiMin;
    int32_t rssiMax;
    int32_t rssiSum;
    int txPower;
    int appearance;
    char name[48];
    char mfgHex[68];
    char svcUuids[160];
    char svcDataJson[200];
    uint8_t raw[128];
    size_t rawLen;
};
static const int MAX_BLE_RAW_CACHE = 36;
static BleRawAdvEntry bleRawCache[MAX_BLE_RAW_CACHE];

class BleRawCaptureCallbacks : public BLEAdvertisedDeviceCallbacks {
    void onResult(BLEAdvertisedDevice dev) override {
        String macStr = dev.getAddress().toString().c_str();
        int rssi = dev.getRSSI();
        int addrType = (int)dev.getAddressType();
        uint8_t* p = dev.getPayload();
        size_t len = dev.getPayloadLength();

        int slot = -1;
        for (int i = 0; i < MAX_BLE_RAW_CACHE; i++) {
            if (bleRawCache[i].used && strcmp(bleRawCache[i].mac, macStr.c_str()) == 0) {
                slot = i;
                break;
            }
            if (!bleRawCache[i].used && slot == -1) {
                slot = i;
            }
        }
        if (slot == -1) return;

        BleRawAdvEntry& e = bleRawCache[slot];
        if (!e.used) {
            e.used = true;
            strncpy(e.mac, macStr.c_str(), 17);
            e.mac[17] = '\0';
            e.addrType = addrType;
            e.advPkts = 0;
            e.rssiMin = rssi;
            e.rssiMax = rssi;
            e.rssiSum = 0;
            e.txPower = -999;
            e.appearance = -1;
            e.name[0] = '\0';
            e.mfgHex[0] = '\0';
            e.svcUuids[0] = '\0';
            e.svcDataJson[0] = '\0';
            e.rawLen = 0;
        }
        e.advPkts++;
        if (rssi < e.rssiMin) e.rssiMin = rssi;
        if (rssi > e.rssiMax) e.rssiMax = rssi;
        e.rssiSum += rssi;

        if (dev.haveName()) {
            String nm = dev.getName().c_str();
            nm.replace("\"", "\\\"");
            if (nm.length() > strlen(e.name)) {
                strncpy(e.name, nm.c_str(), sizeof(e.name) - 1);
                e.name[sizeof(e.name) - 1] = '\0';
            }
        }
        if (dev.haveTXPower()) {
            e.txPower = (int)dev.getTXPower();
        }
        if (dev.haveAppearance()) {
            e.appearance = (int)dev.getAppearance();
        }
        if (dev.haveManufacturerData()) {
            std::string mfg = dev.getManufacturerData();
            String mh = "";
            for (size_t k = 0; k < mfg.length() && k < 32; k++) {
                char buf[3];
                snprintf(buf, sizeof(buf), "%02x", (uint8_t)mfg[k]);
                mh += buf;
            }
            if (mh.length() >= strlen(e.mfgHex)) {
                strncpy(e.mfgHex, mh.c_str(), sizeof(e.mfgHex) - 1);
                e.mfgHex[sizeof(e.mfgHex) - 1] = '\0';
            }
        }
        int nUuid = dev.getServiceUUIDCount();
        if (nUuid > 0 && strlen(e.svcUuids) == 0) {
            String ulist = "";
            for (int u = 0; u < nUuid; u++) {
                if (u > 0) ulist += ",";
                ulist += "\"";
                ulist += dev.getServiceUUID(u).toString().c_str();
                ulist += "\"";
            }
            strncpy(e.svcUuids, ulist.c_str(), sizeof(e.svcUuids) - 1);
            e.svcUuids[sizeof(e.svcUuids) - 1] = '\0';
        }
        int nSd = dev.getServiceDataCount();
        if (nSd > 0 && strlen(e.svcDataJson) == 0) {
            String sdList = "";
            for (int s = 0; s < nSd; s++) {
                if (s > 0) sdList += ",";
                std::string sd = dev.getServiceData(s);
                sdList += "{\"uuid\":\"";
                sdList += dev.getServiceDataUUID(s).toString().c_str();
                sdList += "\",\"hex\":\"";
                for (size_t k = 0; k < sd.length() && k < 32; k++) {
                    char buf[3];
                    snprintf(buf, sizeof(buf), "%02x", (uint8_t)sd[k]);
                    sdList += buf;
                }
                sdList += "\"}";
            }
            strncpy(e.svcDataJson, sdList.c_str(), sizeof(e.svcDataJson) - 1);
            e.svcDataJson[sizeof(e.svcDataJson) - 1] = '\0';
        }
        if (p && len > 0) {
            if (len > 64) len = 64;
            if (len >= e.rawLen) {
                memcpy(e.raw, p, len);
                e.rawLen = len;
            }
        }
    }
};
static BleRawCaptureCallbacks bleRawCb;

void performBleScan(uint32_t durationSec, bool activeScan = false) {
    if (durationSec < 1 || durationSec > 30) durationSec = 8;

    if (oledPowered) {
        display.clear();
        display.setFont(ArialMT_Plain_10);
        display.drawString(0, 0, activeScan ? "BLE Active Survey" : "BLE Passive Survey");
        display.drawString(0, 14, String(activeScan ? "SCAN_REQ (" : "RX-Only (") + String(durationSec) + "s)...");
        display.display();
    }

    Serial.printf("{\"type\":\"ble_scan_start\",\"duration_s\":%lu,\"mode\":\"%s\"}\n",
                  (unsigned long)durationSec, (activeScan ? "active_scan_rsp" : "passive_rx_only"));

    memset(bleRawCache, 0, sizeof(bleRawCache));
    BLEDevice::init("");
    BLEScan* pBLEScan = BLEDevice::getScan();
    pBLEScan->setAdvertisedDeviceCallbacks(&bleRawCb, true);
    pBLEScan->setActiveScan(activeScan);
    pBLEScan->setInterval(80);
    pBLEScan->setWindow(79);

    pBLEScan->start(durationSec, false);
    int count = 0;
    radarItemCount = 0;
    radarPageIdx = 0;

    for (int i = 0; i < MAX_BLE_RAW_CACHE; i++) {
        if (!bleRawCache[i].used) continue;
        BleRawAdvEntry& e = bleRawCache[i];
        count++;
        int addrType = e.addrType;
        const char* addrTypeStr = (addrType == 0) ? "PUBLIC" : (addrType == 1) ? "RANDOM" : (addrType == 2) ? "RPA_PUBLIC" : "RPA_RANDOM";
        int rssi = (int)e.rssiMax;
        float rssiAvg = (e.advPkts > 0) ? ((float)e.rssiSum / e.advPkts) : (float)rssi;

        if (radarItemCount < MAX_RADAR_ITEMS) {
            String dispLabel = (strlen(e.name) > 0) ? String(e.name) : String(e.mac);
            radarItems[radarItemCount].label = dispLabel;
            radarItems[radarItemCount].sub   = String(e.mac);
            radarItems[radarItemCount].rssi  = rssi;
            radarItems[radarItemCount].ch    = addrType;
            radarItemCount++;
        }

        Serial.printf("{\"type\":\"ble_dev\",\"mac\":\"%s\",\"addr_type\":\"%s\",\"addr_type_id\":%d,\"adv_pkts\":%lu,\"rssi\":%d,\"rssi_min\":%ld,\"rssi_max\":%ld,\"rssi_avg\":%.1f,\"tx_power\":%d,\"appearance\":%d,\"name\":\"%s\",\"service_uuids\":[%s],\"service_data\":[%s],\"mfg_hex\":\"%s\",\"raw_payload_len\":%u,\"raw_payload_hex\":\"",
                      e.mac, addrTypeStr, addrType, (unsigned long)e.advPkts, rssi,
                      (long)e.rssiMin, (long)e.rssiMax, rssiAvg,
                      e.txPower, e.appearance, e.name, e.svcUuids, e.svcDataJson, e.mfgHex,
                      (unsigned int)e.rawLen);
        for (size_t k = 0; k < e.rawLen; k++) {
            Serial.printf("%02x", e.raw[k]);
        }
        Serial.println("\"}");
    }

    Serial.printf("{\"type\":\"ble_scan_done\",\"count\":%d,\"active\":%s}\n", count, (activeScan ? "true" : "false"));

    pBLEScan->clearResults();
    BLEDevice::deinit(false);

    if (currentMode == MODE_BLE_RADAR) {
        drawRadarPageOled();
    } else if (currentMode == MODE_SWEEP) {
        enterFskSweepMode();
    } else if (currentMode == MODE_SNIFF) {
        enterLoraSniffMode();
    }
}

void performBlePassiveScan(uint32_t durationSec) {
    performBleScan(durationSec, false);
}

static volatile uint32_t bleNotifyCount = 0;
static void bleEnumNotifyCb(BLERemoteCharacteristic* pChar, uint8_t* pData, size_t length, bool isNotify) {
    bleNotifyCount++;
    uint16_t h = pChar->getHandle();
    std::string u = pChar->getUUID().toString();
    Serial.printf("{\"type\":\"ble_enum_notify\",\"event\":\"%s\",\"handle\":%u,\"uuid\":\"%s\",\"rx_ms\":%lu,\"len\":%u,\"hex\":\"",
                  (isNotify ? "notify" : "indicate"), h, u.c_str(), (unsigned long)millis(), (unsigned int)length);
    for (size_t i = 0; i < length; i++) {
        Serial.printf("%02x", pData[i]);
    }
    Serial.print("\",\"ascii\":\"");
    printEscapedAscii(pData, length);
    Serial.println("\"}");
}

void performBleDeepEnum(String targetMacStr, int addrTypeHint, uint32_t notifyWaitMs) {
    targetMacStr.trim();
    targetMacStr.toLowerCase();
    if (notifyWaitMs > 15000) notifyWaitMs = 15000;

    if (oledPowered) {
        display.clear();
        display.setFont(ArialMT_Plain_10);
        display.drawString(0, 0, "BLE Deep GATT Enum");
        display.drawString(0, 14, targetMacStr);
        display.drawString(0, 28, "Connecting...");
        display.display();
    }

    Serial.printf("{\"type\":\"ble_enum_start\",\"mac\":\"%s\",\"addr_type_hint\":%d,\"notify_wait_ms\":%lu}\n",
                  targetMacStr.c_str(), addrTypeHint, (unsigned long)notifyWaitMs);

    BLEDevice::init("Heltec-RF-Survey");
    BLEDevice::setMTU(517);
    BLEClient* pClient = BLEDevice::createClient();

    BLEAddress addr(targetMacStr.c_str());
    bool connected = false;
    int usedAddrType = 0;
    uint32_t t0 = millis();

    // Try requested address type first, then fallback to alternate (PUBLIC=0 vs RANDOM=1)
    int tryTypes[2] = {0, 1};
    if (addrTypeHint == 1) {
        tryTypes[0] = 1;
        tryTypes[1] = 0;
    }

    for (int attempt = 0; attempt < 2 && !connected; attempt++) {
        if (addrTypeHint >= 0 && attempt == 1) {
            // Still allow fallback if first attempt failed
        }
        esp_ble_addr_type_t at = (tryTypes[attempt] == 1) ? BLE_ADDR_TYPE_RANDOM : BLE_ADDR_TYPE_PUBLIC;
        t0 = millis();
        if (pClient->connect(addr, at)) {
            connected = true;
            usedAddrType = tryTypes[attempt];
            break;
        }
        delay(100);
    }

    uint32_t connectMs = millis() - t0;

    if (!connected || !pClient->isConnected()) {
        Serial.printf("{\"type\":\"ble_enum_done\",\"mac\":\"%s\",\"connected\":false,\"error\":\"connect_failed_or_non_connectable\"}\n",
                      targetMacStr.c_str());
        if (oledPowered) {
            display.clear();
            display.drawString(0, 0, "BLE GATT Enum");
            display.drawString(0, 14, targetMacStr);
            display.drawString(0, 28, "Connect Failed /");
            display.drawString(0, 42, "Non-Connectable Adv");
            display.display();
            delay(500);
        }
        BLEDevice::deinit(false);
        if (currentMode == MODE_SWEEP) enterFskSweepMode();
        else if (currentMode == MODE_SNIFF) enterLoraSniffMode();
        return;
    }

    pClient->setMTU(517);
    delay(80);
    uint16_t mtu = pClient->getMTU();
    int connRssi = pClient->getRssi();

    Serial.printf("{\"type\":\"ble_enum_connected\",\"mac\":\"%s\",\"addr_type\":%d,\"connect_ms\":%lu,\"mtu\":%u,\"rssi\":%d}\n",
                  targetMacStr.c_str(), usedAddrType, (unsigned long)connectMs, mtu, connRssi);

    if (oledPowered) {
        display.clear();
        display.drawString(0, 0, "BLE GATT Connected!");
        display.drawString(0, 14, targetMacStr);
        display.drawString(0, 28, "MTU:" + String(mtu) + " RSSI:" + String(connRssi) + "dB");
        display.drawString(0, 42, "Walking GATT Tree...");
        display.display();
    }

    int svcCount = 0;
    int charCount = 0;
    int descCount = 0;
    int subscribedCount = 0;
    bleNotifyCount = 0;

    std::map<std::string, BLERemoteService*>* pServices = pClient->getServices();
    if (pServices != nullptr) {
        for (auto itSvc = pServices->begin(); itSvc != pServices->end(); ++itSvc) {
            BLERemoteService* pSvc = itSvc->second;
            if (pSvc == nullptr) continue;
            svcCount++;
            std::string svcUuid = pSvc->getUUID().toString();
            uint16_t svcHandle = pSvc->getHandle();

            Serial.printf("{\"type\":\"ble_enum_service\",\"mac\":\"%s\",\"uuid\":\"%s\",\"handle\":%u}\n",
                          targetMacStr.c_str(), svcUuid.c_str(), svcHandle);

            std::map<uint16_t, BLERemoteCharacteristic*>* pChars = pSvc->getCharacteristicsByHandle();
            if (pChars != nullptr) {
                for (auto itChar = pChars->begin(); itChar != pChars->end(); ++itChar) {
                    BLERemoteCharacteristic* pChar = itChar->second;
                    if (pChar == nullptr) continue;
                    charCount++;

                    uint16_t cHandle = pChar->getHandle();
                    std::string cUuid = pChar->getUUID().toString();
                    bool canRd  = pChar->canRead();
                    bool canWr  = pChar->canWrite();
                    bool canWnr = pChar->canWriteNoResponse();
                    bool canNot = pChar->canNotify();
                    bool canInd = pChar->canIndicate();
                    bool canBrc = pChar->canBroadcast();

                    std::string val = "";
                    bool readOk = false;
                    if (canRd && pClient->isConnected()) {
                        val = pChar->readValue();
                        readOk = true;
                    }

                    Serial.printf("{\"type\":\"ble_enum_char\",\"svc_uuid\":\"%s\",\"uuid\":\"%s\",\"handle\":%u,\"props\":{\"read\":%s,\"write\":%s,\"write_nr\":%s,\"notify\":%s,\"indicate\":%s,\"broadcast\":%s},\"read_ok\":%s,\"val_len\":%u,\"val_hex\":\"",
                                  svcUuid.c_str(), cUuid.c_str(), cHandle,
                                  (canRd ? "true" : "false"), (canWr ? "true" : "false"), (canWnr ? "true" : "false"),
                                  (canNot ? "true" : "false"), (canInd ? "true" : "false"), (canBrc ? "true" : "false"),
                                  (readOk ? "true" : "false"), (unsigned int)val.length());
                    for (size_t k = 0; k < val.length(); k++) {
                        Serial.printf("%02x", (uint8_t)val[k]);
                    }
                    Serial.print("\",\"val_ascii\":\"");
                    printEscapedAscii((const uint8_t*)val.data(), val.length());
                    Serial.println("\"}");

                    // Enumerate all Descriptors on this Characteristic
                    std::map<std::string, BLERemoteDescriptor*>* pDescs = pChar->getDescriptors();
                    if (pDescs != nullptr) {
                        for (auto itDesc = pDescs->begin(); itDesc != pDescs->end(); ++itDesc) {
                            BLERemoteDescriptor* pDesc = itDesc->second;
                            if (pDesc == nullptr) continue;
                            descCount++;
                            uint16_t dHandle = pDesc->getHandle();
                            std::string dUuid = pDesc->getUUID().toString();
                            std::string dVal = "";
                            if (pClient->isConnected()) {
                                dVal = pDesc->readValue();
                            }
                            Serial.printf("{\"type\":\"ble_enum_desc\",\"char_handle\":%u,\"char_uuid\":\"%s\",\"uuid\":\"%s\",\"handle\":%u,\"val_len\":%u,\"val_hex\":\"",
                                          cHandle, cUuid.c_str(), dUuid.c_str(), dHandle, (unsigned int)dVal.length());
                            for (size_t k = 0; k < dVal.length(); k++) {
                                Serial.printf("%02x", (uint8_t)dVal[k]);
                            }
                            Serial.print("\",\"val_ascii\":\"");
                            printEscapedAscii((const uint8_t*)dVal.data(), dVal.length());
                            Serial.println("\"}");
                        }
                    }

                    // Subscribe to notifications if requested
                    if (notifyWaitMs > 0 && canNot && pClient->isConnected()) {
                        pChar->registerForNotify(bleEnumNotifyCb, true);
                        subscribedCount++;
                    }
                }
            }
        }
    }

    if (notifyWaitMs > 0 && subscribedCount > 0 && pClient->isConnected()) {
        if (oledPowered) {
            display.clear();
            display.drawString(0, 0, "BLE GATT Sniffing");
            display.drawString(0, 14, "Svc:" + String(svcCount) + " Chr:" + String(charCount) + " Dsc:" + String(descCount));
            display.drawString(0, 28, "Sub'd " + String(subscribedCount) + " Notify Chars");
            display.drawString(0, 42, "Listening " + String(notifyWaitMs) + "ms...");
            display.display();
        }
        uint32_t waitStart = millis();
        while ((millis() - waitStart) < notifyWaitMs && pClient->isConnected()) {
            delay(20);
        }
    }

    if (pClient->isConnected()) {
        pClient->disconnect();
    }

    if (oledPowered) {
        display.clear();
        display.drawString(0, 0, "BLE Enum Complete");
        display.drawString(0, 14, targetMacStr);
        display.drawString(0, 28, "Svc:" + String(svcCount) + " Chr:" + String(charCount) + " Dsc:" + String(descCount));
        display.drawString(0, 42, "Notif Pkts: " + String(bleNotifyCount));
        display.display();
        delay(500);
    }

    Serial.printf("{\"type\":\"ble_enum_done\",\"mac\":\"%s\",\"connected\":true,\"addr_type\":%d,\"mtu\":%u,\"rssi\":%d,\"services\":%d,\"characteristics\":%d,\"descriptors\":%d,\"subscribed\":%d,\"notifications\":%lu}\n",
                  targetMacStr.c_str(), usedAddrType, mtu, connRssi, svcCount, charCount, descCount, subscribedCount, (unsigned long)bleNotifyCount);

    BLEDevice::deinit(false);

    if (currentMode == MODE_BLE_RADAR) {
        drawRadarPageOled();
    } else if (currentMode == MODE_SWEEP) {
        enterFskSweepMode();
    } else if (currentMode == MODE_SNIFF) {
        enterLoraSniffMode();
    }
}

void checkLoraSniff() {
    if (!loraPacketReceived) return;
    loraPacketReceived = false;

    int len = radio.getPacketLength();
    if (len <= 0 || len > 256) len = 256;
    uint8_t buf[256];
    int state = radio.readData(buf, len);

    float rssi = radio.getRSSI();
    float snr  = radio.getSNR();
    float ferr = radio.getFrequencyError();
    sniffPktCount++;

    Serial.printf("{\"type\":\"lora_pkt\",\"state\":%d,\"freq\":%.3f,\"bw\":%.1f,\"sf\":%d,\"sync\":\"0x%02X\",\"len\":%d,\"rssi\":%.1f,\"snr\":%.2f,\"ferr_hz\":%.1f,\"hex\":\"",
                  state, sniffFreqMhz, sniffBwKhz, sniffSf, sniffSyncWord, len, rssi, snr, ferr);
    for (int i = 0; i < len; i++) {
        Serial.printf("%02x", buf[i]);
    }
    Serial.println("\"}");

    if (oledPowered) {
        display.clear();
        display.drawString(0, 0, "LoRa Sniff " + String(sniffFreqMhz, 3) + "M");
        display.drawString(0, 14, "SF" + String(sniffSf) + " BW" + String(sniffBwKhz, 0) + " SW:0x" + String(sniffSyncWord, HEX));
        display.drawString(0, 28, "Len:" + String(len) + " RSSI:" + String(rssi, 1) + "dB");
        display.drawString(0, 42, "SNR:" + String(snr, 1) + "dB #" + String(sniffPktCount));
        display.display();
    }

    radio.startReceive();
}

// ============================================================================
// NON-BLOCKING MULTI-GESTURE PHYSICAL BUTTON CONTROLLER (PRG GPIO 0)
// ============================================================================
#define BTN_DEBOUNCE_MS      30
#define BTN_MULTICLICK_MS   320
#define BTN_HOLD_UI_MS      500
#define BTN_LONG_PRESS_MS  1000
#define BTN_XLONG_PRESS_MS 3000

bool     btnLastRaw       = HIGH;
bool     btnStableState   = HIGH;
uint32_t btnLastEdgeMs    = 0;
uint32_t btnPressStartMs  = 0;
uint32_t btnLastReleaseMs = 0;
uint8_t  btnClickCount    = 0;
bool     btnHoldHandled   = false;
uint32_t btnLastUiDrawMs  = 0;

void switchOperatingMode(ScannerMode nextMode) {
    ensureOledAwake();
    currentMode = nextMode;
    const char* modeName = "SWEEP";

    if (currentMode == MODE_SWEEP) {
        modeName = "SWEEP";
        enterFskSweepMode();
    } else if (currentMode == MODE_SNIFF) {
        modeName = "LORA_SNIFF";
        enterLoraSniffMode();
        drawLoraSniffIdleOled();
    } else if (currentMode == MODE_WIFI_RADAR) {
        modeName = "WIFI_RADAR";
        radio.sleep();
        performWifiScan();
    } else if (currentMode == MODE_BLE_RADAR) {
        modeName = "BLE_RADAR";
        radio.sleep();
        performBleScan(4, true);
    }
    Serial.printf("{\"type\":\"mode_change\",\"mode\":%d,\"name\":\"%s\"}\n", (int)currentMode, modeName);
}

void cycleLedProfile() {
    static int ledCycleIdx = 0;
    ledCycleIdx = (ledCycleIdx + 1) % 5;
    const char* label = "";

    ensureOledAwake();
    if (ledCycleIdx == 0) {
        stealthDimActive = false;
        display.setContrast(255);
        ledMode = LED_MODE_SWEEP;
        label = "SWEEP STROBE";
    } else if (ledCycleIdx == 1) {
        stealthDimActive = false;
        display.setContrast(255);
        ledMode = LED_MODE_RSSI;
        label = "RSSI GEIGER";
    } else if (ledCycleIdx == 2) {
        stealthDimActive = false;
        display.setContrast(255);
        ledMode = LED_MODE_MORSE;
        buildMorseSequence(MORSE_BEACON_TEXT, 15, true);
        label = "MORSE: " MORSE_BEACON_TEXT;
    } else if (ledCycleIdx == 3) {
        stealthDimActive = false;
        display.setContrast(255);
        ledMode = LED_MODE_BREATHE;
        label = "SMOOTH BREATHE";
    } else {
        stealthDimActive = true;
        display.setContrast(10);
        ledMode = LED_MODE_OFF;
        setLedPwm(0);
        label = "STEALTH (LED OFF)";
    }

    display.clear();
    display.setFont(ArialMT_Plain_10);
    display.drawString(0, 0, "LED PROFILE (3x PRG)");
    display.drawString(0, 18, label);
    display.display();
    delay(300);

    Serial.printf("{\"type\":\"button_event\",\"gesture\":\"triple_click\",\"action\":\"cycle_led\",\"profile\":\"%s\"}\n", label);
}

void executeClickGesture(uint8_t clicks) {
    // If parked/sleeping, any short click wakes the radio up
    if (!oledPowered || currentMode == MODE_PAUSED) {
        ensureOledAwake();
        if (!stealthDimActive) display.setContrast(255);
        ledMode = stealthDimActive ? LED_MODE_OFF : LED_MODE_SWEEP;
        currentMode = MODE_SWEEP;
        enterFskSweepMode();
        Serial.println("{\"type\":\"button_event\",\"gesture\":\"short_press\",\"action\":\"wake_from_sleep\"}");
        return;
    }

    if (clicks == 1) {
        if (currentMode == MODE_SWEEP) {
            int nextP = (currentPresetIdx + 1) % NUM_BAND_PRESETS;
            Serial.printf("{\"type\":\"button_event\",\"gesture\":\"single_click\",\"action\":\"next_band_preset\",\"preset\":%d}\n", nextP);
            applyBandPreset(nextP, true);
        } else if (currentMode == MODE_SNIFF) {
            sniffPresetIdx = (sniffPresetIdx + 1) % 2;
            if (sniffPresetIdx == 0) {
                sniffFreqMhz  = SNIFF_PRIMARY_FREQ_MHZ;
                sniffBwKhz    = SNIFF_PRIMARY_BW_KHZ;
                sniffSf       = SNIFF_PRIMARY_SF;
                sniffSyncWord = SNIFF_PRIMARY_SYNC;
            } else {
                sniffFreqMhz  = SNIFF_SEC_FREQ_MHZ;
                sniffBwKhz    = SNIFF_SEC_BW_KHZ;
                sniffSf       = SNIFF_SEC_SF;
                sniffSyncWord = SNIFF_SEC_SYNC;
            }
            enterLoraSniffMode();
            drawLoraSniffIdleOled();
            Serial.printf("{\"type\":\"button_event\",\"gesture\":\"single_click\",\"action\":\"toggle_sniff_preset\",\"freq\":%.3f,\"sf\":%d}\n",
                          sniffFreqMhz, sniffSf);
        } else if (currentMode == MODE_WIFI_RADAR || currentMode == MODE_BLE_RADAR) {
            radarPageIdx++;
            drawRadarPageOled();
            Serial.printf("{\"type\":\"button_event\",\"gesture\":\"single_click\",\"action\":\"next_radar_page\",\"page\":%d}\n", radarPageIdx);
        }
    } else if (clicks == 2) {
        if (currentMode == MODE_SWEEP) {
            currentView = (OledViewMode)(((int)currentView + 1) % NUM_OLED_VIEWS);
            const char* vNames[] = {"BAR_GRAPH", "WATERFALL", "TOP_PEAKS", "FOX_HUNT", "NYAN_SPLIT", "NYAN_CLASSIC"};
            if (oledPowered) {
                display.clear();
                display.setFont(ArialMT_Plain_10);
                display.drawString(0, 0, "DISPLAY VIEW (2x PRG)");
                display.drawString(0, 18, vNames[(int)currentView]);
                display.display();
                delay(250);
            }
            Serial.printf("{\"type\":\"button_event\",\"gesture\":\"double_click\",\"action\":\"cycle_view\",\"view\":%d,\"name\":\"%s\"}\n",
                          (int)currentView, vNames[(int)currentView]);
        } else if (currentMode == MODE_WIFI_RADAR) {
            Serial.println("{\"type\":\"button_event\",\"gesture\":\"double_click\",\"action\":\"wifi_rescan\"}");
            performWifiScan();
        } else if (currentMode == MODE_BLE_RADAR) {
            Serial.println("{\"type\":\"button_event\",\"gesture\":\"double_click\",\"action\":\"ble_rescan\"}");
            performBleScan(4, true);
        } else if (currentMode == MODE_SNIFF) {
            sniffPktCount = 0;
            drawLoraSniffIdleOled();
            Serial.println("{\"type\":\"button_event\",\"gesture\":\"double_click\",\"action\":\"reset_sniff_count\"}");
        }
    } else if (clicks == 3) {
        cycleLedProfile();
    } else if (clicks >= 4) {
        nyanMode = (nyanMode + 1) % 6;
        ensureOledAwake();
        if (nyanMode == 1) currentView = VIEW_BAR_GRAPH;
        else if (nyanMode == 2) currentView = VIEW_FOX_HUNT;
        else if (nyanMode == 4) currentView = VIEW_NYAN_CLASSIC;
        else if (nyanMode == 5) currentView = VIEW_NYAN_SPLIT;

        display.clear();
        display.setFont(ArialMT_Plain_10);
        display.drawString(0, 0, "NYAN MODE (4x PRG)");
        display.drawString(0, 16, NYAN_MODE_NAMES[nyanMode]);
        display.drawString(0, 34, "~=[,,_,,]:3  *  +");
        display.display();
        delay(300);

        Serial.printf("{\"type\":\"button_event\",\"gesture\":\"quad_click\",\"action\":\"cycle_nyan\",\"nyan_mode\":%d,\"name\":\"%s\"}\n",
                      (int)nyanMode, NYAN_MODE_NAMES[nyanMode]);
    }
}

void updateButtonController() {
    uint32_t now = millis();
    bool raw = digitalRead(PRG_BTN);

    if (raw != btnLastRaw) {
        btnLastEdgeMs = now;
        btnLastRaw = raw;
    }

    if ((now - btnLastEdgeMs) >= BTN_DEBOUNCE_MS) {
        if (raw != btnStableState) {
            btnStableState = raw;
            if (btnStableState == LOW) {
                // Button pressed
                btnPressStartMs = now;
                btnHoldHandled = false;
                btnLastUiDrawMs = 0;
            } else {
                // Button released
                uint32_t heldMs = now - btnPressStartMs;
                if (!btnHoldHandled) {
                    if (heldMs >= BTN_LONG_PRESS_MS) {
                        // Long press (1.0 - 2.9s): Cycle Operating Mode
                        btnClickCount = 0;
                        ScannerMode nextM = MODE_SWEEP;
                        if (currentMode == MODE_SWEEP) nextM = MODE_SNIFF;
                        else if (currentMode == MODE_SNIFF) nextM = MODE_WIFI_RADAR;
                        else if (currentMode == MODE_WIFI_RADAR) nextM = MODE_BLE_RADAR;
                        else nextM = MODE_SWEEP;
                        Serial.printf("{\"type\":\"button_event\",\"gesture\":\"long_press\",\"held_ms\":%lu,\"action\":\"cycle_mode\"}\n",
                                      (unsigned long)heldMs);
                        switchOperatingMode(nextM);
                    } else {
                        // Short tap: accumulate for multi-click window
                        btnClickCount++;
                        btnLastReleaseMs = now;
                    }
                }
            }
        }
    }

    // While button is held down: render hold progress overlay or trigger Extra-Long Shutdown (>= 3.0s)
    if (btnStableState == LOW && !btnHoldHandled) {
        uint32_t heldMs = now - btnPressStartMs;
        if (heldMs >= BTN_XLONG_PRESS_MS) {
            btnHoldHandled = true;
            btnClickCount = 0;
            Serial.printf("{\"type\":\"button_event\",\"gesture\":\"extra_long_press\",\"held_ms\":%lu,\"action\":\"shutdown_sleep\"}\n",
                          (unsigned long)heldMs);
            parkAndSleepDevice();
            // Wait for physical release so release edge doesn't wake device
            while (digitalRead(PRG_BTN) == LOW) {
                delay(10);
            }
            btnStableState = HIGH;
            btnLastRaw = HIGH;
            btnLastEdgeMs = millis();
            return;
        } else if (heldMs >= BTN_HOLD_UI_MS && oledPowered && (now - btnLastUiDrawMs) >= 80) {
            btnLastUiDrawMs = now;
            display.clear();
            display.setFont(ArialMT_Plain_10);
            if (heldMs < BTN_LONG_PRESS_MS) {
                display.drawString(0, 0, "HOLD PRG BUTTON...");
                display.drawString(0, 16, "1.0s : Switch Op Mode");
                display.drawString(0, 30, "3.0s : Shutdown/Sleep");
            } else {
                display.drawString(0, 0, "RELEASE: SWITCH MODE");
                display.drawString(0, 16, "Keep Holding (3.0s):");
                display.drawString(0, 30, "-> Graceful Shutdown");
            }
            display.drawRect(0, 48, 128, 12);
            int barW = (int)((heldMs * 124UL) / BTN_XLONG_PRESS_MS);
            if (barW > 124) barW = 124;
            display.fillRect(2, 50, barW, 8);
            display.display();
        }
    }

    // Check if multi-click window expired while button is released
    if (btnStableState == HIGH && btnClickCount > 0 && (now - btnLastReleaseMs) >= BTN_MULTICLICK_MS) {
        uint8_t clicks = btnClickCount;
        btnClickCount = 0;
        executeClickGesture(clicks);
    }
}

void handleSerialCommand(String line) {
    line.trim();
    if (line.length() == 0) return;

    if (line.equalsIgnoreCase("STATUS")) {
        Serial.printf("{\"type\":\"status\",\"version\":\"1.5.0\",\"mode\":%d,\"view\":%d,\"nyan\":%d,\"preset\":%d,\"stealth\":%s,\"f_start\":%.3f,\"f_stop\":%.3f,\"step_khz\":%.1f,\"samples\":%d,\"sweeps\":%lu,\"sniff_freq\":%.3f,\"sniff_bw\":%.1f,\"sniff_sf\":%d,\"sniff_sync\":\"0x%02X\",\"tx_permitted_band_mhz\":[%.3f,%.3f]}\n",
                      (int)currentMode, (int)currentView, (int)nyanMode, currentPresetIdx, (stealthDimActive ? "true" : "false"),
                      sweepStartMhz, sweepStopMhz, sweepStepKhz, samplesPerBin, (unsigned long)sweepCount,
                      sniffFreqMhz, sniffBwKhz, sniffSf, sniffSyncWord, TX_PERMITTED_MIN_MHZ, TX_PERMITTED_MAX_MHZ);
    } else if (line.equalsIgnoreCase("PAUSE") || line.equalsIgnoreCase("MODE PAUSE")) {
        currentMode = MODE_PAUSED;
        Serial.println("{\"type\":\"ack\",\"cmd\":\"PAUSE\"}");
    } else if (line.equalsIgnoreCase("SHUTDOWN") || line.equalsIgnoreCase("SLEEP")) {
        parkAndSleepDevice();
    } else if (line.equalsIgnoreCase("RESUME") || line.equalsIgnoreCase("WAKE") || line.equalsIgnoreCase("MODE SWEEP")) {
        ensureOledAwake();
        currentMode = MODE_SWEEP;
        enterFskSweepMode();
        Serial.println("{\"type\":\"ack\",\"cmd\":\"MODE_SWEEP\",\"oled\":\"on\",\"sx1262\":\"active_rx\"}");
    } else if (line.equalsIgnoreCase("MODE SNIFF")) {
        switchOperatingMode(MODE_SNIFF);
    } else if (line.equalsIgnoreCase("MODE WIFI")) {
        switchOperatingMode(MODE_WIFI_RADAR);
    } else if (line.equalsIgnoreCase("MODE BLE")) {
        switchOperatingMode(MODE_BLE_RADAR);
    } else if (line.startsWith("PRESET ") || line.startsWith("preset ")) {
        int p = line.substring(7).toInt();
        applyBandPreset(p, true);
    } else if (line.startsWith("VIEW ") || line.startsWith("view ")) {
        int v = line.substring(5).toInt();
        if (v >= 0 && v < NUM_OLED_VIEWS) {
            currentView = (OledViewMode)v;
            if (nyanMode == 4 || nyanMode == 5) nyanMode = 1; // Let view selection control layout
            const char* vNames[] = {"BAR_GRAPH", "WATERFALL", "TOP_PEAKS", "FOX_HUNT", "NYAN_SPLIT", "NYAN_CLASSIC"};
            Serial.printf("{\"type\":\"ack\",\"cmd\":\"VIEW\",\"view\":%d,\"name\":\"%s\"}\n", v, vNames[v]);
        } else {
            Serial.println("{\"type\":\"error\",\"msg\":\"Use: VIEW <0=BAR|1=WATERFALL|2=PEAKS|3=FOXHUNT|4=NYAN_SPLIT|5=NYAN_CLASSIC>\"}");
        }
    } else if (line.startsWith("NYAN ") || line.startsWith("nyan ")) {
        String sub = line.substring(5);
        sub.trim();
        int nm = -1;
        if (sub.equalsIgnoreCase("OFF") || sub == "0") nm = 0;
        else if (sub == "1") nm = 1;
        else if (sub == "2") nm = 2;
        else if (sub == "3") nm = 3;
        else if (sub == "4") nm = 4;
        else if (sub == "5") nm = 5;

        if (nm >= 0 && nm <= 5) {
            nyanMode = (uint8_t)nm;
            ensureOledAwake();
            if (nyanMode == 1) currentView = VIEW_BAR_GRAPH;
            else if (nyanMode == 2) currentView = VIEW_FOX_HUNT;
            else if (nyanMode == 4) currentView = VIEW_NYAN_CLASSIC;
            else if (nyanMode == 5) currentView = VIEW_NYAN_SPLIT;
            else if (nyanMode == 0 && (currentView == VIEW_NYAN_SPLIT || currentView == VIEW_NYAN_CLASSIC)) {
                currentView = VIEW_BAR_GRAPH;
            }

            display.clear();
            display.setFont(ArialMT_Plain_10);
            display.drawString(0, 0, "NYAN MODE (4x PRG)");
            display.drawString(0, 16, NYAN_MODE_NAMES[nyanMode]);
            display.drawString(0, 34, "~=[,,_,,]:3  *  +");
            display.display();
            delay(350);

            Serial.printf("{\"type\":\"ack\",\"cmd\":\"NYAN\",\"nyan_mode\":%d,\"name\":\"%s\",\"view\":%d}\n",
                          (int)nyanMode, NYAN_MODE_NAMES[nyanMode], (int)currentView);
        } else {
            Serial.println("{\"type\":\"error\",\"msg\":\"Use: NYAN <0=OFF|1=SURFER|2=RAINBOW_BAR|3=HUD|4=CLASSIC_ASCII|5=SPLIT>\"}");
        }
    } else if (line.equalsIgnoreCase("RESET_HOLD")) {
        resetHoldTrace();
        Serial.println("{\"type\":\"ack\",\"cmd\":\"RESET_HOLD\"}");
    } else if (line.equalsIgnoreCase("SINGLE")) {
        ScannerMode prev = currentMode;
        currentMode = MODE_SWEEP;
        enterFskSweepMode();
        performSweep();
        currentMode = prev;
        if (currentMode == MODE_SNIFF) enterLoraSniffMode();
    } else if (line.startsWith("RANGE ") || line.startsWith("range ")) {
        float f1 = sweepStartMhz, f2 = sweepStopMhz, st = sweepStepKhz;
        int ns = samplesPerBin;
        int parsed = sscanf(line.c_str() + 6, "%f %f %f %d", &f1, &f2, &st, &ns);
        if (parsed >= 3 && f2 > f1 && st >= 1.0f) {
            sweepStartMhz = f1;
            sweepStopMhz  = f2;
            sweepStepKhz  = st;
            if (parsed >= 4 && ns >= 1 && ns <= 500) samplesPerBin = ns;
            resetHoldTrace();
            if (currentMode == MODE_SWEEP) enterFskSweepMode();
            Serial.printf("{\"type\":\"ack\",\"cmd\":\"RANGE\",\"f_start\":%.3f,\"f_stop\":%.3f,\"step_khz\":%.1f,\"samples\":%d}\n",
                          sweepStartMhz, sweepStopMhz, sweepStepKhz, samplesPerBin);
        } else {
            Serial.println("{\"type\":\"error\",\"msg\":\"Invalid RANGE syntax. Use: RANGE <start_mhz> <stop_mhz> <step_khz> [samples]\"}");
        }
    } else if (line.startsWith("CAD ") || line.startsWith("cad ")) {
        float f1 = DEFAULT_CAD_START_MHZ, f2 = DEFAULT_CAD_STOP_MHZ, st = 500.0f;
        sscanf(line.c_str() + 4, "%f %f %f", &f1, &f2, &st);
        performCadScan(f1, f2, st);
    } else if (line.startsWith("SNIFF ") || line.startsWith("sniff ")) {
        float f = sniffFreqMhz, bw = sniffBwKhz;
        int sf = sniffSf;
        unsigned int sw = sniffSyncWord;
        int parsed = sscanf(line.c_str() + 6, "%f %f %d %x", &f, &bw, &sf, &sw);
        if (parsed >= 3) {
            sniffFreqMhz = f;
            sniffBwKhz = bw;
            sniffSf = (uint8_t)sf;
            if (parsed >= 4) sniffSyncWord = (uint8_t)sw;
            currentMode = MODE_SNIFF;
            if (enterLoraSniffMode()) {
                drawLoraSniffIdleOled();
                Serial.printf("{\"type\":\"ack\",\"cmd\":\"SNIFF\",\"freq\":%.3f,\"bw\":%.1f,\"sf\":%d,\"sync\":\"0x%02X\"}\n",
                              sniffFreqMhz, sniffBwKhz, sniffSf, sniffSyncWord);
            }
        }
    } else if (line.equalsIgnoreCase("WIFI")) {
        performWifiScan();
    } else if (line.startsWith("WIFIDEEP") || line.startsWith("wifideep")) {
        int ch = 6;
        unsigned long durMs = 8000;
        if (line.length() > 8) {
            sscanf(line.c_str() + 8, "%d %lu", &ch, &durMs);
        }
        performWifiDeepScan(ch, (uint32_t)durMs);
    } else if (line.startsWith("BLEENUM ") || line.startsWith("bleenum ")) {
        char macBuf[32] = {0};
        int atHint = -1;
        unsigned long nWaitMs = 2500;
        int parsed = sscanf(line.c_str() + 8, "%31s %d %lu", macBuf, &atHint, &nWaitMs);
        if (parsed >= 1) {
            performBleDeepEnum(String(macBuf), atHint, (uint32_t)nWaitMs);
        } else {
            Serial.println("{\"type\":\"error\",\"msg\":\"Use: BLEENUM <mac> [addr_type_-1_0_1] [notify_wait_ms]\"}");
        }
    } else if (line.startsWith("BLESCAN") || line.startsWith("blescan")) {
        unsigned long durSec = 8;
        int act = 1;
        if (line.length() > 7) {
            sscanf(line.c_str() + 7, "%lu %d", &durSec, &act);
        }
        performBleScan((uint32_t)durSec, (act != 0));
    } else if (line.startsWith("BLE") || line.startsWith("ble")) {
        unsigned long durSec = 8;
        if (line.length() > 3) {
            sscanf(line.c_str() + 3, "%lu", &durSec);
        }
        performBlePassiveScan((uint32_t)durSec);
    } else if (line.startsWith("LED ") || line.startsWith("led ")) {
        String sub = line.substring(4);
        sub.trim();
        if (sub.equalsIgnoreCase("OFF")) {
            ledMode = LED_MODE_OFF;
            setLedPwm(0);
            Serial.println("{\"type\":\"ack\",\"cmd\":\"LED\",\"mode\":\"OFF\",\"duty\":0}");
        } else if (sub.startsWith("ON") || sub.startsWith("on")) {
            int br = 255;
            if (sub.length() > 2) sscanf(sub.c_str() + 2, "%d", &br);
            if (br < 0) br = 0;
            if (br > 255) br = 255;
            ledBrightness = (uint8_t)br;
            ledMode = LED_MODE_SOLID;
            setLedPwm(ledBrightness);
            Serial.printf("{\"type\":\"ack\",\"cmd\":\"LED\",\"mode\":\"SOLID\",\"brightness\":%d}\n", ledBrightness);
        } else if (sub.startsWith("BLINK") || sub.startsWith("blink")) {
            unsigned long onM = 100, offM = 100;
            int br = 255;
            if (sub.length() > 5) sscanf(sub.c_str() + 5, "%lu %lu %d", &onM, &offM, &br);
            blinkOnMs = (uint32_t)onM;
            blinkOffMs = (uint32_t)offM;
            if (br >= 0 && br <= 255) ledBrightness = (uint8_t)br;
            ledMode = LED_MODE_BLINK;
            Serial.printf("{\"type\":\"ack\",\"cmd\":\"LED\",\"mode\":\"BLINK\",\"on_ms\":%lu,\"off_ms\":%lu,\"brightness\":%d}\n",
                          (unsigned long)blinkOnMs, (unsigned long)blinkOffMs, ledBrightness);
        } else if (sub.startsWith("BREATHE") || sub.startsWith("breathe")) {
            unsigned long perM = 2000;
            int br = 255;
            if (sub.length() > 7) sscanf(sub.c_str() + 7, "%lu %d", &perM, &br);
            breathePeriodMs = (uint32_t)perM;
            if (br >= 0 && br <= 255) ledBrightness = (uint8_t)br;
            ledMode = LED_MODE_BREATHE;
            Serial.printf("{\"type\":\"ack\",\"cmd\":\"LED\",\"mode\":\"BREATHE\",\"period_ms\":%lu,\"brightness\":%d}\n",
                          (unsigned long)breathePeriodMs, ledBrightness);
        } else if (sub.equalsIgnoreCase("RSSI")) {
            ledMode = LED_MODE_RSSI;
            Serial.println("{\"type\":\"ack\",\"cmd\":\"LED\",\"mode\":\"RSSI\"}");
        } else if (sub.equalsIgnoreCase("SWEEP")) {
            ledMode = LED_MODE_SWEEP;
            Serial.println("{\"type\":\"ack\",\"cmd\":\"LED\",\"mode\":\"SWEEP\"}");
        } else {
            Serial.println("{\"type\":\"error\",\"msg\":\"Use: LED OFF | LED ON [0-255] | LED BLINK <on_ms> <off_ms> [0-255] | LED BREATHE [period_ms] [0-255] | LED RSSI | LED SWEEP\"}");
        }
    } else if (line.startsWith("MORSE ") || line.startsWith("morse ")) {
        // Syntax: MORSE <wpm> <repeat_0_or_1> <message>
        int wpm = 15;
        int rep = 1;
        int idx1 = line.indexOf(' ', 6);
        if (idx1 > 6) {
            wpm = line.substring(6, idx1).toInt();
            int idx2 = line.indexOf(' ', idx1 + 1);
            if (idx2 > idx1) {
                rep = line.substring(idx1 + 1, idx2).toInt();
                String msg = line.substring(idx2 + 1);
                msg.trim();
                ledMode = LED_MODE_MORSE;
                buildMorseSequence(msg, (uint16_t)wpm, (rep != 0));
                Serial.printf("{\"type\":\"ack\",\"cmd\":\"MORSE\",\"wpm\":%d,\"repeat\":%s,\"steps\":%d,\"text\":\"%s\"}\n",
                              (int)morseWpm, (morseRepeat ? "true" : "false"), morseStepCount, morseText.c_str());
            }
        } else {
            String msg = line.substring(6);
            msg.trim();
            ledMode = LED_MODE_MORSE;
            buildMorseSequence(msg, 15, true);
            Serial.printf("{\"type\":\"ack\",\"cmd\":\"MORSE\",\"wpm\":15,\"repeat\":true,\"steps\":%d,\"text\":\"%s\"}\n",
                          morseStepCount, morseText.c_str());
        }
    } else if (line.equalsIgnoreCase("HELP")) {
        Serial.println("{\"type\":\"help\",\"commands\":[\"STATUS\",\"MODE <SWEEP|SNIFF|WIFI|BLE|PAUSE>\",\"PRESET <0-5>\",\"VIEW <0-5>\",\"NYAN <0-5|OFF>\",\"WAKE\",\"PAUSE\",\"SHUTDOWN\",\"SINGLE\",\"RESET_HOLD\",\"RANGE <f_start_mhz> <f_stop_mhz> <step_khz> [samples]\",\"CAD <f_start> <f_stop> <step_khz>\",\"SNIFF <freq_mhz> <bw_khz> <sf> [sync_hex]\",\"WIFI\",\"WIFIDEEP [ch] [duration_ms]\",\"BLE [duration_s]\",\"BLESCAN [duration_s] [active_0_1]\",\"BLEENUM <mac> [addr_type_-1_0_1] [notify_wait_ms]\",\"LED <OFF|ON [0-255]|BLINK <on_ms> <off_ms> [0-255]|BREATHE [period_ms] [0-255]|RSSI|SWEEP>\",\"MORSE <wpm> <repeat_0_1> <text>\"]}");
    }
}

void setup() {
    Serial.begin(115200);
    ledcSetup(LED_PWM_CH, LED_PWM_FREQ, LED_PWM_BITS);
    ledcAttachPin(LED_PIN, LED_PWM_CH);
    setLedPwm(0);
    pinMode(PRG_BTN, INPUT_PULLUP);

    // Check RTC_NOINIT_ATTR for double-tap RST within 1.5s window
    if (rtcBootMagic == RTC_BOOT_MAGIC_VAL && rtcRapidBootFlag == 1) {
        stealthBootActive = true;
        stealthDimActive  = true;
        ledMode = LED_MODE_OFF;
        setLedPwm(0);
        rtcRapidBootFlag = 0;
    } else {
        rtcBootMagic = RTC_BOOT_MAGIC_VAL;
        rtcRapidBootFlag = 1; // Armed for 1.5s window
    }

    initOled();
    if (stealthBootActive) {
        display.setContrast(10);
        display.clear();
        display.setFont(ArialMT_Plain_10);
        display.drawString(0, 0, "STEALTH MODE (2x RST)");
        display.drawString(0, 16, "LED: OFF | OLED: DIM");
        display.drawString(0, 32, "100% Passive RX Ready");
        display.display();
        delay(600);
    }

    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
    resetHoldTrace();

    if (enterFskSweepMode()) {
        Serial.printf("{\"type\":\"boot\",\"device\":\"Heltec-V3-SX1262-Scanner\",\"version\":\"1.5.0\",\"stealth_boot\":%s,\"nyan_mode\":%d,\"status\":\"ready\"}\n",
                      (stealthBootActive ? "true" : "false"), (int)nyanMode);
    }
}

String serialBuf = "";
void loop() {
    // Disarm double-tap RST flag once uptime exceeds 1500 ms
    if (rtcRapidBootFlag == 1 && millis() > 1500) {
        rtcRapidBootFlag = 0;
    }

    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
            if (serialBuf.length() > 0) {
                handleSerialCommand(serialBuf);
                serialBuf = "";
            }
        } else {
            serialBuf += c;
        }
    }

    updateButtonController();
    updateLedController();

    if (currentMode == MODE_SWEEP) {
        if (ledMode == LED_MODE_SWEEP) setLedPwm(ledBrightness);
        performSweep();
        if (ledMode == LED_MODE_SWEEP) setLedPwm(0);
    } else if (currentMode == MODE_SNIFF) {
        checkLoraSniff();
    } else {
        delay(10);
    }
}
