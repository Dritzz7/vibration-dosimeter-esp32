/**
 * @file    main.cpp
 * @brief   Vibration Dosimeter ESP32 — Main Unit Firmware (FreeRTOS Dual-Core)
 *
 * @details Simultaneous Hand-Arm Vibration (HAV) and Whole-Body Vibration (WBV)
 *          measurement system conforming to ISO 5349-1 (HAV) and ISO 2631-1 (WBV).
 *
 *          ┌──────────────────────────────────────────────────────────────────┐
 *          │  CORE 0  (PRO_CPU) — Real-Time Acquisition & DSP                 │
 *          │   • vTaskWBVAcquisition  — 200 Hz,  Priority 4                   │
 *          ├──────────────────────────────────────────────────────────────────┤
 *          │  CORE 1  (APP_CPU) — Logging, HMI & BLE Management               │
 *          │   • vTaskBLEReceiver     — event-driven, Priority 3              │
 *          │   • vTaskDataLogger      — 1 Hz,    Priority 2                   │
 *          │   • vTaskHMIAndController— 10 Hz,   Priority 1                   │
 *          └──────────────────────────────────────────────────────────────────┘
 *
 *          HAV data is received wirelessly from the HAV Node (Darren) via BLE.
 *          The HAV Node acts as BLE Server (GATT Peripheral); this unit is BLE
 *          Client (GATT Central). Payload format: "HAV,seq,millis,ahwx,ahwy,ahwz,ahv,n"
 *
 *          WBV: Wd(X,Y)/Wk(Z) weighting, fs=400 Hz, 3 & 4 biquad sections.
 *
 * @note    Target Hardware : ESP32 Dual-Core (240 MHz)
 *          Framework       : Arduino Core + FreeRTOS
 *          HAV Data Source : BLE from HAV Node ("HAV_NODE" device name)
 *          WBV Sensor      : ADXL345 (I2C, auto-detect 0x53 or 0x1D), 400 Hz ODR
 *          RTC             : DS3231 (I2C)
 *          Storage         : SD Card (SPI)
 *          Display         : SH1106 1.3" OLED (I2C)
 *
 * @author  Team EL4060
 * @date    2026-06-17
 */

// =============================================================================
// INCLUDES
// =============================================================================
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/timers.h>
#include <math.h>

// BLE Client (ESP32 built-in Bluetooth stack)
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEClient.h>
#include <BLERemoteCharacteristic.h>
#include <BLEAdvertisedDevice.h>

// Project filter coefficient headers (MATLAB-generated, ISO 8041)
#include "wbv_coefficients.h"

// Third-party library headers — installed via platformio.ini lib_deps
#include <RTClib.h>             // Adafruit RTClib for DS3231
#include <SD.h>                 // Arduino SD library
#include <Adafruit_SH110X.h>    // Official Adafruit SH110X OLED driver (for SH1106 1.3")
#include <TinyGPS++.h>          // NMEA GPS parser for u-blox NEO-6M

// =============================================================================
// DEBUG & BLE CONFIGURATION
// =============================================================================
#define DEBUG_ENABLED      1
#define USE_BLE_HAV        1   // 1 = Receive HAV RMS from HAV Node via BLE (production)
                               // 0 = No HAV data (WBV-only mode, for bench testing)

#if DEBUG_ENABLED
  #define LOG_I(tag, fmt, ...)  Serial.printf("[INFO][%s] " fmt "\n", tag, ##__VA_ARGS__)
  #define LOG_W(tag, fmt, ...)  Serial.printf("[WARN][%s] " fmt "\n", tag, ##__VA_ARGS__)
  #define LOG_E(tag, fmt, ...)  Serial.printf("[ERR ][%s] " fmt "\n", tag, ##__VA_ARGS__)
#else
  #define LOG_I(tag, fmt, ...)  do {} while(0)
  #define LOG_W(tag, fmt, ...)  do {} while(0)
  #define LOG_E(tag, fmt, ...)  do {} while(0)
#endif

// =============================================================================
// HARDWARE PIN DEFINITIONS
// =============================================================================
// --- I2C Bus (shared: HAV sensor, WBV sensor, RTC, OLED) ---
#define PIN_I2C_SDA          21
#define PIN_I2C_SCL          22

// --- SPI Bus (SD Card) ---
#define PIN_SPI_MOSI         23
#define PIN_SPI_MISO         19
#define PIN_SPI_CLK          18
#define PIN_SD_CS             5
#define PIN_SD_CD            33   // GPIO 33 (SD_CD_N: active-LOW when MicroSD inserted)

// --- HMI ---
#define PIN_BUTTON            4   // Tactile push-button (active-low, internal pull-up)
#define PIN_LED_STATUS        2   // On-board LED for status indication

// --- Battery ADC Monitoring (2S Li-ion/Li-Po pack: nominal 7.4V, max 8.4V) ---
#define ENABLE_BATTERY_MONITOR 1
#define PIN_VBAT_SENSE        35    // GPIO 35 (ADC1_CH7) voltage divider (Input-only)
#define VBAT_DIVIDER_RATIO    4.30f // R21=330k (1%), R22=100k (1%) -> (330k+100k)/100k = 4.30
#define VBAT_MIN_VALID        5.50f // Minimum valid battery voltage (filters floating pin on USB)
#define VBAT_LOW_THRESHOLD    6.60f // Low battery cut-off warning for 2S pack (3.30V per cell)
#define VBAT_CRITICAL_THRESHOLD 6.40f // Critical battery threshold for 2S pack (3.20V per cell)
#define VBAT_FULL_VOLTAGE     8.40f // Fully charged 2S pack (4.20V per cell)
#define VBAT_EMPTY_VOLTAGE    6.60f // Empty threshold for 0% display (3.30V per cell)

// --- GPS Module (u-blox NEO-6M via UART2) ---
#define PIN_GPS_RX           16   // ESP32 RX2 connected to GPS TX
#define PIN_GPS_TX           17   // ESP32 TX2 connected to GPS RX
#define GPS_BAUD_RATE        9600

// --- ADXL345 I2C Addresses (WBV only) ---
#define ADXL345_ADDR_WBV     0x1D   // WBV sensor (SDO tied to 3V3)

// =============================================================================
// BLE CLIENT CONFIGURATION (must match HAV Node firmware by Darren)
// =============================================================================
#define BLE_HAV_DEVICE_NAME  "HAV_NODE"
#define BLE_SERVICE_UUID     "9b6f0001-5f5a-4f0d-9d7f-000000000001"
#define BLE_CHAR_UUID_HAV    "9b6f0002-5f5a-4f0d-9d7f-000000000002"
#define BLE_SCAN_DURATION_S  5      // Scan window per attempt (seconds)
#define BLE_RECONNECT_MS     5000   // Wait between reconnect attempts

// --- DS3231 I2C Address ---
#define DS3231_ADDR          0x68

// =============================================================================
// ADXL345 REGISTER MAP
// =============================================================================
#define ADXL_REG_DEVID       0x00
#define ADXL_REG_BW_RATE     0x2C
#define ADXL_REG_POWER_CTL   0x2D
#define ADXL_REG_DATA_FORMAT 0x31
#define ADXL_REG_DATAX0      0x32
#define ADXL_DEVID_EXPECTED  0xE5

// ADXL345 BW_RATE values
#define ADXL_BW_3200HZ       0x0F   // 3200 Hz ODR — HAV
#define ADXL_BW_400HZ        0x0C   //  400 Hz ODR — WBV

// ADXL345 DATA_FORMAT: FULL_RES | Range ±16g
#define ADXL_FORMAT_FULLRES  0x0B
#define ADXL_SCALE_G_PER_LSB 0.0039f   // full-resolution scale factor (g/LSB)
#define G_TO_MPS2            9.80665f  // gravitational acceleration (m/s²)

// =============================================================================
// SAMPLING & TIMING CONSTANTS
// =============================================================================
// HAV: epochs arrive over BLE from HAV Node (~1 per second)

// WBV task: target 200 Hz (every 5 ms). Epoch = 1 second = 200 samples.
#define WBV_SAMPLE_RATE_HZ   200U
#define WBV_PERIOD_MS        5U                              // 5 ms period
#define WBV_EPOCH_SAMPLES    (WBV_SAMPLE_RATE_HZ * 1U)      // 200 samples per 1-s epoch

// Data logger: 1 Hz polling of queues
#define LOGGER_PERIOD_MS     1000U

// HMI task: 100 ms poll for button and FSM; OLED updated at 1 Hz sub-rate
#define HMI_PERIOD_MS        100U
#define OLED_UPDATE_DIVIDER  10U    // Update OLED every 10th HMI tick = 1 Hz
#define OLED_SCREENSAVER_S   30U    // Blank screen after 30s of LOGGING inactivity

// Button debounce
#define BUTTON_DEBOUNCE_MS   50U

// =============================================================================
// RTOS CONFIGURATION
// =============================================================================
#define TASK_STACK_WBV       4096U
#define TASK_STACK_BLE       8192U   // BLE stack needs extra heap
#define TASK_STACK_LOGGER    8192U   // Larger — handles file I/O
#define TASK_STACK_HMI       4096U
#define TASK_STACK_GPS       3072U   // GPS parser task

#define TASK_PRIO_WBV        4
#define TASK_PRIO_BLE        3       // BLE Receiver (event-driven, Core 1)
#define TASK_PRIO_LOGGER     2
#define TASK_PRIO_HMI        1
#define TASK_PRIO_GPS        1       // GPS parsing (background stream on Core 1)

#define CORE_DSP             0       // PRO_CPU — WBV Acquisition & DSP
#define CORE_PERIPHERAL      1       // APP_CPU — BLE, Logging, HMI & GPS

#define QUEUE_HAV_LENGTH     8U      // Buffer up to 8 BLE-received HAV epochs
#define QUEUE_WBV_LENGTH     8U

// =============================================================================
// DATA STRUCTURES
// =============================================================================

/**
 * @struct HavRmsData
 * @brief  One-second RMS epoch result for HAV (ISO 5349-1).
 *         All acceleration values in m/s², timestamp in UNIX epoch seconds.
 */
typedef struct {
    float    ahwx;        ///< Wh-weighted RMS, X-axis  [m/s²]
    float    ahwy;        ///< Wh-weighted RMS, Y-axis  [m/s²]
    float    ahwz;        ///< Wh-weighted RMS, Z-axis  [m/s²]
    float    ahv;         ///< Vector-sum RMS: √(x²+y²+z²) [m/s²]
    uint32_t timestamp;   ///< UNIX epoch time of epoch end [s]
    uint32_t n_samples;   ///< Actual samples accumulated in this epoch
} HavRmsData_t;

/**
 * @struct WbvRmsData
 * @brief  One-second RMS epoch result for WBV (ISO 2631-1).
 *         Wd weighting on X,Y axes; Wk weighting on Z axis.
 */
typedef struct {
    float    awx;         ///< Wd-weighted RMS, X-axis  [m/s²]
    float    awy;         ///< Wd-weighted RMS, Y-axis  [m/s²]
    float    awz;         ///< Wk-weighted RMS, Z-axis  [m/s²]
    float    av;          ///< Total WBV: √((1.4·awx)²+(1.4·awy)²+(awz)²) [m/s²]
    uint32_t timestamp;   ///< UNIX epoch time of epoch end [s]
    uint32_t n_samples;   ///< Actual samples accumulated in this epoch
} WbvRmsData_t;

/**
 * @struct GpsData
 * @brief  Snapshot of latest GPS navigation and quality metrics from u-blox NEO-6M.
 */
typedef struct {
    double   latitude;    ///< Latitude in degrees (e.g. -6.891234)
    double   longitude;   ///< Longitude in degrees (e.g. 107.610123)
    float    speedKmh;    ///< Ground speed [km/h]
    int32_t  altitudeMM;  ///< Altitude above mean sea level [millimeters]
    float    hdop;        ///< Horizontal Dilution of Precision
    uint32_t satellites;  ///< Number of satellites in view
    uint32_t ageMs;       ///< Time since last position update [ms]
    bool     fixValid;    ///< True if valid location fix acquired
} GpsData_t;

// =============================================================================
// SYSTEM FSM
// =============================================================================
typedef enum {
    SYS_INIT      = 0,   ///< Power-on initialisation
    SYS_SELF_TEST = 1,   ///< Sensor self-test & I2C scan
    SYS_READY     = 2,   ///< Idle — sensors OK, SD ready, waiting for user
    SYS_LOGGING   = 3,   ///< Active measurement & logging
    SYS_ERROR     = 4    ///< Fatal/recoverable error
} SystemState_t;

// =============================================================================
// GLOBAL RTOS HANDLES
// =============================================================================

// Task handles
static TaskHandle_t  hTaskBLE     = nullptr;   // BLE Receiver (replaces local HAV ACQ)
static TaskHandle_t  hTaskWBV     = nullptr;
static TaskHandle_t  hTaskLogger  = nullptr;
static TaskHandle_t  hTaskHMI     = nullptr;
static TaskHandle_t  hTaskGPS     = nullptr;

// Queue handles — inter-core data passing (preferred over mutexes for producers→consumers)
static QueueHandle_t xQueueHAVData = nullptr;
static QueueHandle_t xQueueWBVData = nullptr;

// Mutex for shared RTC time resource (accessed by both acquisition tasks for timestamps)
static SemaphoreHandle_t xMutexRTC  = nullptr;

// Mutex for SD Card SPI bus (Logger is the sole writer, but guard for future extensions)
static SemaphoreHandle_t xMutexSD   = nullptr;

// Mutex protecting the systemState variable (written by HMI, read by all tasks)
static SemaphoreHandle_t xMutexState = nullptr;

// Mutex protecting shared latestGpsData snapshot
static SemaphoreHandle_t xMutexGPS   = nullptr;

// =============================================================================
// GLOBAL SHARED STATE (mutex-protected where applicable)
// =============================================================================
static volatile SystemState_t systemState = SYS_INIT;

// Sensor/peripheral availability flags
static bool wbvSensorOK   = false;
static uint8_t actual_wbv_addr = 0x00;
static bool rtcOK         = false;
static bool sdOK          = false;
static bool oledOK        = false;
static bool gpsHardwareOK = false;

// GPS hardware & shared data objects
static HardwareSerial gpsSerial(2);
static TinyGPSPlus    gps;
static GpsData_t      latestGpsData = {0.0, 0.0, 0.0f, 0, 99.99f, 0, 0xFFFFFFFFUL, false};

// BLE connection status (volatile: written by BLE callback on Core 1, read by HMI)
static volatile bool bleConnected   = false;   // true = HAV Node BLE link is up
static volatile bool bleHavDataOK   = false;   // true = at least one valid packet received

// Battery monitoring state (updated periodically by vTaskHMIAndController)
static float   vbatVoltage = 0.0f;
static uint8_t vbatPercent = 0;
static bool    vbatValid   = false;
static bool    vbatLow     = false;

// Global driver instances
static RTC_DS3231 rtc;
static Adafruit_SH1106G oled(128, 64, &Wire, -1);

// =============================================================================
// BIQUAD CASCADE FILTER CLASS
// =============================================================================
/**
 * @class BiquadCascade
 * @brief Thread-local Direct Form II Transposed IIR biquad cascade filter.
 *        Each task instance owns its own state — no mutex required.
 *
 * Difference equation per section (a0 = 1 normalised):
 *   y[n] = b0·x[n] + b1·x[n-1] + b2·x[n-2] − a1·y[n-1] − a2·y[n-2]
 *
 * Coefficient layout: coeff[section][5] = {b0, b1, b2, a1, a2}
 */
class BiquadCascade {
public:
    static constexpr int MAX_SECTIONS = 4; ///< Max to support Wk (4 sections)

    BiquadCascade(const float (*coeff)[5], int numSections)
        : coeff_(coeff), numSections_(numSections) {
        reset();
    }

    /**
     * @brief  Process a single input sample through all biquad sections.
     * @param  input  Raw accelerometer sample [m/s²]
     * @return Frequency-weighted output sample [m/s²]
     */
    inline float process(float input) {
        float x = input;
        for (int i = 0; i < numSections_; ++i) {
            const float b0 = coeff_[i][0];
            const float b1 = coeff_[i][1];
            const float b2 = coeff_[i][2];
            const float a1 = coeff_[i][3];
            const float a2 = coeff_[i][4];

            const float y = b0 * x   + b1 * x1_[i] + b2 * x2_[i]
                              - a1 * y1_[i] - a2 * y2_[i];

            x2_[i] = x1_[i];   x1_[i] = x;
            y2_[i] = y1_[i];   y1_[i] = y;
            x = y;
        }
        return x;
    }

    /** @brief Reset all internal delay-line states to zero (call on FSM state change). */
    void reset() {
        for (int i = 0; i < MAX_SECTIONS; ++i) {
            x1_[i] = x2_[i] = y1_[i] = y2_[i] = 0.0f;
        }
    }

private:
    const float (*coeff_)[5];
    int          numSections_;
    float        x1_[MAX_SECTIONS];
    float        x2_[MAX_SECTIONS];
    float        y1_[MAX_SECTIONS];
    float        y2_[MAX_SECTIONS];
};

// =============================================================================
// I2C HELPER FUNCTIONS  (Wire-based, blocking, called only from setup/self-test)
// =============================================================================
static bool i2c_writeReg(uint8_t devAddr, uint8_t reg, uint8_t value) {
    Wire.beginTransmission(devAddr);
    Wire.write(reg);
    Wire.write(value);
    return (Wire.endTransmission() == 0);
}

static bool i2c_readReg(uint8_t devAddr, uint8_t reg, uint8_t &value) {
    Wire.beginTransmission(devAddr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)devAddr, 1) != 1) return false;
    if (!Wire.available()) return false;
    value = Wire.read();
    return true;
}

static bool i2c_readBurst(uint8_t devAddr, uint8_t startReg, uint8_t *buf, uint8_t len) {
    Wire.beginTransmission(devAddr);
    Wire.write(startReg);
    if (Wire.endTransmission(false) != 0) return false;
    if ((uint8_t)Wire.requestFrom((int)devAddr, (int)len) != len) {
        while (Wire.available()) Wire.read(); // flush
        return false;
    }
    for (uint8_t i = 0; i < len; ++i) {
        if (!Wire.available()) return false;
        buf[i] = Wire.read();
    }
    return true;
}

// =============================================================================
// ADXL345 DRIVER FUNCTIONS
// =============================================================================
static bool adxl345_detect(uint8_t addr) {
    uint8_t devid = 0;
    if (!i2c_readReg(addr, ADXL_REG_DEVID, devid)) return false;
    return (devid == ADXL_DEVID_EXPECTED);
}

static bool adxl345_init(uint8_t addr, uint8_t bwRate) {
    // 1. Standby mode
    if (!i2c_writeReg(addr, ADXL_REG_POWER_CTL, 0x00)) return false;
    // 2. Set output data rate
    if (!i2c_writeReg(addr, ADXL_REG_BW_RATE, bwRate))  return false;
    // 3. DATA_FORMAT: FULL_RES=1, Range=±16g
    if (!i2c_writeReg(addr, ADXL_REG_DATA_FORMAT, ADXL_FORMAT_FULLRES)) return false;
    // 4. Measurement mode
    if (!i2c_writeReg(addr, ADXL_REG_POWER_CTL, 0x08)) return false;
    return true;
}

/**
 * @brief Read tri-axial acceleration from an ADXL345.
 * @param addr  I2C address of the sensor.
 * @param[out] ax, ay, az  Acceleration in m/s².
 * @return true on success.
 */
static bool adxl345_read(uint8_t addr, float &ax, float &ay, float &az) {
    uint8_t raw[6];
    if (!i2c_readBurst(addr, ADXL_REG_DATAX0, raw, 6)) return false;

    const int16_t rawX = (int16_t)((raw[1] << 8) | raw[0]);
    const int16_t rawY = (int16_t)((raw[3] << 8) | raw[2]);
    const int16_t rawZ = (int16_t)((raw[5] << 8) | raw[4]);

    ax = rawX * ADXL_SCALE_G_PER_LSB * G_TO_MPS2;
    ay = rawY * ADXL_SCALE_G_PER_LSB * G_TO_MPS2;
    az = rawZ * ADXL_SCALE_G_PER_LSB * G_TO_MPS2;
    return true;
}

// =============================================================================
// RTC HELPER  (DS3231 integration using RTClib)
// =============================================================================
/**
 * @brief  Read current UNIX timestamp from DS3231 via I2C.
 * @return UNIX timestamp in seconds, or 0 on failure.
 */
static uint32_t rtc_getUnixTimestamp() {
    uint32_t ts = 0;
    if (xSemaphoreTake(xMutexRTC, pdMS_TO_TICKS(5)) == pdTRUE) {
        if (rtcOK) {
            ts = rtc.now().unixtime();
        } else {
            ts = (uint32_t)(millis() / 1000UL); // fallback relative timestamp
        }
        xSemaphoreGive(xMutexRTC);
    } else {
        ts = (uint32_t)(millis() / 1000UL); // fallback
    }
    return ts;
}

// =============================================================================
// BATTERY ADC HELPER (GPIO 35 — ADC1_CH7)
// =============================================================================
#if ENABLE_BATTERY_MONITOR
/**
 * @brief Sample battery voltage through resistive divider on GPIO 35 (ADC1_CH7).
 *        Uses multi-sample averaging (16 samples) to filter transient switching noise.
 * @return Measured battery voltage in Volts.
 */
static float readBatteryVoltage() {
    uint32_t rawSum = 0;
    const uint8_t SAMPLES = 16;
    for (uint8_t i = 0; i < SAMPLES; i++) {
        rawSum += analogRead(PIN_VBAT_SENSE);
    }
    const float rawAvg = (float)rawSum / (float)SAMPLES;
    const float pinVoltage = (rawAvg / 4095.0f) * 3.3f;
    return pinVoltage * VBAT_DIVIDER_RATIO;
}

/**
 * @brief Convert measured battery voltage to estimated charge percentage (0-100%).
 *        Assumes 2S Li-Ion/Li-Po pack (6.60V = 0%, 8.40V = 100%).
 */
static uint8_t calculateBatteryPercentage(float vbat) {
    if (vbat >= VBAT_FULL_VOLTAGE) return 100;
    if (vbat <= VBAT_EMPTY_VOLTAGE) return 0;
    float pct = ((vbat - VBAT_EMPTY_VOLTAGE) / (VBAT_FULL_VOLTAGE - VBAT_EMPTY_VOLTAGE)) * 100.0f;
    return (uint8_t)pct;
}
#endif

/**
 * @brief  Read current date-time from DS3231 via I2C formatted as YYYY-MM-DD HH:MM:SS (WIB).
 * @param[out] buf     Buffer to store formatted string.
 * @param      bufLen  Buffer length.
 */
static void rtc_getFormattedTime(char *buf, size_t bufLen) {
    if (xSemaphoreTake(xMutexRTC, pdMS_TO_TICKS(5)) == pdTRUE) {
        if (rtcOK) {
            DateTime now = rtc.now();
            snprintf(buf, bufLen, "%04d-%02d-%02d %02d:%02d:%02d",
                     now.year(), now.month(), now.day(),
                     now.hour(), now.minute(), now.second());
        } else {
            uint32_t sec = (uint32_t)(millis() / 1000UL);
            snprintf(buf, bufLen, "U+%lu", sec);
        }
        xSemaphoreGive(xMutexRTC);
    } else {
        uint32_t sec = (uint32_t)(millis() / 1000UL);
        snprintf(buf, bufLen, "U+%lu", sec);
    }
}

// =============================================================================
// SYSTEM STATE HELPER (mutex-protected read/write)
// =============================================================================
static SystemState_t getSystemState() {
    SystemState_t s;
    if (xSemaphoreTake(xMutexState, pdMS_TO_TICKS(5)) == pdTRUE) {
        s = systemState;
        xSemaphoreGive(xMutexState);
    } else {
        s = systemState; // safe-read: volatile
    }
    return s;
}

static void setSystemState(SystemState_t newState) {
    if (xSemaphoreTake(xMutexState, pdMS_TO_TICKS(10)) == pdTRUE) {
        systemState = newState;
        xSemaphoreGive(xMutexState);
    }
}

// =============================================================================
// BLE CLIENT — Scan Callback & Notification Callback
// =============================================================================

// Forward declarations for BLE objects (defined below)
static BLEClient            *pBleClient          = nullptr;
static BLERemoteCharacteristic *pHavCharacteristic = nullptr;
static BLEAdvertisedDevice  *pFoundDevice        = nullptr;
static bool                  doConnect            = false;
static bool                  doScan               = false;

/**
 * @brief  Parse HAV BLE CSV payload and push to xQueueHAVData.
 *
 *         Expected format from Darren's HAV Node:
 *         "HAV,<seq>,<millis_ms>,<ahwx>,<ahwy>,<ahwz>,<ahv>,<n_samples>"
 */
static void parseAndEnqueueHavPayload(const char *payload) {
    // Tokenise using sscanf for speed (no heap allocation)
    uint32_t seq      = 0;
    uint32_t millisMs = 0;
    float    ahwx     = 0.0f;
    float    ahwy     = 0.0f;
    float    ahwz     = 0.0f;
    float    ahv      = 0.0f;
    uint32_t nSamples = 0;

    // Expected: "HAV,%lu,%lu,%f,%f,%f,%f,%u"
    int parsed = sscanf(payload,
                        "HAV,%lu,%lu,%f,%f,%f,%f,%lu",
                        &seq, &millisMs, &ahwx, &ahwy, &ahwz, &ahv, &nSamples);

    if (parsed != 7) {
        LOG_W("BLE_RX", "Bad HAV payload (parsed=%d): %s", parsed, payload);
        return;
    }

    HavRmsData_t result;
    result.ahwx     = ahwx;
    result.ahwy     = ahwy;
    result.ahwz     = ahwz;
    result.ahv      = ahv;
    result.n_samples = nSamples;
    // Stamp with local RTC (authoritative time source on Main Unit)
    result.timestamp = rtc_getUnixTimestamp();

    bleHavDataOK = true;

    if (xQueueSend(xQueueHAVData, &result, 0) != pdTRUE) {
        LOG_W("BLE_RX", "xQueueHAVData full — BLE HAV epoch dropped (seq=%lu)", seq);
    } else {
        LOG_I("HAV_ACQ", "ahv=%.4f m/s2 | ahwx=%.4f ahwy=%.4f ahwz=%.4f | n=%lu (seq=%lu)",
              ahv, ahwx, ahwy, ahwz, nSamples, seq);
    }
}

/** @brief Called by BLE stack when a notification arrives from HAV Node. */
static void onHavNotify(BLERemoteCharacteristic *pChar,
                        uint8_t *pData, size_t length, bool isNotify) {
    // Ensure null-termination before parsing
    char buf[160];
    size_t copyLen = (length < sizeof(buf) - 1) ? length : sizeof(buf) - 2;
    memcpy(buf, pData, copyLen);
    buf[copyLen] = '\0';

    parseAndEnqueueHavPayload(buf);
}

/** @brief Scan result callback — stores the first matching HAV Node device. */
class HavAdvertisedDeviceCallbacks : public BLEAdvertisedDeviceCallbacks {
    void onResult(BLEAdvertisedDevice advertisedDevice) override {
        if (advertisedDevice.getName() == BLE_HAV_DEVICE_NAME ||
            advertisedDevice.haveServiceUUID() &&
            advertisedDevice.isAdvertisingService(BLEUUID(BLE_SERVICE_UUID)))
        {
            BLEDevice::getScan()->stop();
            pFoundDevice = new BLEAdvertisedDevice(advertisedDevice);
            doConnect    = true;
            doScan       = false;
            LOG_I("BLE", "HAV Node found: %s", advertisedDevice.getAddress().toString().c_str());
        }
    }
};

class HavBleClientCallbacks : public BLEClientCallbacks {
    void onConnect(BLEClient *pclient) override {
        LOG_I("BLE_RX", "BLE GATT client connected successfully.");
    }

    void onDisconnect(BLEClient *pclient) override {
        bleConnected = false;
        bleHavDataOK = false;
        doScan       = true;
        LOG_W("BLE_RX", "BLE GATT client disconnected. Rescanning queued.");
    }
};

// =============================================================================
// TASK: vTaskBLEReceiver
// Core 1 | Priority 3 | Event-driven (blocks on BLE callbacks)
// =============================================================================
/**
 * @brief  BLE Receiver task — Core 1, Priority 3.
 *
 *         Manages the full BLE Client lifecycle:
 *           1. Scan for "HAV_NODE" advertising the HAV Service UUID.
 *           2. Connect and subscribe to HAV Characteristic (NOTIFY).
 *           3. Receive HAV RMS epoch notifications from HAV Node firmware.
 *           4. Parse CSV payload and enqueue HavRmsData_t to xQueueHAVData.
 *           5. Detect disconnection and automatically reconnect.
 *
 *         The task does NOT gate on SYS_LOGGING — it keeps BLE alive at all
 *         times so that HAV data is ready the moment logging starts.
 */
static void vTaskBLEReceiver(void *pvParameters) {
    static const char *TAG = "BLE_RX";

    LOG_I(TAG, "BLE Receiver task started on Core %d", xPortGetCoreID());

    BLEDevice::init("");   // Initialise BLE stack (client mode, no name needed)
    BLEDevice::setMTU(128);
    doScan = true;

    while (true) {
        // ── 1. Initiate Scan (only when disconnected) ───────────────────────
        if (doScan && !bleConnected) {
            doScan = false;

            LOG_I(TAG, "Scanning for %s ...", BLE_HAV_DEVICE_NAME);
            BLEScan *pScan = BLEDevice::getScan();
            pScan->setAdvertisedDeviceCallbacks(new HavAdvertisedDeviceCallbacks());
            pScan->setActiveScan(true);
            pScan->setInterval(100);
            pScan->setWindow(99);
            pScan->start(BLE_SCAN_DURATION_S, false);
            pScan->clearResults();

            if (!doConnect && !bleConnected) {
                // Not found in this scan window — wait, then retry
                LOG_W(TAG, "HAV Node not found. Retrying in %d ms...", BLE_RECONNECT_MS);
                vTaskDelay(pdMS_TO_TICKS(BLE_RECONNECT_MS));
                doScan = true;
            }
        }

        // ── 2. Connect & Subscribe ───────────────────────────────────────────
        if (doConnect && pFoundDevice != nullptr && !bleConnected) {
            doConnect = false;

            if (pBleClient != nullptr) {
                if (pBleClient->isConnected()) pBleClient->disconnect();
                delete pBleClient;
            }
            pBleClient = BLEDevice::createClient();
            pBleClient->setClientCallbacks(new HavBleClientCallbacks());

            LOG_I(TAG, "Connecting to HAV Node...");

            if (!pBleClient->connect(pFoundDevice)) {
                LOG_E(TAG, "BLE connect failed. Will retry scan.");
                delete pFoundDevice;
                pFoundDevice = nullptr;
                doScan = true;
                vTaskDelay(pdMS_TO_TICKS(BLE_RECONNECT_MS));
                continue;
            }

            LOG_I(TAG, "Connected to HAV Node.");
            pBleClient->setMTU(128);

            // Get the remote service
            BLERemoteService *pRemoteService =
                pBleClient->getService(BLEUUID(BLE_SERVICE_UUID));

            if (pRemoteService == nullptr) {
                LOG_E(TAG, "HAV Service UUID not found on device.");
                pBleClient->disconnect();
                doScan = true;
                continue;
            }

            // Get the HAV characteristic
            pHavCharacteristic =
                pRemoteService->getCharacteristic(BLEUUID(BLE_CHAR_UUID_HAV));

            if (pHavCharacteristic == nullptr) {
                LOG_E(TAG, "HAV Characteristic UUID not found.");
                pBleClient->disconnect();
                doScan = true;
                continue;
            }

            // Register notification callback
            if (pHavCharacteristic->canNotify()) {
                pHavCharacteristic->registerForNotify(onHavNotify);
                LOG_I(TAG, "Subscribed to HAV notifications.");
            } else {
                LOG_W(TAG, "Characteristic does not support NOTIFY.");
            }

            bleConnected = true;

            delete pFoundDevice;
            pFoundDevice = nullptr;
        }

        // ── 3. Monitor Connection ────────────────────────────────────────────
        if (bleConnected) {
            if (pBleClient == nullptr || !pBleClient->isConnected()) {
                if (bleConnected) {
                    bleConnected  = false;
                    bleHavDataOK  = false;
                    doScan        = true;
                    LOG_W(TAG, "BLE connection lost. Rescanning...");
                }
            }
        }

        // Yield — BLE notifications arrive asynchronously via callback
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// =============================================================================
// TASK: vTaskWBVAcquisition
// Core 0 | Priority 4 | Period 5 ms (200 Hz)
// =============================================================================
/**
 * @brief  WBV acquisition task — Core 0, Priority 4.
 *
 *         Reads tri-axial acceleration from the WBV ADXL345 at 200 Hz,
 *         applies ISO 8041 Wd (X,Y axes) and Wk (Z axis) frequency weighting,
 *         accumulates for 1-second RMS epoch, then pushes WbvRmsData_t onto
 *         xQueueWBVData.
 *
 * @note   ADXL345 hardware ODR is set to 400 Hz; the FreeRTOS task reads at 200 Hz.
 *         This intentional 2× oversampling avoids aliasing; the IIR filter acts
 *         as anti-alias before the 200 Hz virtual rate.
 */
static void vTaskWBVAcquisition(void *pvParameters) {
    static const char *TAG = "WBV_ACQ";

    // Per-axis frequency-weighting filters (task-local, no mutex needed)
    static BiquadCascade filterWBV_X(coeff_wd, NUM_SECTIONS_WD); // Wd
    static BiquadCascade filterWBV_Y(coeff_wd, NUM_SECTIONS_WD); // Wd
    static BiquadCascade filterWBV_Z(coeff_wk, NUM_SECTIONS_WK); // Wk

    // RMS accumulators
    float sumX2 = 0.0f, sumY2 = 0.0f, sumZ2 = 0.0f;
    uint32_t sampleCount = 0;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(WBV_PERIOD_MS); // 5 ms

    LOG_I(TAG, "WBV acquisition task started on Core %d", xPortGetCoreID());

    while (true) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);

        const SystemState_t state = getSystemState();
        if (state != SYS_LOGGING) {
            if (state == SYS_READY || state == SYS_ERROR) {
                filterWBV_X.reset();
                filterWBV_Y.reset();
                filterWBV_Z.reset();
                sumX2 = sumY2 = sumZ2 = 0.0f;
                sampleCount = 0;
            }
            continue;
        }

        if (!wbvSensorOK) continue;

        // ── Sensor Read ───────────────────────────────────────────────────────
        float ax = 0.0f, ay = 0.0f, az = 0.0f;
        if (!adxl345_read(actual_wbv_addr, ax, ay, az)) {
            continue;
        }

        // ── Frequency Weighting: Wd (X,Y) and Wk (Z) ─────────────────────────
        const float axWd = filterWBV_X.process(ax);
        const float ayWd = filterWBV_Y.process(ay);
        const float azWk = filterWBV_Z.process(az);

        // ── RMS Accumulation ──────────────────────────────────────────────────
        sumX2 += axWd * axWd;
        sumY2 += ayWd * ayWd;
        sumZ2 += azWk * azWk;
        sampleCount++;

        // ── 1-Second Epoch Boundary ───────────────────────────────────────────
        if (sampleCount >= WBV_EPOCH_SAMPLES) {
            WbvRmsData_t result;
            result.n_samples = sampleCount;
            result.awx       = sqrtf(sumX2 / sampleCount);
            result.awy       = sqrtf(sumY2 / sampleCount);
            result.awz       = sqrtf(sumZ2 / sampleCount);
            // ISO 2631-1 total WBV (seated): av = √((1.4·awx)²+(1.4·awy)²+(awz)²)
            result.av        = sqrtf(
                                   (1.4f * result.awx) * (1.4f * result.awx) +
                                   (1.4f * result.awy) * (1.4f * result.awy) +
                                   (       result.awz) * (       result.awz));
            result.timestamp = rtc_getUnixTimestamp();

            if (xQueueSend(xQueueWBVData, &result, 0) != pdTRUE) {
                LOG_W(TAG, "xQueueWBVData full — epoch dropped (t=%lu)", result.timestamp);
            }

            LOG_I(TAG, "av=%.4f m/s2 | awx=%.4f awy=%.4f awz=%.4f | n=%lu",
                  result.av, result.awx, result.awy, result.awz, result.n_samples);

            sumX2 = sumY2 = sumZ2 = 0.0f;
            sampleCount = 0;
        }
    }
}

// =============================================================================
// TASK: vTaskGPS
// Core 1 | Priority 1 | Period 50 ms
// =============================================================================
/**
 * @brief  GPS acquisition & NMEA parsing task — Core 1, Priority 1.
 *         Continuously reads incoming characters from UART2 hardware FIFO,
 *         feeds TinyGPS++ parser, and publishes thread-safe GpsData_t snapshot.
 */
static void vTaskGPS(void *pvParameters) {
    static const char *TAG = "GPS";
    LOG_I(TAG, "GPS task started on Core %d", xPortGetCoreID());

    uint32_t lastNmeaTimeMs = gpsHardwareOK ? millis() : 0;

    while (true) {
        bool receivedAnyNmea = false;

        // Read all available bytes from UART2 FIFO
        while (gpsSerial.available() > 0) {
            char c = (char)gpsSerial.read();
            // Validate printable ASCII / valid NMEA framing ($GPRMC, $GPGGA)
            if (c == '$' || (c >= 32 && c <= 126) || c == '\r' || c == '\n') {
                if (gps.encode(c) || c == '$') {
                    receivedAnyNmea = true;
                }
            }
        }

        const uint32_t now = millis();
        if (receivedAnyNmea) {
            lastNmeaTimeMs = now;
            gpsHardwareOK = true;
        } else if (now - lastNmeaTimeMs > 3000UL) {
            // No valid NMEA data for 3 seconds -> Hardware disconnected or lost power
            gpsHardwareOK = false;
        }

        // Update latestGpsData snapshot under mutex
        if (xSemaphoreTake(xMutexGPS, pdMS_TO_TICKS(20)) == pdTRUE) {
            const bool hasValidFix = (gpsHardwareOK && gps.location.isValid() && gps.location.age() < 2000UL);
            latestGpsData.fixValid   = hasValidFix;
            latestGpsData.latitude   = hasValidFix ? gps.location.lat() : 0.0;
            latestGpsData.longitude  = hasValidFix ? gps.location.lng() : 0.0;
            latestGpsData.speedKmh   = (hasValidFix && gps.speed.isValid() && gps.speed.age() < 2000UL) ? (float)gps.speed.kmph() : 0.0f;
            latestGpsData.altitudeMM = (hasValidFix && gps.altitude.isValid() && gps.altitude.age() < 2000UL) ? (int32_t)(gps.altitude.meters() * 1000.0f) : 0;
            latestGpsData.hdop       = (gpsHardwareOK && gps.hdop.isValid()) ? (float)gps.hdop.hdop() : 99.99f;
            latestGpsData.satellites = (gpsHardwareOK && gps.satellites.isValid()) ? (uint32_t)gps.satellites.value() : 0;
            latestGpsData.ageMs      = (gpsHardwareOK && gps.location.isValid()) ? (uint32_t)gps.location.age() : 0xFFFFFFFFUL;
            xSemaphoreGive(xMutexGPS);
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// =============================================================================
// SD CARD HARDWARE CARD-DETECT (GPIO 33) & MOUNT HELPERS
// =============================================================================
static volatile bool s_sdCdChanged = false;

static inline bool sd_isCardPresent() {
    return (digitalRead(PIN_SD_CD) == LOW);
}

static void IRAM_ATTR isrSDCardDetect() {
    s_sdCdChanged = true;
}

static void sd_ensureCsvHeader() {
    const char *csvPath = "/dosimeter.csv";
    const char *headerStr = "timestamp,ahwx,ahwy,ahwz,ahv,awx,awy,awz,av,lat,lon,speed_kmh,altitudeMM,hdop,satellites,ageMs,fix_valid";
    bool needHeader = !SD.exists(csvPath);
    if (!needHeader) {
        File checkF = SD.open(csvPath, FILE_READ);
        if (checkF) {
            if (checkF.size() == 0) needHeader = true;
            checkF.close();
        }
    }
    if (needHeader) {
        File f = SD.open(csvPath, FILE_WRITE);
        if (f) {
            f.println(headerStr);
            f.close();
        }
    }
}

static bool sd_mount(void) {
    if (!sd_isCardPresent()) {
        sdOK = false;
        return false;
    }
    if (xSemaphoreTake(xMutexSD, pdMS_TO_TICKS(100)) == pdTRUE) {
        SD.end();
        pinMode(PIN_SD_CS, OUTPUT);
        digitalWrite(PIN_SD_CS, HIGH);
        pinMode(PIN_SPI_MISO, INPUT_PULLUP);

        sdOK = SD.begin(PIN_SD_CS, SPI, 4000000);
        if (!sdOK) {
            sdOK = SD.begin(PIN_SD_CS, SPI, 1000000);
        }
        if (sdOK) {
            sd_ensureCsvHeader();
        }
        xSemaphoreGive(xMutexSD);
    }
    return sdOK;
}

static void sd_unmount(void) {
    if (xSemaphoreTake(xMutexSD, pdMS_TO_TICKS(100)) == pdTRUE) {
        SD.end();
        sdOK = false;
        xSemaphoreGive(xMutexSD);
    } else {
        sdOK = false;
    }
}

/**
 * @brief  Data Logger task — Core 1, Priority 2.
 *
 *         Runs at 1 Hz. Non-blocking queue receives aggregate all available
 *         HAV and WBV epoch results, reads the RTC for a precise timestamp,
 *         and appends structured CSV records to the SD card.
 *
 *         Fail-safe: The file is closed (flushed) after every write batch.
 *         Card presence is monitored via hardware Card-Detect interrupt (GPIO 33).
 */
static void vTaskDataLogger(void *pvParameters) {
    static const char *TAG = "LOGGER";

    // Local aggregation buffers (pre-declared to avoid heap fragmentation)
    HavRmsData_t havData;
    WbvRmsData_t wbvData;

    bool havReceived = false;
    bool wbvReceived = false;
    uint8_t sdFailCount = 0;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(LOGGER_PERIOD_MS);

    LOG_I(TAG, "Data logger task started on Core %d", xPortGetCoreID());

    // ── SD Card Initialisation ────────────────────────────────────────────────
    if (sd_isCardPresent() && sdOK) {
        if (xSemaphoreTake(xMutexSD, pdMS_TO_TICKS(50)) == pdTRUE) {
            sd_ensureCsvHeader();
            xSemaphoreGive(xMutexSD);
        }
    }

    while (true) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);

        const SystemState_t state = getSystemState();
        if (state != SYS_LOGGING) {
            sdFailCount = 0;
            continue;
        }

        // ── Non-blocking queue drain ──────────────────────────────────────────
        // Drain all available HAV epochs (non-blocking, timeout = 0)
        havReceived = false;
        while (xQueueReceive(xQueueHAVData, &havData, 0) == pdTRUE) {
            havReceived = true;
            // Latest value wins; older epochs in the same second are still logged below
            // For continuous logging, loop and write each one individually:
            // [PLACEHOLDER — Write HAV record to SD]
        }

        // Drain all available WBV epochs
        wbvReceived = false;
        while (xQueueReceive(xQueueWBVData, &wbvData, 0) == pdTRUE) {
            wbvReceived = true;
        }

        // ── SD Write & Log ───────────────────────────────────────────────────
        if (havReceived || wbvReceived) {
            char timeStr[32];
            rtc_getFormattedTime(timeStr, sizeof(timeStr));

            // Snapshot latest GPS data under mutex
            GpsData_t gpsSnap;
            if (xSemaphoreTake(xMutexGPS, pdMS_TO_TICKS(20)) == pdTRUE) {
                gpsSnap = latestGpsData;
                xSemaphoreGive(xMutexGPS);
            } else {
                gpsSnap.latitude   = 0.0;
                gpsSnap.longitude  = 0.0;
                gpsSnap.speedKmh   = 0.0f;
                gpsSnap.altitudeMM = 0;
                gpsSnap.hdop       = 99.99f;
                gpsSnap.satellites = 0;
                gpsSnap.ageMs      = 0xFFFFFFFFUL;
                gpsSnap.fixValid   = false;
            }

            if (sd_isCardPresent() && sdOK) {
                // Take mutex to guard SPI bus if other tasks use SPI
                if (xSemaphoreTake(xMutexSD, pdMS_TO_TICKS(50)) == pdTRUE) {
                    const char *csvPath = "/dosimeter.csv";
                    const char *headerStr = "timestamp,ahwx,ahwy,ahwz,ahv,awx,awy,awz,av,lat,lon,speed_kmh,altitudeMM,hdop,satellites,ageMs,fix_valid";

                    File f = SD.open(csvPath, FILE_APPEND);
                    if (f) {
                        sdFailCount = 0; // Reset fail count on success
                        if (f.size() == 0) {
                            f.println(headerStr);
                        }
                        // Compose CSV line with ISO vibration + geospatial metrics
                        char line[256];
                        snprintf(line, sizeof(line),
                                 "%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.6f,%.6f,%.2f,%ld,%.2f,%lu,%lu,%d",
                                 timeStr,
                                 havReceived ? havData.ahwx : 0.0f,
                                 havReceived ? havData.ahwy : 0.0f,
                                 havReceived ? havData.ahwz : 0.0f,
                                 havReceived ? havData.ahv  : 0.0f,
                                 wbvReceived ? wbvData.awx  : 0.0f,
                                 wbvReceived ? wbvData.awy  : 0.0f,
                                 wbvReceived ? wbvData.awz  : 0.0f,
                                 wbvReceived ? wbvData.av   : 0.0f,
                                 gpsSnap.latitude,
                                 gpsSnap.longitude,
                                 gpsSnap.speedKmh,
                                 (long)gpsSnap.altitudeMM,
                                 gpsSnap.hdop,
                                 (unsigned long)gpsSnap.satellites,
                                 (unsigned long)gpsSnap.ageMs,
                                 gpsSnap.fixValid ? 1 : 0);
                        f.println(line);
                        f.close();  // Fail-safe flush on every write
                    } else {
                        sdFailCount++;
                        LOG_E(TAG, "Cannot open CSV file for logging! (Fail %u/3)", sdFailCount);
                        if (sdFailCount >= 3) {
                            LOG_E(TAG, "SD Card detached or unreadable! Unmounting and transitioning to SYS_ERROR.");
                            sdOK = false;
                            SD.end(); // Unmount filesystem to stop SPI timeouts and bus spam
                            setSystemState(SYS_ERROR);
                            sdFailCount = 0;
                        }
                    }
                    xSemaphoreGive(xMutexSD);
                }
            }

#if ENABLE_BATTERY_MONITOR
            if (vbatValid) {
                LOG_I(TAG, "LOGGER t=%s | HAV ahv=%.4f | WBV av=%.4f | GPS fix=%d sat=%lu spd=%.1f km/h alt=%.1f m hdop=%.2f | BAT=%.2fV (%u%%)%s",
                      timeStr,
                      havReceived ? havData.ahv  : 0.0f,
                      wbvReceived ? wbvData.av   : 0.0f,
                      gpsSnap.fixValid ? 1 : 0,
                      (unsigned long)gpsSnap.satellites,
                      gpsSnap.speedKmh,
                      gpsSnap.altitudeMM / 1000.0f,
                      gpsSnap.hdop,
                      vbatVoltage,
                      vbatPercent,
                      vbatLow ? " [LOW BATTERY]" : "");
            } else {
                LOG_I(TAG, "LOGGER t=%s | HAV ahv=%.4f | WBV av=%.4f | GPS fix=%d sat=%lu spd=%.1f km/h alt=%.1f m hdop=%.2f | BAT=USB",
                      timeStr,
                      havReceived ? havData.ahv  : 0.0f,
                      wbvReceived ? wbvData.av   : 0.0f,
                      gpsSnap.fixValid ? 1 : 0,
                      (unsigned long)gpsSnap.satellites,
                      gpsSnap.speedKmh,
                      gpsSnap.altitudeMM / 1000.0f,
                      gpsSnap.hdop);
            }
#else
            LOG_I(TAG, "LOGGER t=%s | HAV ahv=%.4f | WBV av=%.4f | GPS fix=%d sat=%lu spd=%.1f km/h alt=%.1f m hdop=%.2f",
                  timeStr,
                  havReceived ? havData.ahv  : 0.0f,
                  wbvReceived ? wbvData.av   : 0.0f,
                  gpsSnap.fixValid ? 1 : 0,
                  (unsigned long)gpsSnap.satellites,
                  gpsSnap.speedKmh,
                  gpsSnap.altitudeMM / 1000.0f,
                  gpsSnap.hdop);
#endif
        }
    }
}

// =============================================================================
// TASK: vTaskHMIAndController
// Core 1 | Priority 2 | Period 100 ms
// =============================================================================
/**
 * @brief  HMI & FSM Controller task — Core 1, Priority 2.
 *
 *         Runs every 100 ms:
 *           1. Debounces the tactile push-button (50 ms window, non-blocking).
 *           2. Drives the System FSM transitions based on button events.
 *           3. Updates the OLED at 1 Hz (sub-divided by OLED_UPDATE_DIVIDER).
 *           4. Implements screen-saver blanking after OLED_SCREENSAVER_S of
 *              continuous LOGGING with no button activity.
 *
 *         FSM Transitions:
 *           INIT      → SELF_TEST  : automatic after init complete
 *           SELF_TEST → READY      : all sensors OK
 *           SELF_TEST → ERROR      : sensor/SD failure
 *           READY     → LOGGING    : button SHORT press
 *           LOGGING   → READY      : button SHORT press (stop)
 *           ERROR     → SELF_TEST  : button LONG press (retry)
 */
static void vTaskHMIAndController(void *pvParameters) {
    static const char *TAG = "HMI";

    // ── Button debounce state ─────────────────────────────────────────────────
    bool     buttonLastState   = HIGH;
    bool     buttonStable      = HIGH;
    uint32_t buttonDebounceMs  = 0;
    uint32_t buttonPressMs     = 0;   // millis() when button went LOW

    // ── OLED sub-rate counter and screen-saver timer ──────────────────────────
    uint32_t oledTickCounter   = 0;
    uint32_t lastActivityMs    = millis();
    bool     screenSaverActive = false;

    // ── Hardware SD Card-Detect debounce state ────────────────────────────────
    bool     sdCdDebouncePending = false;
    uint32_t sdCdEventMs         = 0;

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(HMI_PERIOD_MS); // 100 ms

    LOG_I(TAG, "HMI task started on Core %d", xPortGetCoreID());

    while (true) {
        vTaskDelayUntil(&xLastWakeTime, xPeriod);

        const uint32_t now = millis();

        // ════════════════════════════════════════════════════════════════════
        // 0. HARDWARE SD CARD-DETECT INTERRUPT PROCESSING (50 ms debounce)
        // ════════════════════════════════════════════════════════════════════
        if (s_sdCdChanged) {
            s_sdCdChanged       = false;
            sdCdDebouncePending = true;
            sdCdEventMs         = now;
        }
        if (sdCdDebouncePending && (now - sdCdEventMs >= BUTTON_DEBOUNCE_MS)) {
            sdCdDebouncePending = false;
            const bool cardPresent = sd_isCardPresent();
            if (!cardPresent && sdOK) {
                sd_unmount();
                LOG_W(TAG, "SD Card physically removed (CD=HIGH). Unmounted.");
                if (getSystemState() == SYS_LOGGING) {
                    setSystemState(SYS_ERROR);
                    LOG_E(TAG, "FSM: LOGGING → ERROR (SD Card detached during logging!)");
                }
            } else if (cardPresent && !sdOK) {
                if (sd_mount()) {
                    LOG_I(TAG, "SD Card physically inserted (CD=LOW) and mounted OK!");
                } else {
                    LOG_E(TAG, "SD Card physically inserted (CD=LOW) but mount FAILED!");
                }
            }
        }

        // ════════════════════════════════════════════════════════════════════
        // 1. NON-BLOCKING BUTTON DEBOUNCE (50 ms sliding window)
        // ════════════════════════════════════════════════════════════════════
        const bool rawButton = (bool)digitalRead(PIN_BUTTON); // active-low

        if (rawButton != buttonLastState) {
            buttonDebounceMs = now;   // restart debounce timer on any edge
            buttonLastState  = rawButton;
        }

        bool buttonEvent = false;   // true = stable press event this tick

        if ((now - buttonDebounceMs) >= BUTTON_DEBOUNCE_MS) {
            if (rawButton != buttonStable) {
                buttonStable = rawButton;
                if (buttonStable == LOW) {
                    // Falling edge confirmed: button pressed
                    buttonPressMs = now;
                    lastActivityMs = now;
                    buttonEvent    = true;
                }
            }
        }

        // ════════════════════════════════════════════════════════════════════
        // 2. SYSTEM FSM
        // ════════════════════════════════════════════════════════════════════
        SystemState_t state = getSystemState();

        switch (state) {
            // ── INIT: One-time boot initialisation; transition to SELF_TEST ──
            case SYS_INIT:
                // Normally transitioned out of in setup(). Kept for robustness.
                setSystemState(SYS_SELF_TEST);
                LOG_I(TAG, "FSM: INIT → SELF_TEST");
                break;

            // ── SELF_TEST: Verify all peripherals ───────────────────────────
            case SYS_SELF_TEST: {
                if (sd_isCardPresent() && !sdOK) {
                    LOG_I(TAG, "SD Card physically present — mounting...");
                    sd_mount();
                    LOG_I(TAG, "SD Card mount result: %s", sdOK ? "OK" : "FAIL");
                } else if (!sd_isCardPresent() && sdOK) {
                    sd_unmount();
                }
                // WBV sensor and SD card are BOTH mandatory for READY.
                // BLE (HAV) connection is optional — logging continues without HAV.
                const bool allOK = (wbvSensorOK && sdOK);
                if (allOK) {
                    setSystemState(SYS_READY);
                    LOG_I(TAG, "FSM: SELF_TEST → READY (WBV=%d SD=%d BLE=%d)",
                          wbvSensorOK, sdOK, (int)bleConnected);
                } else {
                    setSystemState(SYS_ERROR);
                    LOG_E(TAG, "FSM: SELF_TEST → ERROR (WBV:%d SD:%d)",
                          wbvSensorOK, sdOK);
                }
                break;
            }

            // ── READY: Waiting for user to start logging ─────────────────────
            case SYS_READY:
                if (buttonEvent) {
                    if (sd_isCardPresent() && sdOK) {
                        setSystemState(SYS_LOGGING);
                        LOG_I(TAG, "FSM: READY → LOGGING");
                        // Notify acquisition tasks (optional: use task notification)
                        if (hTaskWBV) xTaskNotify(hTaskWBV, 1UL, eSetBits);
                    } else {
                        setSystemState(SYS_ERROR);
                        LOG_E(TAG, "FSM: Cannot start logging (SD present=%d, mounted=%d)! Returning to ERROR.",
                              (int)sd_isCardPresent(), (int)sdOK);
                    }
                }
                break;

            // ── LOGGING: Active measurement session ──────────────────────────
            case SYS_LOGGING:
                if (buttonEvent) {
                    setSystemState(SYS_READY);
                    LOG_I(TAG, "FSM: LOGGING → READY (user stopped)");
                }
                break;

            // ── ERROR: Fault state; long-press to retry ──────────────────────
            case SYS_ERROR:
                if (buttonEvent) {
                    setSystemState(SYS_SELF_TEST);
                    LOG_I(TAG, "FSM: ERROR → SELF_TEST (user retry)");
                }
                break;

            default:
                break;
        }

        // ── Periodic Battery Voltage Monitoring (every 3 seconds) ────────────
#if ENABLE_BATTERY_MONITOR
        static uint32_t lastBatteryCheckMs = 0;
        if (now - lastBatteryCheckMs >= 3000UL) {
            lastBatteryCheckMs = now;
            const float vbat = readBatteryVoltage();
            if (vbat >= VBAT_MIN_VALID) {
                vbatVoltage = vbat;
                vbatPercent = calculateBatteryPercentage(vbat);
                vbatValid   = true;
                bool wasLow = vbatLow;
                vbatLow     = (vbat < VBAT_LOW_THRESHOLD);

                if (vbatLow && !wasLow) {
                    LOG_W("PWR", "Low battery warning! Vbat=%.2f V (%u%%) < %.2f V",
                          vbatVoltage, vbatPercent, VBAT_LOW_THRESHOLD);
                }
            } else {
                vbatVoltage = vbat;
                vbatPercent = 0;
                vbatValid   = false;
                vbatLow     = false;
            }
        }
#endif

        // ════════════════════════════════════════════════════════════════════
        // 3. OLED UPDATE at 1 Hz + SCREEN-SAVER
        // ════════════════════════════════════════════════════════════════════
        oledTickCounter++;
        if (oledTickCounter >= OLED_UPDATE_DIVIDER) {
            oledTickCounter = 0;

            // Screen-saver: blank after inactivity during LOGGING
            const uint32_t idleSeconds = (now - lastActivityMs) / 1000UL;

            // Auto-wake screensaver if battery drops to warning level!
            if (vbatLow && screenSaverActive) {
                screenSaverActive = false;
                lastActivityMs = now;
                LOG_W(TAG, "Screensaver interrupted: Low Battery Alert!");
            }

            if (state == SYS_LOGGING && idleSeconds >= OLED_SCREENSAVER_S && !vbatLow) {
                if (!screenSaverActive) {
                    screenSaverActive = true;
                    LOG_I(TAG, "OLED screensaver activated (blinking dot mode)");
                }

                if (oledOK) {
                    static bool dotState = false;
                    dotState = !dotState; // Toggle state every 1 Hz tick
                    
                    oled.clearDisplay();
                    if (dotState) {
                        // Gambar titik kecil di sudut kanan atas sebagai indikator sistem hidup
                        oled.fillCircle(124, 4, 2, SH110X_WHITE);
                    }
                    oled.display();
                }
            } else {
                screenSaverActive = false;
                if (oledOK && !screenSaverActive) {
                    oled.clearDisplay();
                    oled.setTextSize(1);
                    oled.setTextColor(SH110X_WHITE);
                    oled.setCursor(0, 0);

                    // Line 0: Header with Battery Indicator
                    if (vbatValid) {
                        if (vbatLow) {
                            static bool warnBlink = false;
                            warnBlink = !warnBlink;
                            if (warnBlink) {
                                oled.printf("VIB DOSI  [! %2u%% !]\n", vbatPercent);
                            } else {
                                oled.printf("VIB DOSI  [!%.2fV!]\n", vbatVoltage);
                            }
                        } else {
                            oled.printf("VIB DOSI   [%2u%%] %.1fV\n", vbatPercent, vbatVoltage);
                        }
                    } else {
                        oled.println("VIB DOSIMETER  (USB)");
                    }
                    oled.println("====================");
                    oled.print("STATUS: ");
                    switch (state) {
                        case SYS_INIT:      oled.println("INIT");      break;
                        case SYS_SELF_TEST: oled.println("SELF TEST"); break;
                        case SYS_READY:     oled.println("READY");     break;
                        case SYS_LOGGING:   oled.println(vbatLow ? "LOG (!BAT)" : "LOGGING"); break;
                        case SYS_ERROR:     oled.println("ERROR");     break;
                    }

                    oled.print("HAV BLE: ");
                    oled.println(bleConnected ? (bleHavDataOK ? "DATA" : "CONN") : "DISC");
                    oled.print("WBV Acc: ");
                    oled.println(wbvSensorOK ? "OK" : "ERR");
                    oled.print("SD Card: ");
                    oled.println(sdOK ? "OK" : "ERR");
                    oled.print("RTC:     ");
                    oled.println(rtcOK ? "OK" : "ERR");
                    oled.print("GPS:     ");
                    if (!gpsHardwareOK) {
                        oled.println("ERR");
                    } else {
                        GpsData_t gSnap;
                        bool gotSnap = false;
                        if (xSemaphoreTake(xMutexGPS, 0) == pdTRUE) {
                            gSnap = latestGpsData;
                            gotSnap = true;
                            xSemaphoreGive(xMutexGPS);
                        }
                        if (gotSnap && gSnap.fixValid) {
                            oled.printf("OK (%lus)\n", (unsigned long)gSnap.satellites);
                        } else {
                            oled.println("NO FIX");
                        }
                    }

                    oled.display();
                }
            }
        }

        // ── 4. STATUS LED INDICATION (GPIO 2) ─────────────────────────────────
        static uint8_t ledTick = 0;
        ledTick++;
        if (vbatLow) {
            // Rapid 5 Hz flash when battery is low (100ms ON, 100ms OFF)
            digitalWrite(PIN_LED_STATUS, (ledTick % 2 == 0) ? HIGH : LOW);
        } else if (state == SYS_LOGGING) {
            // 1 Hz heartbeat blink during active logging (100ms ON every 10 ticks)
            digitalWrite(PIN_LED_STATUS, (ledTick % 10 == 0) ? HIGH : LOW);
        } else if (state == SYS_ERROR) {
            // Solid ON during system error
            digitalWrite(PIN_LED_STATUS, HIGH);
        } else {
            // OFF during READY / INIT
            digitalWrite(PIN_LED_STATUS, LOW);
        }

        // Activity tracker: reset screensaver if button pressed
        if (buttonEvent) {
            lastActivityMs    = now;
            screenSaverActive = false;
        }
    }
}

// =============================================================================
// SENSOR SELF-TEST (called from setup() before tasks are created)
// =============================================================================
static void runSelfTest() {
    LOG_I("INIT", "Running sensor self-test...");

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(100000); // Start at 100 kHz for detection

#if USE_BLE_HAV
    LOG_I("INIT", "HAV source: BLE (HAV_NODE) — local HAV sensor not probed");
#else
    LOG_I("INIT", "HAV source: None (WBV-only mode)");
#endif

    // WBV ADXL345 Auto-Detect (0x53 or 0x1D)
    if (adxl345_detect(0x53)) {
        actual_wbv_addr = 0x53;
        wbvSensorOK = adxl345_init(actual_wbv_addr, ADXL_BW_400HZ);
    } else if (adxl345_detect(0x1D)) {
        actual_wbv_addr = 0x1D;
        wbvSensorOK = adxl345_init(actual_wbv_addr, ADXL_BW_400HZ);
    } else {
        wbvSensorOK = false;
    }

    if (wbvSensorOK) {
        LOG_I("INIT", "WBV ADXL345 @ 0x%02X init OK", actual_wbv_addr);
    } else {
        LOG_E("INIT", "WBV ADXL345 NOT FOUND (checked 0x53 and 0x1D)");
    }

    // DS3231 RTC Self-Test
    rtcOK = rtc.begin();
    LOG_I("INIT", "DS3231 RTC init %s", rtcOK ? "OK" : "NOT FOUND");
    if (rtcOK) {
        DateTime now = rtc.now();
        DateTime compiled = DateTime(F(__DATE__), F(__TIME__));
        if (now < compiled || rtc.lostPower()) {
            LOG_W("INIT", "RTC time (%04d-%02d-%02d %02d:%02d:%02d) is behind compile time! Updating to %04d-%02d-%02d %02d:%02d:%02d",
                  now.year(), now.month(), now.day(), now.hour(), now.minute(), now.second(),
                  compiled.year(), compiled.month(), compiled.day(), compiled.hour(), compiled.minute(), compiled.second());
            rtc.adjust(compiled);
        }
    }

    // SD Card Self-Test with Hardware Card-Detect (GPIO 33, active-LOW)
    pinMode(PIN_SD_CD, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_SD_CD), isrSDCardDetect, CHANGE);

    pinMode(PIN_SD_CS, OUTPUT);
    digitalWrite(PIN_SD_CS, HIGH);
    pinMode(PIN_SPI_MISO, INPUT_PULLUP); // Helps with long jumper wires
    
    SPI.begin(PIN_SPI_CLK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SD_CS);

    if (sd_isCardPresent()) {
        // Try explicit 4 MHz first, fallback to 1 MHz if it fails
        sdOK = SD.begin(PIN_SD_CS, SPI, 4000000);
        if (!sdOK) {
            LOG_W("INIT", "SD init failed at 4MHz, retrying at 1MHz...");
            sdOK = SD.begin(PIN_SD_CS, SPI, 1000000);
        }
        LOG_I("INIT", "SD Card physically present (CD=LOW) — init %s", sdOK ? "OK" : "FAIL");
    } else {
        sdOK = false;
        LOG_W("INIT", "SD Card NOT present (CD=HIGH) — skipping SPI mount");
    }

    // OLED Init
    oledOK = oled.begin(0x3C, true);
    if (oledOK) {
        oled.clearDisplay();
        oled.display();
        LOG_I("INIT", "SH1106 OLED init OK");
    } else {
        LOG_E("INIT", "SH1106 OLED init FAIL");
    }

    // After detection, raise I2C clock for normal operation
    Wire.setClock(400000);

    // GPS u-blox NEO-6M UART2 Probe
    // Enable internal pull-up on RX pin to prevent floating noise when disconnected
    pinMode(PIN_GPS_RX, INPUT_PULLUP);
    gpsSerial.begin(GPS_BAUD_RATE, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
    
    // Flush any stale buffer
    while (gpsSerial.available()) gpsSerial.read();

    // Probe for actual NMEA framing characters ($) within 1500 ms window
    uint32_t gpsProbeStart = millis();
    bool gpsGotNmea = false;
    while (millis() - gpsProbeStart < 1500UL) {
        while (gpsSerial.available() > 0) {
            char c = (char)gpsSerial.read();
            if (c == '$' || gps.encode(c)) {
                gpsGotNmea = true;
            }
        }
        if (gpsGotNmea) break;
        delay(10);
    }
    gpsHardwareOK = gpsGotNmea;
    LOG_I("INIT", "GPS u-blox NEO-6M UART2 probe: %s", gpsHardwareOK ? "OK (NMEA stream live)" : "NO RESPONSE / DISCONNECTED");

    // Battery Probe
#if ENABLE_BATTERY_MONITOR
    const float initVbat = readBatteryVoltage();
    if (initVbat >= VBAT_MIN_VALID) {
        vbatVoltage = initVbat;
        vbatPercent = calculateBatteryPercentage(initVbat);
        vbatValid   = true;
        vbatLow     = (initVbat < VBAT_LOW_THRESHOLD);
        LOG_I("INIT", "Battery probe: %.2f V (%u%%)%s",
              vbatVoltage, vbatPercent, vbatLow ? " [LOW BATTERY WARNING]" : " [OK]");
    } else {
        vbatVoltage = initVbat;
        vbatPercent = 0;
        vbatValid   = false;
        vbatLow     = false;
        LOG_I("INIT", "Battery probe: %.2f V (No battery / USB powered)", initVbat);
    }
#endif

    LOG_I("INIT", "Self-test complete: WBV=%d RTC=%d SD=%d OLED=%d GPS=%d",
          wbvSensorOK, rtcOK, sdOK, oledOK, gpsHardwareOK);
}

// =============================================================================
// RTOS RESOURCE CREATION
// =============================================================================
static void createRTOSObjects() {
    // Inter-core data queues
    xQueueHAVData = xQueueCreate(QUEUE_HAV_LENGTH, sizeof(HavRmsData_t));
    xQueueWBVData = xQueueCreate(QUEUE_WBV_LENGTH, sizeof(WbvRmsData_t));
    configASSERT(xQueueHAVData != nullptr);
    configASSERT(xQueueWBVData != nullptr);

    // Mutexes
    xMutexRTC   = xSemaphoreCreateMutex();
    xMutexSD    = xSemaphoreCreateMutex();
    xMutexState = xSemaphoreCreateMutex();
    xMutexGPS   = xSemaphoreCreateMutex();
    configASSERT(xMutexRTC   != nullptr);
    configASSERT(xMutexSD    != nullptr);
    configASSERT(xMutexState != nullptr);
    configASSERT(xMutexGPS   != nullptr);
}

// =============================================================================
// TASK CREATION
// =============================================================================
static void createTasks() {
    BaseType_t res;

    // ── Core 0: WBV Acquisition ─────────
    res = xTaskCreatePinnedToCore(
        vTaskWBVAcquisition, "WBV_ACQ",
        TASK_STACK_WBV, nullptr,
        TASK_PRIO_WBV, &hTaskWBV,
        CORE_DSP);
    configASSERT(res == pdPASS);

    // ── Core 1: BLE Receiver, Logger, HMI, GPS ───────────────────────────────
#if USE_BLE_HAV
    res = xTaskCreatePinnedToCore(
        vTaskBLEReceiver, "BLE_RX",
        TASK_STACK_BLE, nullptr,
        TASK_PRIO_BLE, &hTaskBLE,
        CORE_PERIPHERAL);
    configASSERT(res == pdPASS);
#endif

    res = xTaskCreatePinnedToCore(
        vTaskGPS, "GPS_ACQ",
        TASK_STACK_GPS, nullptr,
        TASK_PRIO_GPS, &hTaskGPS,
        CORE_PERIPHERAL);
    configASSERT(res == pdPASS);

    res = xTaskCreatePinnedToCore(
        vTaskDataLogger, "LOGGER",
        TASK_STACK_LOGGER, nullptr,
        TASK_PRIO_LOGGER, &hTaskLogger,
        CORE_PERIPHERAL);
    configASSERT(res == pdPASS);

    res = xTaskCreatePinnedToCore(
        vTaskHMIAndController, "HMI",
        TASK_STACK_HMI, nullptr,
        TASK_PRIO_HMI, &hTaskHMI,
        CORE_PERIPHERAL);
    configASSERT(res == pdPASS);

    LOG_I("INIT", "All tasks created successfully.");
}

// =============================================================================
// ARDUINO SETUP — Runs once on Core 1 before the scheduler
// =============================================================================
void setup() {
#if DEBUG_ENABLED
    Serial.begin(115200);
    // Short settling delay before tasks start
    delay(500);
#endif

    Serial.println();
    Serial.println("==========================================================");
    Serial.println("  Vibration Dosimeter — Main Unit Firmware v2.0            ");
    Serial.println("  Standards: ISO 5349-1 (HAV) | ISO 2631-1 (WBV)          ");
    Serial.println("  HAV: BLE from HAV Node | WBV: Local ADXL345              ");
    Serial.println("  Framework: Arduino + FreeRTOS Dual-Core                  ");
    Serial.println("==========================================================");

    // GPIO initialisation
    pinMode(PIN_BUTTON,     INPUT_PULLUP);
    pinMode(PIN_LED_STATUS, OUTPUT);
    digitalWrite(PIN_LED_STATUS, LOW);

#if ENABLE_BATTERY_MONITOR
    pinMode(PIN_VBAT_SENSE, INPUT);
#endif

    // Initial system state
    systemState = SYS_INIT;

    // Create RTOS queues and mutexes before tasks
    createRTOSObjects();

    // Run synchronous sensor self-test before starting tasks
    runSelfTest();

    // Set initial FSM state based on self-test results.
    // BLE connection is NOT required to transition to READY.
    // (BLE Receiver task connects asynchronously after scheduler starts.)
    if (wbvSensorOK && sdOK) {
        setSystemState(SYS_READY);
        LOG_I("INIT", "FSM: INIT → READY (WBV OK, SD OK, BLE connecting in background)");
    } else {
        setSystemState(SYS_ERROR);
        LOG_E("INIT", "FSM: INIT → ERROR — WBV=%d SD=%d", wbvSensorOK, sdOK);
    }

    // Create and pin all FreeRTOS tasks
    createTasks();

    LOG_I("INIT", "FreeRTOS scheduler running. loop() is intentionally empty.");

    // Status LED: blink twice to indicate successful boot
    for (int i = 0; i < 2; ++i) {
        digitalWrite(PIN_LED_STATUS, HIGH); delay(100);
        digitalWrite(PIN_LED_STATUS, LOW);  delay(100);
    }
}

// =============================================================================
// ARDUINO LOOP — Intentionally empty per FreeRTOS best practice
// =============================================================================
/**
 * @brief  loop() is left empty. All application logic runs inside
 *         FreeRTOS tasks pinned to dedicated cores. The Arduino loop task
 *         (running on Core 1, lowest priority) simply yields to the scheduler.
 */
void loop() {
    vTaskDelay(portMAX_DELAY); // Permanently suspend the loop task
}