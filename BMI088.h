/*
    A library for Grove - 6-Axis Accelerometer&Gyroscope（BMI088）
    Modified for CURIO Flight Control Board (I2C0 Hardware Wire)
    製作 : 火箭鳥創客倉庫

    ================================================================
    四層 I2C 匯流排防護 (2026 更新)
    ----------------------------------------------------------------
    Layer 1 (逾時)      : attachBusProtection() 內部呼叫 Wire.setTimeout()，
                           確保任何一次 I2C 交易都有時間上限，不再無限期阻塞 loop()。
    Layer 2 (Bus Recovery): 連續 N 次交易失敗後，自動觸發 i2cBusRecovery()，
                           以 bit-bang 方式打 9 個 SCL 脈衝逼迫卡死的從機釋放
                           SDA、產生 STOP 條件，再重新初始化 Wire。作法參考
                           Betaflight bus_i2c_hal.c 的 i2cUnstick()。
    Layer 3 (健康監控)   : isHealthy() 以「距離上次成功讀取的時間」為依據，
                           跟驅動內部細節解耦，供飛控主迴圈判斷是否該保護性上鎖。
    Layer 4 (硬體 Watchdog): 不在本類別內，由 CURIO2.ino 呼叫
                           rp2040.wdt_begin()/wdt_reset() 實作，作為最後防線。
    ================================================================
*/

#ifndef __BOSCH_BMI088_H__
#define __BOSCH_BMI088_H__

#include <Arduino.h>
#include <Wire.h>

// Custom Flight Control Board Defaults
#define BMI088_ACC_ADDRESS          0x19
#define BMI088_ACC_ALT_ADDRESS      0x18

#define BMI088_ACC_CHIP_ID          0x00 // Default value 0x1E
#define BMI088_ACC_ERR_REG          0x02
#define BMI088_ACC_STATUS           0x03

#define BMI088_ACC_X_LSB            0x12
#define BMI088_ACC_X_MSB            0x13
#define BMI088_ACC_Y_LSB            0x14
#define BMI088_ACC_Y_MSB            0x15
#define BMI088_ACC_Z_LSB            0x16
#define BMI088_ACC_Z_MSB            0x17

#define BMI088_ACC_SENSOR_TIME_0    0x18
#define BMI088_ACC_SENSOR_TIME_1    0x19
#define BMI088_ACC_SENSOR_TIME_2    0x1A

#define BMI088_ACC_INT_STAT_1       0x1D

#define BMI088_ACC_TEMP_MSB         0x22
#define BMI088_ACC_TEMP_LSB         0x23

#define BMI088_ACC_CONF             0x40
#define BMI088_ACC_RANGE            0x41

#define BMI088_ACC_INT1_IO_CTRL     0x53
#define BMI088_ACC_INT2_IO_CTRL     0x54
#define BMI088_ACC_INT_MAP_DATA     0x58

#define BMI088_ACC_SELF_TEST        0x6D

#define BMI088_ACC_PWR_CONF         0x7C
#define BMI088_ACC_PWR_CTRl         0x7D

#define BMI088_ACC_SOFT_RESET       0x7E

#define BMI088_GYRO_ADDRESS         0x69
#define BMI088_GYRO_ALT_ADDRESS     0x68

#define BMI088_GYRO_CHIP_ID             0x00 // Default value 0x0F

#define BMI088_GYRO_RATE_X_LSB          0x02
#define BMI088_GYRO_RATE_X_MSB          0x03
#define BMI088_GYRO_RATE_Y_LSB          0x04
#define BMI088_GYRO_RATE_Y_MSB          0x05
#define BMI088_GYRO_RATE_Z_LSB          0x06
#define BMI088_GYRO_RATE_Z_MSB          0x07

#define BMI088_GYRO_INT_STAT_1          0x0A

#define BMI088_GYRO_RANGE               0x0F
#define BMI088_GYRO_BAND_WIDTH          0x10

#define BMI088_GYRO_LPM_1               0x11

#define BMI088_GYRO_SOFT_RESET          0x14

#define BMI088_GYRO_INT_CTRL            0x15
#define BMI088_GYRO_INT3_INT4_IO_CONF   0x16
#define BMI088_GYRO_INT3_INT4_IO_MAP    0x18

#define BMI088_GYRO_SELF_TEST           0x3C

enum device_type_t {
    ACC = 0x00,
    GYRO = 0x01,
};

enum acc_scale_type_t {
    RANGE_3G = 0x00,
    RANGE_6G = 0x01,
    RANGE_12G = 0x02,
    RANGE_24G = 0x03,
};

enum acc_odr_type_t {
    ODR_12 = 0x05,
    ODR_25 = 0x06,
    ODR_50 = 0x07,
    ODR_100 = 0x08,
    ODR_200 = 0x09,
    ODR_400 = 0x0A,
    ODR_800 = 0x0B,
    ODR_1600 = 0x0C,
};

enum acc_power_type_t {
    ACC_ACTIVE = 0x00,
    ACC_SUSPEND = 0x03,
};

// 🎛️ 加速度計內部濾波頻寬 (ACC_CONF 暫存器高4位，跟 ODR 是獨立欄位)。
// 原本 setAccOutputDataRate() 只改低4位 (ODR)，高4位一直停在晶片開機
// 預設值 Normal (濾波最弱)。震動環境建議改用 OSR2 或 OSR4。
enum acc_bwp_type_t {
    ACC_BWP_OSR4   = 0x08, // 濾波最強 (頻寬最窄)，高震動環境建議
    ACC_BWP_OSR2   = 0x09, // 中等
    ACC_BWP_NORMAL = 0x0A, // 晶片開機預設值，濾波最弱
};

enum gyro_scale_type_t {
    RANGE_2000 = 0x00,
    RANGE_1000 = 0x01,
    RANGE_500 = 0x02,
    RANGE_250 = 0x03,
    RANGE_125 = 0x04,
};

enum gyro_odr_type_t {
    ODR_2000_BW_532 = 0x00,
    ODR_2000_BW_230 = 0x01,
    OD0_1000_BW_116 = 0x02,
    ODR_400_BW_47 = 0x03,
    ODR_200_BW_23 = 0x04,
    ODR_100_BW_12 = 0x05,
    ODR_200_BW_64 = 0x06,
    ODR_100_BW_32 = 0x07,
};

enum gyro_power_type_t {
    GYRO_NORMAL = 0x00,
    GYRO_SUSPEND = 0x80,
    GYRO_DEEP_SUSPEND = 0x20,
};

class BMI088 {
public:
    // Constructor accepts standard Wire instances to allow dynamic RP2354A pin configurations
    BMI088(TwoWire& wireInstance, uint8_t acc_addr, uint8_t gyro_addr);

    bool isConnection(void);
    void initialize(void);

    // ============================================================
    // 四層防護：Layer 1 (逾時) + Layer 2 (Bus Recovery) 掛載入口
    // ============================================================
    // 必須在 Wire.begin() 之後、initialize() 之前呼叫一次。
    //   sdaPin/sclPin   : 實際硬體腳位 (供 Layer2 bit-bang 復原使用)
    //   timeoutMs       : 單筆 I2C 交易的逾時上限 (Layer 1)
    //   failThreshold   : 連續失敗幾次才觸發 Layer2 bus recovery
    void attachBusProtection(uint8_t sdaPin, uint8_t sclPin,
                              unsigned long timeoutMs = 20,
                              uint8_t failThreshold = 3);

    // ============================================================
    // Layer 3：感測器健康狀態查詢，供飛控主迴圈判斷是否該保護性上鎖
    // ============================================================
    // 距離上次成功讀取是否已經超過 staleTimeoutMs (代表資料已不可信)
    bool isHealthy(uint32_t staleTimeoutMs) const;
    uint32_t getLastGoodReadMs(void) const;
    uint32_t getI2cErrorCount(void) const;
    uint32_t getI2cRecoveryCount(void) const;

    void setAccPoweMode(acc_power_type_t mode);
    void setGyroPoweMode(gyro_power_type_t mode);

    void setAccScaleRange(acc_scale_type_t range);
    void setAccOutputDataRate(acc_odr_type_t odr);
    // 🎛️ 加速度計濾波頻寬，跟 ODR 各自獨立設定 (見 acc_bwp_type_t 說明)
    void setAccBandwidth(acc_bwp_type_t bwp);

    void setGyroScaleRange(gyro_scale_type_t range);
    void setGyroOutputDataRate(gyro_odr_type_t odr);

    // 回傳值版本 (建議飛控主迴圈使用)：
    //   true  = 本次讀取成功，資料可信
    //   false = 本次 I2C 交易失敗，*x/*y/*z 會回填「上一筆有效值」而非 0，
    //           避免 Mahony 濾波器瞬間收到零向量造成姿態跳變或除以零。
    bool getAcceleration(float* x, float* y, float* z);
    bool getGyroscope(float* x, float* y, float* z);

    // 保留單軸介面 (相容既有呼叫)；內部一律走 getAcceleration/getGyroscope
    // 的區塊讀取 + 保護機制，讀取失敗時回傳快取的上一筆有效值。
    float getAccelerationX(void);
    float getAccelerationY(void);
    float getAccelerationZ(void);

    float getGyroscopeX(void);
    float getGyroscopeY(void);
    float getGyroscopeZ(void);

    int16_t getTemperature(void);

    uint8_t getAccID(void);
    uint8_t getGyroID(void);

    void resetAcc(void);
    void resetGyro(void);

private:
    void write8(device_type_t dev, uint8_t reg, uint8_t val);
    uint8_t read8(device_type_t dev, uint8_t reg);
    uint16_t read16(device_type_t dev, uint8_t reg);
    uint16_t read16Be(device_type_t dev, uint8_t reg);
    uint32_t read24(device_type_t dev, uint8_t reg);
    bool read(device_type_t dev, uint8_t reg, uint8_t* buf, uint16_t len); // 改為回傳成功與否

    // ============================================================
    // 四層防護內部機制 (private)
    // ============================================================
    void noteI2cResult(bool ok);   // 記錄本次交易結果；達失敗閾值時觸發 Layer2 復原
    void i2cBusRecovery(void);     // Layer 2: bit-bang 解卡 + 重新初始化 Wire

    TwoWire* _wire; // Pointer to selected hardware I2C peripheral block
    float accRange;
    float gyroRange;
    uint8_t devAddrAcc;
    uint8_t devAddrGyro;

    // ---- 保護機制狀態 ----
    bool          _protectionAttached = false;
    uint8_t       _sdaPin = 0, _sclPin = 0;
    unsigned long _timeoutMs = 20;
    uint8_t       _failThreshold = 3;
    uint8_t       _consecutiveFails = 0;
    uint32_t      _i2cErrorCount = 0;
    uint32_t      _i2cRecoveryCount = 0;
    uint32_t      _lastGoodReadMs = 0;
    uint32_t      _lastRecoveryMs = 0;

    // ---- 上一筆有效讀值快取 (I2C 失敗時回填用，避免零向量) ----
    float _lastAx = 0.0f, _lastAy = 0.0f, _lastAz = 1.0f; // 預設 Z=1g 較安全
    float _lastGx = 0.0f, _lastGy = 0.0f, _lastGz = 0.0f;
};

#endif
