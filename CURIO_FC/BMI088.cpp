/*
    A library for Grove - 6-Axis Accelerometer&Gyroscope（BMI088）
    Modified for CURIO Flight Control Board (I2C0 Hardware Wire)
    Unit Conversion: Acceleration output changed from mg to m/s^2
    製作 : 火箭鳥創客倉庫

    四層 I2C 匯流排防護實作說明請見 BMI088.h 檔頭註解。
*/

#include "BMI088.h"
#include <hardware/gpio.h>   // Layer 2 bus recovery 需要直接操作 GPIO 腳位功能

BMI088::BMI088(TwoWire& wireInstance, uint8_t acc_addr, uint8_t gyro_addr) { 
    _wire = &wireInstance;
    devAddrAcc = acc_addr; 
    devAddrGyro = gyro_addr; 
}

// ====================================================================
// 四層防護：Layer 1 (逾時) 掛載入口
// ====================================================================
void BMI088::attachBusProtection(uint8_t sdaPin, uint8_t sclPin,
                                  unsigned long timeoutMs, uint8_t failThreshold) {
    _sdaPin = sdaPin;
    _sclPin = sclPin;
    _timeoutMs = timeoutMs;
    _failThreshold = failThreshold;
    _protectionAttached = true;
    _lastGoodReadMs = millis();
    _consecutiveFails = 0;

    // Layer 1: 交易逾時上限，避免 Wire.requestFrom()/available() 無限期阻塞 loop()
    _wire->setTimeout(_timeoutMs);
}

// ====================================================================
// Layer 3：感測器健康狀態查詢
// ====================================================================
bool BMI088::isHealthy(uint32_t staleTimeoutMs) const {
    return (millis() - _lastGoodReadMs) < staleTimeoutMs;
}

uint32_t BMI088::getLastGoodReadMs(void) const   { return _lastGoodReadMs; }
uint32_t BMI088::getI2cErrorCount(void) const    { return _i2cErrorCount; }
uint32_t BMI088::getI2cRecoveryCount(void) const { return _i2cRecoveryCount; }

// ====================================================================
// Layer 2：Bus Recovery (仿 Betaflight bus_i2c_hal.c 的 i2cUnstick() 手法)
//   1. 先停用 Wire 週邊，避免內部狀態機與後續 GPIO bit-bang 互相干擾
//   2. 把 SDA/SCL 暫時切回一般 GPIO 開漏輸出，兩線先預設高電位
//   3. 打 9 個 SCL 脈衝，逼迫卡死的從機把剩餘資料吐完並釋放 SDA
//   4. 在 SCL 高電位時把 SDA 由低翻高，產生一個乾淨的 STOP 條件
//   5. 交還給 I2C 週邊，重新初始化 Wire 與逾時設定
// ====================================================================
void BMI088::i2cBusRecovery(void) {
    if (!_protectionAttached) return; // 未登記腳位，無法執行復原

    _i2cRecoveryCount++;
    _lastRecoveryMs = millis();

    // 1. 停用 I2C 週邊
    _wire->end();

    // 2. 切回一般 GPIO，開漏輸出，兩線先拉高
    gpio_set_function(_sclPin, GPIO_FUNC_SIO);
    gpio_set_function(_sdaPin, GPIO_FUNC_SIO);
    gpio_set_dir(_sclPin, GPIO_OUT);
    gpio_set_dir(_sdaPin, GPIO_OUT);
    gpio_put(_sclPin, 1);
    gpio_put(_sdaPin, 1);
    delayMicroseconds(10);

    // 3. 打 9 個 clock 脈衝，逼迫卡住的從機吐完資料、釋放 SDA
    for (uint8_t i = 0; i < 9; i++) {
        gpio_put(_sclPin, 0);
        delayMicroseconds(5);
        gpio_put(_sclPin, 1);
        delayMicroseconds(5);
        if (gpio_get(_sdaPin)) {
            // SDA 已釋放，但仍建議打滿 9 個脈衝較保險 (避免從機還停在
            // ACK 相位)，這裡選擇繼續跑完迴圈而不 break。
        }
    }

    // 4. 產生乾淨的 STOP 條件：SCL 高電位時，SDA 由低翻高
    gpio_put(_sdaPin, 0);
    delayMicroseconds(5);
    gpio_put(_sclPin, 1);
    delayMicroseconds(5);
    gpio_put(_sdaPin, 1);
    delayMicroseconds(5);

    // 5. 交還給 I2C 週邊，重新初始化 Wire (含 Layer1 逾時設定)
    _wire->setSDA(_sdaPin);
    _wire->setSCL(_sclPin);
    _wire->begin();
    _wire->setClock(400000);
    _wire->setTimeout(_timeoutMs);

    _consecutiveFails = 0;
}

// ====================================================================
// 四層防護內部樞紐：每次 I2C 交易結束後都要呼叫，
// 記錄成功/失敗，並在連續失敗達門檻時觸發 Layer2 復原。
// ====================================================================
void BMI088::noteI2cResult(bool ok) {
    if (ok) {
        _consecutiveFails = 0;
        _lastGoodReadMs = millis();
        return;
    }

    _i2cErrorCount++;
    _consecutiveFails++;

    if (_protectionAttached &&
        _consecutiveFails >= _failThreshold &&
        (millis() - _lastRecoveryMs) > 20) {  // 20ms 冷卻，避免連續觸發洗版
        i2cBusRecovery();
    }
}

void BMI088::initialize(void) {
    setAccScaleRange(RANGE_6G);
    // 🎛️ 加速度計原本 ODR_100 只有 100Hz，遠低於 1kHz 輪詢頻率，
    // 等於每 10 次讀取有 9 次讀到同一筆舊資料，改為 ODR_800。
    setAccOutputDataRate(ODR_800);
    setAccBandwidth(ACC_BWP_OSR2);   // 🎛️ 震動環境：加速度計改用中等濾波頻寬 (原本停在最弱的 Normal)
    setAccPoweMode(ACC_ACTIVE);

    setGyroScaleRange(RANGE_2000);
    setGyroOutputDataRate(ODR_2000_BW_230);  // 🎛️ 同樣 2000Hz 輸出率，內部濾波頻寬從 532Hz 收窄到 230Hz
    setGyroPoweMode(GYRO_NORMAL);
}

bool BMI088::isConnection(void) {
    return ((getAccID() == 0x1E) && (getGyroID() == 0x0F));
}

void BMI088::resetAcc(void) {
    write8(ACC, BMI088_ACC_SOFT_RESET, 0xB6);
}

void BMI088::resetGyro(void) {
    write8(GYRO, BMI088_GYRO_SOFT_RESET, 0xB6);
}

uint8_t BMI088::getAccID(void) {
    return read8(ACC, BMI088_ACC_CHIP_ID);
}

uint8_t BMI088::getGyroID(void) {
    return read8(GYRO, BMI088_GYRO_CHIP_ID);
}

void BMI088::setAccPoweMode(acc_power_type_t mode) {
    if (mode == ACC_ACTIVE) {
        write8(ACC, BMI088_ACC_PWR_CTRl, 0x04);
        write8(ACC, BMI088_ACC_PWR_CONF, 0x00);
    } else if (mode == ACC_SUSPEND) {
        write8(ACC, BMI088_ACC_PWR_CONF, 0x03);
        write8(ACC, BMI088_ACC_PWR_CTRl, 0x00);
    }
}

void BMI088::setGyroPoweMode(gyro_power_type_t mode) {
    if (mode == GYRO_NORMAL) {
        write8(GYRO, BMI088_GYRO_LPM_1, (uint8_t)GYRO_NORMAL);
    } else if (mode == GYRO_SUSPEND) {
        write8(GYRO, BMI088_GYRO_LPM_1, (uint8_t)GYRO_SUSPEND);
    } else if (mode == GYRO_DEEP_SUSPEND) {
        write8(GYRO, BMI088_GYRO_LPM_1, (uint8_t)GYRO_DEEP_SUSPEND);
    }
}

void BMI088::setAccScaleRange(acc_scale_type_t range) {
    if (range == RANGE_3G) {
        accRange = 3000;
    } else if (range == RANGE_6G) {
        accRange = 6000;
    } else if (range == RANGE_12G) {
        accRange = 12000;
    } else if (range == RANGE_24G) {
        accRange = 24000;
    }

    write8(ACC, BMI088_ACC_RANGE, (uint8_t)range);
}

void BMI088::setAccOutputDataRate(acc_odr_type_t odr) {
    uint8_t data = 0;

    data = read8(ACC, BMI088_ACC_CONF);
    data = data & 0xf0;
    data = data | (uint8_t)odr;

    write8(ACC, BMI088_ACC_CONF, data);
}

// 🎛️ 設定加速度計內部濾波頻寬 (ACC_CONF 高4位)，跟 ODR (低4位) 各自獨立，
// 寫入前先讀出現有值、只改高4位、保留低4位不動，避免意外把 ODR 改掉。
void BMI088::setAccBandwidth(acc_bwp_type_t bwp) {
    uint8_t data = read8(ACC, BMI088_ACC_CONF);
    data = data & 0x0f;
    data = data | ((uint8_t)bwp << 4);
    write8(ACC, BMI088_ACC_CONF, data);
}

void BMI088::setGyroScaleRange(gyro_scale_type_t range) {
    if (range == RANGE_2000) {
        gyroRange = 2000;
    } else if (range == RANGE_1000) {
        gyroRange = 1000;
    } else if (range == RANGE_500) {
        gyroRange = 500;
    } else if (range == RANGE_250) {
        gyroRange = 250;
    } else if (range == RANGE_125) {
        gyroRange = 125;
    }

    write8(GYRO, BMI088_GYRO_RANGE, (uint8_t)range);
}

void BMI088::setGyroOutputDataRate(gyro_odr_type_t odr) {
    write8(GYRO, BMI088_GYRO_BAND_WIDTH, (uint8_t)odr);
}

// ====================================================================
// 區塊讀取 (建議飛控主迴圈使用)：回傳 true/false 代表本次讀取是否可信。
// 失敗時 *x/*y/*z 回填快取的「上一筆有效值」，而不是 0，
// 避免 Mahony 濾波器瞬間收到零向量造成姿態跳變、或加速度正規化時除以零。
// ====================================================================
bool BMI088::getAcceleration(float* x, float* y, float* z) {
    uint8_t buf[6] = {0};
    bool ok = read(ACC, BMI088_ACC_X_LSB, buf, 6);

    if (ok) {
        int16_t rawX = (int16_t)(buf[0] | (buf[1] << 8));
        int16_t rawY = (int16_t)(buf[2] | (buf[3] << 8));
        int16_t rawZ = (int16_t)(buf[4] | (buf[5] << 8));

        // 單位轉換公式：(mg 原始值) * 0.00980665 = m/s^2
        _lastAx = (accRange * (float)rawX / 32768.0f) * 0.00980665f;
        _lastAy = (accRange * (float)rawY / 32768.0f) * 0.00980665f;
        _lastAz = (accRange * (float)rawZ / 32768.0f) * 0.00980665f;
    }

    *x = _lastAx;
    *y = _lastAy;
    *z = _lastAz;
    return ok;
}

bool BMI088::getGyroscope(float* x, float* y, float* z) {
    uint8_t buf[6] = {0};
    bool ok = read(GYRO, BMI088_GYRO_RATE_X_LSB, buf, 6);

    if (ok) {
        int16_t rawX = (int16_t)(buf[0] | (buf[1] << 8));
        int16_t rawY = (int16_t)(buf[2] | (buf[3] << 8));
        int16_t rawZ = (int16_t)(buf[4] | (buf[5] << 8));

        _lastGx = gyroRange * (float)rawX / 32768.0f;
        _lastGy = gyroRange * (float)rawY / 32768.0f;
        _lastGz = gyroRange * (float)rawZ / 32768.0f;
    }

    *x = _lastGx;
    *y = _lastGy;
    *z = _lastGz;
    return ok;
}

// ---- 單軸相容介面：內部一律走區塊讀取 + 保護機制 ----
float BMI088::getAccelerationX(void) { float x, y, z; getAcceleration(&x, &y, &z); return x; }
float BMI088::getAccelerationY(void) { float x, y, z; getAcceleration(&x, &y, &z); return y; }
float BMI088::getAccelerationZ(void) { float x, y, z; getAcceleration(&x, &y, &z); return z; }

float BMI088::getGyroscopeX(void) { float x, y, z; getGyroscope(&x, &y, &z); return x; }
float BMI088::getGyroscopeY(void) { float x, y, z; getGyroscope(&x, &y, &z); return y; }
float BMI088::getGyroscopeZ(void) { float x, y, z; getGyroscope(&x, &y, &z); return z; }

int16_t BMI088::getTemperature(void) {
    uint16_t data = 0;

    data = read16Be(ACC, BMI088_ACC_TEMP_MSB);
    data = data >> 5;

    if (data > 1023) {
        data = data - 2048;
    }

    return (int16_t)(data / 8 + 23);
}

void BMI088::write8(device_type_t dev, uint8_t reg, uint8_t val) {
    uint8_t addr = (dev) ? devAddrGyro : devAddrAcc;

    _wire->beginTransmission(addr);
    _wire->write(reg);
    _wire->write(val);
    uint8_t txErr = _wire->endTransmission();

    noteI2cResult(txErr == 0);
}

uint8_t BMI088::read8(device_type_t dev, uint8_t reg) {
    uint8_t addr = (dev) ? devAddrGyro : devAddrAcc;
    uint8_t data = 0;

    _wire->beginTransmission(addr);
    _wire->write(reg);
    uint8_t txErr = _wire->endTransmission(false); // repeated start

    uint8_t got = _wire->requestFrom(addr, (uint8_t)1);
    if (got == 1 && _wire->available()) {
        data = _wire->read();
    }

    noteI2cResult(txErr == 0 && got == 1);
    return data;
}

uint16_t BMI088::read16(device_type_t dev, uint8_t reg) {
    uint8_t addr = (dev) ? devAddrGyro : devAddrAcc;
    uint16_t msb = 0, lsb = 0;

    _wire->beginTransmission(addr);
    _wire->write(reg);
    uint8_t txErr = _wire->endTransmission(false);

    uint8_t got = _wire->requestFrom(addr, (uint8_t)2);
    if (got == 2 && _wire->available() >= 2) {
        lsb = _wire->read();
        msb = _wire->read();
    }

    noteI2cResult(txErr == 0 && got == 2);
    return (lsb | (msb << 8));
}

uint16_t BMI088::read16Be(device_type_t dev, uint8_t reg) {
    uint8_t addr = (dev) ? devAddrGyro : devAddrAcc;
    uint16_t msb = 0, lsb = 0;

    _wire->beginTransmission(addr);
    _wire->write(reg);
    uint8_t txErr = _wire->endTransmission(false);

    uint8_t got = _wire->requestFrom(addr, (uint8_t)2);
    if (got == 2 && _wire->available() >= 2) {
        msb = _wire->read();
        lsb = _wire->read();
    }

    noteI2cResult(txErr == 0 && got == 2);
    return (lsb | (msb << 8));
}

uint32_t BMI088::read24(device_type_t dev, uint8_t reg) {
    uint8_t addr = (dev) ? devAddrGyro : devAddrAcc;
    uint32_t hsb = 0, msb = 0, lsb = 0;

    _wire->beginTransmission(addr);
    _wire->write(reg);
    uint8_t txErr = _wire->endTransmission(false);

    uint8_t got = _wire->requestFrom(addr, (uint8_t)3);
    if (got == 3 && _wire->available() >= 3) {
        lsb = _wire->read();
        msb = _wire->read();
        hsb = _wire->read();
    }

    noteI2cResult(txErr == 0 && got == 3);
    return (lsb | (msb << 8) | (hsb << 16));
}

// ====================================================================
// 通用區塊讀取：回傳 true/false 代表本次交易是否成功。
//   - endTransmission(false) 使用 repeated start 維持與從機的連續交易
//   - 若實際收到的 byte 數 (got) 少於預期 len，剩餘欄位填 0，
//     並回傳 false，交由 noteI2cResult() 統一計入失敗次數 /
//     判斷是否觸發 Layer2 bus recovery
// ====================================================================
bool BMI088::read(device_type_t dev, uint8_t reg, uint8_t* buf, uint16_t len) {
    uint8_t addr = (dev) ? devAddrGyro : devAddrAcc;

    _wire->beginTransmission(addr);
    _wire->write(reg);
    uint8_t txErr = _wire->endTransmission(false);

    uint8_t got = _wire->requestFrom(addr, len);
    for (uint16_t i = 0; i < len; i++) {
        buf[i] = (i < got && _wire->available()) ? _wire->read() : 0;
    }

    bool ok = (txErr == 0) && (got == len);
    noteI2cResult(ok);
    return ok;
}
