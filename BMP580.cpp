/*
 * BMP580.cpp — 對應 BMP580.h
 * 暫存器位址與流程均比對 Bosch 官方 BMP5_SensorAPI (bmp5_defs.h / bmp5.c) 確認。
 */

#include "BMP580.h"

// ------------------------------------------------------------------
// 暫存器位址 (取自 bmp5_defs.h)
// ------------------------------------------------------------------
static constexpr uint8_t REG_CHIP_ID        = 0x01;
static constexpr uint8_t REG_REV_ID         = 0x02;
static constexpr uint8_t REG_CHIP_STATUS    = 0x11;
static constexpr uint8_t REG_INT_CONFIG     = 0x14;
static constexpr uint8_t REG_INT_SOURCE     = 0x15;
static constexpr uint8_t REG_TEMP_DATA_XLSB = 0x1D; // 0x1D,0x1E,0x1F
static constexpr uint8_t REG_PRESS_DATA_XLSB= 0x20; // 0x20,0x21,0x22
static constexpr uint8_t REG_INT_STATUS     = 0x27;
static constexpr uint8_t REG_STATUS         = 0x28;
static constexpr uint8_t REG_DSP_CONFIG     = 0x30;
static constexpr uint8_t REG_DSP_IIR        = 0x31;
static constexpr uint8_t REG_OSR_CONFIG     = 0x36;
static constexpr uint8_t REG_ODR_CONFIG     = 0x37;
static constexpr uint8_t REG_OSR_EFF        = 0x38;
static constexpr uint8_t REG_CMD            = 0x7E;

static constexpr uint8_t CHIP_ID_BMP580_581 = 0x50;
static constexpr uint8_t CHIP_ID_BMP585     = 0x51;

static constexpr uint8_t SOFT_RESET_CMD     = 0xB6;

static constexpr uint8_t INT_ASSERTED_DRDY               = 0x01;
static constexpr uint8_t INT_ASSERTED_POR_SOFTRESET_DONE = 0x10;

// ODR_CONFIG (0x37) bit 欄位
static constexpr uint8_t POWERMODE_MSK   = 0x03; // bit1:0
static constexpr uint8_t ODR_MSK         = 0x7C; // bit6:2
static constexpr uint8_t ODR_POS         = 2;
static constexpr uint8_t DEEP_DISABLE_MSK= 0x80; // bit7 (1=禁用deep-standby)

enum PowerMode : uint8_t {
    PM_STANDBY    = 0,
    PM_NORMAL     = 1,
    PM_FORCED     = 2,
    PM_CONTINUOUS = 3
};

// OSR_CONFIG (0x36) bit 欄位
static constexpr uint8_t TEMP_OS_MSK  = 0x07; // bit2:0
static constexpr uint8_t PRESS_OS_MSK = 0x38; // bit5:3
static constexpr uint8_t PRESS_OS_POS = 3;
static constexpr uint8_t PRESS_EN_MSK = 0x40; // bit6
static constexpr uint8_t PRESS_EN_POS = 6;

// DSP_IIR (0x31) bit 欄位
static constexpr uint8_t IIR_TEMP_MSK  = 0x07; // bit2:0
static constexpr uint8_t IIR_PRESS_MSK = 0x38; // bit5:3
static constexpr uint8_t IIR_PRESS_POS = 3;

// INT_CONFIG (0x14) bit 欄位
static constexpr uint8_t INT_MODE_MSK = 0x01; // 0=pulsed,1=latched
static constexpr uint8_t INT_POL_MSK  = 0x02; // bit1, 0=active-low,1=active-high
static constexpr uint8_t INT_POL_POS  = 1;
static constexpr uint8_t INT_OD_MSK   = 0x04; // bit2, 0=push-pull,1=open-drain
static constexpr uint8_t INT_OD_POS   = 2;
static constexpr uint8_t INT_EN_MSK   = 0x08; // bit3, 中斷腳總開關
static constexpr uint8_t INT_EN_POS   = 3;

// INT_SOURCE (0x15) bit 欄位
static constexpr uint8_t INT_DRDY_EN_MSK = 0x01;

// ------------------------------------------------------------------

BMP580::BMP580(TwoWire &wire, uint8_t i2cAddr, int8_t intPin)
    : _wire(wire), _addr(i2cAddr), _intPin(intPin) {}

bool BMP580::writeReg(uint8_t reg, uint8_t val) {
    _wire.beginTransmission(_addr);
    _wire.write(reg);
    _wire.write(val);
    return (_wire.endTransmission() == 0);
}

bool BMP580::readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
    _wire.beginTransmission(_addr);
    _wire.write(reg);
    if (_wire.endTransmission(false) != 0) {   // repeated-start，保持匯流排
        return false;
    }
    uint8_t n = _wire.requestFrom(_addr, len);
    if (n != len) return false;
    for (uint8_t i = 0; i < len; i++) buf[i] = _wire.read();
    return true;
}

uint8_t BMP580::readChipId() {
    uint8_t id = 0;
    readRegs(REG_CHIP_ID, &id, 1);
    return id;
}

bool BMP580::softReset() {
    if (!writeReg(REG_CMD, SOFT_RESET_CMD)) return false;
    delayMicroseconds(2000); // datasheet: soft-reset 執行約需 2ms

    uint8_t st = 0;
    if (!readRegs(REG_INT_STATUS, &st, 1)) return false;
    return (st & INT_ASSERTED_POR_SOFTRESET_DONE) != 0;
}

bool BMP580::enterStandbyDisableDeep(uint8_t odr) {
    // 開機預設為 DEEP_STANDBY。依 bmp5_set_power_mode() 邏輯：
    // 切到 STANDBY 的同時把 DEEP_DISABLE 設 1，才能之後把 ODR 設到 >5Hz。
    uint8_t reg = 0;
    reg |= DEEP_DISABLE_MSK;                       // bit7 = 1 (deep-standby 停用)
    reg |= (PM_STANDBY & POWERMODE_MSK);           // bit1:0 = 00 (standby)
    reg |= ((odr << ODR_POS) & ODR_MSK);           // bit6:2 = odr code
    if (!writeReg(REG_ODR_CONFIG, reg)) return false;
    delayMicroseconds(2500); // t_standby，讓感測器完成模式轉換
    return true;
}

bool BMP580::enterContinuous(uint8_t odr) {
    uint8_t reg = 0;
    reg |= DEEP_DISABLE_MSK;
    reg |= (PM_CONTINUOUS & POWERMODE_MSK);
    reg |= ((odr << ODR_POS) & ODR_MSK);
    return writeReg(REG_ODR_CONFIG, reg);
}

bool BMP580::begin(uint8_t osrTemp, uint8_t osrPress, uint8_t odr,
                    uint8_t iirPress, uint8_t iirTemp) {
    _wire.begin();

    if (!softReset()) return false;

    uint8_t id = readChipId();
    if (id != CHIP_ID_BMP580_581 && id != CHIP_ID_BMP585) {
        return false; // CHIP_ID 對不上，接線或位址有誤
    }

    if (_intPin >= 0) {
        pinMode(_intPin, INPUT);
    }

    // --- 先進入 STANDBY 並停用 deep-standby，OSR/IIR 只能在此模式下設定 ---
    if (!enterStandbyDisableDeep(odr)) return false;

    // --- OSR_CONFIG (0x36): 溫度/氣壓過採樣倍率 + 氣壓致能 ---
    uint8_t osrReg = 0;
    osrReg |= (osrTemp & TEMP_OS_MSK);
    osrReg |= ((osrPress << PRESS_OS_POS) & PRESS_OS_MSK);
    osrReg |= (1 << PRESS_EN_POS) & PRESS_EN_MSK;   // 致能氣壓量測
    if (!writeReg(REG_OSR_CONFIG, osrReg)) return false;

    // --- DSP_IIR (0x31): IIR 濾波係數 ---
    uint8_t iirReg = 0;
    iirReg |= (iirTemp & IIR_TEMP_MSK);
    iirReg |= ((iirPress << IIR_PRESS_POS) & IIR_PRESS_MSK);
    if (!writeReg(REG_DSP_IIR, iirReg)) return false;

    // --- INT_SOURCE (0x15): 只啟用 data-ready 中斷來源 ---
    if (!writeReg(REG_INT_SOURCE, INT_DRDY_EN_MSK)) return false;

    // --- INT_CONFIG (0x14): latched, active-high, push-pull, 致能中斷腳 ---
    // 用 latched 而非 pulsed：若上層應用是用 digitalRead(INT_PIN) 在高頻
    // (例如 1kHz) 主迴圈輪詢中斷腳，pulsed 模式的脈衝寬度很短，兩次輪詢
    // 之間可能剛好把脈衝漏掉；latched 模式會讓 INT 腳一直維持 asserted，
    // 直到讀取 INT_STATUS(0x27) 才清除閂鎖，因此輪詢頻率只要 >= ODR 就
    // 保證不漏接 data-ready 事件。dataReady() 內部就是讀 INT_STATUS，
    // 同時兼具「確認事件」與「清除閂鎖」兩個目的。
    uint8_t intCfg = 0;
    intCfg |= INT_MODE_MSK;                          // bit0=1 -> latched
    intCfg |= (1 << INT_POL_POS) & INT_POL_MSK;      // active-high
    intCfg |= 0;                                     // push-pull
    intCfg |= (1 << INT_EN_POS) & INT_EN_MSK;         // 致能 INT 腳輸出
    if (!writeReg(REG_INT_CONFIG, intCfg)) return false;

    // --- 最後切換到 CONTINUOUS 連續量測模式 ---
    if (!enterContinuous(odr)) return false;

    return true;
}

bool BMP580::dataReady() {
    uint8_t st = 0;
    if (!readRegs(REG_INT_STATUS, &st, 1)) return false;
    return (st & INT_ASSERTED_DRDY) != 0;
}

bool BMP580::intPinAsserted() const {
    if (_intPin < 0) return false;
    return digitalRead(_intPin) == HIGH; // active-high, pulsed
}

bool BMP580::readRaw(int32_t &rawTemp, uint32_t &rawPress) {
    uint8_t buf[6];
    // 一次燒錄式讀取 TEMP_DATA(3B) + PRESS_DATA(3B)，位址連續 0x1D~0x22
    if (!readRegs(REG_TEMP_DATA_XLSB, buf, 6)) return false;

    // 溫度: 24-bit 二補數，符號延伸方式與官方 bmp5.c 完全一致
    uint32_t tCombined = ((uint32_t)buf[2] << 16) | ((uint32_t)buf[1] << 8) | buf[0];
    rawTemp = (int32_t)(tCombined << 8) >> 8;

    // 氣壓: 24-bit 無號
    rawPress = ((uint32_t)buf[5] << 16) | ((uint32_t)buf[4] << 8) | buf[3];

    return true;
}

bool BMP580::readData(float &tempC, float &pressPa) {
    int32_t rawT;
    uint32_t rawP;
    if (!readRaw(rawT, rawP)) return false;

    // 換算公式取自官方 bmp5_get_sensor_data():
    //   temperature = raw_data_t / 65536.0   (2^16)
    //   pressure    = raw_data_p / 64.0      (2^6)
    tempC  = (float)rawT / 65536.0f;
    pressPa = (float)rawP / 64.0f;
    return true;
}
