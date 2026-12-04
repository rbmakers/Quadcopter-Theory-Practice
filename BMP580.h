/*
 * BMP580.h — Bosch BMP580 氣壓/溫度感測器驅動程式 (RP2354A / Arduino-Pico)
 *
 * 硬體接線 (本專案固定接法):
 *   SDA1 -> GPIO18   (RP2040/RP2350: GPIO % 4 == 2  => I2C1 SDA)
 *   SCL1 -> GPIO19   (RP2040/RP2350: GPIO % 4 == 3  => I2C1 SCL)
 *   INT  -> GPIO17   (資料就緒中斷腳, push-pull, active-high, pulsed)
 *   SDO  -> GND      (=> I2C 位址固定為 0x46)
 *
 * 暫存器位址、上電/省電模式切換流程、原始值換算公式，
 * 均逐一比對 Bosch 官方 BMP5_SensorAPI 原始碼確認：
 *   https://github.com/boschsensortec/BMP5_SensorAPI
 *   - bmp5_defs.h : 暫存器位址表 / bit 欄位 / 常數
 *   - bmp5.c      : bmp5_init() / bmp5_set_osr_odr_press_config() /
 *                   bmp5_set_power_mode() / bmp5_get_sensor_data()
 *
 * 重點觀念（與 BMP280/BMP388 系列不同）：
 *   BMP580 內部已完成線性化與溫度補償，PRESS_DATA / TEMP_DATA
 *   暫存器讀出來的 24-bit 值可以「直接」用固定除數換算成物理量，
 *   不需要再讀 NVM 校正係數表、也不需要做多項式補償計算：
 *       temperature[°C] = raw_t(24-bit, 二補數) / 65536.0
 *       pressure[Pa]    = raw_p(24-bit, 無號)   / 64.0
 */

#ifndef BMP580_H
#define BMP580_H

#include <Arduino.h>
#include <Wire.h>

class BMP580 {
public:
    // ---- 對外常數：Oversampling ----
    enum OSR : uint8_t {
        OSR_1X   = 0x00,
        OSR_2X   = 0x01,
        OSR_4X   = 0x02,
        OSR_8X   = 0x03,
        OSR_16X  = 0x04,
        OSR_32X  = 0x05,
        OSR_64X  = 0x06,
        OSR_128X = 0x07
    };

    // ---- 對外常數：Output Data Rate（節錄常用幾檔，完整表見 datasheet）----
    enum ODR : uint8_t {
        ODR_240HZ  = 0x00,
        ODR_100HZ  = 0x0A,   // 100.2 Hz
        ODR_50HZ   = 0x0F,
        ODR_25HZ   = 0x14,
        ODR_10HZ   = 0x17,
        ODR_1HZ    = 0x1C
    };

    // ---- 對外常數：IIR 濾波係數 ----
    enum IIR : uint8_t {
        IIR_BYPASS   = 0x00,
        IIR_COEFF_1  = 0x01,
        IIR_COEFF_3  = 0x02,
        IIR_COEFF_7  = 0x03,
        IIR_COEFF_15 = 0x04,
        IIR_COEFF_31 = 0x05,
        IIR_COEFF_63 = 0x06,
        IIR_COEFF_127= 0x07
    };

    // intPin 可傳 -1 表示不使用 INT 腳（純輪詢 I2C 狀態暫存器）
    BMP580(TwoWire &wire = Wire1, uint8_t i2cAddr = 0x46, int8_t intPin = 17);

    // 初始化：軟重置 -> 檢查 CHIP_ID -> 設定 OSR/ODR/IIR -> 進入 CONTINUOUS 模式
    bool begin(uint8_t osrTemp = OSR_1X,
               uint8_t osrPress = OSR_8X,
               uint8_t odr = ODR_50HZ,
               uint8_t iirPress = IIR_COEFF_3,
               uint8_t iirTemp = IIR_COEFF_1);

    bool softReset();
    uint8_t readChipId();

    // 讀 INT_STATUS(0x27) bit0，資料就緒回傳 true（同時會清除該中斷狀態位元）
    bool dataReady();

    // 若使用硬體 INT 腳，可直接讀腳位電位判斷 (pulsed, active-high)
    bool intPinAsserted() const;

    // 讀取原始 24-bit 值（溫度已做二補數符號延伸，氣壓為無號）
    bool readRaw(int32_t &rawTemp, uint32_t &rawPress);

    // 讀取換算後物理量：溫度(°C)、氣壓(Pa)
    bool readData(float &tempC, float &pressPa);

    int8_t getIntPin() const { return _intPin; }

private:
    TwoWire &_wire;
    uint8_t  _addr;
    int8_t   _intPin;

    bool writeReg(uint8_t reg, uint8_t val);
    bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len);

    // 依 bmp5_set_power_mode() 邏輯：由 DEEP_STANDBY 切到目標模式，
    // 必須先經過 STANDBY 再進入 NORMAL/FORCED/CONTINUOUS。
    bool enterStandbyDisableDeep(uint8_t odr);
    bool enterContinuous(uint8_t odr);
};

#endif // BMP580_H
