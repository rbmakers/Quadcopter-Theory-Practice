// AW1 experimental anti-windup update; see README_AW1.txt.
// ====================================================================
//  CURIO4.ino — CURIO3 基礎上新增「氣壓定高」控制模式
//  高性能雙環串接 (Angle外環 200Hz + Rate內環 1000Hz) 飛行控制韌體
//        + I2C 匯流排四層防護 (Layer1 逾時 / Layer2 Bus Recovery /
//          Layer3 感測器健康監控 / Layer4 硬體 Watchdog)
//        + YAW Heading-Hold 外環 + Rate 內環雙環控制 (抑制起飛自旋轉)
//        + Feedforward (減少搖桿遲滯感)
//        + Yaw 獨立 TPA (避免飛速加快時 Yaw 被跟著衰減)
//        + 二階 Biquad 低通濾波 (取代原本一階 IIR，濾波效果更好)
//  🆕 CURIO4 新增：
//        + BMP580 氣壓計 (I2C1, SDA=18/SCL=19/INT=17/SDO=GND) 驅動整合
//        + 高度/垂直速度互補濾波估測 (氣壓計 + Mahony姿態旋轉後的
//          垂直加速度融合，見 altitude.h/altitude.cpp)
//        + Throttle 搖桿改為「動作觸發式垂直速度」控制：搖桿停止移動
//          (不要求停在中點) 就鎖定當下高度，明顯移動才給爬升/下降速度
//          (2026-08 三版設計，沿革見 altitude.h 檔頭說明)
//        + 獨立於 Angle/Rate 姿態雙環之外的「位置P→速度PID」串級定高
//          控制器 (架構理由見 altitude.h 檔頭說明)
//        + CH_HOVER(AUX4) 重新定義為「定高模式啟用開關」：ON=氣壓定高，
//          OFF=退回原本手動油門直接映射 (保留飛控驗證期間的安全後路)
//  硬體平台：CURIO (RP2350 / RP2354A)
// ====================================================================

#include <Arduino.h>
#include <Wire.h>
#include "BMI088.h"
#include "BMP580.h"
#include "elrs.h"
#include "mahony.h"
#include "altitude.h"

// 映射接收機中的 AUX4 (CH8) 通道。
// 🌡️ CURIO4：語意由「懸停命令」改為「氣壓定高模式啟用開關」，
// 詳見 loop() 內 run_outer 區塊的 altHoldEnabled 判斷。
// 🛠️ 修正 (2026-08)：原本借用 CH_AUTOTUNE (CH6/AUX2/SB)，但 SB 是
// 3-position 開關，中間檔位 (實測 1503us) 太接近 >1500 判斷門檻，
// 切換有模糊地帶。改用 CH_AUX4 (CH8/AUX4)，對應 LiteRadio4 的 SD
// (2-position)，兩個檔位遠離門檻，判斷乾淨、不會抖動。
#ifndef CH_HOVER
#define CH_HOVER CH_AUX4  // 對應 elrs.h 的 CH_AUX4 (CRSF CH8 / AUX4)
#endif

// ==========================================
// 📐 結構體定義：單軸雙環 PID 狀態
// ==========================================
struct PIDAxisState {
    float target_angle = 0.0f;
    float target_rate = 0.0f;
    float prev_target_angle = 0.0f; // 🚀 供 Feedforward 使用：上一次外環 tick 的 target_angle
    float err_prev_angle = 0.0f;
    float err_prev_rate = 0.0f;
    float int_angle = 0.0f;
    float int_rate = 0.0f;

    // PID 增益參數
    float pid_p_angle = 0.0f;
    float pid_i_angle = 0.0f;
    float pid_d_angle = 0.0f;
    float pid_ff_angle = 0.0f; // 🚀 Feedforward 增益：對「搖桿移動速度」的直接前饋

    float pid_p_rate  = 0.0f; 
    float pid_i_rate  = 0.0f;
    float pid_d_rate  = 0.0f;
};

// 宣告三軸獨立的控制狀態 (Yaw 這次改用同一套結構，見下方 computeYawOutput 說明)
PIDAxisState roll_axis;
PIDAxisState pitch_axis;
PIDAxisState yaw_axis;

// 🌀 Yaw 虛擬航向角：純陀螺積分而來 (BMI088 沒有磁力計，無法取得絕對航向)，
// 只用來做短中期的 Heading-Hold 鎖定，長期會有零偏造成的緩慢漂移。
float yaw_heading_deg = 0.0f;

// ==========================================
// 🛠️ 硬體接腳與安全常量定義
// ==========================================
#define M1_PIN              0   // 右前馬達 (CW)
#define M2_PIN              11  // 右後馬達 (CCW)
#define M3_PIN              14  // 左後馬達 (CW)
#define M4_PIN              28  // 左前馬達 (CCW)

#define LED_C               8   // 紅色 LED (GPIO 24，無衝突，作為系統狀態與解除鎖定指示)

#define MOTOR_IDLE_PWM      20  // 最低怠速運轉 (計數器週期為 216)
#define MOTOR_MAX_LIMIT     200 // 馬達最高功率上限輸出防護
static_assert(ALT_OUTPUT_MIN_PWM == MOTOR_IDLE_PWM, "Altitude min mismatch");
static_assert(ALT_OUTPUT_MAX_PWM == MOTOR_MAX_LIMIT, "Altitude max mismatch");

#define STICK_DEADBAND_US   15  // 遙控器中點死區 (微秒)
#define FAILSAFE_TIMEOUT_MS 350 // ELRS 訊號失聯超時硬限制
#define SEVERE_TILT_CUTOFF_DEG 45.0f // 終極傾斜安全保護角度 (度)

// ==========================================
// 🌀 YAW Heading-Hold 相關常量
// ==========================================
#define YAW_MAX_RATE_DPS         120.0f // 搖桿打滿時的最大 yaw 角速度指令 (deg/s)
// 遲滯死區：進入 Hold 模式的門檻較窄、離開 Hold 模式的門檻較寬，
// 避免搖桿剛好停在單一門檻附近時，在 Hold/Rate 兩種模式間高頻切換。
#define YAW_HOLD_ENTER_DEADBAND_US   15
#define YAW_HOLD_EXIT_DEADBAND_US    35
#define YAW_HOLD_CORRECTION_LIMIT_DPS 60.0f // Heading-Hold 外環修正量上限

// ==========================================
// 🛡️ I2C 匯流排四層防護 相關常量
// ==========================================
#define IMU_SDA_PIN          20   // 對應 Wire.setSDA(20)
#define IMU_SCL_PIN          25   // 對應 Wire.setSCL(25)
#define I2C_TRANSACTION_TIMEOUT_MS 20   // Layer1: 單筆 I2C 交易逾時上限
#define I2C_FAIL_THRESHOLD          3   // Layer2: 連續失敗幾次才觸發 Bus Recovery
#define IMU_STALE_TIMEOUT_MS      100   // Layer3: 超過此時間沒有新資料視為感測器故障
#define WDT_TIMEOUT_MS             500  // Layer4: 硬體 Watchdog 逾時 (ms)

// ==========================================
// 🌡️ BMP580 氣壓計接腳 (I2C1，跟 BMI088 的 I2C0 完全獨立的匯流排)
// ==========================================
#define BARO_SDA_PIN         18   // GPIO18 (GPIO%4==2 -> I2C1 SDA)
#define BARO_SCL_PIN         19   // GPIO19 (GPIO%4==3 -> I2C1 SCL)
#define BARO_INT_PIN         17   // Data-ready 中斷腳 (latched, active-high)
#define BARO_I2C_ADDR        0x46 // SDO 接地

// ==========================================
// 🎛️ IMU 一階 IIR 低通濾波 相關常量
// ==========================================
// 拔槳測試/雲台上沒有真實氣動震動，看不出這個問題；裝槳實際飛行後，
// 馬達震動會直接混進 D 項放大，餵進 PID 前先做一階濾波才能濾掉。
// fc 越低濾得越乾淨但相位延遲越大，90Hz 是常見起始值，可依實際
// 抖動情況微調 (若抖動仍明顯可以先降到 60~70Hz 觀察)。
#define IMU_LPF_CUTOFF_HZ         90.0f

// ==========================================
// 🎚️ 油門增益排程 (Throttle PID Attenuation, TPA) 相關常量
// ==========================================
// 等效被控增益 K 正比於 (motor_base - MOTOR_IDLE_PWM)，不是常數。固定 Kp
// 在低油門時反應偏弱 (需要推到底才有感覺)，在高油門時迴路增益被放大、
// 容易衝過穩定邊界造成發散翻覆。這裡讓 Rate 內環的 P/D 隨油門反向縮放，
// 抵銷 K 本身隨油門上升的效應，讓迴路增益在整個油門範圍內大致一致。
//
// TPA_REFERENCE_MOTOR_BASE：🌡️ CURIO4 更新 — 定高模式啟用後，motor_base
// 不再是搖桿直接映射的寬範圍值，而是圍繞 ALT_HOVER_MOTOR_BASE (見
// altitude.h) 上下微調的懸停推力，操作點大幅改變，因此把 TPA 基準
// 一併對齊到同一個懸停點，維持「gainScale=1.0 落在實際飛行操作點」
// 這個設計意圖。若之後手動模式 (CH_HOVER=OFF) 測出更準的懸停 PWM，
// AW1: TPA 固定90；ALT_HOVER_MOTOR_BASE 是獨立前饋參數，不跟著調整。
#define TPA_REFERENCE_MOTOR_BASE   90.0f
#define TPA_MIN_SCALE               0.4f  // 高油門時最多衰減到 40%，避免完全失去權限
#define TPA_MAX_SCALE               2.0f  // 低油門時最多放大到 200%，避免怠速附近雜訊被過度放大

// 🌀 YAW 獨立的 TPA 參數：Roll/Pitch 的翻覆問題是高油門迴路增益暴衝，但 Yaw
// 目前沒有回報過高油門不穩定，反而希望飛速加快 (油門升高) 時仍保持乾脆，
// 所以給 Yaw 一組獨立、範圍窄很多、幾乎貼近 1.0 的縮放曲線，不跟著 Roll/Pitch
// 一起大幅衰減。之後如果高油門真的出現 Yaw 不穩，再把這個範圍拉寬即可。
#define YAW_TPA_REFERENCE_MOTOR_BASE 150.0f
#define YAW_TPA_MIN_SCALE              0.8f
#define YAW_TPA_MAX_SCALE              1.5f

// 🚀 Feedforward 限幅：避免搖桿被瞬間打滿時，前饋項算出一個過大的瞬間尖峰
#define FEEDFORWARD_LIMIT_DPS       80.0f

// ==========================================
// 🎛️ 二階 IIR (Biquad) 低通濾波 相關常量
// ==========================================
// 取代原本的一階濾波器。取樣頻率固定為內環頻率 1000Hz (濾波器套用在
// 1kHz 更新的感測器訊號上，跟 200Hz 外環頻率無關)。同樣截止頻率下，
// 二階濾波器衰減斜率是一階的兩倍 (-12dB/oct vs -6dB/oct)，雜訊抑制力
// 更強、相位延遲增加得比想像中少。Q=0.7071 對應 Butterworth 響應
// (通帶最平坦、截止頻率附近不會有共振峰值)。
#define IMU_BIQUAD_SAMPLE_RATE_HZ 1000.0f
#define IMU_BIQUAD_Q               0.7071f

// ==========================================
// 🌡️ BMI088 校準前穩定時間 相關常量
// ==========================================
// BMI088 上電/切換量程後，內部振盪器與類比電路需要時間穩定，且晶片本身
// 開機初期會有自體發熱 (self-heating) 造成的零點緩慢漂移，太早開始校準
// 平均，算出來的偏移量會不準。這裡拉長「校準前穩定等待」與「校準取樣
// 總時長」兩段時間，讓平均值更可信。
#define IMU_WARMUP_MS       2000  // imu.initialize() 之後，開始取樣校準前的穩定等待時間
#define CALIB_SAMPLES        1000  // 校準取樣次數 (配合下面 CALIB_SAMPLE_INTERVAL_MS，
                                    // 1000 次 × 2ms ≈ 2 秒總取樣時間，比原本 500 次/1 秒更穩)
#define CALIB_SAMPLE_INTERVAL_MS 2

// ==========================================
// 🎯 馬達混控自動權重學習 (Auto Motor Mixer Weighting)
// ==========================================
// 目的：補償馬達品質不均/重心偏移造成的系統性推力差異，不需要頻繁重調
// PID。只在「搖桿置中、確實在飛、姿態正常」時才評估與更新，用 Rate 內環
// 積分項的慢速低通估計值當作不平衡程度的量化訊號 (比直接看加速度計原始
// 值更乾淨，因為積分本來就是設計來吸收這種持續性穩態偏差的機制)。
#define TRIM_LEARNING_ENABLED         true
#define TRIM_STICK_DEADBAND_US          20   // 搖桿視為置中的容許範圍 (微秒)
#define TRIM_MIN_CENTERED_MS          3000   // 搖桿需連續置中這麼久，才開始評估是否更新
#define TRIM_MIN_MOTOR_BASE             50   // motor_base 需高於此值，代表真的在飛，不是地面怠速
#define TRIM_UPDATE_INTERVAL_MS       1000   // 每隔多久評估/更新一次 (刻意放慢，不是每個 tick 都調)
#define TRIM_LEARNING_RATE         0.00002f  // 極小學習率，每次只微調一點點，避免暴衝
#define TRIM_MAX_DEVIATION            0.15f  // trim 允許偏離 1.0 的最大範圍 (±15%)
#define TRIM_BIAS_LPF_TAU_S             2.0f // int_rate 慢速低通估計的時間常數 (秒)

// 全局系統狀態 (使用硬體實際成功位址：ACC=0x18, GYRO=0x69)
BMI088 imu(Wire, BMI088_ACC_ALT_ADDRESS, 0x69);
bool is_armed = false;
float ax_g = 0, ay_g = 0, az_g = 0;
float gx_d = 0, gy_d = 0, gz_d = 0;
// 🎛️ 二階 Biquad 濾波後訊號：PID 回授、Mahony、Yaw 航向積分一律改用這組
float ax_f = 0, ay_f = 0, az_f = 0;
float gx_f = 0, gy_f = 0, gz_f = 0;
float gx_offset = 0, gy_offset = 0, gz_offset = 0;
// 🧭 加速度計水平基準校正偏移量 (原本這個版本沒有做，這次補上)
float ax_offset = 0, ay_offset = 0, az_offset = 0;

// ==========================================
// 🌡️ CURIO4 新增：氣壓定高相關全域狀態
// ==========================================
float target_altitude_cm  = 0.0f;  // 目前 Hold 子模式鎖定的高度參考點 (cm)，僅供除錯顯示用
float alt_motor_base_output = 0.0f; // 定高控制器 (或手動模式) 算出的建議 motor_base
bool  altHoldEnabled       = false; // CH_HOVER(AUX4) 開關狀態：true=氣壓定高，false=手動油門
// 🛠️ 修復 (2026-08)：氣壓計是否本次開機成功初始化/校準。若為 false，
// 代表硬體未接妥或校準失敗，飛控仍必須能正常解鎖飛行 (退回手動油門)，
// 只是無法使用定高模式 —— 絕對不能讓選配的定高子系統變成能否解鎖的
// 硬性門檻 (這正是先前版本「能 Binding 但無法 ARMing」的根因)。
bool  baroAvailable       = false;
// 氣壓計「即時」健康狀態 (baroAvailable && 資料是否新鮮)，每 1kHz tick
// 更新一次；宣告在全域層級是因為除錯輸出區塊跟 1kHz 主控制區塊是各自
// 獨立的 millis() 計時窗口，範圍不重疊，區域變數無法跨過去用。
bool  baroHealthy         = false;

// ==========================================
// 🎛️ Biquad 二階低通濾波器
// ==========================================
// 六個通道共用同一組係數 (Fs/Fc/Q 都一樣)，只有內部狀態變數各自獨立。
float biq_b0 = 0, biq_b1 = 0, biq_b2 = 0, biq_a1 = 0, biq_a2 = 0;

struct BiquadChannelState {
    float z1 = 0.0f, z2 = 0.0f; // Direct Form II Transposed 狀態變數
};
BiquadChannelState biqAx, biqAy, biqAz, biqGx, biqGy, biqGz;

// 計算 Butterworth 二階低通濾波器係數 (RBJ Audio EQ Cookbook 公式)，
// 開機時算一次即可，不需要每個 tick 重算 (避免每 1ms 都算 sin/cos)。
void computeBiquadLPF(float fs, float fc, float Q,
                       float &b0, float &b1, float &b2, float &a1, float &a2) {
    float omega = 2.0f * PI * fc / fs;
    float alpha = sinf(omega) / (2.0f * Q);
    float cosw  = cosf(omega);

    float b0r = (1.0f - cosw) / 2.0f;
    float b1r = 1.0f - cosw;
    float b2r = (1.0f - cosw) / 2.0f;
    float a0r = 1.0f + alpha;
    float a1r = -2.0f * cosw;
    float a2r = 1.0f - alpha;

    b0 = b0r / a0r;
    b1 = b1r / a0r;
    b2 = b2r / a0r;
    a1 = a1r / a0r;
    a2 = a2r / a0r;
}

// Direct Form II Transposed：數值穩定、embedded 常用的 Biquad 實作方式
static inline float applyBiquad(BiquadChannelState &s, float x) {
    float y = biq_b0 * x + s.z1;
    s.z1 = biq_b1 * x - biq_a1 * y + s.z2;
    s.z2 = biq_b2 * x - biq_a2 * y;
    return y;
}

// 🔧 除錯用：記錄最近一次實際寫入 analogWrite() 的四顆馬達 PWM 值，
// 供 100ms 除錯輸出印出，檢查馬達輸出跟搖桿/姿態變化是否一致。
int dbg_m1 = 0, dbg_m2 = 0, dbg_m3 = 0, dbg_m4 = 0;

// ====================================================================
// 🎯 馬達混控自動權重學習：狀態變數
// ====================================================================
float trimM1 = 1.0f, trimM2 = 1.0f, trimM3 = 1.0f, trimM4 = 1.0f;
float trimRollBiasFiltered = 0.0f, trimPitchBiasFiltered = 0.0f;
uint32_t trimStickCenteredSinceMs = 0;
uint32_t trimLastUpdateMs = 0;

// 這兩組符號必須跟混控矩陣裡 output_roll/output_pitch 對 M1~M4 的正負號
// 完全一致 (見 loop() 裡的等比例縮放混控區塊)，這樣不管以後混控符號
// 有沒有調整過，這段學習邏輯都會自動對到正確的方向，不需要手動判斷
// 「該調哪兩顆馬達」。
const float TRIM_SIGN_ROLL[4]  = { -1.0f, +1.0f, +1.0f, -1.0f }; // M1,M2,M3,M4
const float TRIM_SIGN_PITCH[4] = { -1.0f, -1.0f, +1.0f, +1.0f }; // M1,M2,M3,M4

// 每個外環 (200Hz) tick 都呼叫。不管條件成不成立，都持續用慢速低通追蹤
// int_rate 的穩態偏置，這樣一旦搖桿置中條件成立，濾波值已經是穩定可信
// 的估計，不用重新累積。真正的 trim 更新則只在條件成立、且距離上次更新
// 超過 TRIM_UPDATE_INTERVAL_MS 時才觸發。
void updateMotorTrimLearning(float rollIntRate, float pitchIntRate,
                              unsigned long roll_us, unsigned long pitch_us,
                              bool armed, int motorBase, bool severeTilt,
                              float outer_dt) {
    // 慢速低通：alpha = dt/(tau+dt)，用 outer_dt (200Hz, 5ms) 更新
    float alpha = outer_dt / (TRIM_BIAS_LPF_TAU_S + outer_dt);
    trimRollBiasFiltered  += alpha * (rollIntRate  - trimRollBiasFiltered);
    trimPitchBiasFiltered += alpha * (pitchIntRate - trimPitchBiasFiltered);

    if (!TRIM_LEARNING_ENABLED) return;

    uint32_t now = millis();
    bool sticksCentered = (labs((long)roll_us  - 1500) < TRIM_STICK_DEADBAND_US) &&
                          (labs((long)pitch_us - 1500) < TRIM_STICK_DEADBAND_US);

    // 任何一個安全條件不成立，重置「已置中多久」的計時，並直接跳過這次更新
    if (!sticksCentered || !armed || severeTilt || motorBase < TRIM_MIN_MOTOR_BASE) {
        trimStickCenteredSinceMs = 0;
        return;
    }
    if (trimStickCenteredSinceMs == 0) {
        trimStickCenteredSinceMs = now; // 剛開始置中，記錄起始時間
        return;
    }
    if (now - trimStickCenteredSinceMs < TRIM_MIN_CENTERED_MS) return; // 置中時間還不夠久

    if (now - trimLastUpdateMs < TRIM_UPDATE_INTERVAL_MS) return; // 距離上次更新還不夠久
    trimLastUpdateMs = now;

    float *trims[4] = { &trimM1, &trimM2, &trimM3, &trimM4 };
    for (int i = 0; i < 4; i++) {
        *trims[i] += TRIM_LEARNING_RATE * TRIM_SIGN_ROLL[i]  * trimRollBiasFiltered;
        *trims[i] += TRIM_LEARNING_RATE * TRIM_SIGN_PITCH[i] * trimPitchBiasFiltered;
        *trims[i] = constrain(*trims[i], 1.0f - TRIM_MAX_DEVIATION, 1.0f + TRIM_MAX_DEVIATION);
    }

    // 重新正規化，讓四顆的平均值維持在 1.0，避免整組一起往上/下漂移
    // (那樣只是改變整體推力大小，不是在修正相對不平衡)
    float avgTrim = (trimM1 + trimM2 + trimM3 + trimM4) / 4.0f;
    trimM1 /= avgTrim; trimM2 /= avgTrim; trimM3 /= avgTrim; trimM4 /= avgTrim;
}

// ====================================================================
// 🛠️ 輔助硬體重置與初始化函式
// ====================================================================

void forceAllMotorsZero() {
    pinMode(M1_PIN, OUTPUT); digitalWrite(M1_PIN, LOW);
    pinMode(M2_PIN, OUTPUT); digitalWrite(M2_PIN, LOW);
    pinMode(M3_PIN, OUTPUT); digitalWrite(M3_PIN, LOW);
    pinMode(M4_PIN, OUTPUT); digitalWrite(M4_PIN, LOW);
    dbg_m1 = dbg_m2 = dbg_m3 = dbg_m4 = 0;
}

void initMotorPWMPins() {
    pinMode(M1_PIN, OUTPUT);
    pinMode(M2_PIN, OUTPUT);
    pinMode(M3_PIN, OUTPUT);
    pinMode(M4_PIN, OUTPUT);
    analogWriteFreq(50000); 
    analogWriteRange(216); 
    
    analogWrite(M1_PIN, 0);
    analogWrite(M2_PIN, 0);
    analogWrite(M3_PIN, 0);
    analogWrite(M4_PIN, 0);
}

// 初始化兩軸完全獨立的 PID 參數
void initPIDParameters() {
    // ----------------------------------------------------
    // 🔴 ROLL 軸參數 
    // ----------------------------------------------------
    roll_axis.pid_p_angle = 6.0f;
    roll_axis.pid_i_angle = 0.0f;
    roll_axis.pid_d_angle = 0.0f;
    roll_axis.pid_ff_angle = 0.01f;  // 🚀 起始建議值，太大會在搖桿剛開始移動時有明顯「頓一下」的甩動感

    roll_axis.pid_p_rate  = 0.12f;  // 之前雲台測試時你自己調到這個值有感覺變好，這次先對齊
    roll_axis.pid_i_rate  = 0.01f;
    roll_axis.pid_d_rate  = 0.001f;

    // ----------------------------------------------------
    // 🟢 PITCH 軸參數 
    // ----------------------------------------------------
    pitch_axis.pid_p_angle = 6.0f; 
    pitch_axis.pid_i_angle = 0.0f;
    pitch_axis.pid_d_angle = 0.0f;
    pitch_axis.pid_ff_angle = 0.01f; // 🚀 起始建議值，跟 Roll 一致，之後可各自微調

    pitch_axis.pid_p_rate  = 0.12f; 
    pitch_axis.pid_i_rate  = 0.01f;
    pitch_axis.pid_d_rate  = 0.001f;

    // ----------------------------------------------------
    // 🔵 YAW 軸參數 (Heading-Hold 外環 + Rate 內環)
    // ----------------------------------------------------
    // 外環：僅在搖桿回中時介入，把目前虛擬航向拉回鎖定角度，直接對抗
    // CW/CCW 馬達力矩不平衡造成的穩態自旋，比單純加大內環積分反應更快。
    yaw_axis.pid_p_angle = 1.20f;
    yaw_axis.pid_i_angle = 0.00f;
    yaw_axis.pid_d_angle = 0.00f;

    // 內環：比原本只有 P=0.60 / I=0.02 (無D) 明顯加大，並加入小量 D。
    // ⚠️ 這組數字是起始建議值，請依實際自旋殘留量與是否出現高頻震盪微調。
    yaw_axis.pid_p_rate  = 0.70f;
    yaw_axis.pid_i_rate  = 0.05f;
    yaw_axis.pid_d_rate  = 0.0005f;
}

// 陀螺零偏 + 加速度計水平基準校正：改用區塊讀取 (getGyroscope/getAcceleration)
// 一次拿三軸，相較舊版三個單軸函式各自呼叫，I2C 交易次數減少，
// 且會自動走新版四層防護機制 (逾時 / bus recovery / 健康監控)。
// ⚠️ 校準期間機體必須「水平放置且完全靜止」，這是這個簡化校正法的前提假設。
void calibrateSensors() {
    double gx_sum = 0, gy_sum = 0, gz_sum = 0;
    double ax_sum = 0, ay_sum = 0, az_sum = 0;
    // 順便統計平方和，取樣結束後可以算標準差，用來判斷取樣期間機體是否真的穩定靜止
    double gx_sq = 0, gy_sq = 0, gz_sq = 0;
    const int samples = CALIB_SAMPLES;
    int validGyro = 0, validAcc = 0;

    for (int i = 0; i < samples; i++) {
        float gx, gy, gz;
        if (imu.getGyroscope(&gx, &gy, &gz)) {
            gx_sum += gx; gy_sum += gy; gz_sum += gz;
            gx_sq += (double)gx * gx; gy_sq += (double)gy * gy; gz_sq += (double)gz * gz;
            validGyro++;
        }

        float ax, ay, az;
        if (imu.getAcceleration(&ax, &ay, &az)) {
            ax_sum += ax; ay_sum += ay; az_sum += az;
            validAcc++;
        }

        // 每 200 個樣本印一個進度點，讓你知道還在跑、不是卡住
        if (i % 200 == 0) Serial.print(".");

        delay(CALIB_SAMPLE_INTERVAL_MS);
    }
    Serial.println();

    if (validGyro > 0) {
        gx_offset = (float)(gx_sum / validGyro);
        gy_offset = (float)(gy_sum / validGyro);
        gz_offset = (float)(gz_sum / validGyro);
    } else {
        // 理論上不該發生 (前面 isConnection 已檢查過)，保底給 0 偏移
        gx_offset = gy_offset = gz_offset = 0.0f;
    }

    if (validAcc > 0) {
        // X/Y 軸理論值應為 0，Z 軸理論值應為標準重力加速度 9.80665 m/s²
        ax_offset = (float)(ax_sum / validAcc);
        ay_offset = (float)(ay_sum / validAcc);
        az_offset = (float)(az_sum / validAcc) - 9.80665f;
    } else {
        ax_offset = ay_offset = az_offset = 0.0f;
    }

    Serial.print("Gyro calibration valid samples: ");
    Serial.print(validGyro);
    Serial.print(" / ");
    Serial.println(samples);
    Serial.print("Acc  calibration valid samples: ");
    Serial.print(validAcc);
    Serial.print(" / ");
    Serial.println(samples);
    Serial.print("Acc offsets (x,y,z): ");
    Serial.print(ax_offset, 4); Serial.print(", ");
    Serial.print(ay_offset, 4); Serial.print(", ");
    Serial.println(az_offset, 4);

    // 簡單防呆：Z 軸偏移過大 (>2 m/s²，約 0.2g) 代表校準時機體很可能沒有真正水平
    if (fabsf(az_offset) > 2.0f) {
        Serial.println("⚠️ WARNING: Acc Z offset 過大，請確認校準時機體是否真的水平靜置！");
    }

    // 🌡️ 陀螺儀標準差檢查：取樣期間如果機體其實有被碰到/晃動，標準差會明顯偏大，
    // 這組偏移量就不可信，建議重新開機校準一次。純雜訊底下標準差通常在
    // 0.1~0.3 deg/s 量級 (依感測器規格而定)，超過 1.0 deg/s 就該懷疑取樣期間不夠穩定。
    if (validGyro > 1) {
        float gx_std = sqrtf((float)(gx_sq / validGyro) - gx_offset * gx_offset);
        float gy_std = sqrtf((float)(gy_sq / validGyro) - gy_offset * gy_offset);
        float gz_std = sqrtf((float)(gz_sq / validGyro) - gz_offset * gz_offset);
        Serial.print("Gyro std-dev (x,y,z) [deg/s]: ");
        Serial.print(gx_std, 3); Serial.print(", ");
        Serial.print(gy_std, 3); Serial.print(", ");
        Serial.println(gz_std, 3);
        if (gx_std > 1.0f || gy_std > 1.0f || gz_std > 1.0f) {
            Serial.println("⚠️ WARNING: 陀螺儀取樣標準差過大，取樣期間機體可能不夠穩定，建議重新校準！");
        }
    }
}

float stickToTarget(unsigned long us, float max_value) {
    long error = (long)us - 1500;
    if (abs(error) < STICK_DEADBAND_US) return 0.0f;
    float norm = (float)error / 500.0f;
    return norm * max_value;
}

// 🌡️ CURIO4：定高模式 (CH_HOVER=ON) 下不再呼叫這個函式，改用
// altitude.h 的 altitudeControl()。
// 保留本函式只為了 CH_HOVER=OFF 手動模式的安全退路 (見 loop() 內
// run_outer 區塊)；此時一律以 hoverMode=false 呼叫，行為與 CURIO3
// 的原始手動油門映射完全相同。
int throttleToBase(unsigned long us, bool hoverMode) {
    if (us < 1000) us = 1000;
    if (us > 2000) us = 2000;
    
    if (hoverMode) {
        if (us > 1450 && us < 1550) return 90;
        return map(us, 1000, 2000, MOTOR_IDLE_PWM, 160);
    }
    return map(us, 1000, 2000, 0, MOTOR_MAX_LIMIT);
}

// 核心計算依舊共用同一套數學邏輯，但內部的增益參數(axis.pid_xxx)已完全抽離獨立
// gainScale：油門增益排程係數 (TPA)，只套用在 Rate 內環的 P/D 項 (跟 Betaflight
// TPA 的做法一致，I 項不縮放，避免干擾積分的穩態/防饋入行為)。
float computeAxisOutput(PIDAxisState &axis, float measured_angle, float measured_rate, bool run_outer, float outer_dt, float inner_dt, float gainScale) {
    if (run_outer) {
        float err_angle = axis.target_angle - measured_angle;
        axis.int_angle += err_angle * outer_dt;
        axis.int_angle = constrain(axis.int_angle, -20.0f, 20.0f); 
        
        float d_angle = (err_angle - axis.err_prev_angle) / outer_dt;
        axis.err_prev_angle = err_angle;

        // 🚀 Feedforward：對「target_angle 本身變化的速度」直接前饋，不需要
        // 等 err_angle 累積出來才有反應。這是解決「搖桿一動、機身要等一下
        // 才跟上」這種遲滯感的關鍵，跟 P/I/D 這種反應式的項互補。
        float ff_angle = (axis.target_angle - axis.prev_target_angle) / outer_dt * axis.pid_ff_angle;
        ff_angle = constrain(ff_angle, -FEEDFORWARD_LIMIT_DPS, FEEDFORWARD_LIMIT_DPS);
        axis.prev_target_angle = axis.target_angle;

        axis.target_rate = (err_angle * axis.pid_p_angle) + (axis.int_angle * axis.pid_i_angle) + (d_angle * axis.pid_d_angle) + ff_angle;
        axis.target_rate = constrain(axis.target_rate, -180.0f, 180.0f); 
    }

    float err_rate = axis.target_rate - measured_rate;
    if (!is_armed || elrsGetChannel(CH_THROTTLE) < 1050) {
        axis.int_rate = 0.0f;
    } else {
        axis.int_rate += err_rate * inner_dt;
        axis.int_rate = constrain(axis.int_rate, -50.0f, 50.0f);
    }

    float d_rate = (err_rate - axis.err_prev_rate) / inner_dt;
    axis.err_prev_rate = err_rate;
    return (err_rate * axis.pid_p_rate * gainScale) + (axis.int_rate * axis.pid_i_rate) + (d_rate * axis.pid_d_rate * gainScale);
}

// ====================================================================
// 🌀 YAW 專用控制器：Heading-Hold 外環 (僅在搖桿回中時介入) + Rate 內環
// ----------------------------------------------------------------
// 起飛油門增加時的自旋轉，通常來自 CW/CCW 馬達力矩不完全平衡，是一個
// 隨油門變化的「準穩態干擾力矩」。單純用 Rate 內環要壓下這種偏置，只能
// 靠內環積分，但受限於防饋入限幅、且干擾力矩本身還在隨油門變化，內環
// 積分很難即時追上，容易表現成「油門一加，機頭就慢慢轉開」。
//
// 這裡比照 RC 直升機陀螺儀常見的 Heading-Hold (AVCS) 模式：
//   - 搖桿回中時：外環用「純陀螺積分出的虛擬航向角」鎖定當下機頭方向，
//     一旦被干擾力矩推轉就主動用比例修正拉回來，反應比單靠內環積分快。
//   - 搖桿主動偏轉時：外環讓出主導權，直接用 Rate 模式回應搖桿，並持續
//     把鎖定航向更新到「目前實際位置」，這樣放開搖桿的瞬間才不會因為
//     累積的角度誤差而反向甩尾。
// 死區採遲滯 (Schmitt trigger)：進入 Hold 用較窄門檻、離開 Hold 用較寬
// 門檻，避免搖桿剛好停在單一門檻附近時反覆切換模式。
//
// 注意：yaw_heading_deg 是純陀螺積分而來 (BMI088 沒有磁力計)，長期會有
// 陀螺零偏造成的緩慢漂移，但對於「壓制油門變化造成的中短期自旋」這個
// 目的來說已經足夠，且沿用跟 computeAxisOutput() 一致的 derivative-on-
// error 寫法，維持全檔案風格一致。
// ====================================================================
float computeYawOutput(unsigned long yaw_us, bool run_outer, float outer_dt, float inner_dt, float gainScale) {
    static bool yawHoldActive = true; // 靜態變數：跨呼叫保留 Hold/Rate 模式狀態

    if (run_outer) {
        long yawDeflection = labs((long)yaw_us - 1500);
        if (yawHoldActive) {
            if (yawDeflection > YAW_HOLD_EXIT_DEADBAND_US) yawHoldActive = false;
        } else {
            if (yawDeflection < YAW_HOLD_ENTER_DEADBAND_US) yawHoldActive = true;
        }

        if (yawHoldActive) {
            // 搖桿回中：外環介入，把目前航向拉回鎖定的 target_angle
            float err_angle = yaw_axis.target_angle - yaw_heading_deg;
            yaw_axis.int_angle += err_angle * outer_dt;
            yaw_axis.int_angle = constrain(yaw_axis.int_angle, -20.0f, 20.0f);

            float d_angle = (err_angle - yaw_axis.err_prev_angle) / outer_dt;
            yaw_axis.err_prev_angle = err_angle;

            yaw_axis.target_rate = (err_angle * yaw_axis.pid_p_angle)
                                  + (yaw_axis.int_angle * yaw_axis.pid_i_angle)
                                  + (d_angle * yaw_axis.pid_d_angle);
            yaw_axis.target_rate = constrain(yaw_axis.target_rate,
                                              -YAW_HOLD_CORRECTION_LIMIT_DPS,
                                               YAW_HOLD_CORRECTION_LIMIT_DPS);
        } else {
            // 搖桿主動偏轉：直接用 Rate 模式回應，並持續把鎖定航向更新到
            // 「目前虛擬航向」，避免放手瞬間累積誤差反向甩尾。
            yaw_axis.target_angle = yaw_heading_deg;
            yaw_axis.int_angle = 0.0f;
            yaw_axis.err_prev_angle = 0.0f;
            yaw_axis.target_rate = stickToTarget(yaw_us, YAW_MAX_RATE_DPS);
        }
    }

    float err_rate = yaw_axis.target_rate - gz_f;
    if (!is_armed || elrsGetChannel(CH_THROTTLE) < 1050) {
        yaw_axis.int_rate = 0.0f;
    } else {
        yaw_axis.int_rate += err_rate * inner_dt;
        yaw_axis.int_rate = constrain(yaw_axis.int_rate, -30.0f, 30.0f);
    }

    float d_rate = (err_rate - yaw_axis.err_prev_rate) / inner_dt;
    yaw_axis.err_prev_rate = err_rate;
    return (err_rate * yaw_axis.pid_p_rate * gainScale) + (yaw_axis.int_rate * yaw_axis.pid_i_rate) + (d_rate * yaw_axis.pid_d_rate * gainScale);
}

// ====================================================================
// 🛡️ Layer 4 輔助：重開機原因診斷輸出 (供除錯，確認 Watchdog 是否曾觸發)
// ====================================================================
void printResetReason() {
    Serial.print("Reset reason: ");
    switch (rp2040.getResetReason()) {
        case RP2040::PWRON_RESET:  Serial.println("Power-on / Brown-out"); break;
        case RP2040::RUN_PIN_RESET: Serial.println("RUN pin"); break;
        case RP2040::SOFT_RESET:    Serial.println("Software reset"); break;
        case RP2040::WDT_RESET:     Serial.println("⚠️ Watchdog timeout (Layer4 已觸發過!)"); break;
        case RP2040::DEBUG_RESET:   Serial.println("Debug port"); break;
        case RP2040::GLITCH_RESET:  Serial.println("Glitch detector"); break;
        case RP2040::BROWNOUT_RESET:Serial.println("Brown-out"); break;
        default:                    Serial.println("Unknown"); break;
    }
}

// ====================================================================
// 主程式初始化
// ====================================================================
void setup() {
    Serial.begin(115200);
    delay(200); // 留一點時間讓 USB CDC 準備好，方便看到開機診斷訊息
    printResetReason();

    forceAllMotorsZero();
    pinMode(LED_C, OUTPUT);
    digitalWrite(LED_C, HIGH); // 預設點亮紅燈，代表初始化中
    
    // 初始化獨立 PID 參數
    initPIDParameters();

    // 🎛️ 計算 Biquad 二階低通濾波器係數 (開機算一次，Fs 固定假設 1000Hz)
    computeBiquadLPF(IMU_BIQUAD_SAMPLE_RATE_HZ, IMU_LPF_CUTOFF_HZ, IMU_BIQUAD_Q,
                      biq_b0, biq_b1, biq_b2, biq_a1, biq_a2);
    
    // 指定硬體實際成功連線 IMU 的 I2C0 引腳
    Wire.setSDA(IMU_SDA_PIN);
    Wire.setSCL(IMU_SCL_PIN);
    Wire.begin();
    Wire.setClock(400000); 

    // 🛡️ Layer 1 + Layer 2 掛載：設定 I2C 逾時上限，並登記 bus recovery 用腳位
    imu.attachBusProtection(IMU_SDA_PIN, IMU_SCL_PIN,
                             I2C_TRANSACTION_TIMEOUT_MS, I2C_FAIL_THRESHOLD);

    delay(500); // 確保傳感器上電程序完全穩定

    Serial.println("Checking IMU connection...");
    if (!imu.isConnection()) {
        Serial.println("❌ ERROR: BMI088 IMU connection FAILED!");
        while (1) {
            digitalWrite(LED_C, HIGH); delay(100);
            digitalWrite(LED_C, LOW);  delay(100);
        }
    }
    Serial.println("✅ SUCCESS: BMI088 IMU detected!");
    imu.initialize();

    // 🌡️ 校準前穩定等待：讓 BMI088 內部振盪器/類比電路穩定，也讓開機初期
    // 的自體發熱零點漂移先穩定下來，再開始取樣校準，算出來的偏移量才可信。
    Serial.print("IMU warming up");
    unsigned long warmupStart = millis();
    while (millis() - warmupStart < IMU_WARMUP_MS) {
        Serial.print(".");
        delay(200);
    }
    Serial.println();

    Serial.println("Calibrating... 請保持機體水平靜止");
    calibrateSensors();

    // ======================================================
    // 🌡️ CURIO4 新增：BMP580 氣壓計初始化 + 地面基準校正
    // ======================================================
    // 🛠️ 修復 (2026-08)：氣壓計是「選配」子系統，初始化/校準失敗絕對
    // 不能讓整台飛控卡在 setup() 出不來 (先前版本在此用 while(1) 卡死，
    // 導致 elrsInit()/loop() 永遠不會執行——ELRS 接收機仍可能顯示已綁定
    // [那是接收機自己的 RF 層行為，與 MCU 是否跑到 loop() 無關]，但飛控
    // 主迴圈完全沒有在跑，自然永遠無法解鎖)。
    // 現在改成：失敗只印警告、LED 短暫閃爍提示，然後繼續往下執行，
    // baroAvailable 設為 false，定高模式會在 loop() 內被強制關閉，
    // 但基本手動飛行完全不受影響。
    Serial.println("Initializing BMP580 barometer (I2C1)...");
    if (!altitudeInit(Wire1, BARO_SDA_PIN, BARO_SCL_PIN, BARO_I2C_ADDR, BARO_INT_PIN)) {
        Serial.println("⚠️ WARNING: BMP580 barometer init FAILED! (檢查 I2C1 接線/SDO是否接地)");
        Serial.println("⚠️ 定高模式本次開機將不可用，僅能使用手動油門 (CH_HOVER 開關無效)。");
        for (int i = 0; i < 6; i++) {
            digitalWrite(LED_C, HIGH); delay(80);
            digitalWrite(LED_C, LOW);  delay(80);
        }
        baroAvailable = false;
    } else {
        Serial.println("✅ SUCCESS: BMP580 barometer detected!");

        Serial.println("Calibrating ground pressure baseline... 請勿移動機體");
        if (!altitudeCalibrateGround(64)) {
            Serial.println("⚠️ WARNING: 地面氣壓校準失敗次數過多，定高模式本次開機將不可用。");
            for (int i = 0; i < 6; i++) {
                digitalWrite(LED_C, HIGH); delay(80);
                digitalWrite(LED_C, LOW);  delay(80);
            }
            baroAvailable = false;
        } else {
            Serial.print("Ground pressure P0 = ");
            Serial.print(altitudeGetLastPressurePa(), 1);
            Serial.println(" Pa -> 此刻相對高度歸零 (0 cm)");
            baroAvailable = true;
        }
    }

    elrsInit();
    digitalWrite(LED_C, LOW); // 順利完成，關閉紅燈

    // 🛡️ Layer 4：硬體 Watchdog 最後啟用 (放在 setup() 最尾端，
    // 避免前面較久的初始化流程 (calibrateSensors 約 1 秒) 被誤判逾時重開機)
    rp2040.wdt_begin(WDT_TIMEOUT_MS);
    Serial.println("Watchdog armed.");
}

// ====================================================================
// 高頻主迴圈執行
// ====================================================================
void loop() {
    // 🛡️ Layer 4：每次迴圈都餵狗，證明主迴圈仍在正常運轉。
    // 這行務必放在 loop() 最前面、且不能被任何提前 return / 長時間阻塞卡在其後。
    rp2040.wdt_reset();

    static unsigned long last_inner_us = micros();
    static unsigned long last_outer_us = micros();
    unsigned long now_us = micros();

    elrsUpdate();

    // 1000Hz 內環與姿態觀測更新
    if (now_us - last_inner_us >= 1000) {
        float inner_dt = (now_us - last_inner_us) / 1000000.0f;
        last_inner_us = now_us;

        // 🛡️ Layer 1/2 已內建於 getAcceleration()/getGyroscope() 呼叫路徑中：
        // 逾時保護在 Wire 底層生效，連續失敗會自動觸發 bus recovery。
        // 回傳 false 時，ax_g/ay_g/az_g 等仍會被回填「上一筆有效值」，
        // 不會是 0，避免 Mahony 濾波器瞬間收到零向量。
        float gx_raw, gy_raw, gz_raw;
        bool accOk  = imu.getAcceleration(&ax_g, &ay_g, &az_g);
        bool gyroOk = imu.getGyroscope(&gx_raw, &gy_raw, &gz_raw);
        (void)accOk; (void)gyroOk; // 個別成功與否不單獨使用，健康判斷統一交給 imu.isHealthy()

        // 🧭 套用加速度計水平基準校正 (原本這個版本沒扣，是造成 R 殘值 ~-2° 的主因)
        ax_g -= ax_offset;
        ay_g -= ay_offset;
        az_g -= az_offset;

        gx_d = gx_raw - gx_offset;
        gy_d = gy_raw - gy_offset;
        gz_d = gz_raw - gz_offset;

        // 🎛️ 二階 Biquad 低通濾波：在餵進 Mahony / PID / 航向積分之前，先濾除
        // 馬達震動帶來的高頻雜訊。係數已在 setup() 算好，這裡只是套用。
        ax_f = applyBiquad(biqAx, ax_g);
        ay_f = applyBiquad(biqAy, ay_g);
        az_f = applyBiquad(biqAz, az_g);
        gx_f = applyBiquad(biqGx, gx_d);
        gy_f = applyBiquad(biqGy, gy_d);
        gz_f = applyBiquad(biqGz, gz_d);

        // 🌀 YAW 虛擬航向角積分 (供 Heading-Hold 外環使用)，吃濾波後的 gz_f
        yaw_heading_deg += gz_f * inner_dt;

        float gx_rad = gx_f * DEG_TO_RAD;
        float gy_rad = gy_f * DEG_TO_RAD;
        float gz_rad = gz_f * DEG_TO_RAD;
        mahonyUpdate(ax_f, ay_f, az_f, gx_rad, gy_rad, gz_rad, inner_dt);
        float roll = mahonyGetRoll();
        float pitch = mahonyGetPitch();

        // 🌡️ CURIO4 新增：高度/垂直速度互補濾波融合，每個 1kHz tick 都跑
        // 加速度積分預測步；氣壓計修正步則由模組內部靠 GPIO 輪詢 INT 腳
        // 自動判斷是否有新資料 (50Hz)，不會每個 tick 都發起 I2C1 交易。
        float aWorldZ = mahonyGetWorldAccelZ(ax_f, ay_f, az_f);
        altitudeSensorTick(aWorldZ, inner_dt);

        // 🛡️ Layer 3：感測器健康監控，跟 I2C 驅動內部細節解耦。
        // 只要「太久沒有成功讀到新資料」就視為感測器故障，不管當下是不是
        // 剛好卡在 run_outer 判斷窗口內，每 1kHz 週期都要檢查一次。
        //
        // 🛠️ 修復 (2026-08)：解鎖/飛行安全門檻只看 imuHealthy，跟 CURIO3
        // 完全一致——IMU 是姿態穩定的必要條件，故障必須強制降落。
        // 氣壓計 (baroHealthy) 只是「定高模式」這個選配功能的必要條件，
        // 絕對不能讓它變成能否解鎖/是否強制斷馬達的門檻 (先前版本把兩者
        // 混在一起的 sensorsHealthy，正是「能 Binding 但無法 ARMing」的
        // 根因：只要氣壓計沒接好，就永遠無法解鎖)。
        bool imuHealthy  = imu.isHealthy(IMU_STALE_TIMEOUT_MS);
        baroHealthy = baroAvailable && altitudeIsHealthy(BARO_STALE_TIMEOUT_MS);
        if (!imuHealthy && is_armed) {
            is_armed = false;
            forceAllMotorsZero();
        }
        // 氣壓計飛行中故障：不強制斷馬達 (那樣反而更危險)，只是強制退回
        // 手動油門模式，並清空定高積分器，避免氣壓計恢復時積分是舊值。
        if (!baroHealthy && altHoldEnabled) {
            altHoldEnabled = false;
            altitudeResetController();
        }

        // 200Hz 外環目標追蹤控制
        bool run_outer = false;
        float outer_dt = 0.0f;
        if (now_us - last_outer_us >= 5000) {
            outer_dt = (now_us - last_outer_us) / 1000000.0f;
            last_outer_us = now_us;
            run_outer = true;

            unsigned long roll_us     = elrsGetChannel(CH_ROLL);
            unsigned long pitch_us    = elrsGetChannel(CH_PITCH);
            unsigned long yaw_us      = elrsGetChannel(CH_YAW);
            unsigned long arm_us      = elrsGetChannel(CH_ARM);
            
            bool armSwitchOn = (arm_us > 1500);
            bool linkOk = elrsLinkOk(FAILSAFE_TIMEOUT_MS);

            // 雙重解鎖與傾斜保護邏輯 (追加 imuHealthy 條件：
            // IMU 資料不新鮮時一律視同失聯，不允許解鎖/維持解鎖。
            // 🛠️ 修復 (2026-08)：不再要求 baroHealthy——氣壓計故障只會在
            // 上方把 altHoldEnabled 強制關閉，不影響能否解鎖，見上方註解。)
            bool severeTilt = (abs(roll) > SEVERE_TILT_CUTOFF_DEG || abs(pitch) > SEVERE_TILT_CUTOFF_DEG);
            if (linkOk && armSwitchOn && imuHealthy) {
                if (severeTilt) {
                    if (is_armed) {
                        is_armed = false;
                        forceAllMotorsZero(); 
                    }
                } else {
                    if (!is_armed) {
                        initMotorPWMPins();
                        is_armed = true;
                        // 🌀 解鎖瞬間重置 Yaw 狀態，鎖定基準設為當下航向，
                        // 避免延用上次解鎖時殘留的積分/鎖定角度。
                        yaw_axis.int_angle = 0.0f;
                        yaw_axis.int_rate = 0.0f;
                        yaw_axis.err_prev_angle = 0.0f;
                        yaw_axis.err_prev_rate = 0.0f;
                        yaw_axis.target_angle = yaw_heading_deg;
                        // 🌡️ CURIO4：解鎖瞬間重置定高控制器積分/微分暫存，
                        // 避免延用上次解鎖時殘留的積分造成起飛瞬間亂衝。
                        altitudeResetController();
                    }
                }
            } else {
                if (is_armed) {
                    is_armed = false;
                    forceAllMotorsZero(); 
                }
            }

            roll_axis.target_angle = stickToTarget(roll_us, 35.0f);
            pitch_axis.target_angle = stickToTarget(pitch_us, 35.0f); 
            // Yaw 的 target_angle/target_rate 改由 computeYawOutput() 內部依
            // Heading-Hold / Rate 兩種模式自行決定，這裡不再直接賦值。

            // ==================================================
            // 🌡️ CURIO4 新增：Throttle 搖桿 -> 目標相對高度，200Hz 更新一次
            // ==================================================
            // CH_HOVER(AUX4) 重新定義為「定高模式啟用開關」：
            //   ON  (>1500us) : 氣壓定高模式，搖桿停止移動就鎖定當下高度
            //                   (不要求停在中點)，明顯移動才給爬升/下降，
            //                   算出維持該高度所需的 motor_base。
            //   OFF (<=1500us): 退回原本手動油門直接映射 motor_base，
            //                   保留一條驗證期間隨時可切回的安全退路 —
            //                   萬一氣壓計/融合估計異常，可立即切手動。
            unsigned long throttle_us = elrsGetChannel(CH_THROTTLE);
            // 🛠️ 修復 (2026-08)：加入 baroHealthy 條件——氣壓計本次開機
            // 未成功初始化/校準，或飛行中失聯，CH_HOVER 開關一律視同 OFF，
            // 強制走手動油門，不會因為開關被扳到 ON 就嘗試用故障的估測值。
            altHoldEnabled = baroHealthy && (elrsGetChannel(CH_HOVER) > 1500);

            if (altHoldEnabled) {
                bool groundHoldActive = (throttle_us < ALT_GROUND_STICK_THRESHOLD_US);
                // 🛠️ 修正 (2026-08 三版)：改用「動作觸發式」定高——判斷依據
                // 是搖桿有沒有在動 (變化速率)，不是停在哪個絕對位置。搖桿
                // 停止移動 (不論停在哪，不要求回到中點) 就立刻鎖定當下高度；
                // 搖桿明顯移動就直接送速度命令，完全跳過任何位置目標的
                // 中間層。詳見 altitude.h 檔頭的 v1→v2→v3 設計沿革說明。
                alt_motor_base_output = altitudeControl(throttle_us, outer_dt,
                                                         is_armed, groundHoldActive);
                target_altitude_cm = altitudeGetHoldTargetCm(); // 除錯輸出用
            } else {
                // 手動模式：沿用 CURIO3 原本的直接映射，但輸出改經過
                // altitudeManualTick() 做反向斜率交接保護。
                // 🛠️ 2026-08 九版：原本直接把 throttleToBase() 的值透傳，
                // 剛從 Hold 模式切出來時 (搖桿可能停在任何位置，因為 Hold
                // 模式下推力是 PID 算的、不是搖桿決定的) 會直接跳到搖桿
                // 當下位置對應的手動推力，可能造成推力驟升/驟降。改成
                // 短時窗內用保守斜率交接，時窗過後才完全透傳、維持手動
                // 模式該有的直接反應速度。同時仍會持續同步當下高度，供
                // 下次切回 Hold 模式 bumpless 接手。
                target_altitude_cm = altitudeGetHoldTargetCm();
                float desiredManual = (float)throttleToBase(throttle_us, false);
                alt_motor_base_output = altitudeManualTick(desiredManual, outer_dt, is_armed);
            }

            // 🎯 馬達混控自動權重學習：用這次 tick 剛算出的 int_rate 當證據，
            // 搭配搖桿是否置中、是否真的在飛、有沒有嚴重傾斜，判斷要不要更新。
            // 🌡️ CURIO4：trimMotorBase 改用「實際即將套用的 motor_base」
            // (alt_motor_base_output)，而不是重新用搖桿位置算一次，因為
            // 定高模式下 motor_base 已經不是搖桿位置的單純函式了。
            int trimMotorBase = (int)alt_motor_base_output;
            updateMotorTrimLearning(roll_axis.int_rate, pitch_axis.int_rate,
                                     roll_us, pitch_us, is_armed, trimMotorBase, severeTilt, outer_dt);
        }

        // 閉迴路控制與 Mixer
        if (is_armed) {
            // 🎚️ motor_base 現在由 run_outer 區塊算好的 alt_motor_base_output
            // 提供 (定高模式=串級PID輸出，手動模式=throttleToBase直接映射)，
            // 200Hz 更新一次、在兩次更新之間的 1kHz tick 沿用同一個值，
            // 跟 output_roll/pitch/yaw held-value 的用法完全一致。
            int motor_base = (int)alt_motor_base_output;

            // 🎚️ TPA：K 正比於 (motor_base - MOTOR_IDLE_PWM)，gainScale 反向縮放
            // Rate 內環的 P/D，抵銷高油門時迴路增益暴衝、低油門時反應過弱的問題。
            float gainScale = (TPA_REFERENCE_MOTOR_BASE - MOTOR_IDLE_PWM)
                             / (float)max(1, motor_base - MOTOR_IDLE_PWM);
            gainScale = constrain(gainScale, TPA_MIN_SCALE, TPA_MAX_SCALE);

            // 🌀 Yaw 用獨立的 TPA 曲線 (範圍窄很多、幾乎貼近 1.0)，不跟著
            // Roll/Pitch 一起大幅衰減，避免飛速加快時 Yaw 手感變遲鈍。
            float yawGainScale = (YAW_TPA_REFERENCE_MOTOR_BASE - MOTOR_IDLE_PWM)
                                / (float)max(1, motor_base - MOTOR_IDLE_PWM);
            yawGainScale = constrain(yawGainScale, YAW_TPA_MIN_SCALE, YAW_TPA_MAX_SCALE);

            // 分別傳入對應的控制狀態結構體，實現完全獨立的計算流程
            float output_roll  = computeAxisOutput(roll_axis,  roll,  gx_f, run_outer, outer_dt, inner_dt, gainScale);
            float output_pitch = computeAxisOutput(pitch_axis, pitch, gy_f, run_outer, outer_dt, inner_dt, gainScale);
            float output_yaw   = computeYawOutput(elrsGetChannel(CH_YAW), run_outer, outer_dt, inner_dt, yawGainScale);

            // 硬限幅防溢位
            output_roll  = constrain(output_roll,  -140.0f, 140.0f);
            output_pitch = constrain(output_pitch, -80.0f, 80.0f);
            output_yaw   = constrain(output_yaw,   -50.0f, 50.0f);
            
            if (motor_base < MOTOR_IDLE_PWM) {
                analogWrite(M1_PIN, 0);
                analogWrite(M2_PIN, 0);
                analogWrite(M3_PIN, 0);
                analogWrite(M4_PIN, 0);
                dbg_m1 = dbg_m2 = dbg_m3 = dbg_m4 = 0;
            } else {
                // 🔧 等比例縮放混控 (取代原本「每顆馬達各自獨立 clamp」的作法)：
                // 先算出四顆馬達「未經 clamp」的原始值，找出超出上/下限的最大偏移量，
                // 四顆馬達一起平移，保留彼此的相對差值 (= 保留姿態修正的完整力道)，
                // 犧牲的只是整體平均推力，不會讓姿態控制力道被不對稱砍半。離地前
                // 油門低、餘裕小，這個改動對「離地前抖動」影響最直接。
                // 🎯 套用馬達自動權重學習算出的 trim (乘性補償，作用在每顆馬達
                // 最終要送出的 PWM 總量上，對應「這顆馬達同樣 PWM 換到的推力
                // 比較多/少」這個物理特性，不是只補在差動項上)
                int m1_raw = (int)(trimM1 * (motor_base - (int)output_roll - (int)output_pitch + (int)output_yaw));
                int m2_raw = (int)(trimM2 * (motor_base + (int)output_roll - (int)output_pitch - (int)output_yaw));
                int m3_raw = (int)(trimM3 * (motor_base + (int)output_roll + (int)output_pitch + (int)output_yaw));
                int m4_raw = (int)(trimM4 * (motor_base - (int)output_roll + (int)output_pitch - (int)output_yaw));

                int maxRaw = max(max(m1_raw, m2_raw), max(m3_raw, m4_raw));
                int minRaw = min(min(m1_raw, m2_raw), min(m3_raw, m4_raw));

                int shift = 0;
                if (maxRaw > MOTOR_MAX_LIMIT) shift = MOTOR_MAX_LIMIT - maxRaw;      // 負值，整組往下平移
                if (minRaw + shift < MOTOR_IDLE_PWM) shift = MOTOR_IDLE_PWM - minRaw; // 下限優先，避免熄火

                dbg_m1 = constrain(m1_raw + shift, MOTOR_IDLE_PWM, MOTOR_MAX_LIMIT);
                dbg_m2 = constrain(m2_raw + shift, MOTOR_IDLE_PWM, MOTOR_MAX_LIMIT);
                dbg_m3 = constrain(m3_raw + shift, MOTOR_IDLE_PWM, MOTOR_MAX_LIMIT);
                dbg_m4 = constrain(m4_raw + shift, MOTOR_IDLE_PWM, MOTOR_MAX_LIMIT);

                // AW1: conservative directional authority feedback, not thrust
                // estimation. Positive trim preserves each motor's response sign.
                // Include common shift and any motor at a rail. OR-latched over
                // all 1kHz ticks until the next 200Hz altitude update.
                if (altHoldEnabled) {
                    bool upLimited = shift < 0 || maxRaw + shift >= MOTOR_MAX_LIMIT;
                    bool downLimited = shift > 0 || minRaw + shift <= MOTOR_IDLE_PWM;
                    altitudeReportMixerLimits(upLimited, downLimited);
                }

                analogWrite(M1_PIN, dbg_m1);
                analogWrite(M2_PIN, dbg_m2);
                analogWrite(M3_PIN, dbg_m3);
                analogWrite(M4_PIN, dbg_m4);
            }
        } else {
            forceAllMotorsZero();
        }
    }

    // LED 指示燈狀態刷新
    static unsigned long led_timer = 0;
    if (millis() - led_timer > 100) {
        led_timer = millis();
        bool linkOkNow = elrsLinkOk(FAILSAFE_TIMEOUT_MS);

        if (!linkOkNow) {
            digitalWrite(LED_C, HIGH);
        } else if (is_armed) {
            static byte blink_cnt = 0;
            blink_cnt++;
            if (blink_cnt % 2 == 0) digitalWrite(LED_C, !digitalRead(LED_C));
        } else {
            digitalWrite(LED_C, LOW);
        }
    }

    // 地面除錯輸出
    static unsigned long last_debug = 0;
    if (millis() - last_debug > 100) {
        last_debug = millis();
        Serial.print("AW1_ms:"); Serial.print(millis());
        Serial.print("ARM:"); Serial.print(is_armed ? 1 : 0);
        Serial.print(" Thr:"); Serial.print(elrsGetChannel(CH_THROTTLE));
        // 🛠️ 2026-08 新增：印出 CH_ARM(CH5/AUX1)、CH_HOVER(CH8/AUX4) 的
        // 原始 us 值，飛行前建議實際扳動 SA/SD 開關對照這兩個數字變化，
        // 用實測結果確認哪個開關對到哪個 channel，不要只靠索引推算。
        Serial.print(" CH5_Arm:"); Serial.print(elrsGetChannel(CH_ARM));
        Serial.print(" CH8_Hover:"); Serial.print(elrsGetChannel(CH_HOVER));
        Serial.print(" Roll_Tgt:"); Serial.print(roll_axis.target_angle, 1);
        Serial.print(" R:"); Serial.print(mahonyGetRoll(), 1);
        Serial.print(" Pitch_Tgt:"); Serial.print(pitch_axis.target_angle, 1);
        Serial.print(" P:"); Serial.print(mahonyGetPitch(), 1);
        // 🌀 Yaw 診斷輸出
        Serial.print(" YawHdg:"); Serial.print(yaw_heading_deg, 1);
        Serial.print(" YawLock:"); Serial.print(yaw_axis.target_angle, 1);
        Serial.print(" Gz:"); Serial.print(gz_d, 1);
        {
            int dbgMotorBase = (int)alt_motor_base_output;
            float dbgGainScale = constrain((TPA_REFERENCE_MOTOR_BASE - MOTOR_IDLE_PWM)
                                / (float)max(1, dbgMotorBase - MOTOR_IDLE_PWM), TPA_MIN_SCALE, TPA_MAX_SCALE);
            float dbgYawGainScale = constrain((YAW_TPA_REFERENCE_MOTOR_BASE - MOTOR_IDLE_PWM)
                                / (float)max(1, dbgMotorBase - MOTOR_IDLE_PWM), YAW_TPA_MIN_SCALE, YAW_TPA_MAX_SCALE);
            Serial.print(" TPA:"); Serial.print(dbgGainScale, 2);
            Serial.print(" YawTPA:"); Serial.print(dbgYawGainScale, 2);
        }
        // 🌡️ CURIO4 新增：定高診斷輸出 — AltHold 是否啟用、目標高度、
        // 融合估計的高度/垂直速度、氣壓計原始讀值與健康狀態。
        Serial.print(" AltHold:"); Serial.print(altHoldEnabled ? 1 : 0);
        Serial.print(" Holding:"); Serial.print(altitudeIsHolding() ? 1 : 0);
        Serial.print(" AltLock:"); Serial.print(target_altitude_cm, 1);
        Serial.print(" AltEst:"); Serial.print(altitudeGetEstimateM() * 100.0f, 1);
        Serial.print(" VelEst:"); Serial.print(altitudeGetVelocityMs() * 100.0f, 1);
        const AltitudeDebug ad = altitudeGetDebug();
        Serial.print(" Base:"); Serial.print(alt_motor_base_output, 1);
        Serial.print(" FF:"); Serial.print(ad.ff, 1);
        Serial.print(" AP:"); Serial.print(ad.p, 1);
        Serial.print(" AI:"); Serial.print(ad.i, 1);
        Serial.print(" AD:"); Serial.print(ad.d, 1);
        Serial.print(" Raw:"); Serial.print(ad.raw, 1);
        Serial.print(" Vt:"); Serial.print(ad.targetVel, 1);
        Serial.print(" AWup:"); Serial.print(ad.blockUp);
        Serial.print(" AWdn:"); Serial.print(ad.blockDown);
        Serial.print(" AWstop:"); Serial.print(ad.iBlocked);
        Serial.print(" MixUp:"); Serial.print(ad.mixerUp);
        Serial.print(" MixDn:"); Serial.print(ad.mixerDown);
        Serial.print(" AZ:"); Serial.print(mahonyGetWorldAccelZ(ax_f, ay_f, az_f), 3);
        Serial.print(" Baro_hPa:"); Serial.print(altitudeGetLastPressurePa() / 100.0f, 2);
        Serial.print(" BaroAvail:"); Serial.print(baroAvailable ? 1 : 0);
        Serial.print(" Baro_OK:"); Serial.print(baroHealthy ? 1 : 0);
        // 🔧 四顆馬達實際 PWM 輸出值 (0~200)，用來檢查跟搖桿/姿態變化是否一致，
        // 也是診斷「哪一顆馬達先撞到 clamp 上下限」的主要依據。
        Serial.print(" M1:"); Serial.print(dbg_m1);
        Serial.print(" M2:"); Serial.print(dbg_m2);
        Serial.print(" M3:"); Serial.print(dbg_m3);
        Serial.print(" M4:"); Serial.print(dbg_m4);
        // 🎯 馬達自動權重學習診斷輸出：Trim1~4 是目前套用的權重 (1.0=不補償)，
        // RollBias/PitchBias 是驅動學習的內環積分偏置估計值 (理想上應該慢慢
        // 趨近 0，代表 trim 已經把系統性不平衡吸收掉，不用再靠積分硬撐)。
        Serial.print(" Trim1:"); Serial.print(trimM1, 4);
        Serial.print(" Trim2:"); Serial.print(trimM2, 4);
        Serial.print(" Trim3:"); Serial.print(trimM3, 4);
        Serial.print(" Trim4:"); Serial.print(trimM4, 4);
        Serial.print(" RollBias:"); Serial.print(trimRollBiasFiltered, 2);
        Serial.print(" PitchBias:"); Serial.print(trimPitchBiasFiltered, 2);
        // 🛡️ 四層防護狀態診斷輸出
        Serial.print(" IMU_OK:"); Serial.print(imu.isHealthy(IMU_STALE_TIMEOUT_MS) ? 1 : 0);
        Serial.print(" I2C_Err:"); Serial.print(imu.getI2cErrorCount());
        Serial.print(" I2C_Recov:"); Serial.println(imu.getI2cRecoveryCount());
    }
}