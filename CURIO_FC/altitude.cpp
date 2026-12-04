/*
    CURIO 氣壓定高模組 — 實作檔
    對應 altitude.h，設計理念、增益推導、版本沿革請見該檔頭註解。
    製作 : 火箭鳥創客倉庫
*/

#include "altitude.h"

static AltitudeDebug g_dbg = {};
static bool g_mixUp = false, g_mixDown = false;
AltitudeDebug altitudeGetDebug() { return g_dbg; }
void altitudeReportMixerLimits(bool up, bool down) {
    g_mixUp |= up; g_mixDown |= down;
}


// ================================================================
//  內部狀態 (對外不可見，僅透過 altitude.h 宣告的 API 存取)
// ================================================================
static BMP580 *g_baro = nullptr;

static float    g_groundPressurePa = 0.0f;   // 開機地面基準氣壓 (Pa)
static bool     g_groundCalibrated  = false;

// 互補濾波估測狀態
static float    g_altEstM  = 0.0f;   // 融合後相對高度估計 (m)
static float    g_velEstMs = 0.0f;   // 融合後垂直速度估計 (m/s)

// 除錯/健康監控
static float    g_lastPressurePa    = 0.0f;
static float    g_lastTemperatureC  = 0.0f;
static uint32_t g_lastBaroGoodMs    = 0;

// 氣壓突波防護狀態
static float    g_lastBaroAltM      = 0.0f;
static uint32_t g_lastBaroSampleMs  = 0;
static bool     g_haveLastBaroAlt   = false;

// 搖桿動作偵測狀態 (Hold/Rate Schmitt trigger)
static float    g_stickFilteredUs   = 1500.0f;
static float    g_stickPrevFilteredUs = 1500.0f;
static bool     g_stickHoldActive   = true;   // true=Hold(鎖定高度) / false=Rate(直接速度控制)
static uint32_t g_quietSinceMs      = 0;
static float    g_holdAltitudeCm    = 0.0f;   // Hold 子模式鎖定的高度參考點

// 串級 PID 控制器狀態
static float g_velIntegral   = 0.0f;
static float g_velErrPrev    = 0.0f;
static float g_heldMotorBase = 0.0f;

// 輸出斜率限制器狀態 + 跨模式 bumpless 邊緣偵測
static float g_motorBaseSlewed  = 0.0f;  // 斜率限制器目前實際輸出值 (跨tick保留)
static bool  g_wasGroundHold    = true;  // 上一個 tick 是否處於地面旁路狀態
static bool  g_wasStickHoldMode = true;  // 上一個 tick 是否處於 Hold 子模式 (跨模式bumpless用)
// 🛠️ 2026-08 十一版：「有效前饋值」，會緩慢朝 ALT_HOVER_MOTOR_BASE 逼近，
// 而不是直接假設它一定對。起始點是切換當下實際的推力，這樣即使前饋猜
// 錯，PID 的動態修正 (不受此限制、永遠全速反應) 也有時間偵測並反向
// 修正，不會被錯誤的前饋值瞬間主導。詳見 altitude.h 對 ALT_FF_RAMP_
// PWM_PER_S 的說明。
static float    g_effectiveHoverFF = 0.0f;
// 🛠️ 2026-08 九版：記錄「上一次呼叫是不是走 Hold 模式的 altitudeControl()」，
// 用來偵測「剛從 Hold 切到手動」這個邊緣，決定手動輸出要不要走交接時窗。
static bool     g_wasHoldModeLastCall = false;
// 🛠️ 2026-08 十版：記錄「手動模式剛切到 Hold 模式，需要D項bumpless保護」，
// 跟 g_wasGroundHold (真正離開地面死區) 分開成獨立旗標。原本
// altitudeManualTick() 直接借用 g_wasGroundHold=true 來觸發D項保護，
// 結果連帶把「保守起飛斜率窗」(300 PWM/s，設計上只給推力從0開始爬升
// 用) 也一起誤觸發了——切到 Hold 模式那一刻，飛機明明已經穩定飛在空
// 中、motor_base 已經是合理值，卻被套用這個極慢的斜率限制，PID 想要
// 的修正量追不上被硬生生卡住，這正是「切換瞬間快速爬升後上下震盪、
// 難以維持高度」的根因。拆開後，Manual→Hold 切換只做D項保護，斜率
// 限制直接用寬鬆的 ALT_CRUISE_SLEW_PWM_PER_S，讓 PID 全力響應。
static bool g_pendingHoldEntryDBumpless = false;
// 記錄離開 Hold 模式的時間點，判斷是否還在交接時窗內 (共用起飛時窗的
// 兩個常數 ALT_STARTUP_SLEW_PWM_PER_S / ALT_STARTUP_SLEW_WINDOW_MS)。
static uint32_t g_holdExitMs = 0;

// ================================================================
//  內部工具函式
// ================================================================

// 氣壓高度計公式 (hypsometric formula)，用即時溫度做修正。
// 只用氣壓「比值」，不需要知道當地實際海平面氣壓，適合相對高度用途。
//   h = [ (P0/P)^(1/5.257) - 1 ] * (T + 273.15) / 0.0065
static float pressureToRelAltitudeM(float pressurePa, float tempC, float refPressurePa) {
    float tempK = tempC + 273.15f;
    float ratio = refPressurePa / pressurePa;
    return (powf(ratio, 1.0f / 5.257f) - 1.0f) * tempK / 0.0065f;
}

// 搖桿濾波器是否已經用真實搖桿值初始化過。地面/未解鎖時不去動濾波器
// 本身的數值 (只標記「尚未初始化」)，避免像 2026-08 三版那樣強制把
// 濾波器釘在 1500，導致搖桿一旦脫離地面死區，濾波器要從假的1500追到
// 實際位置，算出一個虛假的巨大速率，把系統誤踢進 Rate 子模式。
static bool g_stickFilterInitialized = false;

// 內部通用重置：把控制器所有狀態拉回「等待起飛/剛放手」的乾淨狀態。
static void resetControllerState() {
    g_dbg = {}; g_mixUp = g_mixDown = false;
    g_velIntegral      = 0.0f;
    g_velErrPrev       = 0.0f;
    g_heldMotorBase    = 0.0f;
    g_motorBaseSlewed  = 0.0f;
    g_effectiveHoverFF = 0.0f; // 地面/未解鎖時前饋歸零，跟輸出一致
    g_wasGroundHold    = true;
    g_stickHoldActive  = true;
    g_wasStickHoldMode = true;
    g_quietSinceMs     = millis();
    g_stickFilterInitialized = false; // 下次呼叫 altitudeControl() 時用當下實際搖桿值初始化
}

// ================================================================
//  對外 API 實作
// ================================================================

bool altitudeInit(TwoWire &wire, uint8_t sdaPin, uint8_t sclPin,
                   uint8_t i2cAddr, int8_t intPin) {
    wire.setSDA(sdaPin);
    wire.setSCL(sclPin);

    if (g_baro != nullptr) {
        delete g_baro; // 理論上不會重複呼叫，保留防呆
    }
    g_baro = new BMP580(wire, i2cAddr, intPin);

    // OSR: 溫度1x/氣壓8x, ODR: 50Hz, IIR: 氣壓係數3/溫度係數1 —
    // 與獨立測試程式 BMP580_AltitudeTest.ino 使用同一組預設值，
    // 已在地面測試中驗證過雜訊/延遲的折衷點。
    bool ok = g_baro->begin(BMP580::OSR_1X, BMP580::OSR_8X, BMP580::ODR_50HZ,
                             BMP580::IIR_COEFF_3, BMP580::IIR_COEFF_1);

    g_groundCalibrated = false;
    g_lastBaroGoodMs = millis(); // 避免初始化剛完成就被誤判逾時故障
    g_haveLastBaroAlt = false;
    return ok;
}

bool altitudeCalibrateGround(int samples) {
    if (g_baro == nullptr) return false;

    double sumP = 0.0;
    int got = 0;
    uint32_t t0 = millis();

    while (got < samples) {
        if (g_baro->dataReady()) {
            float t, p;
            if (g_baro->readData(t, p)) {
                sumP += p;
                got++;
            }
        }
        // 保底逾時，避免感測器異常時 setup() 卡死在這裡
        if (millis() - t0 > 5000UL + (uint32_t)samples * 40UL) break;
    }

    if (got < samples / 2) {
        // 有效樣本數不到一半，視為校準失敗，不更新基準值
        return false;
    }

    g_groundPressurePa = (float)(sumP / got);
    g_altEstM  = 0.0f;
    g_velEstMs = 0.0f;
    g_groundCalibrated = true;
    g_lastBaroGoodMs = millis();
    g_haveLastBaroAlt = false;
    return true;
}

void altitudeSensorTick(float aWorldZ_ms2, float dt) {
    if (g_baro == nullptr || dt <= 0.0f) return;

    // ---- 預測步：每個 tick 都執行，靠加速度計撐住氣壓計取樣間隔之間的動態 ----
    g_velEstMs += aWorldZ_ms2 * dt;
    g_altEstM  += g_velEstMs * dt;

    // ---- 修正步：用 I2C 讀 INT_STATUS 判斷是否有新資料 ----
    if (g_baro->dataReady()) {
        float tempC, pressPa;
        if (g_baro->readData(tempC, pressPa)) {
            g_lastPressurePa   = pressPa;
            g_lastTemperatureC = tempC;
            g_lastBaroGoodMs   = millis();

            if (g_groundCalibrated) {
                float altBaroM = pressureToRelAltitudeM(pressPa, tempC, g_groundPressurePa);

                // 🌬️ 氣壓突波(陣風/動壓)防護：檢查這次氣壓推算出的高度，
                // 跟上一次相比的「隱含變化速率」是否超出這台機體物理上
                // 合理的範圍。超出的話不是整個丟棄這筆修正 (丟棄可能漏掉
                // 真的快速下降之類需要儘快反應的情況)，而是大幅降低這次
                // 修正的信任權重，讓它對估計值的影響變小。
                float trustScale = 1.0f;
                uint32_t nowMs = millis();
                if (g_haveLastBaroAlt) {
                    float sampleDt = (float)(nowMs - g_lastBaroSampleMs) / 1000.0f;
                    if (sampleDt < 0.001f) sampleDt = 0.001f;
                    float impliedRateMs = (altBaroM - g_lastBaroAltM) / sampleDt;
                    if (fabsf(impliedRateMs) > ALT_BARO_MAX_PLAUSIBLE_RATE_MS) {
                        trustScale = ALT_BARO_GLITCH_TRUST_SCALE;
                    }
                }
                g_lastBaroAltM     = altBaroM;
                g_lastBaroSampleMs = nowMs;
                g_haveLastBaroAlt  = true;

                float altError = altBaroM - g_altEstM;

                // 互補濾波修正：同時修正位置與速度兩個狀態，避免只修
                // 正位置導致速度估計長期偏置、下次預測步又把誤差積回來。
                g_altEstM  += ALT_COMP_KPOS * altError * trustScale;
                g_velEstMs += ALT_COMP_KVEL * altError * trustScale;
            }
        }
    }
}

bool altitudeIsHealthy(uint32_t staleTimeoutMs) {
    return (millis() - g_lastBaroGoodMs) < staleTimeoutMs;
}

float altitudeGetEstimateM()  { return g_altEstM; }
float altitudeGetVelocityMs() { return g_velEstMs; }
float altitudeGetLastPressurePa()   { return g_lastPressurePa; }
float altitudeGetLastTemperatureC() { return g_lastTemperatureC; }
bool  altitudeIsHolding()      { return g_stickHoldActive; }
float altitudeGetHoldTargetCm() { return g_holdAltitudeCm; }

void altitudeResetController() {
    resetControllerState();
    // 解鎖起飛視為「一開始就是安靜的」，第一個 tick 就會鎖定當下高度
    // (此時剛校準完地面氣壓、估計值本來就 ≈0)，滿足「起飛前高度=0cm」。
    g_holdAltitudeCm = g_altEstM * 100.0f;
}

float altitudeManualTick(float desiredManualBase, float outer_dt, bool armed) {
    g_dbg = {}; g_mixUp = g_mixDown = false;
    // ---- 準備：讓下次進入 Hold 模式時能從當下高度 bumpless 接手 ----
    g_velIntegral      = 0.0f;
    g_velErrPrev       = 0.0f;
    g_pendingHoldEntryDBumpless = true; // 只做D項保護，不觸發保守起飛斜率窗 (見上方十版說明)
    g_holdAltitudeCm   = g_altEstM * 100.0f; // 持續同步當下高度，隨時可平滑接手
    g_stickHoldActive  = true;  // 見 2026-08 八版修正：切回 Hold 一律先鎖定當下高度，不重新解讀搖桿位置
    g_wasStickHoldMode = true;
    g_quietSinceMs     = millis();
    g_stickFilterInitialized = false;

    if (!armed || outer_dt <= 0.0f) {
        g_motorBaseSlewed = 0.0f;
        g_heldMotorBase   = 0.0f;
        g_wasHoldModeLastCall = false;
        return 0.0f;
    }

    // ---- 輸出：剛從 Hold 模式切出來的短時窗內，用保守斜率交接 ----
    // (共用起飛短時窗同一組常數，理由對稱：Hold 模式下搖桿可能停在
    // 任何位置，切到手動瞬間直接透傳搖桿位置對應的推力，可能跟 Hold
    // 當下正在輸出的推力差很多，造成推力驟升/驟降。)
    if (g_wasHoldModeLastCall) {
        g_holdExitMs = millis();
    }
    g_wasHoldModeLastCall = false;

    bool inHandoffWindow = (millis() - g_holdExitMs) < ALT_STARTUP_SLEW_WINDOW_MS;
    if (inHandoffWindow) {
        float maxStep = ALT_STARTUP_SLEW_PWM_PER_S * outer_dt;
        float step = constrain(desiredManualBase - g_motorBaseSlewed, -maxStep, maxStep);
        g_motorBaseSlewed += step;
    } else {
        // 交接時窗過後完全透傳，維持手動模式該有的直接反應速度
        g_motorBaseSlewed = desiredManualBase;
    }

    g_heldMotorBase = g_motorBaseSlewed;
    return g_heldMotorBase;
}

float altitudeControl(unsigned long throttle_us, float outer_dt,
                       bool armed, bool groundHold) {
    // 🛠️ 2026-08 九版：標記本次呼叫是 Hold 模式路徑，供 altitudeManualTick()
    // 偵測「剛從 Hold 切到手動」的邊緣，觸發反向斜率交接保護。
    g_wasHoldModeLastCall = true;

    if (!armed || groundHold || outer_dt <= 0.0f) {
        resetControllerState();
        g_holdAltitudeCm = g_altEstM * 100.0f; // 保持跟當下高度同步，隨時可平滑接手
        return 0.0f;
    }

    // ---- 搖桿動作偵測：輕度低通後取變化速率，Schmitt trigger 判斷 ----
    if (!g_stickFilterInitialized) {
        // 剛從地面/重置狀態進入主動控制：用當下實際搖桿值初始化濾波器，
        // 而不是假設從 1500 開始，避免第一個 tick 就算出虛假的巨大速率。
        g_stickFilteredUs = (float)throttle_us;
        g_stickPrevFilteredUs = (float)throttle_us;
        g_stickFilterInitialized = true;
    }
    g_stickFilteredUs += ((float)throttle_us - g_stickFilteredUs) * ALT_STICK_FILTER_ALPHA;
    float stickRateUsPerS = (g_stickFilteredUs - g_stickPrevFilteredUs) / outer_dt;
    g_stickPrevFilteredUs = g_stickFilteredUs;

    if (g_stickHoldActive) {
        if (fabsf(stickRateUsPerS) > ALT_STICK_MOVE_EXIT_RATE_US_S) {
            g_stickHoldActive = false; // 偵測到明顯推動作，離開 Hold 進入 Rate
        }
    } else {
        if (fabsf(stickRateUsPerS) < ALT_STICK_QUIET_ENTER_RATE_US_S) {
            if (millis() - g_quietSinceMs > ALT_STICK_QUIET_HOLD_MS) {
                g_stickHoldActive = true;              // 安靜夠久，鎖定
                g_holdAltitudeCm  = g_altEstM * 100.0f; // 用「當下高度」鎖定，不論搖桿停在哪
            }
        } else {
            g_quietSinceMs = millis(); // 還在動，持續刷新「安靜起點」
        }
    }

    // ---- 依 Hold/Rate 子模式決定目標垂直速度 ----
    float targetVelCms;
    if (g_stickHoldActive) {
        float altErrorCm = g_holdAltitudeCm - (g_altEstM * 100.0f);
        targetVelCms = constrain(altErrorCm * ALT_POS_KP,
                                  -ALT_MAX_CLIMB_RATE_CMS, ALT_MAX_CLIMB_RATE_CMS);
    } else {
        // 🛠️ 修正 (2026-08 四版)：中性點改成貼著地面死區上緣
        // (ALT_STICK_NEUTRAL_US)，而不是整個行程的物理中點 1500——
        // 理由見 altitude.h 對 ALT_STICK_NEUTRAL_US 的說明。下降區跟
        // 爬升區分開映射、各自獨立限幅 (下降本來就該比爬升慢，且下降
        // 區行程短，用同一個大上限會太陡、太敏感)。
        // 🛠️ 修正 (2026-08 七版)：中性點附近留一個小死區，搖桿沒有精準
        // 停在數學交叉點也視為 0 速度，避免殘留的微小指令讓飛手覺得
        // 「過中點附近還是會緩慢飄」。
        if (throttle_us > ALT_STICK_NEUTRAL_US + ALT_STICK_NEUTRAL_DEADBAND_US) {
            float norm = (float)(throttle_us - (ALT_STICK_NEUTRAL_US + ALT_STICK_NEUTRAL_DEADBAND_US))
                       / (float)(2000 - (ALT_STICK_NEUTRAL_US + ALT_STICK_NEUTRAL_DEADBAND_US));
            norm = constrain(norm, 0.0f, 1.0f);
            targetVelCms = norm * ALT_MAX_CLIMB_RATE_CMS;
        } else if (throttle_us < ALT_STICK_NEUTRAL_US - ALT_STICK_NEUTRAL_DEADBAND_US) {
            float norm = (float)((ALT_STICK_NEUTRAL_US - ALT_STICK_NEUTRAL_DEADBAND_US) - throttle_us)
                       / (float)((ALT_STICK_NEUTRAL_US - ALT_STICK_NEUTRAL_DEADBAND_US) - ALT_GROUND_STICK_THRESHOLD_US);
            norm = constrain(norm, 0.0f, 1.0f);
            targetVelCms = -norm * ALT_MAX_DESCEND_RATE_CMS;
        } else {
            targetVelCms = 0.0f; // 中性死區內：0 速度指令
        }
    }

    // ---- Bumpless：地面旁路剛解除、Hold/Rate 子模式剛切換、或剛從手動模式
    //      切回來，這一 tick 的微分項用「這一刻算出來的真實誤差」直接當
    //      err_prev，避免尖峰 ----
    bool justLeftGround = g_wasGroundHold;
    bool justEnteredFromManual = g_pendingHoldEntryDBumpless;
    bool justSwitchedMode = (g_wasStickHoldMode != g_stickHoldActive);
    bool justEnteredHold = justSwitchedMode && g_stickHoldActive; // 特別是 Rate→Hold 這個方向
    g_wasGroundHold    = false;
    g_pendingHoldEntryDBumpless = false;
    g_wasStickHoldMode = g_stickHoldActive;

    // 🛠️ 2026-08 十版：保守起飛斜率窗只在「真正離開地面死區」時觸發
    // (justLeftGround)，不能被 justEnteredFromManual (手動→Hold 切換)
    // 一起帶到——那是已經在空中飛行時的模式切換，應該用寬鬆的巡航斜率，
    // 讓 PID 能立即全力響應，而不是被限制在 300 PWM/s 追不上。
    // 🛠️ 2026-08 十一版：起飛短時窗的判斷已經被下面的「有效前饋緩爬升」
    // 機制取代 (更精準地只針對前饋這個開迴路猜測做保護，不再連帶限制
    // PID 的動態修正速度)，這裡不再需要單獨計時。

    // 🛠️ 修正 (2026-08 七版)：從 Rate 模式切回 Hold 的瞬間，把積分項
    // 部分洩放掉。持續爬升/下降期間，errVel 長時間同號，積分會累積出
    // 一個不小的值；切回 Hold 後這個殘留積分還是會繼續多推/多拉一段
    // 時間的力，直到後續反向誤差把它慢慢中和掉，飛手看起來就像「放手
    // 後還會繼續緩慢爬升一段時間才穩定」。這裡直接洩放掉大部分 (保留
    // 30%)，讓 Hold 幾乎是從乾淨的積分狀態開始守住新的高度基準，同時
    // 保留一點點延續性，不會完全變成硬重置的 bump。
    if (justEnteredHold) {
        g_velIntegral *= 0.3f;
    }

    float curVelCms = g_velEstMs * 100.0f;
    float errVel = targetVelCms - curVelCms;

    if (justLeftGround || justSwitchedMode || justEnteredFromManual) {
        g_velErrPrev = errVel; // 這一 tick 的 d 項會是 0
    }

    // 🛠️ 2026-08 十一版：Hold 模式啟動的瞬間 (真正離地、或手動切過來)，
    // 讓「有效前饋」從當下實際輸出開始，而不是直接假設 ALT_HOVER_
    // MOTOR_BASE 一定對。
    if (justLeftGround || justEnteredFromManual) {
        g_effectiveHoverFF = g_motorBaseSlewed;
    }
    // 每個 tick 都朝真正的懸停前饋值緩慢逼近，猜錯的話這裡的緩衝時間
    // 讓 PID 動態修正 (下面 pidOut，不受此限制) 有機會先偵測到誤差、
    // 反向修正，不會被錯誤的前饋值瞬間主導。
    float ffMaxStep = ALT_FF_RAMP_PWM_PER_S * outer_dt;
    float ffStep = constrain(ALT_HOVER_MOTOR_BASE - g_effectiveHoverFF, -ffMaxStep, ffMaxStep);
    g_effectiveHoverFF += ffStep;

    float dVel = (errVel - g_velErrPrev) / outer_dt;
    g_velErrPrev = errVel;

    // AW1: directional conditional integration. Limits are checked with the
    // candidate, then the output is RECOMPUTED with the accepted integral.
    const bool mixerUp = g_mixUp, mixerDown = g_mixDown;
    g_mixUp = g_mixDown = false;
    const float p = errVel * ALT_VEL_KP;
    const float d = dVel * ALT_VEL_KD;
    const float candidate = constrain(g_velIntegral + errVel * outer_dt,
                                     -ALT_VEL_INT_LIMIT, ALT_VEL_INT_LIMIT);
    const float trial = g_effectiveHoverFF + p + ALT_VEL_KI * candidate + d;
    const float maxStep = ALT_CRUISE_SLEW_PWM_PER_S * outer_dt;
    const float bounded = constrain(trial, ALT_OUTPUT_MIN_PWM, ALT_OUTPUT_MAX_PWM);
    const float reachable = constrain(g_motorBaseSlewed +
        constrain(bounded - g_motorBaseSlewed, -maxStep, maxStep),
        ALT_OUTPUT_MIN_PWM, ALT_OUTPUT_MAX_PWM);
    const bool blockUp = trial > reachable + 0.0001f || mixerUp;
    const bool blockDown = trial < reachable - 0.0001f || mixerDown;
    const float deltaI = ALT_VEL_KI * (candidate - g_velIntegral);
    const bool iBlocked = (deltaI > 0.0f && blockUp) ||
                          (deltaI < 0.0f && blockDown);
    if (!iBlocked) g_velIntegral = candidate;

    const float raw = g_effectiveHoverFF + p + ALT_VEL_KI * g_velIntegral + d;
    const float limited = constrain(raw, ALT_OUTPUT_MIN_PWM, ALT_OUTPUT_MAX_PWM);
    g_motorBaseSlewed = constrain(g_motorBaseSlewed +
        constrain(limited - g_motorBaseSlewed, -maxStep, maxStep),
        ALT_OUTPUT_MIN_PWM, ALT_OUTPUT_MAX_PWM);
    g_heldMotorBase = g_motorBaseSlewed;
    g_dbg = {g_effectiveHoverFF, p, ALT_VEL_KI * g_velIntegral, d,
             raw, g_heldMotorBase, targetVelCms,
             blockUp, blockDown, iBlocked, mixerUp, mixerDown};
    return g_heldMotorBase;
}
