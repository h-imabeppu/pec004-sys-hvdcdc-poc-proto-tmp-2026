/*@S@************************************************************************************************/
/*! @addtogroup DCC
    @{
    @file       DabEpsLut.h
    @brief      放電用の一次側EPS付加角をルックアップテーブルから求める。
*****************************************************************************************************/
#ifndef MID_DCC_DABEPSLUT_H_
#define MID_DCC_DABEPSLUT_H_

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#ifndef D_DCC_EPS_SLEW_ENABLE
#define D_DCC_EPS_SLEW_ENABLE (0)
#endif /* D_DCC_EPS_SLEW_ENABLE */

#define D_DCC_EPS_SAMPLE_MAX_AGE_CYCLES (8U) /* 基準PWM割り込みで数える計測の有効期限。 */
#define D_DCC_EPS_ALL_DABS (0x7U)

/*! @enum  e_Dcc_EpsStatus
    @brief LUT運転、計測、位相指令の状態。
*/
typedef enum
{
    E_DCC_EPS_OFF = 0,
    E_DCC_EPS_WAIT_SAMPLE,
    E_DCC_EPS_VALID,
    E_DCC_EPS_INVALID_SAMPLE,
    E_DCC_EPS_NONPOSITIVE_POWER,
    E_DCC_EPS_STALE_SAMPLE,
    E_DCC_EPS_INVALID_SELECTION,
    E_DCC_EPS_INVALID_SPS
} e_Dcc_EpsStatus;

/*! @struct st_Dcc_EpsLutResult
    @brief  LUT補間結果。
*/
typedef struct
{
    float angle;           /**< 一次側Leg2への付加角度［度］。 */
    e_Dcc_EpsStatus status; /**< 計測値の判定と補間結果の状態。 */
} st_Dcc_EpsLutResult;

/****************************************************************************************************/
/*! @fn         Dcc_EpsSampleExpired
    @brief      符号なしの経過周期数から計測の有効期限を判定する。
    @param[in]  lu32_now 現在の基準PWM周期カウンタ値。
    @param[in]  lu32_sample_tick 計測時の基準PWM周期カウンタ値。
    @return     trueは期限切れ、falseは期限内。
*****************************************************************************************************/
static inline bool Dcc_EpsSampleExpired(uint32_t lu32_now, uint32_t lu32_sample_tick)
{
    return (lu32_now - lu32_sample_tick) >= D_DCC_EPS_SAMPLE_MAX_AGE_CYCLES;
}

/****************************************************************************************************/
/*! @fn         Dcc_EpsDabMask
    @brief      起動時の相選択値をDABのビットマスクに変換する。
    @param[in]  lu16_selection 0は全相、1～3はDAB1～3の単機。
    @return     ビット0～2はDAB1～3。不正な相選択は0。
*****************************************************************************************************/
static inline uint16_t Dcc_EpsDabMask(uint16_t lu16_selection)
{
    if (lu16_selection == 0U)
    {
        return D_DCC_EPS_ALL_DABS;
    }
    return lu16_selection <= 3U ? (uint16_t)(1U << (lu16_selection - 1U)) : 0U;
}

/****************************************************************************************************/
/*! @fn         Dcc_EpsClamp
    @brief      入力値を指定範囲の上下限で制限する。
    @param[in]  lf32_value 制限する値。
    @param[in]  lf32_low 下限値。
    @param[in]  lf32_high 上限値。
    @return     範囲内なら入力値、範囲外なら最も近い端の値。
*****************************************************************************************************/
static inline float Dcc_EpsClamp(float lf32_value, float lf32_low, float lf32_high)
{
    return lf32_value < lf32_low ? lf32_low : (lf32_value > lf32_high ? lf32_high : lf32_value);
}

/****************************************************************************************************/
/*! @fn         Dcc_EpsInterval
    @brief      昇順の軸上で範囲内の補間区間を二分探索する。
    @param[in]  lf32_axis 2点以上の昇順の格子点。
    @param[in]  lu16_count 格子点数。
    @param[in]  lf32_value 軸の範囲に制限済みの入力値。
    @return     補間区間の下側の添字。入力値が軸の上限なら最後の区間を返す。
*****************************************************************************************************/
static inline uint16_t Dcc_EpsInterval(const float *lf32_axis, uint16_t lu16_count, float lf32_value)
{
    uint16_t lu16_lo = 0U;
    uint16_t lu16_hi = lu16_count - 1U;

    while ((lu16_hi - lu16_lo) > 1)
    {
        const uint16_t lu16_mid = (lu16_lo + lu16_hi) / 2U;
        if (lf32_value < lf32_axis[lu16_mid])
        {
            lu16_hi = lu16_mid;
        }
        else
        {
            lu16_lo = lu16_mid;
        }
    }
    return lu16_lo;
}

/****************************************************************************************************/
/*! @fn         Dcc_EpsLerp
    @brief      2点の値を線形補間する。
    @param[in]  lf32_low 下側の値。
    @param[in]  lf32_high 上側の値。
    @param[in]  lf32_weight 下側を0、上側を1とした区間内の比率。
    @return     補間値。
*****************************************************************************************************/
static inline float Dcc_EpsLerp(float lf32_low, float lf32_high, float lf32_weight)
{
    return lf32_low + (lf32_high - lf32_low) * lf32_weight;
}

/****************************************************************************************************/
/*! @fn         Dcc_EpsLookup
    @brief      電池電圧と1相当たりの放電出力電力から一次側EPS付加角を補間する。
    @param[in]  lf32_volt_bat 電池電圧［V］。
    @param[in]  lf32_volt_out 放電出力電圧［V］。
    @param[in]  lf32_current_out 放電出力電流［A］。符号反転や絶対値化は行わない。
    @param[in]  lu16_dab_mask 選択したDABのビットマスク。
    @return     補間角と状態。計測不正または非正電力では0度と該当状態を返す。
*****************************************************************************************************/
static inline st_Dcc_EpsLutResult Dcc_EpsLookup(
    float lf32_volt_bat, float lf32_volt_out, float lf32_current_out, uint16_t lu16_dab_mask)
{
    /* 縦軸は電池電圧［V］、横軸は1相当たりの放電出力［kW/相］、表値は一次Leg2への付加角［度］。 */
    static const float kVoltages[] = {250.0F, 260.0F, 270.0F, 280.0F, 290.0F, 300.0F, 312.0F};
    static const float kPowers[] = {0.01F, 0.1F, 1.0F, 2.0F, 3.0F, 4.0F, 5.0F,
                                    6.0F, 7.0F, 8.0F, 9.0F, 10.0F, 10.38F};
    static const float kAngles[7][13] =
    {
        {25, 25, 25, 25, 4,    7,  10,    12,    22.5F, 25,    30,    30,    30},
        {35, 35, 35, 25, 19,   10, 15,    15,    25,    27.5F, 32.5F, 35,    35},
        {45, 45, 40, 40, 28.5F,25, 25,    25,    27.5F, 32.5F, 34,    35,    35},
        {45, 45, 45, 45, 40,   32.5F, 30.8F, 31, 33,    35,    37.5F, 40,    40},
        {60, 60, 50, 50, 50,   43,    36.5F, 36, 36,    38,    40,    42.5F, 42.5F},
        {55, 55, 60, 60, 55,   49,    45,    41, 41,    41,    42.5F, 45,    45},
        {70, 70, 70, 70, 65,   60,    56,    49, 46.5F, 45,    45,    50,    50}
    };
    const uint16_t lu16_volt_count = sizeof(kVoltages) / sizeof(kVoltages[0]);
    const uint16_t lu16_power_count = sizeof(kPowers) / sizeof(kPowers[0]);
    const float lf32_power_total_kw = (lf32_volt_out * lf32_current_out) * 0.001F;
    float lf32_power_phase_kw;
    float lf32_volt_weight;
    float lf32_power_weight;
    uint16_t i;
    uint16_t j;

    if (!isfinite(lf32_volt_bat) || !isfinite(lf32_volt_out) || !isfinite(lf32_current_out)
        || !isfinite(lf32_power_total_kw) || lf32_volt_bat <= 0.0F || lf32_volt_out <= 0.0F)
    {
        return (st_Dcc_EpsLutResult){0.0F, E_DCC_EPS_INVALID_SAMPLE};
    }
    if (lf32_power_total_kw <= 0.0F)
    {
        return (st_Dcc_EpsLutResult){0.0F, E_DCC_EPS_NONPOSITIVE_POWER};
    }

    /*
     * 装置全体の出力を運転相数で均等換算する。相ごとの実測電力ではない。
     * 有効な入力だけを表の端点に収めて外挿を避ける。この範囲制限は機器の運転許容範囲とは別。
     */
    lf32_volt_bat = Dcc_EpsClamp(lf32_volt_bat, kVoltages[0], kVoltages[lu16_volt_count - 1U]);
    lf32_power_phase_kw = lu16_dab_mask == D_DCC_EPS_ALL_DABS
        ? lf32_power_total_kw / 3.0F : lf32_power_total_kw;
    lf32_power_phase_kw = Dcc_EpsClamp(
        lf32_power_phase_kw, kPowers[0], kPowers[lu16_power_count - 1U]);
    /* 軸の刻みは一定ではないため、実際の格子間隔から重みを求め、電力軸、電圧軸の順で補間する。 */
    i = Dcc_EpsInterval(kVoltages, lu16_volt_count, lf32_volt_bat);
    j = Dcc_EpsInterval(kPowers, lu16_power_count, lf32_power_phase_kw);
    lf32_volt_weight = (lf32_volt_bat - kVoltages[i]) / (kVoltages[i + 1U] - kVoltages[i]);
    lf32_power_weight = (lf32_power_phase_kw - kPowers[j]) / (kPowers[j + 1U] - kPowers[j]);

    return (st_Dcc_EpsLutResult){
        Dcc_EpsLerp(Dcc_EpsLerp(kAngles[i][j], kAngles[i][j + 1U], lf32_power_weight),
                    Dcc_EpsLerp(kAngles[i + 1U][j], kAngles[i + 1U][j + 1U], lf32_power_weight),
                    lf32_volt_weight),
        E_DCC_EPS_VALID
    };
}

/****************************************************************************************************/
/*! @fn         Dcc_EpsNextAngle
    @brief      前回反映済みの角度から次回適用するEPS角を求める。
    @param[in]  lf32_applied_deg 前回反映済みの角度［度］。
    @param[in]  lf32_target_deg 今回の目標角度［度］。
    @return     制限有効時は1回につき最大±2度進めた角度、既定では目標角度そのもの。
*****************************************************************************************************/
static inline float Dcc_EpsNextAngle(float lf32_applied_deg, float lf32_target_deg)
{
#if D_DCC_EPS_SLEW_ENABLE
    return lf32_applied_deg + Dcc_EpsClamp(lf32_target_deg - lf32_applied_deg, -2.0F, 2.0F);
#else
    (void)lf32_applied_deg;
    return lf32_target_deg;
#endif /* D_DCC_EPS_SLEW_ENABLE */
}

#endif /* MID_DCC_DABEPSLUT_H_ */

/**@}*/
