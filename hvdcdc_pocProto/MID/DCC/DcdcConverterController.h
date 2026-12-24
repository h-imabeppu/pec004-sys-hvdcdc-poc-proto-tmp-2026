/*
 * DcdcConverterController.h
 * DCDC converter circuit controller.
 *  Created on: 2024/10/01
 *      Author: 7004009
 */

#ifndef MID_DCC_DCDCCONVERTERCONTROLLER_H_
#define MID_DCC_DCDCCONVERTERCONTROLLER_H_

typedef enum {
    E_DCC_STATE_STANDBY  = 0,     /* DCC停止 */
    E_DCC_STATE_PRECHARGE,        /* DCCプリチャージ */
    E_DCC_STATE_READY,            /* 準備完了（コンデンサCV維持） */
    E_DCC_STATE_CHARGING,         /* 充電モード */
    E_DCC_STATE_DISCHARGING       /* 放電モード */
} e_Dcc_State;

/* サブモード定義 */
typedef enum {
    E_DCC_SUBMODE_INIT = 0,
    E_DCC_SUBMODE_PRECHARGE_STEP1,      /* プリチャージSTEP1 */
    E_DCC_SUBMODE_PRECHARGE_STEP2,      /* プリチャージSTEP2 */      
    E_DCC_SUBMODE_PRECHARGE_STEP3,      /* プリチャージSTEP3 */
    E_DCC_SUBMODE_PRECHARGE_STEP4,      /* プリチャージSTEP4 */
    E_DCC_SUBMODE_CAP_CHARGE,           /* コンデンサ充電モード  */
    E_DCC_SUBMODE_CC_CHARGE,            /* 定電流充電モード*/
    E_DCC_SUBMODE_CV_CHARGE,            /* 定電圧充電モード */
    E_DCC_SUBMODE_DISCHARGE,            /* 放電モード */
    E_DCC_SUBMODE_EXTRA                 /* 仮設定            */
} e_Dcc_SubMode;

/*  放電出力テーブル設定用    */
/*  DAB番号     */
typedef enum
{
    E_DCHG_DAB1 = 0,
    E_DCHG_DAB2,
    E_DCHG_DAB3,
    E_DCHG_DAB_NUM
} e_Dchg_DabNo;

/*  LEG番号     */
typedef enum
{
    E_DCHG_LEG1 = 0,
    E_DCHG_LEG2,
    E_DCHG_LEG3,
    E_DCHG_LEG4,
    E_DCHG_LEG_NUM
} e_Dchg_LegNo;

/*  放電_PWM出力先設定   */
static const uint32_t gau32_DabEpwmBase[E_DCHG_DAB_NUM]
                                        [E_DCHG_LEG_NUM] =
{
    {EPWM1_BASE,  EPWM2_BASE,  EPWM3_BASE,  EPWM4_BASE},
    {EPWM5_BASE,  EPWM8_BASE,  EPWM7_BASE,  EPWM9_BASE},
    {EPWM10_BASE, EPWM13_BASE, EPWM14_BASE, EPWM17_BASE}
};

/*  構造体設定      */
/* @brief DAB/LEG位相シフト制御情報 */
typedef struct
{    
    int16_t     s16_TbPhs;                /*< TBPHS設定値（符号付き） */
    float32_t   f32_PhaseShiftIntegral;   /*< PI積分値 */
    float32_t   f32_FeedbackCurrent;      /*< フィードバック電流 */
} st_Dab_PhaseShiftState;

/* グローバル変数宣言 */

/* Duty・Period計算方法検索用 */
/* テーブル構造体 */
typedef struct {
    e_Dcc_SubMode e_sub_mode;      /* サブモード */
    uint16_t u16_conv_mode;        /* 変換モード */
    uint8_t u8_ctrl_type;          /* 制御種別: 0=増分, 1=PI, 2=初期化 */
    float32_t f32_duty_step;       /* Duty増分[0.01%/1ms] */
    float32_t f32_freq_step;       /* Freq増分[kHz/1ms] */
    float32_t f32_duty_min;        /* Duty最小値[0.01%] */
    float32_t f32_duty_max;        /* Duty最大値[0.01%] */
    float32_t f32_freq_min;        /* Freq最小値[kHz] */
    float32_t f32_freq_max;        /* Freq最大値[kHz] */
    uint16_t u16_tbprd_fix;        /* 固定TBPRD値[カウント] */
    uint16_t u16_cmpa_fix;         /* 固定CMPA値[カウント] */
    uint16_t u16_dbred_fix;        /* 固定デッドバンドRED値[カウント] */
    uint16_t u16_dbfed_fix;        /* 固定デッドバンドFED値[カウント] */
    uint16_t u16_phase_min;        /* フェーズシフト最小値[カウント] */
    uint16_t u16_phase_max;        /* フェーズシフト最大値[カウント] */
} st_Dcc_PwmControlTable;

/* テーブルサイズ   */
#define D_DCC_CONV_MODE_TABLE_SIZE     (sizeof(cst_Dcc_PwmControlTable) / sizeof(cst_Dcc_PwmControlTable[0]))
extern const st_Dcc_PwmControlTable cst_Dcc_PwmControlTable[];

/**
 * @brief 周波数PI制御パラメータ構造体
 */
typedef struct {
    float32_t f32_kp;           /* 比例ゲイン [kHz/V] or [kHz/A] */
    float32_t f32_ki;           /* 積分ゲイン [kHz/V] or [kHz/A] */
    float32_t f32_i_term;       /* 積分項 [kHz] */
    float32_t f32_i_min;        /* 積分項下限 [kHz] */
    float32_t f32_i_max;        /* 積分項上限 [kHz] */
    float32_t f32_freq_min;     /* 周波数下限 [kHz] */
    float32_t f32_freq_max;     /* 周波数上限 [kHz] */
} st_Dcc_PiParam_Freq_t;

/*! @struct st_Dcc_DiffPiData
    @brief  差分形PI制御のデータを保持する構造体
            前回誤差・前回操作量(ope)をそれぞれ保持し、
            モード(CAP_CHARGE/CC_CHARGE/CV_CHARGE)毎に独立して使用する。
*/
typedef struct {
    float32_t f32_ErrOld;   /* 前回誤差                     */
    float32_t f32_OpeOld;   /* 前回出力値（周波数換算値）値） */
} st_Dcc_DiffPiData;

/*
 * マクロ定義 
 */

/* ========================================
 * 基本パラメータ
 * ======================================== */
#define ABS_F(x)                    ((x) < 0.0f ? -(x) : (x))  /* 絶対値変換用マクロ */
#define D_DCC_CTRL_CYCLE_US         (100.0f)                   /* メイン周期 100[us] */
#define D_DCC_TBCLK                 (200000000.0f)             /* ePWMタイムベースクロック周波数 [Hz] */
#define D_CHG_ADC_TIMER_PERIOD_US   (100.0f)                   /* CHG_ADC_timer周期[us] (10kHz) */

/* ========================================
 * 変換モード定義
 * ======================================== */
#define D_DCC_CONV_MODE_PERIOD_VAR         (0U)  /* Duty固定・周期可変 */
#define D_DCC_CONV_MODE_DUTY_VAR           (1U)  /* Duty可変・周期固定 */
#define D_DCC_CONV_MODE_FIX_VAR            (2U)  /* 固定出力 */
#define D_DCC_CONV_MODE_PHASE_VAR          (3U)  /* フェーズシフト可変 */
#define D_DCC_CONV_MODE_DUTY_PERIOD_VAR    (4U)  /* Duty可変・周期可変 */

/* ========================================
 * 制御種別定義
 * ======================================== */
#define D_DCC_CTRL_TYPE_STEP        0U                         /* 増分制御 */
#define D_DCC_CTRL_TYPE_PI          1U                         /* PI制御 */
#define D_DCC_CTRL_TYPE_INIT        2U                         /* 初期化のみ */

/* ========================================
 * 初期化フラグ定義
 * ======================================== */
#define D_DCC_INIT_DISABLE          0U                         /* 初期化しない（前回値継続） */
#define D_DCC_INIT_ENABLE           1U                         /* 初期化する */

/* ========================================
 * アイソレーション制御定義
 * ======================================== */
#define D_DCC_ISO_ON                (1u)                       /* ON */
#define D_DCC_ISO_OFF               (0u)                       /* OFF */

/* ========================================
 * 指令モード定義
 * ======================================== */
#define D_DCC_REQ_MODE_NON          (0u)                       /* 指令なし */
#define D_DCC_REQ_MODE_CC           (1u)                       /* CC指令 */
#define D_DCC_REQ_MODE_CV           (2u)                       /* CV指令 */

/* ========================================
 * 電圧差定義（プリチャージ遷移用）
 * ======================================== */
#define D_DCC_PRECHARGE_DIFF_MIN    (-4.0f)                    /* 電池電圧 > 出力電圧 - 4 */
#define D_DCC_PRECHARGE_DIFF_MAX    (-2.0f)                    /* 電池電圧 < 出力電圧 - 2 */

/* ========================================
 * 電圧差定義（CC/CV開始条件）
 * ======================================== */
#define D_DCC_CHG_DIFF_MIN          (-5.0f)                    /* 電池電圧 > 出力電圧 - 5 */
#define D_DCC_CHG_DIFF_MAX          (0.0f)                     /* 電池電圧 < 出力電圧 */

/* ========================================
 * 電圧差絶対値条件
 * ======================================== */
#define D_DCC_DIFF_ABS_MAX          (5.0f)                     /* |出力電圧 - 電池電圧| < 5 */

/* ========================================
 * 出力電圧しきい値
 * ======================================== */
#define D_DCC_VOUT_STEP1_TH         (150.0f)                   /* プリチャージSTEP1判定用 */
/* ========================================
 * バッテリ電圧しきい値
 * ======================================== */
#define D_DCC_VBAT_LOW_TH           (300.0f)                   /* バッテリ電圧 < 300 */

/* ========================================
 * 放電関連定義
 * ======================================== */
#define D_DCC_DCHG_VOLT_DIFF_MAX    0.0f                       /* インラッシュ電流規定値 仕様未確定 */

/* ========================================
 * Duty関連定義
 * ======================================== */
/* Duty初期値 */
#define D_DCC_DUTY_INIT_ZERO        0.0f                       /* Duty初期値 0% */
#define D_DCC_DUTY_INIT_50          5000.0f                    /* Duty固定値 50% (0.01[%]) */

/* Dutyスルーレート */
#define D_DCC_DUTY_SLEW_STEP1       1.25f                      /* プリチャージStep 1: 1.25%/20ms */
#define D_DCC_DUTY_SLEW_STEP2       10.0f                      /* プリチャージStep 2: 10%/10ms */

/* Duty範囲 [0.01%] */
#define D_DCC_DUTY_MIN_ZERO         0.0f                       /* Duty最小値 0% (0.01[%]) */
#define D_DCC_DUTY_MIN_10           100.0f                     /* Duty最小値 10% (0.01[%]) */
#define D_DCC_DUTY_MAX_10           100.0f                     /* Duty最大値 10% (0.01[%]) */
#define D_DCC_DUTY_MAX_50           5000.0f                    /* Duty最大値 50% (0.01[%]) */
#define D_DCC_DUTY_MAX_100          10000.0f                   /* Duty最大値 100% (0.01[%]) */

/* Duty固定値 [0.01%] */
#define D_DCC_DUTY_FIX_50           5000.0f                    /* Duty固定値 50% (0.01[%]) */

/* Duty出力制限 [0.01%] */
#define D_DCC_DUTY_MAX              (10000.0f)                 /* Duty上限 100.00% */
#define D_DCC_DUTY_MIN              (0.0f)                     /* Duty下限 0.00% */

/* Duty分解能（参考値） */
#define D_DCC_DUTY_RESOLUTION       (0.01f)                    /* Duty分解能 [%] */
#define D_DCC_DUTY_SCALE            (100.0f)                   /* 内部表現倍率（0.01%単位化） */

/* ========================================
 * Freq関連定義
 * ======================================== */
/* Freq初期値 [kHz] */
#define D_DCC_FREQ_INIT_ZERO        0.0f                       /* Freq初期値なし */
#define D_DCC_FREQ_INIT_70K         70.0f                      /* Freq初期値 70kHz */
#define D_DCC_FREQ_INIT_200K        200.0f                     /* Freq初期値 200kHz */
#define D_DCC_FREQ_INIT_260K        260.0f                     /* Freq初期値 260kHz */

/* Freqスルーレート [Hz/100us] */
#define D_DCC_FREQ_SLEW_GT100K      (-200.0f)                  /* 100kHz超過時 */
#define D_DCC_FREQ_SLEW_LE100K      (-25.0f)                   /* 100kHz以下時 */

/* Freq増分（メイン周期換算） [Hz/ms] */
#define D_DCC_FREQ_STEP_GT100K      (D_DCC_FREQ_SLEW_GT100K * (D_CHG_ADC_TIMER_PERIOD_US  / 100.0f))  /* -2000Hz/ms */
#define D_DCC_FREQ_STEP_LE100K      (D_DCC_FREQ_SLEW_LE100K * (D_CHG_ADC_TIMER_PERIOD_US  / 100.0f))  /* -250Hz/ms */
#define D_DCC_FREQ_STEP_NONE        0.0f                       /* Freq増分なし */

/* Freq範囲 [kHz] */
#define D_DCC_FREQ_MIN_ZERO         0.0f                       /* Freq最小値なし */
#define D_DCC_FREQ_MIN_40K          40.0f                      /* Freq最小値 40kHz */
#define D_DCC_FREQ_MIN_100K         100.0f                     /* Freq最小値 100kHz */
#define D_DCC_FREQ_MAX_100K         100.0f                     /* Freq最大値 100kHz */
#define D_DCC_FREQ_MAX_200K         200.0f                     /* Freq最大値 200kHz */
#define D_DCC_FREQ_MAX_260K         260.0f                     /* Freq最大値 260kHz */
#define D_DCC_FREQ_MAX_300K         300.0f                     /* Freq最大値 300kHz */

/* 周波数出力制限 [Hz] */
#define D_DCC_FREQ_MIN              (15000.0f)                 /* 周波数下限 15kHz */
#define D_DCC_FREQ_MAX              (60000.0f)                 /* 周波数上限 60kHz */

/* 周期時間 [us] */
#define D_DCC_PERIOD_70K            14.286f                    /* 1/70kHz = 14.286us */

/* ========================================
 * デッドバンド設定
 * ======================================== */
#define D_DCC_DEADBANDTIME          (400.0e-9f)                  /* deadband time [s] (400ns) */
#define D_DCC_CMPA_MIN              (1.0f)                       /* CPMA最小値 */
#define D_DCC_CMPA_DISCHARGE        (1000.0f)                      /* CPMA(放電) */

/* ========================================
 * PI制御ゲイン定義（Duty制御用）
 * ======================================== */
/* 積分値制限（アンチワインドアップ） [0.01%] */
#define D_DCC_I_DUTY_MAX            (8000.0f)                  /* 積分値上限 80.00% */
#define D_DCC_I_DUTY_MIN            (0.0f)                     /* 積分値下限 0.00% */
#define D_DCC_I_DUTY_FIX            (50.0f)                     /* 積分値下限 0.00% */

/* ========================================
 * PI制御ゲイン定義（周波数制御用）
 * ======================================== */
/* コンデンサCV（コンデンサ充電） */
#define D_DCC_KP_FREQ_CAP_CV        (5.0f)                     /* 比例ゲイン */
#define D_DCC_KI_FREQ_CAP_CV        (0.10f)                    /* 積分ゲイン */

/* CC充電（一定電流） */
#define D_DCC_KP_FREQ_CC            (10.0f)                    /* 比例ゲイン */
#define D_DCC_KI_FREQ_CC            (0.20f)                    /* 積分ゲイン */

/* CV充電（一定電圧） */
#define D_DCC_KP_FREQ_CV            (8.0f)                     /* 比例ゲイン */
#define D_DCC_KI_FREQ_CV            (0.15f)                    /* 積分ゲイン */

/* 汎用周波数制御 */
#define D_DCC_KP_FREQ               (10.0f)                    /* 比例ゲイン [Hz/V] or [Hz/A] */
#define D_DCC_KI_FREQ               (0.5f)                     /* 積分ゲイン [Hz/V] or [Hz/A] */

/* 積分値制限（アンチワインドアップ） [Hz] */
#define D_DCC_I_FREQ_MAX            (50000.0f)                 /* 積分値上限 50kHz */
#define D_DCC_I_FREQ_MIN            (20000.0f)                 /* 積分値下限 20kHz */

#define D_CHARGE_BAT_VOLT_AVG_REF_V (311.6f)                    /* 電池電圧平均値[V] */
#define D_CAP_CHARGE_BAT_VOLT_AVG_REF_V (308.6f)                /* 電池電圧平均値[V]    コンデンサ充電用(仮)   */
#define D_CC_CHARGE_CURRENT_REF_A (1.66f)                       /* 電池電流指令値[A] */
#define D_CV_CHARGE_BAT_VOLT_REF_V (311.6f)                     /* 電池電圧指令値[V] */
#define D_DCHG_CURR_REF_A (1.66f)                               /* 放電電流目標値[A] */
/* ========================================
 * PI制御ゲイン定義（差分PI計測用）
 * ======================================== */
#define D_DCC_CONST_A_CAP_CV    (2500.0f)                       /* コンデンサ充電用制御係数①     */
#define D_DCC_CONST_B_CAP_CV    (1500.0f)                       /* コンデンサ充電用制御係数②     */
#define D_DCC_CONST_A_CC        (2500.0f)                       /* CC充電用制御係数①            */
#define D_DCC_CONST_B_CC        (1500.0f)                       /* CC充電用制御係数②            */
#define D_DCC_CONST_A_CV        (2500.0f)                       /* CV充電用制御係数①            */
#define D_DCC_CONST_B_CV        (1500.0f)                       /* CV充電用制御係数②            */

/* ========================================
 * TBPRD固定値定義
 * ======================================== */
#define D_DCC_TBPRD_NONE            0U                         /* TBPRD固定値なし */
#define D_DCC_TBPRD_FIX_INIT        2000U                      /* 初期化モード用TBPRD */

/* ========================================
 * TBPRD範囲定義 TBPRD = (TBCLK / Fsw) / 2 - 1
 * ======================================== */
#define D_DCC_TBPRD_MIN             999U                        /* 最小TBPRD (200kHz対応) */
#define D_DCC_TBPRD_MAX             6665U                       /* 最大TBPRD (15kHz対応) */

#define D_DCC_TBPRD_200KHZ          499U                        /* TBPRD (200kHz対応) */
#define D_DCC_TBPRD_100KHZ          999U                        /* TBPRD (100kHz対応) */
#define D_DCC_TBPRD_40KHZ           2499U                       /* TBPRD (40kHz対応) */
#define D_DCC_TBPRD_FIX_70K         2856U                       /* 70kHz用TBPRD（フェーズシフトモード） */

/* ========================================
 * CMPA固定値定義
 * ======================================== */
#define D_DCC_CMPA_NONE             0U                         /* CMPA固定値なし */
#define D_DCC_CMPA_FIX_50           1428U                      /* 50% Duty用CMPA（TBPRD=2854時） */

/* ========================================
 * デッドバンド定義
 * ======================================== */
/* デッドバンド時間 = DBカウント × (1/TBCLK)
 * 例: 50カウント × (1/200MHz) = 250ns
 */
#define D_DCC_DB_NONE               0U                         /* デッドバンドなし */
#define D_DCC_DBRED_PHASE           50U                        /* Rising Edge Delay 250ns */
#define D_DCC_DBFED_PHASE           50U                        /* Falling Edge Delay 250ns */

/* ========================================
 * フェーズシフト範囲定義
 * ======================================== */
/* TBPRD */

/* Tbphs退避用情報 */
/* 位相シフト量制限値 */
#define D_DCC_PHASE_NONE            0U                         /* フェーズシフトなし */
#define D_DCC_PHASE_MIN             0U                         /* 位相シフト最小値 0° */
#define D_DCC_PHASE_MAX_70K         2856U                      /* 70kHz動作時のTBPRD基準値（TBPRD=2856時） */

/* 符号付き位相シフト量の範囲（DCC_CalcPhaseShift戻り値用） */
#define D_DCC_PHASE_CENTER          ((int16_t)(D_DCC_PHASE_MAX_70K / 2))     /* 中心値 1428 */
#define D_DCC_PHASE_SIGNED_MAX      ((int16_t)(D_DCC_PHASE_MAX_70K / 2))     /* 符号付き上限 +1428 */
#define D_DCC_PHASE_SIGNED_MIN      ((int16_t)(-(D_DCC_PHASE_MAX_70K / 2)))  /* 符号付き下限 -1428 */


/* 3相インターリーブ用の位相差 */
#define D_DCHG_TBPHS_BASE_DAB1      (0)                                     /* DAB1   0° */
#define D_DCC_PHASE_STEP_120  ((int16_t)(D_DCC_PHASE_MAX_70K  / 3))         /* 120°オフセット 2856 / 3 = 952*/
#define D_DCC_PHASE_STEP_240  ((int16_t)((D_DCC_PHASE_MAX_70K * 2) / 3))    /* 240°オフセット 5712 / 3 = 1904*/

/* スルーレート制限値 */
#define D_DCC_PHASE_SLEW_RATE       (20U)                      /* 位相シフト変化速度制限（符号付きに統一） */

/* ========================================
 * PI制御ゲイン定義（位相シフト制御用）
 * ======================================== */
/* PIゲイン */
#define D_DCC_PHASE_KP              (1.0f)                     /* 比例ゲイン:仮値 */
#define D_DCC_PHASE_KI              (0.05f)                    /* 積分ゲイン:仮値 */

/* 目標値入力範囲 */
#define D_DCC_PHASE_TARGET_MAX      (500.0f)                   /* 目標値上限 */
#define D_DCC_PHASE_TARGET_MIN      (0.0f)                     /* 目標値下限 */

/* フィードバック入力範囲 */
#define D_DCC_PHASE_FB_MAX          (500.0f)                   /* フィードバック上限 */
#define D_DCC_PHASE_FB_MIN          (0.0f)                     /* フィードバック下限 */

/* 積分項制限値（アンチワインドアップ） */
#define D_DCC_PHASE_INTEGRAL_MAX    (100.0f)                   /* 積分値上限 */
#define D_DCC_PHASE_INTEGRAL_MIN    (-100.0f)                  /* 積分値下限 */

//////////////////////ここから
/* ========================================
 * PreCharge Duty関連
 * ======================================== */

/* STEP1初期値 */
#define D_DCC_PRECHARGE_STEP1_DUTY_INIT      (0.0f)        /* Duty 0% */

/* STEP3/STEP4初期値 */
#define D_DCC_PRECHARGE_STEP3_DUTY_INIT      (5000.0f)     /* STEP3初期Duty 0.01[%]*/
#define D_DCC_PRECHARGE_STEP4_DUTY_INIT      (5000.0f)     /* STEP4初期Duty 0.01[%]*/

/* STEP遷移条件 */
#define D_DCC_PRECHARGE_STEP1_DUTY_TH        (1000.0f)     /* STEP1終了条件 Duty 0.01[%]*/
#define D_DCC_PRECHARGE_STEP2_DUTY_TH        (5000.0f)     /* STEP2終了条件 Duty 0.01[%]*/

/* STEP1制御 : Duty 0→10% (1.25%/20ms) */
#define D_DCC_PRECHARGE_DUTY_SLEW_STEP1      (1.25f)        /*STEP1 Dutyランプ率 [%/20ms]*/

#define D_DCC_PRECHARGE_STEP1_DUTY_INC \
    (D_DCC_PRECHARGE_DUTY_SLEW_STEP1 * 100.0f * \
    (D_CHG_ADC_TIMER_PERIOD_US / 20000.0f))               /*  STEP1 Duty増分(割り込み周期あたり) 0.01[%] */ 

/* STEP2制御 : Duty 10→50% (10%/10ms) */
#define D_DCC_PRECHARGE_DUTY_SLEW_STEP2      (10.0f)

#define D_DCC_PRECHARGE_STEP2_DUTY_INC \
    (D_DCC_PRECHARGE_DUTY_SLEW_STEP2 * 100.0f * \
    (D_CHG_ADC_TIMER_PERIOD_US / 10000.0f))                /*  STEP2 Duty増分(割り込み周期あたり) 0.01[%] */


/* ========================================
 * PreCharge Fsw関連
 * ======================================== */

/* STEP1/STEP2初期値 */
#define D_DCC_PRECHARGE_STEP1_FSW_INIT       (200.0f)      /* 200kHz */
#define D_DCC_PRECHARGE_STEP2_FSW_INIT       (200.0f)      /* 200kHz */

/* STEP3→STEP4遷移条件 */
#define D_DCC_PRECHARGE_STEP3_FSW_TH         (100.0f)      /* STEP3→STEP4判定周波数 [kHz] */

/* STEP3制御 : -0.2kHz/100us (= -200Hz/100us) */
#define D_DCC_PRECHARGE_FSW_SLEW_STEP3      (-0.2f)         /* STEP3 Fswランプ率 kHz/100us */

#define D_DCC_PRECHARGE_FSW_STEP3 \
    (D_DCC_PRECHARGE_FSW_SLEW_STEP3 * (D_CHG_ADC_TIMER_PERIOD_US / 100.0f))

/* STEP4制御 : -0.025kHz/100us (= -25Hz/100us) */
#define D_DCC_PRECHARGE_FSW_SLEW_STEP4      (-0.025f)

#define D_DCC_PRECHARGE_FSW_STEP4 \
    (D_DCC_PRECHARGE_FSW_SLEW_STEP4 * (D_CHG_ADC_TIMER_PERIOD_US / 100.0f))

/* ========================================
 * PreCharge 電圧条件
 * ======================================== */

#define D_DCC_PRECHARGE_STEP1_VOUT_TH        (150.0f)      /* STEP1→STEP2判定電圧 [V] */

/*  公開変数    */

/*  公開関数    */
/******************************************************************************
 * 関数プロトタイプ
 *****************************************************************************/
void DCC_init();
void DCC_main();
void DCC_StopAllPwmOutput();
void Dcc_SetState(e_Dcc_State lu16_state);
void Dcc_SetSubMode(e_Dcc_SubMode lu16_sub_mode);
void Dcc_SetPrechargeStart(uint16_t lu_PrechageStart);
uint16_t Dcc_GetPrechargeStart(void);
void Dcc_SetPrechargeCompleted(uint16_t lu16_PrechargeCompleted);
uint16_t Dcc_GetPrechargeCompleted(void);

//デバッグ用
void debug_off();
void debug_on();
void AD_get();
void phaseshift_test();
extern void DCC_ISRPhaseShift(void);
extern void DAB_startphase_Release(uint16_t dab_num);
extern volatile uint16_t startphase_finish;
/*****************************************************************************************************
 * 放電起動時の運転相確定、PWM同期、出力許可判定
*****************************************************************************************************/
bool DCC_PrepareDischargeStart(void);
uint16_t DCC_DischargeEpsMask(void);
bool DCC_DischargeUsesStartupSync(void);
bool DCC_DischargeStartComplete(void);
bool DCC_EpsTakeStartupReady(void);
bool DCC_EpsReleaseStartPhase(uint16_t lu16_dab);
/*****************************************************************************************************
 * LUT計測値、相別SPS指令、PWM反映用データの受け渡し
*****************************************************************************************************/
void DCC_EpsRecordSample(bool valid);
void DCC_EpsSubmitSps(uint16_t dab, float32_t angle);
void DCC_EpsPreparePhase(void);
extern void all_reset(void);
void set_pri_sec_Phase_ALL(float32_t ps);
void set_pri_sec_Phase_DAB1(float32_t ps);
void set_pri_sec_Phase_DAB2(float32_t ps);
void set_pri_sec_Phase_DAB3(float32_t ps);
uint16_t get_debug_flag(void);

void ALL_TZ_DCclear();
void ALL_TZ_ISRclear();

void AQ_low(uint32_t epwm_base);
void AQ_high(uint32_t epwm_base);
#endif /* MID_DCC_DCDCCONVERTERCONTROLLER_H_ */
