/*
 * DcdcConverterController.c
 *
 *  Created on: 2024/10/01
 *      Author: 7004009
 */

#include "device.h"
#include "board.h"
#include <float.h>
#include "DcdcConverterController.h"
#include "DabEpsLut.h"
#include "MID\DTM\DataManagement.h"
#include "MID\ERM\ErrorManagement.h"

#include <math.h>

//macros
#define PWMCLK 100000000.f  //PWM clock is 100MHz
#define CONVERT_KHZ2HZ(a) (1000.f*a)

#define PHS_SUB_INIT_1 (50)//[1.f/PWMCLK] 初期位相差「基準180°から0°方向への位相差(時間単位）」DCDC1  kidera 初期値l500ns
#define PHS_SUB_INIT_2 (50)//[1.f/PWMCLK] 初期位相差「基準180°から0°方向への位相差(時間単位）」DCDC2  kidera 初期値l500ns


/******************************************************************************
 * グローバル変数（状態保持用）
 ******************************************************************************/
float32_t gf32_Dcc_TargetValue = 0.0f;          /* 目標値 [V/A]             */
float32_t gf32_Dcc_FeedbackValue = 0.0f;        /* フィードバック値 [V/A]    */

/******************************************************************************
 * static変数
 ******************************************************************************/
/*  状態定義                  */
static e_Dcc_State gu16_dcc_state = E_DCC_STATE_STANDBY;        /* DCCシステム状態         */
static e_Dcc_SubMode gu16_dcc_sub_mode = E_DCC_SUBMODE_INIT;    /*cc指令or CV指令なし    */
/*  プリチャージ開始状態フラグ                  */
static uint16_t gu16_Dcc_PrechargeStart = 0U;                   /* プリチャージ遷移未初期化  */
static uint16_t gsu16_dcc_precharge_completed = false;          /* プリチャージ未完了 */
/******************************************************************************
* PWM出力制御(GateEnable)
******************************************************************************/
static uint16_t gu16_GateEnabled = false;               /* GateEnable OFF     */
static st_Dcc_DiffPiData gst_dcc_pi_state_cap;            /* CAP_CHARGE用 */
static st_Dcc_DiffPiData gst_dcc_pi_state_cv;             /* CV_CHARGE用 */
static st_Dcc_DiffPiData gst_dcc_pi_state_cc;             /* CC_CHARGE用 */

/******************************************************************************
* 放電制御（三相インターリーブ）状態保持
******************************************************************************/
/* レジスタ設定値（ハードウェア設定用） */
static uint16_t gu16_Dcc_Tbprd = 0U;                /* PWM周期カウンタ      */
static uint16_t gu16_Dcc_Cmpa  = 0U;                /* 比較値A（Duty）      */
static uint16_t gu16_Dcc_Tbphs = 0U;                /* 位相シフト量         */
static uint16_t gu16_Dcc_Dbred = 0U;                /* デッドバンド立上り   */
static uint16_t gu16_Dcc_Dbfed = 0U;                /* デッドバンド立下り   */

/* PI制御積分項（状態保持）             */
static float32_t gf32_I_freq = 0.0f;                /* Freq PI積分項 [Hz]       */
static float32_t gf32_PhaseShift_Integral = 0.0f;   /* Phase PI積分項            */

static int16_t gs16_PhaseShift_Prev = 0;            /*スルーレート制限用の前回位相シフト                    */
static uint16_t gu16_PhaseShift_Calculated  = 0;     /*算出された位相シフト量（符号なし、TBPHS設定用）の退避  */

/* プリチャージ増減値取得用カウンタ             */
static uint32_t gu32_chrgeAccSum_Prev_count;        /* DTMプリチャージ充電前回処理カウンタ */

/* PWM制御パラメータ（前回値継続用）    */
static float32_t gf32_Dcc_Duty = D_DCC_DUTY_INIT_ZERO; /* Duty値 [0.01%]   */
static float32_t gf32_Dcc_Freq = D_DCC_FREQ_MAX_200K;  /* 周波数 [kHz]     */

/* PI制御用の積分項保持変数 */
static float32_t gf32_Dcc_FreqPi_Integral = 0.0f;  // 周波数PI制御積分項
static float32_t gf32_Dcc_DutyPi_Integral = 0.0f;  // DutyPI制御積分項

/*  放電出力情報退避エリア */
static st_Dab_PhaseShiftState gsta_DabPhaseShiftState[E_DCHG_DAB_NUM][E_DCHG_LEG_NUM];
/*  main処理時間ごとの増減量退避(プリチャージ)*/
static float32_t gf32_DCC_precharge_step_inc;       /* 周期増分値（STEP制御用、外部で計算済みの値をセット） */
static float32_t gf32_DCC_duty_step_inc;            /* Duty増分値（STEP制御用、外部で計算済みの値をセット） */

/* Duty・Period計算方法検索用 */
/* テーブル構造体 */
const st_Dcc_PwmControlTable cst_Dcc_PwmControlTable[] = {
/* ========================================
 * E_DCC_SUBMODE_INIT (0)
 * 変換モード: D_DCC_CONV_MODE_FIX_VAR (2)
 * ======================================== */
    {
        E_DCC_SUBMODE_INIT,                 /* サブモード */
        D_DCC_CONV_MODE_FIX_VAR,            /* 変換モード */
        D_DCC_CTRL_TYPE_INIT,               /* 制御種別: 初期化のみ */
        D_DCC_DUTY_INIT_ZERO,               /* Duty増分 :未使用*/
        D_DCC_FREQ_STEP_NONE,               /* Freq増分 :未使用 */
        D_DCC_DUTY_MIN_ZERO,                /* Duty最小値 */
        D_DCC_DUTY_MAX_100,                 /* Duty最大値 */
        D_DCC_FREQ_MIN_ZERO,                /* Freq最小値 */
        D_DCC_FREQ_MAX_200K,                /* Freq最大値 */
        D_DCC_TBPRD_FIX_INIT,               /* TBPRD固定値 */
        D_DCC_CMPA_NONE,                    /* CMPA固定値 */
        D_DCC_DB_NONE,                      /* DBRED固定値 */
        D_DCC_DB_NONE,                      /* DBFED固定値 */
        D_DCC_PHASE_NONE,                   /* Phase最小値 */
        D_DCC_PHASE_NONE                    /* Phase最大値 */
    },

/* ========================================
 * E_DCC_SUBMODE_PRECHARGE_STEP1 (1)
 * 変換モード: D_DCC_CONV_MODE_DUTY_VAR (0)
 * Duty増分制御、Freq固定
 * ======================================== */
    {
        E_DCC_SUBMODE_PRECHARGE_STEP1,      /* サブモード */
        D_DCC_CONV_MODE_DUTY_VAR,           /* 変換モード */
        D_DCC_CTRL_TYPE_STEP,               /* 制御種別: 増分制御 */
        D_DCC_PRECHARGE_STEP1_DUTY_INC,     /* Duty増分  :未使用*/
        D_DCC_FREQ_STEP_NONE,               /* Freq増分なし :未使用 */
        D_DCC_DUTY_MIN_ZERO,                /* Duty最小値 0% */
        D_DCC_PRECHARGE_STEP1_DUTY_TH,      /* Duty最大値 100% */
        D_DCC_FREQ_MIN_ZERO,                /* Freq最小値 */
        D_DCC_FREQ_MAX_200K,                /* Freq最大値 */
        D_DCC_TBPRD_NONE,                   /* TBPRD固定値なし */
        D_DCC_CMPA_NONE,                    /* CMPA固定値なし */
        D_DCC_DB_NONE,                      /* DBRED固定値なし */
        D_DCC_DB_NONE,                      /* DBFED固定値なし */
        D_DCC_PHASE_NONE,                   /* Phase最小値 */
        D_DCC_PHASE_NONE                    /* Phase最大値 */
    },

/* ======================================== */
/* E_DCC_SUBMODE_PRECHARGE_STEP2 (2)        */
/* 変換モード: D_DCC_CONV_MODE_DUTY_VAR (0)  */
/* Duty増分制御（前回値継続）、               */
/* ======================================== */
    {
        E_DCC_SUBMODE_PRECHARGE_STEP2,      /* サブモード */
        D_DCC_CONV_MODE_DUTY_VAR,           /* 変換モード */
        D_DCC_CTRL_TYPE_STEP,               /* 制御種別: 増分制御 */
        D_DCC_PRECHARGE_STEP2_DUTY_INC,     /* Duty増分  :未使用 */
        D_DCC_FREQ_STEP_NONE,               /* Freq増分 :未使用 */
        D_DCC_PRECHARGE_STEP1_DUTY_TH,      /* Duty最小値 10% */
        D_DCC_PRECHARGE_STEP2_DUTY_TH,      /* Duty最大値 50% */
        D_DCC_FREQ_MIN_ZERO,                /* Freq最小値 */
        D_DCC_FREQ_MAX_200K,                /* Freq最大値 */
        D_DCC_TBPRD_NONE,                   /* TBPRD固定値なし */
        D_DCC_CMPA_NONE,                    /* CMPA固定値なし */
        D_DCC_DB_NONE,                      /* DBRED固定値なし */
        D_DCC_DB_NONE,                      /* DBFED固定値なし */
        D_DCC_PHASE_NONE,                   /* Phase最小値 */
        D_DCC_PHASE_NONE                    /* Phase最大値 */
    },

/* ========================================
 * E_DCC_SUBMODE_PRECHARGE_STEP3 (3)
 * 変換モード: D_DCC_CONV_MODE_PERIOD_VAR (1)
 * Freq減算制御（200kHz→100kHz）、Duty固定50%
 * ======================================== */
    {
        E_DCC_SUBMODE_PRECHARGE_STEP3,      /* サブモード */
        D_DCC_CONV_MODE_PERIOD_VAR,         /* 変換モード */
        D_DCC_CTRL_TYPE_STEP,               /* 制御種別: 増分制御 */
        D_DCC_DUTY_INIT_ZERO,               /* Duty増分 :未使用*/
        D_DCC_PRECHARGE_FSW_STEP3,          /* Freq増分 :未使用 */
        D_DCC_PRECHARGE_STEP2_DUTY_TH,      /* Duty最小値 50% (固定) */
        D_DCC_PRECHARGE_STEP2_DUTY_TH,      /* Duty最大値 50% (固定) */
        D_DCC_PRECHARGE_STEP3_FSW_TH,       /* Freq最小値 100kHz */
        D_DCC_PRECHARGE_STEP2_FSW_INIT,     /* Freq最大値 200kHz */
        D_DCC_TBPRD_NONE,                   /* TBPRD固定値なし */
        D_DCC_CMPA_NONE,                    /* CMPA固定値なし */
        D_DCC_DB_NONE,                      /* DBRED固定値なし */
        D_DCC_DB_NONE,                      /* DBFED固定値なし */
        D_DCC_PHASE_NONE,                   /* Phase最小値 */
        D_DCC_PHASE_NONE                    /* Phase最大値 */
    },

/* ========================================
 * E_DCC_SUBMODE_PRECHARGE_STEP4 (4)
 * 変換モード: D_DCC_CONV_MODE_PERIOD_VAR (1)
 * Freq減算制御（100kHz→20kHz）、Duty固定50%
 * ======================================== */
    {
        E_DCC_SUBMODE_PRECHARGE_STEP4,      /* サブモード */
        D_DCC_CONV_MODE_PERIOD_VAR,         /* 変換モード */
        D_DCC_CTRL_TYPE_STEP,               /* 制御種別: 増分制御 */
        D_DCC_DUTY_INIT_ZERO,               /* Duty増分 :未使用 */
        D_DCC_PRECHARGE_FSW_STEP4,          /* Freq増分 :未使用 */
        D_DCC_PRECHARGE_STEP2_DUTY_TH,      /* Duty最小値 50% (固定) */
        D_DCC_PRECHARGE_STEP2_DUTY_TH,      /* Duty最大値 50% (固定) */
        D_DCC_FREQ_MIN_40K,                 /* Freq最小値 40kHz */
        D_DCC_PRECHARGE_STEP3_FSW_TH,       /* Freq最大値 100kHz */
        D_DCC_TBPRD_NONE,                   /* TBPRD固定値なし */
        D_DCC_CMPA_NONE,                    /* CMPA固定値なし */
        D_DCC_DB_NONE,                      /* DBRED固定値なし */
        D_DCC_DB_NONE,                      /* DBFED固定値なし */
        D_DCC_PHASE_NONE,                   /* Phase最小値 */
        D_DCC_PHASE_NONE                    /* Phase最大値 */
    },
/* ========================================
 * E_DCC_SUBMODE_CAP_CHARGE (5)
 * 変換モード: D_DCC_CONV_MODE_DUTY_VAR (0)
 * Duty 50%固定、Freq固定　PI制御
 * ======================================== */
    {
        E_DCC_SUBMODE_CAP_CHARGE,           /* サブモード */
        D_DCC_CONV_MODE_PERIOD_VAR,         /* 変換モード */
        D_DCC_CTRL_TYPE_PI,                 /* 制御種別: PI制御 */
        D_DCC_DUTY_INIT_ZERO,               /* Duty増分 :未使用 */
        D_DCC_FREQ_STEP_NONE,               /* Freq増分 :未使用 */
        D_DCC_DUTY_MIN_ZERO,                /* Duty最小値 0% */
        D_DCC_DUTY_FIX_50,                  /* Duty最大値 50% */
        D_DCC_FREQ_MIN_40K,                 /* Freq最小値 200kHz*/
        D_DCC_FREQ_MAX_260K,                /* Freq最大値 260kHz */
        D_DCC_TBPRD_NONE,                   /* TBPRD固定値なし */
        D_DCC_CMPA_NONE,                    /* CMPA固定値なし */
        D_DCC_DB_NONE,                      /* DBRED固定値なし */
        D_DCC_DB_NONE,                      /* DBFED固定値なし */
        D_DCC_PHASE_NONE,                   /* Phase最小値 */
        D_DCC_PHASE_NONE                    /* Phase最大値 */
    },
/* ========================================
 * E_DCC_SUBMODE_CC_CHARGE_CHARGE (6)
 * 変換モード: D_DCC_CONV_MODE_PERIOD_VAR (1)
 * Freq PI制御（30～100kHz）、Duty固定50%
 * ======================================== */
    {
        E_DCC_SUBMODE_CC_CHARGE,            /* サブモード */
        D_DCC_CONV_MODE_PERIOD_VAR,         /* 変換モード */
        D_DCC_CTRL_TYPE_PI,                 /* 制御種別: PI制御 */
        D_DCC_DUTY_INIT_ZERO,               /* Duty増分 :未使用*/
        D_DCC_FREQ_STEP_NONE,               /* Freq増分 :未使用 */
        D_DCC_DUTY_MIN_ZERO,                /* Duty最小値 */
        D_DCC_DUTY_FIX_50,                  /* Duty最大値 50% */
        D_DCC_FREQ_MIN_40K,                 /* Freq最小値 40kHz */
        D_DCC_FREQ_MAX_260K,                /* Freq最大値 100kHz */
        D_DCC_TBPRD_NONE,                   /* TBPRD固定値なし */
        D_DCC_CMPA_NONE,                    /* CMPA固定値なし */
        D_DCC_DB_NONE,                      /* DBRED固定値なし */
        D_DCC_DB_NONE,                      /* DBFED固定値なし */
        D_DCC_PHASE_NONE,                   /* Phase最小値 */
        D_DCC_PHASE_NONE                    /* Phase最大値 */
    },

/* ========================================
 * E_DCC_SUBMODE_CV_CHARGE (7)
 * 変換モード: D_DCC_CONV_MODE_PERIOD_VAR (1)
 * Freq PI制御（30～100kHz）、Duty固定50%
 * ======================================== */
    {
        E_DCC_SUBMODE_CV_CHARGE,            /* サブモード */
        D_DCC_CONV_MODE_PERIOD_VAR,         /* 変換モード */
        D_DCC_CTRL_TYPE_PI,                 /* 制御種別: PI制御 */
        D_DCC_DUTY_INIT_ZERO,               /* Duty増分 :未使用*/
        D_DCC_FREQ_STEP_NONE,               /* Freq増分 :未使用 */
        D_DCC_DUTY_MIN_ZERO,                /* Duty最小値 */
        D_DCC_DUTY_FIX_50,                  /* Duty最大値 */
        D_DCC_FREQ_MIN_40K,                 /* Freq最小値 40kHz */
        D_DCC_FREQ_MAX_260K,                /* Freq最大値 100kHz */
        D_DCC_TBPRD_NONE,                   /* TBPRD固定値なし */
        D_DCC_CMPA_NONE,                    /* CMPA固定値なし */
        D_DCC_DB_NONE,                      /* DBRED固定値なし */
        D_DCC_DB_NONE,                      /* DBFED固定値なし */
        D_DCC_PHASE_NONE,                   /* Phase最小値 */
        D_DCC_PHASE_NONE                    /* Phase最大値 */
    },

/* ========================================
 * E_DCC_SUBMODE_DISCHARGE (8)
 * 変換モード: D_DCC_CONV_MODE_PHASE_VAR (3)
 * フェーズシフトPI制御、Duty/Freq固定
 * ======================================== */
    {
        E_DCC_SUBMODE_DISCHARGE,            /* サブモード */
        D_DCC_CONV_MODE_PHASE_VAR,          /* 変換モード */
        D_DCC_CTRL_TYPE_STEP,               /* 制御種別: 増分制御 */
        D_DCC_I_DUTY_FIX,                   /* Duty増分 :未使用 */
        D_DCC_FREQ_INIT_70K,                /* Freq増分 :未使用 */
        D_DCC_I_DUTY_FIX,                   /* Duty最小値 50% (固定) */
        D_DCC_I_DUTY_FIX,                   /* Duty最大値 50% (固定) */
        D_DCC_FREQ_INIT_70K,                /* Freq最小値 70kHz (固定) */
        D_DCC_FREQ_INIT_70K,                /* Freq最大値 70kHz (固定)  */
        D_DCC_TBPRD_FIX_70K,                /* T70kHz用TBPRD     */
        D_DCC_CMPA_DISCHARGE,               /* CPMA(放電)        */
        D_DCC_DB_NONE,                      /* DBRED固定値なし */
        D_DCC_DB_NONE,                      /* DBFED固定値なし */
        D_DCC_PHASE_NONE,                   /* Phase最小値 */
        D_DCC_PHASE_NONE                    /* Phase最大値 */
    },
/* ========================================
 * E_DCC_SUBMODE_EXTRA
 * 変換モード: D_DCC_CONV_MODE_DUTY_PERIOD_VAR    (4)
 * Duty/Freq可変
 * ======================================== */
    {
        E_DCC_SUBMODE_DISCHARGE,            /* サブモード */
        D_DCC_CONV_MODE_DUTY_PERIOD_VAR,    /* 変換モード */
        D_DCC_CTRL_TYPE_PI,                 /* 制御種別: PI制御 */
        D_DCC_DUTY_INIT_ZERO,               /* Duty増分なし */
        D_DCC_FREQ_STEP_NONE,               /* Freq増分なし */
        D_DCC_DUTY_MIN_ZERO,                /* Duty最小値（使用しない） */
        D_DCC_DUTY_FIX_50,                  /* Duty最大値（使用しない） */
        D_DCC_FREQ_MIN_ZERO,                /* Freq最小値（使用しない） */
        D_DCC_FREQ_MIN_ZERO,                /* Freq最大値（使用しない） */
        D_DCC_TBPRD_FIX_70K,                /* TBPRD固定値 2856 */
        D_DCC_CMPA_FIX_50,                  /* CMPA固定値 1428 */
        D_DCC_DBRED_PHASE,                  /* DBRED固定値: 50 (250ns)  */
        D_DCC_DBFED_PHASE,                  /* DBRED固定値: 50 (250ns)  */
        D_DCC_PHASE_MIN,                    /* Phase最小値 0 */
        D_DCC_PHASE_MAX_70K                 /* Phase最大値 2856 (360°) */
    }
};
/***************************** */
/* prototype                    */
/***************************** */
static void DCC_Ready(void);                    /*  コンデンサ充電 E_DCC_SUBMODE_CAP_CHARGE */
static void DCC_Precharge(void);                /*  プリチャージ充電 E_DCC_SUBMODE_CAP_CHARGE */
static void DCC_Chg_Main(void);                 /*  充電 CC/CV      */
static void DCC_Dchg_Main(void);                /*  放電            */

static void DCC_InitCapCharge(void);
static void DCC_InitCcCharging(void);
static void DCC_InitCvCharging(void);
static void DCC_InitDisCharging(void);

static void DCC_InitPreChargeStep1(void);
static void DCC_InitPreChargeStep2(void);
static void DCC_InitPreChargeStep3(void);
static void DCC_InitPreChargeStep4(void);

static void Dcc_UpdateState();
static void DCC_CalcPwmParam(void);
static const st_Dcc_PwmControlTable *DCC_GetConvMode(e_Dcc_SubMode le_sub_mode);

static void Dcc_GateStopProcess(void);
static e_Dcc_SubMode Dcc_Chg_UpdatePrechargeStep(void);
static uint16_t Dcc_Ready_CheckVoltageCondition(float32_t af32_volt_out, float32_t af32_volt_bat);
static uint16_t Dcc_Precharge_CheckVoltageCondition(float32_t af32_volt_out, float32_t af32_volt_bat);

static  float32_t DCC_CalcFreqPi(float32_t lf32_target,
                        float32_t lf32_feedback,
                        float32_t lf32_freq_min,
                        float32_t lf32_freq_max);
static int16_t DCC_CalcPhaseShift(
                        float32_t f32_target,
                        float32_t f32_feedback);
static  void  DCC_DisableAllPWM();
static  void  DCC_EnablePWM_Charge();
static  void  DCC_EnablePWM_DisCharge();
static  void  CalcDAB_PhaseShift(uint8_t dab_id, float32_t feedback_current,
                                    int16_t base_counter, int16_t phase_offset);
static  void  UpdateDAB_PWMRegisters(uint8_t dab_id,
                                    uint8_t leg_id,
                                    uint32_t epwm_base);
/*  外部関数にするかもしれない関数      */
/*  判定用関数      */
static uint16_t Dcc_IsSlowStartActive(void);
static uint16_t Dcc_IsDischargeCommandReceived(void);
static uint16_t Dcc_GetIsoRelayRequest(void);
static e_Dcc_SubMode Dcc_GetChargeCommand(void);

/*  **************************************/
/*  関数設定*/
/*  **************************************/

static const uint32_t dabPwmBaseList[] =
{
    DisCHG_Pri_PWM1_Leg1_BASE, DisCHG_Pri_PWM1_Leg2_BASE,
    DisCHG_Sec_PWM1_Leg1_BASE, DisCHG_Sec_PWM1_Leg2_BASE,
    DisCHG_Pri_PWM2_Leg1_BASE, DisCHG_Pri_PWM2_Leg2_BASE,
    DisCHG_Sec_PWM2_Leg1_BASE, DisCHG_Sec_PWM2_Leg2_BASE,
    DisCHG_Pri_PWM3_Leg1_BASE, DisCHG_Pri_PWM3_Leg2_BASE,
    DisCHG_Sec_PWM3_Leg1_BASE, DisCHG_Sec_PWM3_Leg2_BASE
};

volatile float32_t dabLastInputPhase[] =
{
    0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F
};

volatile float32_t dabManualPhase[] =
{
    0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F
};

volatile float32_t dabPrevPhase[] =
{
    0.0F,   0.0F,   0.0F,   0.0F,
    120.0F, 120.0F, 120.0F, 120.0F,
    240.0F, 240.0F, 240.0F, 240.0F
};

volatile float32_t dabtotalPhase[] =
{
    0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F,
    0.0F, 0.0F, 0.0F, 0.0F
};

volatile uint16_t dabtotalCounter[] =
{
    0U, 0U, 0U, 0U,
    0U, 0U, 0U, 0U,
    0U, 0U, 0U, 0U
};

static const uint32_t dabPwmBaseInit[] =
{
    DisCHG_Pri_PWM1_Leg1_BASE,
    DisCHG_Pri_PWM2_Leg1_BASE,
    DisCHG_Pri_PWM3_Leg1_BASE
};

static const uint32_t dabLeg1IntNum[] =
{
    INT_EPWM1,
    INT_EPWM5,
    INT_EPWM10
};

volatile uint16_t dbg_tbctr_at_enable[] =
{
    0U,
    0U,
    0U
};

volatile float32_t leg12Phase_DAB1[] = {0U,0U};        //leg1とleg2間のシフト調整DAB1
volatile float32_t leg12Phase_DAB2[] = {0U,0U};        //leg1とleg2間のシフト調整DAB2
volatile float32_t leg12Phase_DAB3[] = {0U,0U};        //leg1とleg2間のシフト調整DAB3

volatile float32_t leg34Phase_DAB1[] = {0U,0U};        //leg3とleg4間のシフト調整DAB1
volatile float32_t leg34Phase_DAB2[] = {0U,0U};        //leg3とleg4間のシフト調整DAB2
volatile float32_t leg34Phase_DAB3[] = {0U,0U};        //leg3とleg4間のシフト調整DAB3

static float32_t pri_sec_Phase_DAB1[] = {0U,0U};     //一次側と二次側のシフト調整DAB1
static float32_t pri_sec_Phase_DAB2[] = {0U,0U};     //一次側と二次側のシフト調整DAB2
static float32_t pri_sec_Phase_DAB3[] = {0U,0U};     //一次側と二次側のシフト調整DAB3

volatile float32_t leg12Phase_ALL[] = {0U,0U};         //leg1とleg2間のシフト調整三相同時
volatile float32_t leg34Phase_ALL[] = {0U,0U};         //leg3leg4間のシフト調整三相同時
static float32_t pri_sec_Phase_ALL[] = {0U,0U};      //一次側と二次側のシフト調整三相同時

volatile uint16_t g_dab_prevCmpbCount[3] = { 0U, 0U, 0U };  //初期位相カウンタ値
volatile float32_t g_dab_manualCmpbCount[3] = { 0.0F, 0.0F, 0.0F };  //初期位相カウンタ設定値

volatile uint16_t debug_flag = 0U;
static uint16_t sps_flag = 0U;
volatile uint16_t DAB_select = 0U; //使うDABを選択する（1 : DAB1　2 : DAB2 3 : DAB3　0 : DAB三つとも）
static volatile uint16_t Change_flag = 0U;
volatile uint16_t DABstartphase_flag = 1U;
volatile uint16_t watach_count[3] = { 0U, 0U, 0U };
static uint16_t phase_counter_calc(float32_t phase);
static uint16_t phase_counter_calc_down(float32_t phase);

extern volatile uint16_t start_flag;
extern volatile uint16_t end_flag;

volatile uint16_t g_dabEpsEnable = 1U; /* 停止中に選択する。1はLUT運転、0は従来経路。 */
volatile e_Dcc_EpsStatus g_dabEpsStatus = E_DCC_EPS_OFF;
volatile float32_t g_dabEpsTargetAngle = 0.0F;
volatile float32_t g_dabEpsAppliedAngle = 0.0F;

/*! @struct st_Dcc_EpsSample
    @brief  ADCA割り込みから渡す計測値一式。
*/
typedef struct
{
    uint32_t tick;           /**< 計測時の基準PWM周期カウンタ値。 */
    float32_t vbat;          /**< 電池電圧［V］。 */
    float32_t vout;          /**< 放電出力電圧［V］。 */
    float32_t iout;          /**< 放電出力電流［A］。 */
    e_Dcc_EpsStatus status;  /**< 計測値の有効状態。 */
} st_Dcc_EpsSample;

/*! @struct st_Dcc_EpsFrame
    @brief  選択した全相分のSPS指令と、共通の計測から求めたLUT角の組。
*/
typedef struct
{
    float32_t sps[3];        /**< 各DABの一次・二次間のSPS指令角度［度］。 */
    float32_t angle;         /**< 全選択相で共通のEPS付加角度［度］。 */
    uint32_t sampleTick;     /**< 補間に使用した計測時の基準PWM周期カウンタ値。 */
    e_Dcc_EpsStatus status;  /**< 指令の作成時点でのLUT状態。 */
} st_Dcc_EpsFrame;

static const float32_t kEpsBaseAngle[] = {0.0F, 120.0F, 240.0F};
static volatile uint16_t epsActiveMask;
static volatile uint16_t epsStartupSyncs;
static volatile bool epsSyncStartup;
static bool epsStartupIssued;
static bool epsBaselineRequired;
static uint16_t epsStartPhaseMode;
static volatile uint32_t epsPwmTick;
static volatile st_Dcc_EpsSample epsSample;
static st_Dcc_EpsFrame epsBuildingFrame;
static uint16_t epsBuildingMask;
static uint32_t epsBuildingTick;
static volatile uint16_t epsInvalidSpsMask;
static volatile st_Dcc_EpsFrame epsFrame;
static volatile bool epsFrameReady;
static volatile bool epsPhasePending;
static volatile uint16_t epsPhaseCounts[3][4];
static volatile float32_t epsPendingAngle;
static volatile uint32_t epsPendingSampleTick;
static volatile bool epsPendingUsesLut;

/* DAB位相更新時のAQイベントスキップ補完（F29H85x TRM p.3791: T1=SYNCIN方式） */
#define D_DCC_DAB_TBPRD_COUNTS   (2856U)
#define D_DCC_DAB_PERIOD_COUNTS  (2857U)
#define D_DCC_DAB_CMPA_COUNTS    (1428U)

static uint16_t dabAppliedTbphs[12] =
{
    0U,    0U,    0U,    0U,
    952U,  952U,  952U,  952U,
    1904U, 1904U, 1904U, 1904U
};
static uint16_t dabT1ActiveMask = 0U;
static bool dabT1Initialized = false;

/****************************************************************************************************/
/*! @fn         Dcc_InitDabPhaseSkipCompensation
    @brief      放電DAB全12chにT1(SYNCIN)によるAQイベントスキップ補完を設定する。
    @par        Refer
                - dabPwmBaseList
    @par        Modify
                - dabT1ActiveMask、dabT1Initialized
*****************************************************************************************************/
static void Dcc_InitDabPhaseSkipCompensation(void)
{
    for (uint16_t ch = 0U; ch < 12U; ++ch)
    {
        const uint32_t base = dabPwmBaseList[ch];
        EPWM_disableActionQualifierShadowLoadMode(base, EPWM_ACTION_QUALIFIER_A);
        EPWM_setActionQualifierT1TriggerSource(base, EPWM_AQ_TRIGGER_EVENT_TRIG_EPWM_SYNCIN);
        EPWM_setActionQualifierAction(base,
                                      EPWM_AQ_OUTPUT_A,
                                      EPWM_AQ_OUTPUT_NO_CHANGE,
                                      EPWM_AQ_OUTPUT_ON_T1_COUNT_DOWN);
    }
    dabT1ActiveMask = 0U;
    dabT1Initialized = true;
}

/****************************************************************************************************/
/*! @fn         Dcc_ClearDabPhaseSkipCompensation
    @brief      前周期に設定したT1(SYNCIN)補完アクションをNO_CHANGEへ戻す。
    @par        Refer
                - dabPwmBaseList
    @par        Modify
                - dabT1ActiveMask
*****************************************************************************************************/
static void Dcc_ClearDabPhaseSkipCompensation(void)
{
    if (dabT1ActiveMask == 0U)
    {
        return;
    }
    for (uint16_t ch = 0U; ch < 12U; ++ch)
    {
        if ((dabT1ActiveMask & (uint16_t)(1U << ch)) != 0U)
        {
            EPWM_setActionQualifierAction(dabPwmBaseList[ch],
                                          EPWM_AQ_OUTPUT_A,
                                          EPWM_AQ_OUTPUT_NO_CHANGE,
                                          EPWM_AQ_OUTPUT_ON_T1_COUNT_DOWN);
        }
    }
    dabT1ActiveMask = 0U;
}

/****************************************************************************************************/
/*! @fn         Dcc_SetDabPhaseShift
    @brief      TBPHSを更新し、ZEROまたはCMPAを飛び越える遷移では1周期のみT1Dで補完する。
    @param[in]  channel 放電DAB PWMチャネル添字（0～11）。
    @param[in]  newTbphs 新しく設定するTBPHSカウント値（0～2856）。
    @param[in]  enableComp trueはスキップ補完を有効化、falseはTBPHS反映のみ。
    @par        Refer
                - dabPwmBaseList、dabT1Initialized
    @par        Modify
                - dabAppliedTbphs、dabT1ActiveMask
*****************************************************************************************************/
static void Dcc_SetDabPhaseShift(uint16_t channel, uint16_t newTbphs, bool enableComp)
{
    if (!dabT1Initialized)
    {
        Dcc_InitDabPhaseSkipCompensation();
    }
    if (newTbphs > D_DCC_DAB_TBPRD_COUNTS)
    {
        newTbphs = D_DCC_DAB_TBPRD_COUNTS;
    }

    const uint16_t prevTbphs = dabAppliedTbphs[channel];

    if (enableComp)
    {
        const uint16_t skipCounts = (uint16_t)(((uint32_t)prevTbphs + D_DCC_DAB_PERIOD_COUNTS
                                                - (uint32_t)newTbphs) % D_DCC_DAB_PERIOD_COUNTS);
        if (skipCounts >= 1U && skipCounts <= D_DCC_DAB_CMPA_COUNTS)
        {
            const bool isEvenCh = (channel & 1U) == 0U;
            EPWM_ActionQualifierOutput action = EPWM_AQ_OUTPUT_NO_CHANGE;

            if (prevTbphs < newTbphs)
            {
                /* ZERO (0) を飛び越える遷移：ZERO相当アクションをSYNCIで補完 */
                action = isEvenCh ? EPWM_AQ_OUTPUT_LOW : EPWM_AQ_OUTPUT_HIGH;
            }
            else if (prevTbphs >= D_DCC_DAB_CMPA_COUNTS && newTbphs < D_DCC_DAB_CMPA_COUNTS)
            {
                /* CMPA (1428) を飛び越える遷移：CMPA相当アクションをSYNCIで補完 */
                action = isEvenCh ? EPWM_AQ_OUTPUT_HIGH : EPWM_AQ_OUTPUT_LOW;
            }

            if (action != EPWM_AQ_OUTPUT_NO_CHANGE)
            {
                EPWM_setActionQualifierAction(dabPwmBaseList[channel],
                                              EPWM_AQ_OUTPUT_A,
                                              action,
                                              EPWM_AQ_OUTPUT_ON_T1_COUNT_DOWN);
                dabT1ActiveMask |= (uint16_t)(1U << channel);
            }
        }
    }

    EPWM_setPhaseShift(dabPwmBaseList[channel], newTbphs);
    dabAppliedTbphs[channel] = newTbphs;
}

/****************************************************************************************************/
/*! @fn         Dcc_EpsLock
    @brief      共有する指令を一括操作するため、全体割り込みを禁止する。
    @return     禁止する直前の全体割り込み許可ビット。
*****************************************************************************************************/
static uint32_t Dcc_EpsLock(void)
{
    const uint32_t enabled = HWREG(PIPE_BASE + PIPE_O_GLOBAL_EN) & PIPE_GLOBAL_EN_ENABLE_M;
    Interrupt_disableGlobal();
    return enabled;
}

/****************************************************************************************************/
/*! @fn         Dcc_EpsUnlock
    @brief      排他区間に入る前に許可されていた場合だけ、全体割り込みを再許可する。
    @param[in]  enabled 排他区間に入る直前の全体割り込み許可ビット。
*****************************************************************************************************/
static void Dcc_EpsUnlock(uint32_t enabled)
{
    if (enabled != 0U)
    {
        HWREG(PIPE_BASE + PIPE_O_GLOBAL_EN) = PIPE_GLOBAL_EN_KEY | enabled;
    }
}

/****************************************************************************************************/
/*! @fn         Dcc_EpsStopRequested
    @brief      運転状態、停止要求、異常フラグ、過電流保護入力を確認する。
    @par        Refer
                - start_flag、end_flag、ERRcode、ERR
    @return     trueは停止条件成立、falseは不成立。
*****************************************************************************************************/
static bool Dcc_EpsStopRequested(void)
{
    return start_flag != 2U || end_flag != 0U || ERRcode.all != 0U ||
           ERR.bit.harderr != 0U || GPIO_readPin(DisCHG_output_current_OCP) != 0U ||
           GPIO_readPin(DisCHG_input_current_OCP) != 0U;
}

/****************************************************************************************************/
/*! @fn         Dcc_EpsReset
    @brief      前回の起動状態、計測、位相指令を次の運転に持ち越さないよう無効化する。
    @par        Modify
                - epsStartupSyncs、epsSyncStartup、epsStartupIssued、epsSample
                - epsBuildingMask、epsInvalidSpsMask、epsFrameReady、epsPhasePending
                - g_dabEpsAppliedAngle、g_dabEpsTargetAngle、Change_flag
*****************************************************************************************************/
static void Dcc_EpsReset(void)
{
    epsStartupSyncs = 0U;
    epsSyncStartup = false;
    epsStartupIssued = false;
    epsSample.status = E_DCC_EPS_WAIT_SAMPLE;
    epsBuildingMask = 0U;
    epsInvalidSpsMask = 0U;
    epsFrameReady = false;
    epsPhasePending = false;
    g_dabEpsAppliedAngle = 0.0F;
    g_dabEpsTargetAngle = 0.0F;
    Change_flag = 0U;
}

/****************************************************************************************************/
/*! @fn         DCC_PrepareDischargeStart
    @brief      放電の起動設定を確認し、必要なら相選択を確定してPWM同期を開始する。
    @par        Refer
                - g_dabEpsEnable、DABstartphase_flag、DAB_select、epsBaselineRequired
                - start_flag、end_flag、ERRcode
    @par        Modify
                - startphase_finish、epsSyncStartup、epsStartPhaseMode、epsStartupSyncs
                - epsActiveMask、g_dabEpsStatus、start_flag
    @return     trueは起動準備完了、falseは設定不正または起動条件不成立。
*****************************************************************************************************/
bool DCC_PrepareDischargeStart(void)
{
    const uint16_t enabled = g_dabEpsEnable;
    const uint16_t startPhaseMode = DABstartphase_flag;
    const uint16_t mask = enabled == 0U ? 0U : Dcc_EpsDabMask(DAB_select);

    /* LUT運転から従来経路へ戻す最初の起動でも、出力許可前に基準位相へ戻す。 */
    if (enabled == 0U && !epsBaselineRequired)
    {
        g_dabEpsStatus = E_DCC_EPS_OFF;
        return true;
    }

    if (enabled > 1U || (enabled == 1U && mask == 0U) || startPhaseMode > 1U)
    {
        g_dabEpsStatus = E_DCC_EPS_INVALID_SELECTION;
        return false;
    }

    const uint32_t key = Dcc_EpsLock();
    if (start_flag != 1U || end_flag != 0U || ERRcode.all != 0U)
    {
        Dcc_EpsUnlock(key);
        return false;
    }
    Dcc_EpsReset();
    startphase_finish = 0U;
    /* EPWM6の基準割り込みで各相の基準位相を設定し、同期が済むまで全相の出力を停止したままにする。 */
    epsSyncStartup = true;
    epsStartPhaseMode = startPhaseMode;
    epsStartupSyncs = 3U;
    epsActiveMask = mask;
    g_dabEpsStatus = mask == 0U ? E_DCC_EPS_OFF : E_DCC_EPS_WAIT_SAMPLE;
    start_flag = 2U;
    /* 停止中のフリーランで溜まったイベントによる即再発火を防ぐため、停止・カウンタ初期化後にフラグをクリアする。 */
    EPWM_disableInterrupt(EPWM6_BASE);
    Interrupt_disable(DAB_PWM_counter);
    EPWM_setInterruptEventCount(EPWM6_BASE, 0U);
    EPWM_clearEventTriggerInterruptFlag(EPWM6_BASE);
    Interrupt_clearFlag(DAB_PWM_counter);
    Interrupt_clearOverflowFlag(DAB_PWM_counter);
    EPWM_setInterruptEventCount(EPWM6_BASE, 1U);
    EPWM_enableInterrupt(EPWM6_BASE);
    Interrupt_enable(DAB_PWM_counter);
    Interrupt_enable(DisCHG_TZ);
    Dcc_EpsUnlock(key);
    return true;
}

/****************************************************************************************************/
/*! @fn         DCC_DischargeUsesStartupSync
    @brief      今回の放電起動でPWM同期を使用するかを取得する。
    @par        Refer
                - epsSyncStartup
    @return     trueは同期起動、falseは従来起動。
*****************************************************************************************************/
bool DCC_DischargeUsesStartupSync(void)
{
    return epsSyncStartup;
}

/****************************************************************************************************/
/*! @fn         DCC_DischargeEpsMask
    @brief      起動時に確定したLUT運転相のマスクを取得する。
    @par        Refer
                - epsActiveMask
    @return     ビット0～2はDAB1～3。0はLUT運転なし。
*****************************************************************************************************/
uint16_t DCC_DischargeEpsMask(void)
{
    return epsActiveMask;
}

/****************************************************************************************************/
/*! @fn         DCC_DischargeStartComplete
    @brief      出力解除済みの相数が選択相数に達したかを判定する。
    @par        Refer
                - epsActiveMask、startphase_finish
    @return     trueは全選択相の起動完了、falseは未完了。
*****************************************************************************************************/
bool DCC_DischargeStartComplete(void)
{
    const uint16_t mask = epsActiveMask;
    return startphase_finish == ((mask == 0U || mask == D_DCC_EPS_ALL_DABS) ? 3U : 1U);
}

/****************************************************************************************************/
/*! @fn         DCC_EpsTakeStartupReady
    @brief      停止条件がない場合に、PWM同期完了の通知を起動ごとに一度だけ受け取る。
    @par        Refer
                - epsStartupSyncs、epsStartupIssued
    @par        Modify
                - start_flag、epsStartupIssued
    @return     trueは今回の呼び出しで通知を受領、falseは未受領。
*****************************************************************************************************/
bool DCC_EpsTakeStartupReady(void)
{
    if (epsStartupSyncs != 0U || epsStartupIssued)
    {
        return false;
    }
    if (Dcc_EpsStopRequested())
    {
        start_flag = 0U;
        return false;
    }
    epsStartupIssued = true;
    return true;
}

/****************************************************************************************************/
/*! @fn         DCC_EpsRecordSample
    @brief      運転中のLUT用に、電池電圧と放電出力の電圧・電流を一組として保存する。
    @param[in]  valid trueはADC割り込みのオーバーフローなし、falseはあり。
    @par        Refer
                - epsActiveMask、start_flag、epsPwmTick
    @par        Modify
                - epsSample
*****************************************************************************************************/
void DCC_EpsRecordSample(bool valid)
{
    if (epsActiveMask == 0U || start_flag != 2U || !DCC_DischargeStartComplete())
    {
        return;
    }
    epsSample = (st_Dcc_EpsSample){
        epsPwmTick, DTM_getDischgInVolt(), DTM_getDischgOutVolt(), DTM_getDischgOutCur(),
        valid ? E_DCC_EPS_VALID : E_DCC_EPS_INVALID_SAMPLE
    };
}

/****************************************************************************************************/
/*! @fn         DCC_EpsSubmitSps
    @brief      相ごとのSPS指令を集め、全選択相がそろった一組を位相合成側へ公開する。
    @param[in]  dab DABの添字（0～2）。
    @param[in]  angle 一次・二次間のSPS指令角度［度］。
    @par        Refer
                - epsActiveMask、start_flag、epsPwmTick、epsSample
    @par        Modify
                - epsInvalidSpsMask、epsBuildingMask、epsBuildingTick、epsBuildingFrame
                - epsFrame、epsFrameReady、g_dabEpsStatus
*****************************************************************************************************/
void DCC_EpsSubmitSps(uint16_t dab, float32_t angle)
{
    const uint16_t mask = epsActiveMask;
    const uint16_t bit = (uint16_t)(1U << dab);

    if ((mask & bit) == 0U || start_flag != 2U || !DCC_DischargeStartComplete())
    {
        return;
    }
    if (!isfinite(angle))
    {
        /* 不正なSPS指令は候補に含めない。完成済みの指令があれば位相合成に使う。 */
        epsInvalidSpsMask |= bit;
        epsBuildingMask = 0U;
        g_dabEpsStatus = E_DCC_EPS_INVALID_SPS;
        return;
    }
    epsInvalidSpsMask &= (uint16_t)~bit;
    /* 同じ相が再到着、または組み立て開始から2周期以上経過したら、未完成の組を破棄する。 */
    if ((epsBuildingMask & bit) != 0U || (epsPwmTick - epsBuildingTick) > 1U)
    {
        epsBuildingMask = 0U;
    }
    if (epsBuildingMask == 0U)
    {
        /* 組の最初の相でだけLUTを引き、残りの相も同じ計測と角度を使う。 */
        const st_Dcc_EpsSample sample = epsSample;
        st_Dcc_EpsLutResult lut = {0.0F, sample.status};

        if (sample.status != E_DCC_EPS_WAIT_SAMPLE && Dcc_EpsSampleExpired(epsPwmTick, sample.tick))
        {
            lut.status = E_DCC_EPS_STALE_SAMPLE;
        }
        else if (sample.status == E_DCC_EPS_VALID)
        {
            lut = Dcc_EpsLookup(sample.vbat, sample.vout, sample.iout, mask);
        }
        epsBuildingFrame.angle = lut.angle;
        epsBuildingFrame.sampleTick = sample.tick;
        epsBuildingFrame.status = lut.status;
        epsBuildingTick = epsPwmTick;
    }
    epsBuildingFrame.sps[dab] = angle;
    epsBuildingMask |= bit;
    if (epsBuildingMask == mask)
    {
        epsFrame = epsBuildingFrame;
        epsFrameReady = true;
        epsBuildingMask = 0U;
    }
}

/****************************************************************************************************/
/*! @fn         DCC_EpsPreparePhase
    @brief      完成済みの相指令から、選択した全相分のPWM位相カウントを用意する。
    @par        Refer
                - epsActiveMask、epsFrameReady、epsPhasePending、epsInvalidSpsMask、epsPwmTick
                - g_dabEpsAppliedAngle、kEpsBaseAngle、start_flag、end_flag
    @par        Modify
                - epsFrame、epsPhaseCounts、epsPendingAngle、epsPendingSampleTick
                - epsPendingUsesLut、g_dabEpsStatus、g_dabEpsTargetAngle、epsPhasePending
*****************************************************************************************************/
void DCC_EpsPreparePhase(void)
{
    const uint16_t mask = epsActiveMask;
    st_Dcc_EpsFrame frame;
    float32_t next;
    uint16_t counts[3][4];
    uint32_t key;

    /* 前回の反映待ちデータは上書きしない。完成済みの相指令だけを取り込む。 */
    if (!epsFrameReady || epsPhasePending || Dcc_EpsStopRequested())
    {
        return;
    }
    key = Dcc_EpsLock();
    frame = epsFrame;
    if (epsInvalidSpsMask != 0U)
    {
        frame.status = E_DCC_EPS_INVALID_SPS;
        frame.angle = 0.0F;
    }
    else if (frame.status == E_DCC_EPS_VALID && Dcc_EpsSampleExpired(epsPwmTick, frame.sampleTick))
    {
        frame.status = E_DCC_EPS_STALE_SAMPLE;
        epsFrame.status = E_DCC_EPS_STALE_SAMPLE;
        frame.angle = 0.0F;
    }
    Dcc_EpsUnlock(key);

    /* 一次Leg2だけに正方向のLUT角を加える。二次の両Legは同じSPS位相とし、手動角は加えない。 */
    next = Dcc_EpsNextAngle(g_dabEpsAppliedAngle, frame.angle);
    for (uint16_t dab = 0U; dab < 3U; ++dab)
    {
        if ((mask & (1U << dab)) != 0U)
        {
            const float32_t base = kEpsBaseAngle[dab];
            counts[dab][0] = phase_counter_calc(base);
            counts[dab][1] = phase_counter_calc(base + next);
            counts[dab][2] = phase_counter_calc(base + frame.sps[dab]);
            counts[dab][3] = counts[dab][2];
        }
    }

    /* カウント化は排他区間の外で行い、完成した一組だけをPWM割り込みへ公開する。 */
    key = Dcc_EpsLock();
    if (start_flag == 2U && end_flag == 0U)
    {
        for (uint16_t dab = 0U; dab < 3U; ++dab)
        {
            if ((mask & (1U << dab)) != 0U)
            {
                for (uint16_t leg = 0U; leg < 4U; ++leg)
                {
                    epsPhaseCounts[dab][leg] = counts[dab][leg];
                }
            }
        }
        epsPendingAngle = next;
        epsPendingSampleTick = frame.sampleTick;
        epsPendingUsesLut = frame.status == E_DCC_EPS_VALID;
        g_dabEpsStatus = frame.status;
        g_dabEpsTargetAngle = frame.angle;
        epsPhasePending = true;
    }
    Dcc_EpsUnlock(key);
}

/****************************************************************************************************/
/*! @fn         Dcc_EpsApplyPhase
    @brief      基準PWM割り込みで起動同期または準備済みの位相指令の一括反映を行う。
    @par        Refer
                - epsActiveMask、epsFrameReady、epsPendingUsesLut、epsPendingSampleTick
                - epsInvalidSpsMask、epsPhaseCounts、epsPendingAngle、kEpsBaseAngle、dabPwmBaseList
    @par        Modify
                - epsPwmTick、start_flag、epsStartupSyncs、epsSample、epsFrame、epsPhasePending
                - dabtotalCounter、dabPrevPhase、dabLastInputPhase、g_dabEpsAppliedAngle
*****************************************************************************************************/
static void Dcc_EpsApplyPhase(void)
{
    ++epsPwmTick;
    if (Dcc_EpsStopRequested())
    {
        start_flag = 0U;
        return;
    }
    if (epsStartupSyncs != 0U)
    {
        if (epsStartupSyncs == 3U)
        {
            for (uint16_t dab = 0U; dab < 3U; ++dab)
            {
                const uint16_t base = phase_counter_calc(kEpsBaseAngle[dab]);
                for (uint16_t leg = 0U; leg < 4U; ++leg)
                {
                    const uint16_t channel = 4U * dab + leg;
                    Dcc_SetDabPhaseShift(channel, base, false);
                    if (epsActiveMask == 0U)
                    {
                        dabtotalCounter[channel] = base;
                        dabPrevPhase[channel] = kEpsBaseAngle[dab];
                        dabLastInputPhase[channel] = kEpsBaseAngle[dab];
                    }
                }
            }
        }
        --epsStartupSyncs;
        return;
    }
    /* 計測の鮮度を基準PWM周期で再確認し、反映待ちの間に無効になったLUT指令も捨てる。 */
    if ((epsSample.status == E_DCC_EPS_VALID || epsSample.status == E_DCC_EPS_INVALID_SAMPLE) &&
        Dcc_EpsSampleExpired(epsPwmTick, epsSample.tick))
    {
        epsSample.status = E_DCC_EPS_STALE_SAMPLE;
    }
    if (epsFrameReady && epsFrame.status == E_DCC_EPS_VALID &&
        Dcc_EpsSampleExpired(epsPwmTick, epsFrame.sampleTick))
    {
        epsFrame.angle = 0.0F;
        epsFrame.status = E_DCC_EPS_STALE_SAMPLE;
    }
    if (!epsPhasePending)
    {
        return;
    }
    if (epsPendingUsesLut && (epsInvalidSpsMask != 0U ||
                             Dcc_EpsSampleExpired(epsPwmTick, epsPendingSampleTick)))
    {
        epsPhasePending = false;
        return;
    }
    for (uint16_t dab = 0U; dab < 3U; ++dab)
    {
        if ((epsActiveMask & (1U << dab)) != 0U)
        {
            for (uint16_t leg = 0U; leg < 4U; ++leg)
            {
                Dcc_SetDabPhaseShift(4U * dab + leg, epsPhaseCounts[dab][leg], true);
            }
        }
    }
    /* 実際にPWMへ書き込んだ角度だけを、次回の変化量制限の起点にする。 */
    g_dabEpsAppliedAngle = epsPendingAngle;
    epsPhasePending = false;
}
//#define DEBUG_START_SIGNAL_GPIO    127U //制御信号確認用デバッグ信号
volatile float32_t adDischgOutCur = 0.0F;
volatile float32_t adDischgOutVolt = 0.0F;
volatile float32_t adDischgInVolt = 0.0F;
volatile float32_t adChgOutVolt = 0.0F;
volatile float32_t adChgOutCur = 0.0F;
volatile float32_t adBusVolt = 0.0F;
volatile float32_t adBusInCur = 0.0F;
volatile float32_t adDischgInCur1 = 0.0F;
volatile float32_t adDischgInCur2 = 0.0F;
volatile float32_t adDischgInCur3 = 0.0F;

volatile uint16_t dbg_tbctr_at_enable[3];
volatile uint16_t dbg_etflg_before[3];
volatile uint16_t dbg_etflg_after_en[3];

void AD_get(void) //AD値取得
{
    adDischgOutCur  = DTM_getDischgOutCur();   // 放電出力電流
    adDischgOutVolt = DTM_getDischgOutVolt();  // 放電出力電圧
    adDischgInVolt  = DTM_getDischgInVolt();   // 放電入力電圧
    adChgOutVolt    = DTM_getVout();           // 充電出力電圧
    adChgOutCur     = DTM_getIout();           // 充電出力電流
    adBusVolt       = DTM_getBusVolt();        // バス電圧
    adBusInCur      = DTM_getBusInCur();       // バス入力電流
    adDischgInCur1  = DTM_getIin1();           // 放電入力電流１
    adDischgInCur2  = DTM_getIin2();           // 放電入力電流２
    adDischgInCur3  = DTM_getIin3();           // 放電入力電流３
}

//原理試作デバッグッグ用
void debug_off(void)
{
    //GPIO_writePin(PW_EN, 0U);
    if (!epsSyncStartup)
    {
        DCC_DisableAllPWM();
//別でPWM6をLowにする必要あり？
//EPWM_forceTripZoneEvent(EPWM6_BASE,  EPWM_TZ_FORCE_EVENT_OST);
        return;
    }

    const uint32_t key = Dcc_EpsLock();
    DCC_DisableAllPWM();
    epsBaselineRequired = epsActiveMask != 0U || epsStartupSyncs != 0U;
    epsActiveMask = 0U;
    startphase_finish = 0U;
    Dcc_EpsReset();
    g_dabEpsStatus = E_DCC_EPS_OFF;
    for (uint16_t dab = 0U; dab < 3U; ++dab)
    {
        EPWM_disableInterrupt(dabPwmBaseInit[dab]);
        Interrupt_disable(dabLeg1IntNum[dab]);
    }
    Dcc_EpsUnlock(key);
}

void debug_on(void)
{   
    const uint16_t epsMask = epsActiveMask;
    const uint16_t startPhaseMode = epsSyncStartup ? epsStartPhaseMode : DABstartphase_flag;

    if (epsSyncStartup && Dcc_EpsStopRequested())
    {
        start_flag = 0U;
        return;
    }
    if (!dabT1Initialized)
    {
        Dcc_InitDabPhaseSkipCompensation();
    }
    else
    {
        Dcc_ClearDabPhaseSkipCompensation();
    }
    //GPIO_writePin(PW_EN, 0U);
    if(startPhaseMode == 1U){ //開始位相制御あり

        uint16_t o;
        uint16_t compcount;

        startphase_finish = 0U;
        // 解除ISRがADC ISRに待たされないよう、解除完了までADC割り込みを止める
        Interrupt_disable(DAB_PWM_counter);
        Interrupt_disable(myADCA1_INT);
        Interrupt_disable(myADCB1_INT);
        Interrupt_disable(myADCB2_INT);
        Interrupt_disable(myADCC1_INT);
        Interrupt_disable(myADCC2_INT);
        Interrupt_disable(myADCC3_INT);
        Interrupt_disable(myCPUTIMER0_INT);
        /* 同期起動では開始位相待ちの間も放電TZ割り込みを有効にしておく。 */
        if (!epsSyncStartup)
        {
            Interrupt_disable(DisCHG_TZ);
        }

        for(o = 0U; o < 3U; o++){

            EPWM_disableInterrupt(dabPwmBaseInit[o]); 
            Interrupt_disable(dabLeg1IntNum[o]);
            EPWM_clearEventTriggerInterruptFlag(dabPwmBaseInit[o]); 
            Interrupt_clearFlag(dabLeg1IntNum[o]);
            Interrupt_clearOverflowFlag(dabLeg1IntNum[o]);
            if (epsMask != 0U && (epsMask & (1U << o)) == 0U)
            {
                continue;
            }

            compcount = phase_counter_calc_down(g_dab_manualCmpbCount[o]);

            EPWM_setCounterCompareValue(dabPwmBaseInit[o], EPWM_COUNTER_COMPARE_B, compcount);
            EPWM_setInterruptEventCount(dabPwmBaseInit[o], 0U); //これが無いと終了後も割り込みが保持されたまま
            EPWM_setInterruptSource(dabPwmBaseInit[o], EPWM_INT_TBCTR_D_CMPB);
            EPWM_setInterruptEventCount(dabPwmBaseInit[o], 1U);

            // フリーラン中に溜まった古い一致フラグを捨ててから許可する（そうしないと許可直後に即解除されてしまう）
            EPWM_clearEventTriggerInterruptFlag(dabPwmBaseInit[o]);
            Interrupt_clearFlag(dabLeg1IntNum[o]);
            Interrupt_clearOverflowFlag(dabLeg1IntNum[o]);
            EPWM_enableInterrupt(dabPwmBaseInit[o]);
            Interrupt_enable(dabLeg1IntNum[o]);
        }
        //GPIO_writePin(PW_EN, 1U);

    }
    else if (startPhaseMode == 0U){ //開始位相制御なし
        if (!epsSyncStartup)
        {
            DCC_EnablePWM_DisCharge();
            //DCC_EnablePWM_Charge();
            startphase_finish = 3U;
            //GPIO_writePin(PW_EN, 1U);
        }
        else
        {
            /* 開始位相制御を使わない同期起動では、同期完了後に選択相だけを解除する。 */
            for (uint16_t dab = 0U; dab < 3U; ++dab)
            {
                if (epsMask == 0U || (epsMask & (1U << dab)) != 0U)
                {
                    if (!DCC_EpsReleaseStartPhase(dab))
                    {
                        start_flag = 0U;
                        break;
                    }
                    ++startphase_finish;
                }
            }
        }
    }

//別でPWM6をLowにする必要あり？
//EPWM_forceTripZoneEvent(EPWM6_BASE,  EPWM_TZ_FORCE_EVENT_OST);
}

void all_reset(void)  //完全リセット用（現在未使用）
{
    uint16_t t;
    uint16_t k;
    for(t = 0U; t < 12U; t++)       //位相シフト量をリセット
        {
            uint16_t reset_shift_value;
            if(t == 0 || t == 1 || t == 2 || t== 3 )
            {
                reset_shift_value = 0U;
            }
            else if(t == 4 || t == 5 || t == 6 || t== 7 )
            {
                reset_shift_value = 952U;
            }
            else if(t == 8 || t == 9 || t == 10 || t== 11 )
            {
                reset_shift_value = 1904U;
            }
            Dcc_SetDabPhaseShift(t, reset_shift_value, false);
            //EPWM_forceSyncPulse(dabPwmBaseList[t]);
            dabManualPhase[t] = 0U;
            //dabPrevPhase[t] = 0U;
            dabPrevPhase[t] = (t < 4U) ? 0.0F : ((t < 8U) ? 120.0F : 240.0F);
            dabtotalPhase[t] = 0U;
            dabtotalCounter[t] = 0U;
        }
        debug_flag = 0U;
        DAB_select = 0U;
        //Change_flag = 0U;

        //設定した位相値クリア
        for(k = 0; k < 2; k++)
        {
            leg12Phase_DAB1[k] = 0U;
            leg12Phase_DAB2[k] = 0U;
            leg12Phase_DAB3[k] = 0U;
            leg34Phase_DAB1[k] = 0U;
            leg34Phase_DAB2[k] = 0U;
            leg34Phase_DAB3[k] = 0U;
            pri_sec_Phase_DAB1[k] = 0U;
            pri_sec_Phase_DAB2[k] = 0U;
            pri_sec_Phase_DAB3[k] = 0U;
            leg12Phase_ALL[k] = 0U;
            leg34Phase_ALL[k] = 0U;
            pri_sec_Phase_ALL[k] = 0U;
        }
}

/****************************************************************************************************/
/*! @fn         DCC_EpsReleaseStartPhase
    @brief      同期起動で選択相の出力停止ラッチを解除する。保護・停止条件を優先する。
    @param[in]  lu16_dab DABの添字（0～2）。
    @par        Refer
                - epsSyncStartup、epsActiveMask、dabPwmBaseList
    @par        Modify
                - start_flag
    @return     trueは解除完了。falseは対象外、停止中、またはトリップ要因あり。
*****************************************************************************************************/
bool DCC_EpsReleaseStartPhase(uint16_t lu16_dab)
{
    if (lu16_dab >= 3U || !epsSyncStartup
        || (epsActiveMask != 0U && (epsActiveMask & (1U << lu16_dab)) == 0U)
        || Dcc_EpsStopRequested())
    {
        start_flag = 0U;
        return false;
    }
    /* 4つのPWMすべてで保護要因を確認してから解除を開始する。 */
    for (uint16_t lu16_leg = 0U; lu16_leg < 4U; ++lu16_leg)
    {
        const uint32_t lu32_base = dabPwmBaseList[4U * lu16_dab + lu16_leg];
        if ((EPWM_getOneShotTripZoneFlagStatus(lu32_base)
             & (EPWM_TZ_OST_FLAG_DCAEVT1 | EPWM_TZ_OST_FLAG_DCBEVT1)) != 0U)
        {
            start_flag = 0U;
            return false;
        }
    }
    for (uint16_t lu16_leg = 0U; lu16_leg < 4U; ++lu16_leg)
    {
        if (Dcc_EpsStopRequested())
        {
            start_flag = 0U;
            return false;
        }
        EPWM_clearTripZoneFlag(dabPwmBaseList[4U * lu16_dab + lu16_leg], EPWM_TZ_FLAG_OST);
    }
    return true;
}

void DAB_startphase_Release(uint16_t dab_num)
{
    if(dab_num == 0U){
        EPWM_clearTripZoneFlag(EPWM1_BASE,  EPWM_TZ_FLAG_OST);
        EPWM_clearTripZoneFlag(EPWM2_BASE,  EPWM_TZ_FLAG_OST);
        EPWM_clearTripZoneFlag(EPWM3_BASE,  EPWM_TZ_FLAG_OST);
        EPWM_clearTripZoneFlag(EPWM4_BASE,  EPWM_TZ_FLAG_OST);
    }
    else if(dab_num == 1U){
        EPWM_clearTripZoneFlag(EPWM5_BASE,  EPWM_TZ_FLAG_OST);
        EPWM_clearTripZoneFlag(EPWM7_BASE,  EPWM_TZ_FLAG_OST);
        EPWM_clearTripZoneFlag(EPWM8_BASE,  EPWM_TZ_FLAG_OST);
        EPWM_clearTripZoneFlag(EPWM9_BASE,  EPWM_TZ_FLAG_OST);
    }
    else if(dab_num == 2U){
        EPWM_clearTripZoneFlag(EPWM10_BASE, EPWM_TZ_FLAG_OST);
        EPWM_clearTripZoneFlag(EPWM13_BASE, EPWM_TZ_FLAG_OST);
        EPWM_clearTripZoneFlag(EPWM14_BASE, EPWM_TZ_FLAG_OST);
        EPWM_clearTripZoneFlag(EPWM17_BASE, EPWM_TZ_FLAG_OST);
    }
}

void phaseshift_test(void)
{
    uint16_t i;
    uint16_t j;
    uint16_t n;
    uint16_t t;
    uint16_t k;

    if(debug_flag == 0U && sps_flag == 0U){       //シフトテスト待機
    //使うdABを選択(デフォルトは0)
        if(DAB_select == 0U){            //三つのDABを使う_特に何もしない
            DCC_EnablePWM_DisCharge();
        }
        else if(DAB_select == 1U){          //DAB1を使う、他のDABは出力low
            EPWM_clearTripZoneFlag(EPWM1_BASE,  EPWM_TZ_FLAG_OST);
            EPWM_clearTripZoneFlag(EPWM2_BASE,  EPWM_TZ_FLAG_OST);
            EPWM_clearTripZoneFlag(EPWM3_BASE,  EPWM_TZ_FLAG_OST);
            EPWM_clearTripZoneFlag(EPWM4_BASE,  EPWM_TZ_FLAG_OST);

            EPWM_forceTripZoneEvent(EPWM5_BASE,  EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM7_BASE,  EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM8_BASE,  EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM9_BASE,  EPWM_TZ_FORCE_EVENT_OST);

            EPWM_forceTripZoneEvent(EPWM10_BASE, EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM13_BASE, EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM14_BASE, EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM17_BASE, EPWM_TZ_FORCE_EVENT_OST);
        }
        else if (DAB_select == 2U){         //DAB2を使う、他のDABは出力low
            EPWM_forceTripZoneEvent(EPWM1_BASE,  EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM2_BASE,  EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM3_BASE,  EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM4_BASE,  EPWM_TZ_FORCE_EVENT_OST);

            EPWM_clearTripZoneFlag(EPWM5_BASE,  EPWM_TZ_FLAG_OST);
            EPWM_clearTripZoneFlag(EPWM7_BASE,  EPWM_TZ_FLAG_OST);
            EPWM_clearTripZoneFlag(EPWM8_BASE,  EPWM_TZ_FLAG_OST);
            EPWM_clearTripZoneFlag(EPWM9_BASE,  EPWM_TZ_FLAG_OST);

            EPWM_forceTripZoneEvent(EPWM10_BASE, EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM13_BASE, EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM14_BASE, EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM17_BASE, EPWM_TZ_FORCE_EVENT_OST);
        }
        else if (DAB_select == 3U){         //DAB3を使う、他のDABは出力low
            EPWM_forceTripZoneEvent(EPWM1_BASE,  EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM2_BASE,  EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM3_BASE,  EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM4_BASE,  EPWM_TZ_FORCE_EVENT_OST);

            EPWM_forceTripZoneEvent(EPWM5_BASE,  EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM7_BASE,  EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM8_BASE,  EPWM_TZ_FORCE_EVENT_OST);
            EPWM_forceTripZoneEvent(EPWM9_BASE,  EPWM_TZ_FORCE_EVENT_OST);

            EPWM_clearTripZoneFlag(EPWM10_BASE, EPWM_TZ_FLAG_OST);
            EPWM_clearTripZoneFlag(EPWM13_BASE, EPWM_TZ_FLAG_OST);
            EPWM_clearTripZoneFlag(EPWM14_BASE, EPWM_TZ_FLAG_OST);
            EPWM_clearTripZoneFlag(EPWM17_BASE, EPWM_TZ_FLAG_OST);
        }
    
    }
    else if(debug_flag == 1U || sps_flag == 1U){  //シフトテストモード
        //シフト量の決定箇所(マニュアル値 + DAB(1~3)1次-2次間 + DAB(1~3)レグ12間 or レグ34間 + 三相同時1次-2次間 + 三相同時レグ12間 or レグ34間 + 0/120/240の三相インターリーブ) の該当箇所を選択(単位は度(位相))
        dabtotalPhase[0] = dabManualPhase[0] + pri_sec_Phase_DAB1[0] + leg12Phase_DAB1[0] + pri_sec_Phase_ALL[0] + leg12Phase_ALL[0];               //PWM1(DAB1leg1) = マニュアル値 + 1次 + レグ1 + 三相1次 + 三相レグ1
        dabtotalPhase[1] = dabManualPhase[1] + pri_sec_Phase_DAB1[0] + leg12Phase_DAB1[1] + pri_sec_Phase_ALL[0] + leg12Phase_ALL[1];               //PWM2(DAB1leg2) = マニュアル値 + 1次 + レグ2 + 三相1次 + 三相レグ2
        dabtotalPhase[2] = dabManualPhase[2] + pri_sec_Phase_DAB1[1] + leg34Phase_DAB1[0] + pri_sec_Phase_ALL[1] + leg34Phase_ALL[0];               //PWM3(DAB1leg3) = マニュアル値 + 2次 + レグ3 + 三相2次 + 三相レグ3
        dabtotalPhase[3] = dabManualPhase[3] + pri_sec_Phase_DAB1[1] + leg34Phase_DAB1[1] + pri_sec_Phase_ALL[1] + leg34Phase_ALL[1];               //PWM4(DAB1leg4) = マニュアル値 + 2次 + レグ4 + 三相2次 + 三相レグ4
        dabtotalPhase[4] = dabManualPhase[4] + pri_sec_Phase_DAB2[0] + leg12Phase_DAB2[0] + pri_sec_Phase_ALL[0] + leg12Phase_ALL[0] + 120.0F;        //PWM5(DAB2leg1) = マニュアル値 + 1次 + レグ1 + 三相1次 + 三相レグ1 + 120度
        dabtotalPhase[5] = dabManualPhase[5] + pri_sec_Phase_DAB2[0] + leg12Phase_DAB2[1] + pri_sec_Phase_ALL[0] + leg12Phase_ALL[1] + 120.0F;        //PWM7(DAB2leg2) = マニュアル値 + 1次 + レグ2 + 三相1次 + 三相レグ2 + 120度
        dabtotalPhase[6] = dabManualPhase[6] + pri_sec_Phase_DAB2[1] + leg34Phase_DAB2[0] + pri_sec_Phase_ALL[1] + leg34Phase_ALL[0] + 120.0F;        //PWM8(DAB2leg3) = マニュアル値 + 2次 + レグ3 + 三相2次 + 三相レグ3 + 120度
        dabtotalPhase[7] = dabManualPhase[7] + pri_sec_Phase_DAB2[1] + leg34Phase_DAB2[1] + pri_sec_Phase_ALL[1] + leg34Phase_ALL[1] + 120.0F;        //PWM9(DAB2leg4) = マニュアル値 + 2次 + レグ4 + 三相2次 + 三相レグ4 + 120度
        dabtotalPhase[8] = dabManualPhase[8] + pri_sec_Phase_DAB3[0] + leg12Phase_DAB3[0] + pri_sec_Phase_ALL[0] + leg12Phase_ALL[0] + 240.0F;        //PWM10(DAB3leg1) = マニュアル値 + 1次 + レグ1 + 三相1次 + 三相レグ1 + 240度
        dabtotalPhase[9] = dabManualPhase[9] + pri_sec_Phase_DAB3[0] + leg12Phase_DAB3[1] + pri_sec_Phase_ALL[0] + leg12Phase_ALL[1] + 240.0F;        //PWM13(DAB3leg2) = マニュアル値 + 1次 + レグ2 + 三相1次 + 三相レグ2 + 240度
        dabtotalPhase[10] = dabManualPhase[10] + pri_sec_Phase_DAB3[1] + leg34Phase_DAB3[0] + pri_sec_Phase_ALL[1] + leg34Phase_ALL[0] + 240.0F;      //PWM14(DAB3leg3) = マニュアル値 + 2次 + レグ3 + 三相2次 + 三相レグ3 + 240度
        dabtotalPhase[11] = dabManualPhase[11] + pri_sec_Phase_DAB3[1] + leg34Phase_DAB3[1] + pri_sec_Phase_ALL[1] + leg34Phase_ALL[1] + 240.0F;      //PWM17(DAB3leg4) = マニュアル値 + 2次 + レグ4 + 三相2次 + 三相レグ4 + 240度
        
        if(Change_flag == 0U){  //位相シフトを更新して箱に入れる

            for(n = 0U; n < 12U; n++)
            {
                //if(dabtotalPhase[n] != dabPrevPhase[n])
                //{
                if(dabtotalPhase[n] != dabLastInputPhase[n])      /* 入力が変わったときだけ判定 */
                {
                    float32_t diff = dabtotalPhase[n] - dabPrevPhase[n];
                    float32_t limited = dabtotalPhase[n];

                    if(diff > 2.0F)
                    {
                        limited = dabPrevPhase[n] + 2.0F;
                    }
                    else if(diff < -2.0F)
                    {
                        limited = dabPrevPhase[n] - 2.0F;
                    }

                    dabtotalCounter[n]   = phase_counter_calc(limited);
                    dabPrevPhase[n]      = limited;               /* 実際に適用した位相 */
                    dabLastInputPhase[n] = dabtotalPhase[n];

                //dabtotalCounter[n] = phase_counter_calc(dabtotalPhase[n]);
                //EPWM_setPhaseShift(dabPwmBaseList[n], dabtotalCounter[n]);   //書き込みのタイミングを考慮しないならここでレジスタにセットする。反映タイミングング は同時
                //dabPrevPhase[n] = dabtotalPhase[n];
                }
            }
            Change_flag = 1U;
        }
    }
    else if(debug_flag == 2U){       //シフト量リセット

        for(t = 0U; t < 12U; t++)       //位相シフト量をリセット
        {
            uint16_t reset_shift_value;
            if(t == 0 || t == 1 || t == 2 || t== 3 )
            {
                reset_shift_value = 0U;
            }
            else if(t == 4 || t == 5 || t == 6 || t== 7 )
            {
                reset_shift_value = 952U;
            }
            else if(t == 8 || t == 9 || t == 10 || t== 11 )
            {
                reset_shift_value = 1904U;
            }
            Dcc_SetDabPhaseShift(t, reset_shift_value, false);
            //EPWM_forceSyncPulse(dabPwmBaseList[t]);
            dabManualPhase[t] = 0U;
            //dabPrevPhase[t] = 0U;
            dabPrevPhase[t] = (t < 4U) ? 0.0F : ((t < 8U) ? 120.0F : 240.0F);
            dabLastInputPhase[t] = dabPrevPhase[t];
            dabtotalPhase[t] = 0U;
            //dabtotalCounter[t] = 0U;
            dabtotalCounter[t] = reset_shift_value;
        }
        debug_flag = 0U;
        DAB_select = 0U;
        //Change_flag = 0U;

        //設定した位相値クリア
        for(k = 0; k < 2; k++)
        {
            leg12Phase_DAB1[k] = 0U;
            leg12Phase_DAB2[k] = 0U;
            leg12Phase_DAB3[k] = 0U;
            leg34Phase_DAB1[k] = 0U;
            leg34Phase_DAB2[k] = 0U;
            leg34Phase_DAB3[k] = 0U;
            pri_sec_Phase_DAB1[k] = 0U;
            pri_sec_Phase_DAB2[k] = 0U;
            pri_sec_Phase_DAB3[k] = 0U;
            leg12Phase_ALL[k] = 0U;
            leg34Phase_ALL[k] = 0U;
            pri_sec_Phase_ALL[k] = 0U;
        }
    }
}

static uint16_t phase_counter_calc(float32_t phase)
{
    float32_t counter;

    phase = fmodf(phase, 360.0F);

    //マイナス位相を補数変換
    if (phase < 0.0F)
    {
        phase += 360.0F;
    }

    //角度を位相シフトカウントへ変換する。
    //0.5Fを加えて四捨五入する。
    counter = ((phase * 2856U)/ 360.0F) + 0.5F;

    //浮動小数点計算誤差に対する上限制限。

    if (counter > 2856U)
    {
    counter = 2856U;
    }

    return (uint16_t)counter;
}

static uint16_t phase_counter_calc_down(float32_t phase)
{
    float32_t counter;

    phase = fmodf(phase, 360.0F);

    //マイナス位相を補数変換
    if (phase < 0.0F)
    {
        phase += 360.0F;
    }

    //角度を位相シフトカウントへ変換する。
    //0.5Fを加えて四捨五入する。
    counter = ((phase * 2856U)/ 360.0F) + 0.5F;

    //浮動小数点計算誤差に対する上限制限。

    if (counter > 2856U)
    {
    counter = 2856U;
    }

    return (2856 - (uint16_t)counter);
}

void set_pri_sec_Phase_ALL(float32_t ps){
    pri_sec_Phase_ALL[1] = ps;
    sps_flag = 1U;
}

void set_pri_sec_Phase_DAB1(float32_t ps){
    pri_sec_Phase_DAB1[1] = ps;
    sps_flag = 1U;
}

void set_pri_sec_Phase_DAB2(float32_t ps){
    pri_sec_Phase_DAB2[1] = ps;
    sps_flag = 1U;
}

void set_pri_sec_Phase_DAB3(float32_t ps){
    pri_sec_Phase_DAB3[1] = ps;
    sps_flag = 1U;
}

uint16_t get_debug_flag(void){
    return debug_flag;
}

void DCC_ISRPhaseShift(void)
{
    uint16_t m;

    Dcc_ClearDabPhaseSkipCompensation();

    /* LUT運転・起動同期中は専用の一括反映を使い、従来の手動位相カウントは書き込まない。 */
    if (epsActiveMask != 0U || epsStartupSyncs != 0U)
    {
        Dcc_EpsApplyPhase();
        return;
    }
    if((debug_flag == 1U || sps_flag == 1U) && (Change_flag == 1U)){

        for(m = 0U; m < 12U; m++)
        {
            Dcc_SetDabPhaseShift(m, dabtotalCounter[m], true);
        }
        Change_flag = 0U;
    }
}

void DCC_init()
{
    gu16_dcc_sub_mode = E_DCC_SUBMODE_INIT;         /*  サブモード未選択     */
    gu16_dcc_state  = E_DCC_STATE_STANDBY;          /*  DCCシステム状態      */
    gf32_Dcc_Duty   = D_DCC_DUTY_INIT_ZERO;         /*  Duty固定 0%         */
    gf32_Dcc_Freq   = D_DCC_FREQ_INIT_200K;         /*  Freq固定 200kHz       */
    gu16_Dcc_Tbprd  = 0;                            /*  TBPRD設定値         */
    gu16_Dcc_Cmpa   = 0;                            /*  CMPA設定値          */
    /*GateEnable=off すべてのPWM出力を停止する  */
    gu16_GateEnabled = false;                       /*  GateEnable:OFF        */
    DCC_DisableAllPWM();                            /*  すべてのPWM出力停止    */
}

/******************************************************************************
    @fn         DCC_StopAllPwmOutput
    @brief      GateEnableを閉じ、全PWM出力を停止する
    @details    異常発生時等の保護動作として、STM等の外部モジュールから
                呼び出される
    @par Refer  gu16_GateEnabled
    @par Modify gu16_GateEnabled
    @return     なし
 ******************************************************************************/
void DCC_StopAllPwmOutput(void)
{
    gu16_GateEnabled = false;                       /*  GateEnable:OFF        */
    DCC_DisableAllPWM();                            /*  すべてのPWM出力停止    */
}

void DCC_main(void)
{
    /* ============================================ */
    /* 【1】スロースタート判定（全状態共通）       */
    /* ============================================ */
    /*
     * TODO:
     * スロースタート判定条件未定
     */
    /* ============================================ */
    /* 【2】ADC更新フラグ取得                         */
    /* ============================================ */

    /* ============================================ */
    /* 【2】状態遷移処理                            */
    /* ============================================ */

    Dcc_UpdateState();

    /* ============================================ */
    /* 【3】状態別処理                              */
    /* ============================================ */
    switch (gu16_dcc_state)
    {
        /* -------------------- */
        case E_DCC_STATE_STANDBY:
            /* 処理なし     固定PWM出力？？ */
            break;

        /* -------------------- */
        case E_DCC_STATE_PRECHARGE:
            DCC_Precharge();        /*  プリチャージ充電    */
            break;

        /* -------------------- */
        case E_DCC_STATE_READY:
            DCC_Ready();            /* コンデンサ充電制御 */
            break;

        /* -------------------- */
        case E_DCC_STATE_CHARGING:
            DCC_Chg_Main();         /* CC充電／CV充電 */
            break;

        /* -------------------- */
        case E_DCC_STATE_DISCHARGING:
        //debug
        //    CalcDAB_PhaseShift(E_DCHG_DAB1, lf32_iin1,  D_DCHG_TBPHS_BASE_DAB1, 0);
        //debug
            DCC_Dchg_Main();        /*  放電処理        */
            break;

        /* -------------------- */
        default:
            /* フォールバック */
            Dcc_SetState(E_DCC_STATE_STANDBY);
            Dcc_SetSubMode(E_DCC_SUBMODE_INIT);
            break;
    }
}

/**
 * @brief DCC状態遷移管理関数
 * @details 全てのDCC状態の遷移判定と処理を統合管理
 * @note DCC_main()から周期的に呼び出される
 */
static void Dcc_UpdateState(void)
{
    float32_t lf32_volt_bat;      // バッテリー電圧
    float32_t lf32_volt_out;      // 出力電圧（コンデンサ電圧）
    uint16_t  lu16_iso_req;             /* 絶縁リレー投入要求    */
    uint16_t  lu16_current_state;       /* 現在のDCC状態        */
    uint16_t  lu16_IsPrechageStart;     /* プリチャージ遷移状態  */

    e_Dcc_SubMode   lu16_dcc_sub_req;      /* 充電指示 */
    
    /* ********************************************************** */
    /* 【1】現在状態の取得                                          */
    /* ********************************************************** */
    lu16_current_state = gu16_dcc_state;
    
    /* ********************************************************** */
    /* 【2】状態別処理                                              */
    /* ********************************************************** */
    switch (lu16_current_state)
    {
        /* ========================================================== */
        /* STANDBY状態の処理                                          */
        /* ========================================================== */
        case E_DCC_STATE_STANDBY:
            /*  処理なし    */

            break;
            
        /* ========================================================== */
        /* PRECHARGE状態の処理                                        */
        /* ========================================================== */
        case E_DCC_STATE_PRECHARGE:
            /*プリチャージ遷移Enty処理  */
            lu16_IsPrechageStart = Dcc_GetPrechargeStart();
            if (lu16_IsPrechageStart == true){
                Dcc_SetSubMode(E_DCC_SUBMODE_PRECHARGE_STEP1);  /* DCCサブモード更新    */
                DCC_InitPreChargeStep1();               /*  プリチャージ1初期化  */
                Dcc_SetPrechargeStart(false);           /*  状態リセット        */
            }

            lf32_volt_out = DTM_getVout();              /* 出力電圧取得         */
            lf32_volt_bat = DTM_GetBatteryVoltage();    /* バッテリー電圧取得   */
            /*  電池電圧-4 < 出力電圧 < 電池電圧-2  */
            if (Dcc_Precharge_CheckVoltageCondition(lf32_volt_out, lf32_volt_bat) == true)
            {
                /* コンデンサ充電に遷移する */
                Dcc_SetState(E_DCC_STATE_READY);                    /*  コンデンサ充電  */
                Dcc_SetSubMode(E_DCC_SUBMODE_CAP_CHARGE);           /*  コンデンサ充電  */
                DCC_InitCapCharge();
                return;
            }
            break;
            
        /* ========================================================== */
        /* READY状態の処理                                            */
        /* ========================================================== */
        case E_DCC_STATE_READY:
            /* ----------------------------------------------------*/
            /* 【2-1】電圧取得                                      */
            /* ----------------------------------------------------*/
            lf32_volt_out = DTM_getVout();              // 出力電圧取得
            lf32_volt_bat = DTM_GetBatteryVoltage();    // バッテリー電圧取得
            
            /* ----------------------------------------------------*/
            /* 【2-2】放電指令確認                                  */
            /* ----------------------------------------------------*/
            if (Dcc_IsDischargeCommandReceived() == true)                       /* 放電指令取得 */
            {
                // 電圧差条件確認
                if (Dcc_Ready_CheckVoltageCondition(lf32_volt_out, lf32_volt_bat) == true)
                {
                    // 放電開始可能 → 状態遷移
                    Dcc_SetState(E_DCC_STATE_DISCHARGING);
                    Dcc_SetSubMode(E_DCC_SUBMODE_DISCHARGE);
                    DCC_InitDisCharging();
                }
            }
            
            // ----------------------------------------------------
            // 【2-3】充電指令確認
            // ----------------------------------------------------
            // 絶縁リレー投入要求取得
            lu16_iso_req = Dcc_GetIsoRelayRequest();                        /*  アイソレーション指令取得    */
            
            // 充電指令取得
            lu16_dcc_sub_req = Dcc_GetChargeCommand();                    /*  充電指令有無                */

             if (lu16_iso_req == D_DCC_ISO_OFF){
                /*  処理なし*/
             }else{
                // 充電指令があり、絶縁リレー投入要求がある場合
                if ((lu16_dcc_sub_req == E_DCC_SUBMODE_CC_CHARGE) || (lu16_dcc_sub_req == E_DCC_SUBMODE_CV_CHARGE))
                {
                    /* 電圧差条件の確認             */
                    /*  (電池電圧-5 < 出力電圧 < 電池電圧) or ((電池電圧 < 300) かつ  (|電池電圧 - 出力電圧| < 5)) */
                    if (Dcc_Ready_CheckVoltageCondition(lf32_volt_out, lf32_volt_bat) == true)
                    {
                        /* 充電開始可能 → 状態遷移    */
                        Dcc_SetState(E_DCC_STATE_CHARGING);
                        
                        if ((lu16_dcc_sub_req == E_DCC_SUBMODE_CC_CHARGE) && (lu16_iso_req == true))             /*  CC指令 かつ アイソレーションON指令 */
                        {
                            /* CC充電開始           */
                            Dcc_SetSubMode(E_DCC_SUBMODE_CC_CHARGE);
                            DCC_InitCcCharging();
                        }
                        else if ((lu16_dcc_sub_req == E_DCC_SUBMODE_CV_CHARGE) && (lu16_iso_req == true))       /*  CV指令 かつ アイソレーションON指令 */
                        {
                            /* CV充電開始           */
                            Dcc_SetSubMode(E_DCC_SUBMODE_CV_CHARGE);
                            DCC_InitCvCharging();
                        }
                        
                        return;
                    }
                    else
                    {
                        // 電圧差条件を満たさない
                        // → READY状態を維持
                        // （次のサイクルで再判定）
                    }
                }
            }
            
            // ここまで来たらREADY状態を維持
            break;
            
        /* ========================================================== */
        /* CHARGING状態の処理                                         */
        /* ========================================================== */
        case E_DCC_STATE_CHARGING:
            // ----------------------------------------------------
            // 【3-1】アイソレーションOFF確認
            // ----------------------------------------------------
            lu16_iso_req = Dcc_GetIsoRelayRequest();
            
            if (lu16_iso_req == D_DCC_ISO_OFF)
            {
                // 状態遷移：READY状態へ
                Dcc_SetState(E_DCC_STATE_READY);
                Dcc_SetSubMode(E_DCC_SUBMODE_CAP_CHARGE);
                DCC_InitCapCharge();
            }
            
            // ----------------------------------------------------
            // 【3-2】放電指令確認
            // ----------------------------------------------------
            /*  仕様確認：充電条件が成立するまでコンデンサ充電をするか？    */           
            if (Dcc_IsDischargeCommandReceived() == false)
            {
                // 状態遷移：DISCHARGING状態へ
                Dcc_SetState(E_DCC_STATE_DISCHARGING);
                Dcc_SetSubMode(E_DCC_SUBMODE_DISCHARGE);
                DCC_InitDisCharging();
            }
            
            // ここまで来たらCHARGING状態を維持
            break;
            
        /* ========================================================== */
        /* DISCHARGING状態の処理                                      */
        /* ========================================================== */
        case E_DCC_STATE_DISCHARGING:
            // ----------------------------------------------------
            // 【4-1】放電指令解除確認（暫定実装）
            // ----------------------------------------------------
            if (Dcc_IsDischargeCommandReceived() == false)
            {
                // 状態遷移：READY状態へ
                Dcc_SetState(E_DCC_STATE_READY);
                Dcc_SetSubMode(E_DCC_SUBMODE_CAP_CHARGE);
                DCC_InitCapCharge();
            }
            
            /* ----------------------------------------------------
              【4-2】充電指令確認:コンデンサ充電をはさむべき？
              ---------------------------------------------------- */
            /*  仕様確認：充電条件が成立するまでコンデンサ充電をするか？    */
            lu16_dcc_sub_req = Dcc_GetChargeCommand();                    /*  仕様未提示  */
            
            if ((lu16_dcc_sub_req == E_DCC_SUBMODE_CC_CHARGE) || 
                (lu16_dcc_sub_req == E_DCC_SUBMODE_CV_CHARGE))
            {
                // 状態遷移：CHARGING状態へ
                Dcc_SetState(E_DCC_STATE_CHARGING);
                
                if (lu16_dcc_sub_req == E_DCC_SUBMODE_CC_CHARGE)
                {
                    // CC充電開始
                    Dcc_SetSubMode(E_DCC_SUBMODE_CC_CHARGE);
                    DCC_InitCcCharging();
                }
                else
                {
                    // CV充電開始
                    Dcc_SetSubMode(E_DCC_SUBMODE_CV_CHARGE);
                    DCC_InitCvCharging();
                }
                
                return;
            }
            
            // ここまで来たらDISCHARGING状態を維持
            break;
            
        /* ========================================================== */
        /* デフォルト処理                                              */
        /* ========================================================== */
        default:
            // 異常状態 → STANDBY状態へ
            Dcc_SetState(E_DCC_STATE_STANDBY);
            Dcc_SetSubMode(E_DCC_SUBMODE_INIT);
            break;
    }
}
/******************************************************************************
 * @fn         DCC_Precharge
 * @brief      PRECHARGE制御処理
 * @details    PRECHARGE用STEPを判定しPWM制御を実行する。
 * @return     なし
 ******************************************************************************/
static void DCC_Precharge(void)
{
    e_Dcc_SubMode le_step;                  /*      遷移先サブモード        */
    uint32_t lu32_diff_count;               /*      差分カウンタ            */
    uint32_t lu_adcb_int1_data_status;       /*     AD値更新状態            */

    /* 増減値 */
    static float32_t lf32_precharge_inc = 0.0f;

    /* STEP判定 */
    le_step = Dcc_Chg_UpdatePrechargeStep();
    /* ③差分カウンタ */
    /*オーバーフロー対策：符号なし整数（uint32_t）の減算により、自動的にモジュロ演算が適用される*/
    lu32_diff_count = (gu32_chrgeAccSum_count - gu32_chrgeAccSum_Prev_count);     /*  データ差分  */
    gu32_chrgeAccSum_Prev_count = gu32_chrgeAccSum_count;
    /* ④AD更新状態判定 */
    lu_adcb_int1_data_status    = DTM_GetAdcbInt1DataStatus();                      /*  新規データ有無状態を取得    */
    if (lu_adcb_int1_data_status == E_DTM_DATA_STATUS_READY) {                      /*  新規データあり              */
        DTM_SetAdcbInt1DataStatus(E_DTM_DATA_STATUS_BUSY );                         /*  充電データ取得状態 = BUSY   */
        /* 累積カウンタ退避 */
        switch (le_step)
        {
            case E_DCC_SUBMODE_PRECHARGE_STEP1:
                lf32_precharge_inc = (float32_t)lu32_diff_count * D_DCC_PRECHARGE_STEP1_DUTY_INC;       /* 差分カウンタ×100μsあたり増分　[0.01%]*/
                break;

            case E_DCC_SUBMODE_PRECHARGE_STEP2:
                lf32_precharge_inc = (float32_t)lu32_diff_count * D_DCC_PRECHARGE_STEP2_DUTY_INC;       /* 差分カウンタ×100μsあたり増分　[0.01%]*/
                break;

            case E_DCC_SUBMODE_PRECHARGE_STEP3:
                lf32_precharge_inc =  (float32_t)lu32_diff_count * D_DCC_PRECHARGE_FSW_STEP3;
                break;

            case E_DCC_SUBMODE_PRECHARGE_STEP4:
                lf32_precharge_inc =  (float32_t)lu32_diff_count  * D_DCC_PRECHARGE_FSW_STEP4;
                break;

            default:
                lf32_precharge_inc = 0.0f;
                break;
        }
        gf32_DCC_precharge_step_inc = lf32_precharge_inc;
        /* PWM出力更新 */
        DCC_CalcPwmParam();
        /*  ⑥充電用PWM出力開始   */
        if (gu16_GateEnabled == false) {
            DCC_EnablePWM_Charge();                     /*  充電用PWM出力開始   */
            gu16_GateEnabled = true;
        }
        DTM_SetAdcbInt1DataStatus(E_DTM_DATA_STATUS_EMPTY);                        /*  充電データ取得状態 = 新規データなし   */
    }else{
        gf32_DCC_precharge_step_inc = 0.0F;             /*  増分値 = 0    */
    }
}

/****************************************************************************************************/
/*! @fn         Dcc_Chg_UpdatePrechargeStep
    @brief      プリチャージ中のサブステップを判定して更新する
    @details    出力電圧、Duty、スイッチング周波数の現在値からプリチャージステップを判定する。
                ステップ変更時はエッジ検出を行い、遷移先ステップに応じた初期化処理を実行した後、
                サブモードを更新する。
    @par Refer  gf32_Dcc_Duty
                gf32_Dcc_Freq
                gu16_dcc_sub_mode
    @par Modify gu16_dcc_sub_mode
    @return     e_Dcc_SubMode 更新後のプリチャージサブモード
*****************************************************************************************************/
static e_Dcc_SubMode Dcc_Chg_UpdatePrechargeStep(void)
{
    float32_t lf32_volt_out;        /* 出力電圧         [V] */
    float32_t lf32_duty;            /* 現在Duty         [%] */
    float32_t lf32_fsw;             /* 現在周波数       [kHz] */
    e_Dcc_SubMode le_new_sub_mode;  /* 新しいサブモード */

    /* ①現在値取得 */
    lf32_volt_out = DTM_getVout();
    lf32_duty     = gf32_Dcc_Duty;
    lf32_fsw      = gf32_Dcc_Freq;

    /* 現在モード維持を初期値とする */
    le_new_sub_mode = gu16_dcc_sub_mode;

    /* ②STEP1判定 Duty < 10% AND 出力電圧 < 150V */
    if ((lf32_duty < D_DCC_PRECHARGE_STEP1_DUTY_TH) &&
        (lf32_volt_out < D_DCC_PRECHARGE_STEP1_VOUT_TH))
    {
        le_new_sub_mode = E_DCC_SUBMODE_PRECHARGE_STEP1;
    }

    /* ③STEP2判定 Duty >= 10% AND 出力電圧 >= 150V AND Duty < 50% */
    else if ((lf32_duty >= D_DCC_PRECHARGE_STEP1_DUTY_TH) &&
             (lf32_volt_out >= D_DCC_PRECHARGE_STEP1_VOUT_TH) &&
             (lf32_duty < D_DCC_PRECHARGE_STEP2_DUTY_TH))
    {
        le_new_sub_mode = E_DCC_SUBMODE_PRECHARGE_STEP2;
    }

    /* ④STEP3判定 Duty >= 50% AND Fsw > 100kHz */
    else if ((lf32_duty >= D_DCC_PRECHARGE_STEP2_DUTY_TH) &&
             (lf32_fsw > D_DCC_PRECHARGE_STEP3_FSW_TH))
    {
        le_new_sub_mode = E_DCC_SUBMODE_PRECHARGE_STEP3;
    }

    /* ⑤STEP4判定 Duty >= 50% AND Fsw <= 100kHz */
    else if ((lf32_duty >= D_DCC_PRECHARGE_STEP2_DUTY_TH) &&
             (lf32_fsw <= D_DCC_PRECHARGE_STEP3_FSW_TH))
    {
        le_new_sub_mode = E_DCC_SUBMODE_PRECHARGE_STEP4;
    }

    /* ⑥該当なし → 現在モード維持 */

    /* ⑦ステップ変更時のエッジ検出 */
    if (le_new_sub_mode != gu16_dcc_sub_mode)
    {
        switch (le_new_sub_mode)
        {
            case E_DCC_SUBMODE_PRECHARGE_STEP2:
                DCC_InitPreChargeStep2();
                break;

            case E_DCC_SUBMODE_PRECHARGE_STEP3:
                DCC_InitPreChargeStep3();
                break;

            case E_DCC_SUBMODE_PRECHARGE_STEP4:
                DCC_InitPreChargeStep4();
                break;

            case E_DCC_SUBMODE_PRECHARGE_STEP1:
            default:
                break;
        }

        Dcc_SetSubMode(le_new_sub_mode);
    }

    return gu16_dcc_sub_mode;
}

/***********************************************************************************************************************
 *!
 * @fn         DCC_Ready
 * @brief      READY状態のメイン処理(CVコンデンサ充電)
 * @details    状態遷移判定および制御実行を行う
 * @par Refer  gf32_Dcc_TargetValue：電池電圧平均値
 * @par Modify gf32_Dcc_FeedbackValue:出力電圧(瞬時値)
 * @return
 **********************************************************************************************************************/
void DCC_Ready(void)
{
    uint16_t lu_adcb_int1_data_status;

    lu_adcb_int1_data_status    = DTM_GetAdcbInt1DataStatus();
    if(lu_adcb_int1_data_status == E_DTM_DATA_STATUS_READY){
        DTM_SetAdcbInt1DataStatus(E_DTM_DATA_STATUS_BUSY );
        // ============================================
        // 【1】AD値取得と制御目標値設定
        // ============================================
        gf32_Dcc_TargetValue = D_CAP_CHARGE_BAT_VOLT_AVG_REF_V;      /* 電池電圧平均値   [V]                 */
        gf32_Dcc_FeedbackValue = DTM_getVout();                      /* AD取得値   ADC_B 充電出力電圧   [V] */
        
        // ============================================
        // 【2】PWMパラメータ計算（PI制御含む）
        // ============================================
        DCC_CalcPwmParam();
        DTM_SetAdcbInt1DataStatus(E_DTM_DATA_STATUS_EMPTY );

    }
}
/******************************************************************************
 *! @fn         DCC_Chg_Main
 *  @brief      充電モード処理
 *  @details    DCC充電サブモードに応じて目標値およびフィードバック値を
 *              設定し、PWM出力処理を実行する。
 *  @par Refer  gu16_dcc_sub_mode
 *  @par Modify gf32_Dcc_TargetValue
 *              gf32_Dcc_FeedbackValue
 *  @return     なし
 ******************************************************************************/
void DCC_Chg_Main(void)
{
    uint16_t lu_adcb_int1_data_status;                                  /* 充電AD取得状態(ADCB1)*/

    lu_adcb_int1_data_status    = DTM_GetAdcbInt1DataStatus();          /* 充電AD取得状態GET */
    switch (gu16_dcc_sub_mode) {
        case E_DCC_SUBMODE_CC_CHARGE:
            if(lu_adcb_int1_data_status == E_DTM_DATA_STATUS_READY){
                /* CC充電制御               */
                DTM_SetAdcbInt1DataStatus(E_DTM_DATA_STATUS_BUSY );
                gf32_Dcc_TargetValue = D_CC_CHARGE_CURRENT_REF_A;           /* 電池電流指令値   [A]                  */
                gf32_Dcc_FeedbackValue = DTM_getIout();                     /* AD取得値        ADC_B 充電出力電流[A] */
                DCC_CalcPwmParam();                                         /* PWM出出力処理   */ 
                DTM_SetAdcbInt1DataStatus(E_DTM_DATA_STATUS_EMPTY );
            }
            break;
        case E_DCC_SUBMODE_CV_CHARGE:
            if(lu_adcb_int1_data_status == E_DTM_DATA_STATUS_READY){
                /* CV充電制御               */
                DTM_SetAdcbInt1DataStatus(E_DTM_DATA_STATUS_BUSY );
                gf32_Dcc_TargetValue = D_CV_CHARGE_BAT_VOLT_REF_V;          /* 電池電圧平均値   [V]                  */
                gf32_Dcc_FeedbackValue = DTM_getVout();                     /* AD取得値         ADC_B 充電出力電圧[V] */
                DCC_CalcPwmParam();                                         /*  PWM出出力処理   */ 
                DTM_SetAdcbInt1DataStatus(E_DTM_DATA_STATUS_EMPTY );
            }
            break;
        default:
            /* 何もしない             */
            break;
    }
}
/***************************************************************************************************
    @fn         DCC_Dchg_Main
    @brief      放電モードのPWM制御処理を実行する
    @details    三相インターリーブ放電制御を実施する。
                各相の入力電流を取得し、相毎にPI制御による位相シフト量を算出する。
                算出した位相シフト量を各PWMのTBPHSレジスタへ反映する。
    @par Refer
                gu16_dcc_sub_mode
                gau16_PhaseShift_Prev[]
                gaf32_PhaseShift_Integral[]
                gaf32_Dchg_Feedback[]

    @par Modify
    @return     なし
*/
/***************************************************************************************************/
void DCC_Dchg_Main(void)
{
    float32_t lf32_iin1;                  /*  入力電流_DAB1    */
    float32_t lf32_iin2;                  /*  入力電流_DAB2   */                                    
    float32_t lf32_iin3;                  /*  入力電流_DAB3   */

    uint16_t lu_adcc_int1_data_status;    /*  ADCC1データ更新状態(DAB1)    */
    uint16_t lu_adcc_int2_data_status;    /*  ADCC2データ更新状態(DAB2)    */
    uint16_t lu_adcc_int3_data_status;    /*  ADCC3データ更新状態(DAB3)    */

    /* 放電AD取得状態  */
    lu_adcc_int1_data_status    = DTM_GetAdccInt1DataStatus();
    lu_adcc_int2_data_status    = DTM_GetAdccInt2DataStatus();
    lu_adcc_int3_data_status    = DTM_GetAdccInt3DataStatus();

    switch(gu16_dcc_sub_mode)
    {
        case E_DCC_SUBMODE_DISCHARGE:                           /*  明示的処理  */
            /*----------------------------------------*/
            /* 新規データ取得判定                       */
            /*----------------------------------------*/
            if ((lu_adcc_int1_data_status == E_DTM_DATA_STATUS_READY) && 
                (lu_adcc_int2_data_status == E_DTM_DATA_STATUS_READY) && 
                (lu_adcc_int3_data_status == E_DTM_DATA_STATUS_READY))
            {
                /* 放電AD取得状態更新 */
                DTM_SetAdccInt1DataStatus(E_DTM_DATA_STATUS_BUSY );
                DTM_SetAdccInt2DataStatus(E_DTM_DATA_STATUS_BUSY );
                DTM_SetAdccInt3DataStatus(E_DTM_DATA_STATUS_BUSY );

                /*----------------------------------------*/
                /* 入力電流取得                           */
                /*----------------------------------------*/
                lf32_iin1 = DTM_getIin1();                  /*  入力電流_DAB1取得    */
                lf32_iin2 = DTM_getIin2();                  /*  入力電流_DAB2取得    */
                lf32_iin3 = DTM_getIin3();                  /*  入力電流_DAB3取得    */
                /*  放電出力情報退避:電流値   */
                gsta_DabPhaseShiftState[E_DCHG_DAB1][E_DCHG_LEG1].f32_FeedbackCurrent = lf32_iin1;
                gsta_DabPhaseShiftState[E_DCHG_DAB2][E_DCHG_LEG1].f32_FeedbackCurrent = lf32_iin2;
                gsta_DabPhaseShiftState[E_DCHG_DAB3][E_DCHG_LEG1].f32_FeedbackCurrent = lf32_iin3;

                /*----------------------------------------*/
                /* DAB1                                   */
                /*----------------------------------------*/
                /*  DAB1計算 */
                CalcDAB_PhaseShift(E_DCHG_DAB1, lf32_iin1,  D_DCHG_TBPHS_BASE_DAB1, 0);
                /*----------------------------------------*/
                /* DAB2 (120°位相)                        */
                /*----------------------------------------*/
                /*  DAB2計算（120°オフセット）*/
                CalcDAB_PhaseShift(E_DCHG_DAB2, lf32_iin2,  D_DCHG_TBPHS_BASE_DAB1, D_DCC_PHASE_STEP_120);
                /*----------------------------------------*/
                /* DAB3                                   */
                /*----------------------------------------*/
                /*  DAB3計算（240°オフセット) */
                CalcDAB_PhaseShift(E_DCHG_DAB3, lf32_iin3,  D_DCHG_TBPHS_BASE_DAB1, D_DCC_PHASE_STEP_240);
                /*  AD取得状態更新  */
                DTM_SetAdccInt1DataStatus(E_DTM_DATA_STATUS_EMPTY );
                DTM_SetAdccInt2DataStatus(E_DTM_DATA_STATUS_EMPTY );
                DTM_SetAdccInt3DataStatus(E_DTM_DATA_STATUS_EMPTY );

                /*  放電用pWM出力開始   */
                if (gu16_GateEnabled == false) {
                    DCC_EnablePWM_DisCharge();                   /*  放電用pWM出力開始   */
                    gu16_GateEnabled    = true;
                }
            }
            break;

        default:
            /* do nothing */
            break;
    }
}

/****************************************************************************************************/
/*! @fn         CalcDAB_PhaseShift
    @brief      DABごとの位相シフト量を算出し、TBPHS設定値を更新する
    @details    フィードバック電流値から位相シフト量を算出し、各レグのTBPHSカウンタ値を
                算出して構造体へ保存する。また、位相シフト制御用の前回値および積分項を
                更新する。
    @param[in]  dab_id DAB識別子
    @param[in]  feedback_current 放電電流フィードバック値[A]
    @param[in]  base_counter TBPHS基準カウンタ値
    @param[in]  phase_offset 位相オフセット値
    @return     なし
*****************************************************************************************************/
static void CalcDAB_PhaseShift(uint8_t dab_id, float32_t feedback_current,
                                int16_t base_counter, int16_t phase_offset)
{
    int16_t li16_ShiftAmount;
    int32_t li32_tbphs_calc = 0;            /*  Tbphs計算用 */

    gf32_PhaseShift_Integral = gsta_DabPhaseShiftState[dab_id][E_DCHG_LEG1].f32_PhaseShiftIntegral; /*  PI積分項        */
    gf32_Dcc_TargetValue = D_DCHG_CURR_REF_A;       /* 放電電流目標値 ??[A] */
    gf32_Dcc_FeedbackValue = feedback_current;      /* 放電入力値 */
    
    DCC_CalcPwmParam();                             /* 位相シフト量計算 */
    
    li16_ShiftAmount = (int16_t)gu16_Dcc_Tbphs;     /*  シフト量を退避する  */
    
    /* 結果を構造体に保存             */
    for (uint8_t lu_leg = E_DCHG_LEG1; lu_leg < E_DCHG_LEG_NUM; lu_leg++)
    {
        /*  TBPHSカウンタ = DABID + 位相シフト量（算出値）*/
        li32_tbphs_calc = (int32_t)base_counter + (int32_t)phase_offset + (int32_t)li16_ShiftAmount;

        /* TBPRDに対するモジュロ処理（周期的な位相であることを保証） */
        if (li32_tbphs_calc >= (int32_t)D_DCC_PHASE_MAX_70K)
        {
            li32_tbphs_calc -= (int32_t)D_DCC_PHASE_MAX_70K;
        }
        else if (li32_tbphs_calc < 0)
        {
            li32_tbphs_calc += (int32_t)D_DCC_PHASE_MAX_70K;
        }

        gsta_DabPhaseShiftState[dab_id][lu_leg].s16_TbPhs = (int16_t)li32_tbphs_calc;       /* TBPHSカウンタ更新 */

        /*レジスタセット*/
        UpdateDAB_PWMRegisters(
            dab_id,                                     /* DAB ID   */
            lu_leg,                                     /* LEG ID   */
            gau32_DabEpwmBase[dab_id][lu_leg]);         /* 出力先PWM */
    }
    /*  シフト量を退避する  */
    gsta_DabPhaseShiftState[dab_id][E_DCHG_LEG1].f32_PhaseShiftIntegral = gf32_PhaseShift_Integral;
}
/****************************************************************************************************/
/*! @fn         UpdateDAB_PWMRegisters
    @brief      DABのPWMレジスタを更新する
    @details    算出済みのTBPHS値をPWM周期内に正規化した後、
                PWM周期値・比較値・位相シフト値・DeadBand値を反映する
    @param[in]  dab_id      DAB番号
    @param[in]  leg_id      LEG番号
    @param[in]  epwm_base   EPWMベースアドレス
    @return     なし
*****************************************************************************************************/
static void UpdateDAB_PWMRegisters(uint8_t dab_id,
                                   uint8_t leg_id,
                                   uint32_t epwm_base)
{
    int16_t li16_TbPhs;

    /* 位相シフト量取得 */
    li16_TbPhs =
        gsta_DabPhaseShiftState[dab_id][leg_id].s16_TbPhs;

    /* TBPHSをPWM周期内に正規化 */
    if(li16_TbPhs < 0)
    {
        li16_TbPhs += (int16_t)gu16_Dcc_Tbprd;
    }
    else if(li16_TbPhs >= (int16_t)gu16_Dcc_Tbprd)
    {
        li16_TbPhs -= (int16_t)gu16_Dcc_Tbprd;
    }

    /* PWM周期設定 */
    EPWM_setTimeBasePeriod(
        epwm_base,                              /* PWM番号*/
        (uint16_t)gu16_Dcc_Tbprd);

    /* Compare設定 */
    EPWM_setCounterCompareValue(
        epwm_base,                             /* PWM番号*/
        EPWM_COUNTER_COMPARE_A,                /* CMPA  */
        (uint16_t)gu16_Dcc_Cmpa);

    /* 位相シフト設定 */
    EPWM_setPhaseShift(
        epwm_base,                             /* PWM番号*/
        li16_TbPhs);

    /* DeadBand設定 */
    EPWM_setRisingEdgeDelayCount(
        epwm_base,                             /* PWM番号*/
        (uint16_t)gu16_Dcc_Dbred);

    EPWM_setFallingEdgeDelayCount(
        epwm_base,                             /* PWM番号*/
        (uint16_t)gu16_Dcc_Dbfed);
}



/******************************************************************************
 * 初期化関数
 ******************************************************************************/

void DCC_InitPreChargeStep1(void)
{
    gf32_Dcc_Duty = D_DCC_PRECHARGE_STEP1_DUTY_INIT;        /*  Duty初期値 0%      */
    gf32_Dcc_Freq = D_DCC_PRECHARGE_STEP1_FSW_INIT;         /*  Freq固定 200kHz    */
    gu16_Dcc_Tbprd  = 0;                                    /*  TBPRD設定値        */
    gu16_Dcc_Cmpa   = 0;                                    /*  CMPA設定値         */
    gu32_chrgeAccSum_Prev_count = gu32_chrgeAccSum_count;   /*  カウンタをセット    */
    gf32_DCC_precharge_step_inc = 0;
}
void DCC_InitPreChargeStep2(void)
{
    /* gf32_Dcc_Duty 前回値を継続する   */
    gf32_Dcc_Freq = D_DCC_PRECHARGE_STEP2_FSW_INIT;         /*  Freq固定 200kHz    */
    gu16_Dcc_Tbprd  = 0;                                    /*  TBPRD設定値         */
    gu16_Dcc_Cmpa   = 0;                                    /*  CMPA設定値         */
    gu32_chrgeAccSum_Prev_count = gu32_chrgeAccSum_count;   /*  カウンタをセット     */
    gf32_DCC_precharge_step_inc = 0;
}
void DCC_InitPreChargeStep3(void)
{
    gf32_Dcc_Duty = D_DCC_PRECHARGE_STEP3_DUTY_INIT;        /*  Duty固定 50%      */
    /* gf32_Dcc_Freq =  前回値を継続する   */
    gu16_Dcc_Tbprd  = 0;                                    /*  TBPRD設定値         */
    gu16_Dcc_Cmpa   = 0;                                    /*  CMPA設定値         */
    gu32_chrgeAccSum_Prev_count = gu32_chrgeAccSum_count;   /*  カウンタをセット     */
    gf32_DCC_precharge_step_inc = 0;
}

void DCC_InitPreChargeStep4(void)
{
    gf32_Dcc_Duty = D_DCC_PRECHARGE_STEP4_DUTY_INIT;        /*  Duty固定 50%      */
    gu16_Dcc_Tbprd  = 0;                                    /*  TBPRD設定値         */
    gu16_Dcc_Cmpa   = 0;                                    /*  CMPA設定値         */    
    gu32_chrgeAccSum_Prev_count = gu32_chrgeAccSum_count;   /*  カウンタをセット     */
    gf32_DCC_precharge_step_inc = 0;
}
/**************************************************************************
 * 関数名 : DCC_InitCapCharge
 * 概要   : CAP_CHARGE状態遷移時の初期化
 * 引数   : lf32_ope_carry_over : 直前状態の最終ope値
 **************************************************************************/
static void DCC_InitCapCharge(){
    gf32_Dcc_Duty = D_DCC_DUTY_INIT_50;                     /*  Duty固定 50%      */
    gf32_Dcc_Freq = D_DCC_FREQ_INIT_260K;                   /*  Freq初期値 260kHz */
    gu16_Dcc_Tbprd  = 0;                                    /*  TBPRD設定値       */
    gu16_Dcc_Cmpa   = 0;                                    /*  CMPA設定値        */
}
/**************************************************************************
 * 関数名 : DCC_InitCcCharging
 * 概要   : CC_CHARGE状態遷移時の初期化。
 **************************************************************************/
static void DCC_InitCcCharging(){
    gf32_Dcc_Duty = D_DCC_DUTY_INIT_50;                     /*  Duty固定 50%      */
    gf32_Dcc_Freq = D_DCC_FREQ_INIT_260K;                   /*  Freq初期値 260kHz */
    gu16_Dcc_Tbprd  = 0;                                    /*  TBPRD設定値       */
    gu16_Dcc_Cmpa   = 0;                                    /*  CMPA設定値        */
}
/**************************************************************************
 * 関数名 : DCC_InitCvCharging
 * 概要   : CV_CHARGE状態遷移時の初期化。
 *          CAP_CHARGEとは状態変数が分離されているため、
 *          CAP_CHARGE→CV_CHARGEの直接遷移でも残留誤差の影響を受けない。
 **************************************************************************/
static void DCC_InitCvCharging(){
    gf32_Dcc_Duty = D_DCC_DUTY_INIT_50;                     /*  Duty固定 50%      */
    gf32_Dcc_Freq = D_DCC_FREQ_INIT_260K;                   /*  Freq初期値 260kHz */
    gu16_Dcc_Tbprd  = 0;                                    /*  TBPRD設定値       */
    gu16_Dcc_Cmpa   = 0;                                    /*  CMPA設定値        */
}
/***************************************************************************************************
    @fn         DCC_InitDisCharging
    @brief      放電制御データを初期化する
    @details    放電開始時に各相の位相シフト制御用データを初期化する。
                PI積分値、前回位相シフト量、位相シフト設定値、
                フィードバック値を初期値へ設定する。
    @par Refer
    @par Modify
    @return     なし
*/
/***************************************************************************************************/
void DCC_InitDisCharging(void)
{
    uint16_t lu16_Dab;    /* DAB番号 */
    uint16_t lu16_Leg;    /* LEG番号 */

    gf32_Dcc_Duty = D_DCC_DUTY_INIT_50;     /* Duty固定 50% */
    gf32_Dcc_Freq = D_DCC_FREQ_INIT_70K;    /* Freq初期値 70kHz */

    for (lu16_Dab = 0U; lu16_Dab < E_DCHG_DAB_NUM; lu16_Dab++)
    {
        for (lu16_Leg = 0U; lu16_Leg < E_DCHG_LEG_NUM; lu16_Leg++)
        {
            gsta_DabPhaseShiftState[lu16_Dab][lu16_Leg].s16_TbPhs              = 0;
            gsta_DabPhaseShiftState[lu16_Dab][lu16_Leg].f32_PhaseShiftIntegral = 0.0F;
            gsta_DabPhaseShiftState[lu16_Dab][lu16_Leg].f32_FeedbackCurrent    = D_DCHG_CURR_REF_A;
        }
    }
}
/******************************************************************************
 * 共通関数
 ******************************************************************************/
 /******************************************************************************
    @fn         Dcc_GateStopProcess
    @brief      ゲート停止処理を実行する
    @details    ゲート停止状態に関連する保護処理を実行する。

                現在はスロースタート処理を想定しているが、
                プリチャージ処理およびコンデンサ充電処理との
                共通化を含めて仕様検討中である。

                詳細アルゴリズムは今後決定する。
    @par Refer  未定
    @par Modify 未定
    @return     なし
 ******************************************************************************/
void Dcc_GateStopProcess(void)
{
    /* TODO:
     * 詳細仕様未定
     *
     * 候補：
     * ・ゲート停止
     * ・スロースタート制御
     * ・プリチャージ処理との共通化
     * ・コンデンサ充電処理との共通化
     */
}
/******************************************************************************
   @fn         Dcc_Ready_CheckVoltageCondition
    @brief      放電、充電開始のための電圧条件チェック
    @details    変換モードに応じてDutyまたは周波数の可変カウンタを計算する
    @param[in]  float32_t 出力電圧 [V]
    @param[in]  float32_t 電池電圧 [V]
    @par Refer  なし
    @par Modify なし
    @return     uint16_t 1:充電遷移可能,0:充電遷移不可
*****************************************************************************/
static uint16_t Dcc_Ready_CheckVoltageCondition
        (float32_t af32_volt_out, float32_t af32_volt_bat)
{
    float32_t lf32_volt_diff;
    uint16_t  lu16_condition1;
    uint16_t  lu16_condition2;
    
    // 電圧差計算
    lf32_volt_diff = af32_volt_out - af32_volt_bat;
    
    // 条件1: D_DCC_CHG_DIFF_MIN < (出力電圧 - 電池電圧) < D_DCC_CHG_DIFF_MAX
    lu16_condition1 = (uint16_t)((lf32_volt_diff > D_DCC_CHG_DIFF_MIN) &&
                                  (lf32_volt_diff < D_DCC_CHG_DIFF_MAX));
    
    // 条件2: (電池電圧 < D_DCC_VBAT_LOW_TH) && (|出力電圧 - 電池電圧| < D_DCC_DIFF_ABS_MAX)
    lu16_condition2 = (uint16_t)((af32_volt_bat < D_DCC_VBAT_LOW_TH) &&
                                  (ABS_F(lf32_volt_diff) < D_DCC_DIFF_ABS_MAX));
    
    // 条件1 または 条件2 が成立
    if ((lu16_condition1 != 0U) || (lu16_condition2 != 0U)){
        return true;
    }else{
        return false;
    }
}
/******************************************************************************
   @fn         Dcc_Precharge_CheckVoltageCondition
    @brief      コンデンサ充電開始のための電圧条件チェック
    @details    変換モードに応じてDutyまたは周波数の可変カウンタを計算する
    @param[in]  float32_t 出力電圧 [V]
    @param[in]  float32_t 電池電圧 [V]
    @par Refer  なし
    @par Modify なし
    @return     uint16_t 1:電圧条件成立,0:電圧条件不成立
*****************************************************************************/
static uint16_t Dcc_Precharge_CheckVoltageCondition
        (float32_t af32_volt_out, float32_t af32_volt_bat)
{
    float32_t lf32_volt_diff;
    uint16_t  lu16_condition1;
    uint16_t  lu16_recCode = false;
    
    /* 電圧差計算               */
    lf32_volt_diff = af32_volt_out - af32_volt_bat;
    
    /* 条件1: D_DCC_CHG_DIFF_MIN < (出力電圧 - 電池電圧) < D_DCC_CHG_DIFF_MAX   */
    /* 電池電圧-4 < 出力電圧 < 電池電圧-2   */
    lu16_condition1 = (uint16_t)((lf32_volt_diff > D_DCC_PRECHARGE_DIFF_MIN) &&                 /*  電圧下限値 */
                                  (lf32_volt_diff < D_DCC_PRECHARGE_DIFF_MAX));                 /*  電圧上限値 */
    
    // 条件が成立していたら次処理へ遷移する
    if (lu16_condition1 != 0U) {
        lu16_recCode =  true;
    }
    return lu16_recCode;
}

/******************************************************************************
   @fn         DCC_CalcPwmParam
   @brief      PWMパラメータを算出する
   @details    変換モードに応じてDuty値、周波数値、位相シフト量から
               PWMレジスタ設定値を算出する
   @param[in]  なし
   @par Refer
   @par Modify
   @return     なし
******************************************************************************/
static void DCC_CalcPwmParam(void)
{
    /*  CMPA/CMPB  */
    uint16_t lu16_cmpa;
    uint16_t lu16_cmpA_max;                      /*  CMPA CMPBの最大値*/
    /*  TBPRD  */
    uint16_t lu16_tbprd;
    uint16_t lu16_tbprd_Min;
    uint16_t lu16_tbprd_Max;
    /*  リミット値  */
    float32_t lf32_deadBndCount_tmp;             /*  デッドバンドカウント端数処理用  */
    uint16_t lu16_deadBndCount;                  /*  リミット値      */

    uint16_t lu16_dbred;
    uint16_t lu16_dbfed;
    int16_t  ls16_phase_signed;                 /* DCC_CalcPhaseShiftの戻り値（符号付き） */
    uint16_t lu16_phase;                        /* オフセット変換後の位相シフト量（符号なし、TBPHS設定用） */

    // 累積Dutyカウンタを整数化して管理
    static float32_t gf32_Dcc_Duty_Accumulator = 0.0f;  // 累積値（内部保持）

    const st_Dcc_PwmControlTable *lp_pwm_tbl; 

    lp_pwm_tbl = DCC_GetConvMode(gu16_dcc_sub_mode);                                /*  変換モード取得  */
    
    if(lp_pwm_tbl == NULL)
    {
        return;
    }

    switch(lp_pwm_tbl->u16_conv_mode)
    {
        /**********************************************************************
         * ②-A Duty可変モード
         * gf32_Dcc_Duty:0.01[%]
         **********************************************************************/
        case D_DCC_CONV_MODE_DUTY_VAR:
        {
            /* ② 制御種別判定 */
            switch(lp_pwm_tbl->u8_ctrl_type)
            {
                case D_DCC_CTRL_TYPE_STEP:
                {
                   /*Duty値加算（累積カウンタ反映） */
                    gf32_Dcc_Duty += gf32_DCC_precharge_step_inc;            /* プリチャージステップDUTY増分(割り込みタイミングごと) 0.01[%]*/

                    /* リミット処理 */
                    if(gf32_Dcc_Duty > lp_pwm_tbl->f32_duty_max) {
                        gf32_Dcc_Duty = lp_pwm_tbl->f32_duty_max;
                    }
                    else if(gf32_Dcc_Duty < lp_pwm_tbl->f32_duty_min) {
                        gf32_Dcc_Duty = lp_pwm_tbl->f32_duty_min;
                    }
                    /* TBPRD値を算出 */
                    /* TBCLK   /  (2 * 出力周期[Hz])        */
                    lu16_tbprd = (uint16_t)((D_DCC_TBCLK / (gf32_Dcc_Freq * 1000.0f)) / 2.0f);
                    /* デッドバンド用リミット値を算出（カウント数固定＝実時間固定） */
                    /* デッドバンドカウント = デッドバンド時間[s] × TBCLK[Hz]        */
                    /* 端数は必ず切り上げとする（安全側：デッドバンドを狭めない）        */
                    lf32_deadBndCount_tmp = D_DCC_DEADBANDTIME * D_DCC_TBCLK;

                    lu16_deadBndCount = (uint16_t)lf32_deadBndCount_tmp;

                    /* デッドバンドカウント計算式（端数切り上げ）     */
                    if((lf32_deadBndCount_tmp - (float32_t)lu16_deadBndCount) > 0.0f) {
                        lu16_deadBndCount++;
                    }

                    /* デッドバンドカウントの下限ガード1 */
                    if(lu16_deadBndCount == 0U){
                        lu16_deadBndCount = 1U;
                    }

                    /* CMPA上限値を算出（アンダーフロー防止ガード付き） */
                    /* CMPA_max = floor(TBPRD/) − デッドバンドカウント             */
                    if(lu16_tbprd > lu16_deadBndCount) {
                        lu16_cmpA_max = lu16_tbprd - lu16_deadBndCount;
                    }
                    else {
                        lu16_cmpA_max = 0U;
                    }

                    /* CMPA値を算出 */
                    lu16_cmpa = (uint16_t)((float32_t)lu16_tbprd * gf32_Dcc_Duty / 10000.0f);       /*  TBPRD×Duty現在値[0.01%] /1000   */

                    /* CMPA値をクリップ */
                    if(lu16_cmpa > lu16_cmpA_max) {
                        lu16_cmpa = lu16_cmpA_max;
                    }
                    else if(lu16_cmpa < D_DCC_CMPA_MIN) {
                        lu16_cmpa = D_DCC_CMPA_MIN;
                    }
                    else {
                        /* クリップ不要 */
                    }

                    /* グローバル変数を更新 */
                    gu16_Dcc_Tbprd = lu16_tbprd;
                    gu16_Dcc_Cmpa  = lu16_cmpa;

                    /* レジスタ更新         */
                    EPWM_setTimeBasePeriod(EPWM15_BASE, lu16_tbprd);
                    EPWM_setCounterCompareValue(EPWM15_BASE, EPWM_COUNTER_COMPARE_A, lu16_cmpa);
                    EPWM_setCounterCompareValue(EPWM15_BASE, EPWM_COUNTER_COMPARE_B, lu16_cmpa);

                    break;
                }

                case D_DCC_CTRL_TYPE_PI:
                {
                    /* PI制御でDuty算出     対象サブモードなし */
                        break;  
                }                                       
                    /*  初期化のみ  */
                case D_DCC_CTRL_TYPE_INIT:
                {
                    /* 初期設定時から変更しない */
                    break;
                }

                default:
                    break;
            }
            break;
        }
        /**********************************************************************
        * ②-B 周波数可変モード
        **********************************************************************/
        case D_DCC_CONV_MODE_PERIOD_VAR:
        {
            switch(lp_pwm_tbl->u8_ctrl_type)
            {
                case D_DCC_CTRL_TYPE_STEP:                                  /* 増分制御 */
                {
                    /* 周波数値加算（累積カウンタ反映） */
                    gf32_Dcc_Freq += gf32_DCC_precharge_step_inc;           /*  現在周波数+増分を加算   */

                    if(gf32_Dcc_Freq > lp_pwm_tbl->f32_freq_max) {          /*  最大値でクリップ       */
                        gf32_Dcc_Freq = lp_pwm_tbl->f32_freq_max;
                    }
                    else if(gf32_Dcc_Freq < lp_pwm_tbl->f32_freq_min) {      /*  最小値でクリップ       */
                        gf32_Dcc_Freq = lp_pwm_tbl->f32_freq_min;
                    }
                    break;
                }

                case D_DCC_CTRL_TYPE_PI:                                    /* 周期をPI制御で算出       */
                {
                    /* submodeの状態遷移時にgf32_Dcc_Freqに初期値をセットする*/
                    
                    /* PI制御で周波数算出 */
                    gf32_Dcc_Freq = DCC_CalcFreqPi(
                        gf32_Dcc_TargetValue,                               /*  目標周期            */
                        gf32_Dcc_FeedbackValue,                             /*  フィードバック値    */
                        lp_pwm_tbl->f32_freq_min,                           /* 最小周波数 [kHz] */
                        lp_pwm_tbl->f32_freq_max);                          /* 最大周波数 [kHz] */
                    break;
                }

                case D_DCC_CTRL_TYPE_INIT:                                     /* 初期化のみ */
                {
                    /* 初期設定時から変更しない */
                    break;
                }

                default:
                    break;
            }

            /* TBPRD値を算出（周波数 → カウンタ値変換） */
            /* TBPRD = (TBCLK / Fsw) / 2(updown) - 1 */
            lu16_tbprd = (uint16_t)((D_DCC_TBCLK / (gf32_Dcc_Freq * 1000.0f)) / 2.0f );

            lu16_tbprd_Max =
                (uint16_t)((D_DCC_TBCLK / (lp_pwm_tbl->f32_freq_min * 1000.0f)) / 2.0f);

            lu16_tbprd_Min =
                (uint16_t)((D_DCC_TBCLK / (lp_pwm_tbl->f32_freq_max * 1000.0f)) / 2.0f);

            /* TBPRD値をクリップ（ハードウェア制約） */
            if(lu16_tbprd > lu16_tbprd_Max) {
                lu16_tbprd = lu16_tbprd_Max; 
            }
            else if(lu16_tbprd < lu16_tbprd_Min) {
                lu16_tbprd = lu16_tbprd_Min; 
            }

            /* デッドバンド用リミット値を算出（カウント数固定＝実時間固定） */
            /* デッドバンドカウント = デッドバンド時間[s] × TBCLK[Hz]        */
            /* 端数は必ず切り捨てとする（安全側：デッドバンドを狭めない）    */
            lu16_deadBndCount = (uint16_t)(D_DCC_DEADBANDTIME * D_DCC_TBCLK);

            /* デッドバンドカウントが0となった場合、デッドバンドが消失してしまうため
               下限を1にガードする（IF(D7=0,1,D7) 相当の処理）             */
            if(lu16_deadBndCount == 0U) {
                lu16_deadBndCount = 1U;
            }            

            /* CMPA上限値を算出 */
            /* CMPA_max = floor(TBPRD) − デッドバンドカウント             */
            lu16_cmpA_max = (uint16_t)lu16_tbprd - lu16_deadBndCount;

            /* 固定Dutyで比較値A(CMPA)を算出 */
            /* CMPA = TBPRD × Duty / 10000 */
            lu16_cmpa = (uint16_t)((float32_t)lu16_tbprd * gf32_Dcc_Duty / 10000.0f);

            /* リミット値でクリップする（デッドバンド確保のため上限のみ制限） */
            if(lu16_cmpa > lu16_cmpA_max) {
                lu16_cmpa = lu16_cmpA_max;
            }
            /* CMPAが下限値(D_DCC_CMPA_MIN)未満とならないようにクリップする   */
            else if(lu16_cmpa < D_DCC_CMPA_MIN) {
                lu16_cmpa = (uint16_t)D_DCC_CMPA_MIN;
            }

            /* グローバル変数を更新 */
            gu16_Dcc_Tbprd = lu16_tbprd;
            gu16_Dcc_Cmpa  = lu16_cmpa;

            EPWM_setTimeBasePeriod(EPWM15_BASE,lu16_tbprd);
            EPWM_setCounterCompareValue(EPWM15_BASE,EPWM_COUNTER_COMPARE_A,lu16_cmpa);      /*  CMPA設定　*/
            EPWM_setCounterCompareValue(EPWM15_BASE,EPWM_COUNTER_COMPARE_B,lu16_cmpa);      /*  CMPBはCMPAと同値になる*/
            break;
        }

        /**********************************************************************
         * ②-C 固定出力モード       (予約 )
         **********************************************************************/
        case D_DCC_CONV_MODE_FIX_VAR:
        {
            switch(lp_pwm_tbl->u8_ctrl_type)
            {
                case D_DCC_CTRL_TYPE_INIT:
                {
                    /*  固定値のまま更新しない    */
                    break;
                }
                
                case D_DCC_CTRL_TYPE_STEP:
                case D_DCC_CTRL_TYPE_PI:
                default:
                    /*  処理なし   */
                    break;
            }       

            /* 固定TBPRD値を設定 */
            lu16_tbprd = lp_pwm_tbl->u16_tbprd_fix;

            /*   ------デッドバンド用リミット値を算出------ */
            /* デッドバンドカウント = デッドバンド時間[s] × TBCLK[Hz]        */
            /* 端数は必ず切り上げとする（安全側：デッドバンドを狭めない）    */
            lf32_deadBndCount_tmp = D_DCC_DEADBANDTIME * D_DCC_TBCLK;

            lu16_deadBndCount = (uint16_t)lf32_deadBndCount_tmp;

            /* デッドバンドカウント計算式（端数切り上げ）     */
            if((lf32_deadBndCount_tmp - (float32_t)lu16_deadBndCount) > 0.0f) {
                lu16_deadBndCount++;
            }

            /* デッドバンドカウントが0となった場合、デッドバンドが消失してしまうため
               下限を1にガードする                                        */
            if(lu16_deadBndCount == 0U) {
                lu16_deadBndCount = 1U;
            }
            /*   ------------- CMPA算出 ---------------- */
            /* CMPA上限値を算出 */
            /* CMPA_max = floor(TBPRD/2) − デッドバンドカウント             */
            lu16_cmpA_max = (uint16_t)(lu16_tbprd / 2U) - lu16_deadBndCount;            

            /* 比較値A(CMPA)を算出 */
            lu16_cmpa = (uint16_t)((float32_t)lu16_tbprd * gf32_Dcc_Duty / 10000.0f);

            /* リミット値でクリップする（デッドバンド確保のため上限を制限） */
            if(lu16_cmpa > lu16_cmpA_max) {
                lu16_cmpa = lu16_cmpA_max;
            }
            /* CMPAが下限値(D_DCC_CMPA_MIN)未満とならないようにクリップする */
            else if(lu16_cmpa < D_DCC_CMPA_MIN) {
                lu16_cmpa = (uint16_t)D_DCC_CMPA_MIN;
            }

            /* グローバル変数を更新 */
            gu16_Dcc_Tbprd = lu16_tbprd;
            gu16_Dcc_Cmpa  = lu16_cmpa;

            EPWM_setTimeBasePeriod(EPWM15_BASE,lu16_tbprd);
            EPWM_setCounterCompareValue(EPWM15_BASE,EPWM_COUNTER_COMPARE_A,lu16_cmpa);
            EPWM_setCounterCompareValue(EPWM15_BASE,EPWM_COUNTER_COMPARE_B,lu16_cmpa);;
            break;
        }

        /**********************************************************************
         * ②-D 位相可変モード
         **********************************************************************/
        case D_DCC_CONV_MODE_PHASE_VAR:
        {
            /* 固定TBPRD値を設定 */
            lu16_tbprd = lp_pwm_tbl->u16_tbprd_fix;

            /* 固定CMPA値を設定 */
            lu16_cmpa = lp_pwm_tbl->u16_cmpa_fix;

            /* 位相シフト量を算出（PI制御、符号付き） */
            ls16_phase_signed = DCC_CalcPhaseShift(
                gf32_Dcc_TargetValue,
                gf32_Dcc_FeedbackValue);

            /* 符号付き→符号なしへオフセット変換（中心値1428を加算） */
            lu16_phase = (uint16_t)((int32_t)ls16_phase_signed + (int32_t)D_DCC_PHASE_CENTER);

            /* 位相シフト量をクリップ */
//            if(lu16_phase > lp_pwm_tbl->u16_phase_max) {
//                lu16_phase = lp_pwm_tbl->u16_phase_max;
//            }
//            else if(lu16_phase < lp_pwm_tbl->u16_phase_min) {
//                lu16_phase = lp_pwm_tbl->u16_phase_min;
//            }

            /* 位相シフト量を退避（デバッグ用） */
            gu16_PhaseShift_Calculated  = lu16_phase;                   
            /* デッドバンド設定値を取得 */  
            lu16_dbred = lp_pwm_tbl->u16_dbred_fix;
            lu16_dbfed = lp_pwm_tbl->u16_dbfed_fix;

            /* グローバル変数を更新 */
            gu16_Dcc_Tbprd = lu16_tbprd;
            gu16_Dcc_Cmpa  = lu16_cmpa;
            gu16_Dcc_Tbphs = lu16_phase;
            gu16_Dcc_Dbred = lu16_dbred;
            gu16_Dcc_Dbfed = lu16_dbfed;

            /* 実際のDutyと周波数を逆算 */
            gf32_Dcc_Duty = ((float32_t)lu16_cmpa / (float32_t)lu16_tbprd) * 10000.0f;
            gf32_Dcc_Freq = ((float32_t)D_DCC_TBCLK / (float32_t)(lu16_tbprd + 1U)) / 1000.0f;

            break;
        }
        /**********************************************************************
        * ②-C Duty可変・周波数可変モード（増分制御）
        **********************************************************************/
        case D_DCC_CONV_MODE_DUTY_PERIOD_VAR:
        {
            /* Freq値加算（累積カウンタ反映） */
            gf32_Dcc_Freq += gf32_DCC_precharge_step_inc;                  /*  現在周波数+増分を加算   */

            if(gf32_Dcc_Freq > lp_pwm_tbl->f32_freq_max) {             /*  最大値でクリップ       */
                gf32_Dcc_Freq = lp_pwm_tbl->f32_freq_max;
            }
            else if(gf32_Dcc_Freq < lp_pwm_tbl->f32_freq_min) {         /*  最小値でクリップ       */
                gf32_Dcc_Freq = lp_pwm_tbl->f32_freq_min;
            }

            /* Duty値加算（累積カウンタ反映） */
            gf32_Dcc_Duty += gf32_DCC_duty_step_inc;                       /*  現在Duty+増分を加算     */

            if(gf32_Dcc_Duty > lp_pwm_tbl->f32_duty_max) {             /*  最大値でクリップ       */
                gf32_Dcc_Duty = lp_pwm_tbl->f32_duty_max;
            }
            else if(gf32_Dcc_Duty < lp_pwm_tbl->f32_duty_min) {        /*  最小値でクリップ       */
                gf32_Dcc_Duty = lp_pwm_tbl->f32_duty_min;
            }

            /* TBPRD値を算出（周波数 → カウンタ値変換） */
            /* TBPRD = (TBCLK / Fsw) / 2(updown) - 1 */
            lu16_tbprd = (uint16_t)((D_DCC_TBCLK /
                (gf32_Dcc_Freq * 1000.0f)) / 2.0f);

            lu16_tbprd_Max =
                (uint16_t)((D_DCC_TBCLK / (lp_pwm_tbl->f32_freq_min * 1000.0f)) / 2.0f );

            lu16_tbprd_Min =
                (uint16_t)((D_DCC_TBCLK / (lp_pwm_tbl->f32_freq_max * 1000.0f)) / 2.0f );

            /* TBPRD値をクリップ（ハードウェア制約） */
            if(lu16_tbprd > lu16_tbprd_Max) {
                lu16_tbprd = lu16_tbprd_Max; 
            }
            else if(lu16_tbprd < lu16_tbprd_Min) {
                lu16_tbprd = lu16_tbprd_Min; 
            }

            /* デッドバンド用リミット値を算出（カウント数固定＝実時間固定） */
            /* デッドバンドカウント = デッドバンド時間[s] × TBCLK[Hz]        */
            /* 端数は必ず切り上げとする（安全側：デッドバンドを狭めない）    */
            lf32_deadBndCount_tmp = D_DCC_DEADBANDTIME * D_DCC_TBCLK;

            lu16_deadBndCount = (uint16_t)lf32_deadBndCount_tmp;

            /* デッドバンドカウント計算式（端数切り上げ）     */
            if((lf32_deadBndCount_tmp - (float32_t)lu16_deadBndCount) > 0.0f) {
                lu16_deadBndCount++;
            }

            /* デッドバンドカウントが0となった場合、デッドバンドが消失してしまうため
               下限を1にガードする                                        */
            if(lu16_deadBndCount == 0U) {
                lu16_deadBndCount = 1U;
            }

            /* CMPA上限値を算出 */
            /* CMPA_max = TBPRD − デッドバンドカウント             */
            lu16_cmpA_max = (uint16_t)(lu16_tbprd  - lu16_deadBndCount);

            /* 更新後のDutyで比較値A(CMPA)を算出 */
            /* CMPA = TBPRD × Duty / 10000 */
            lu16_cmpa = (uint16_t)((float32_t)lu16_tbprd * gf32_Dcc_Duty / 10000.0f);

            /* リミット値でクリップする（デッドバンド確保のため上限を制限） */
            if(lu16_cmpa > lu16_cmpA_max) {
                lu16_cmpa = lu16_cmpA_max;
            }
            /* CMPAが下限値(D_DCC_CMPA_MIN)未満とならないようにクリップする   */
            else if(lu16_cmpa < D_DCC_CMPA_MIN) {
                lu16_cmpa = (uint16_t)D_DCC_CMPA_MIN;
            }

            /* グローバル変数を更新 */
            gu16_Dcc_Tbprd = lu16_tbprd;
            gu16_Dcc_Cmpa  = lu16_cmpa;

            EPWM_setTimeBasePeriod(EPWM15_BASE,lu16_tbprd);
            EPWM_setCounterCompareValue(EPWM15_BASE,EPWM_COUNTER_COMPARE_A,lu16_cmpa);      /*  CMPA設定　*/
            EPWM_setCounterCompareValue(EPWM15_BASE,EPWM_COUNTER_COMPARE_B,lu16_cmpa);      /*  CMPBはCMPAと同値になる*/
            break;
        }
        default:
            break;
    }
}


/******************************************************************************
 * I/F関数: レジスタ値取得
 ******************************************************************************/
void DCC_GetPwmRegisters(
    uint16_t *p_tbprd,
    uint16_t *p_cmpa,
    uint16_t *p_tbphs,
    uint16_t *p_dbred,
    uint16_t *p_dbfed)
{
    if (p_tbprd != NULL) *p_tbprd = gu16_Dcc_Tbprd;
    if (p_cmpa  != NULL) *p_cmpa  = gu16_Dcc_Cmpa;
    if (p_tbphs != NULL) *p_tbphs = gu16_Dcc_Tbphs;
    if (p_dbred != NULL) *p_dbred = gu16_Dcc_Dbred;
    if (p_dbfed != NULL) *p_dbfed = gu16_Dcc_Dbfed;
}

/******************************************************************************
 * I/F関数: 制御値取得
 ******************************************************************************/
void DCC_GetControlValues(
    float32_t *p_duty,
    float32_t *p_freq,
    uint16_t  *p_phase_shift)
{
    if (p_duty        != NULL) *p_duty        = gf32_Dcc_Duty;
    if (p_freq        != NULL) *p_freq        = gf32_Dcc_Freq;
    if (p_phase_shift != NULL) *p_phase_shift = gu16_Dcc_Tbphs;
}


/******************************************************************************
    @fn         DCC_CalcDutyPi
    @brief      PWM周期固定・Duty可変制御におけるDuty値のPI演算
    @details    目標値と測定値の誤差から比例項・積分項を計算し、
                Duty(0.01[%])を算出して整数値で返却する
    @param[in]  lf32_target   目標値 [V]または[A]（float型）
    @param[in]  lf32_feedback 測定値 [V]または[A]（float型、AD値から物理量変換済み）
    @par Refer  D_DCC_KP_DUTY, D_DCC_KI_DUTY, gf32_I_duty
    @par Modify gf32_I_duty
    @return     u16 Duty値（整数型、0.01%単位　0～10000 (0.00%～100.00%)）
*******************************************************************************/
uint16_t DCC_CalcDutyPi(float32_t lf32_target, float32_t lf32_feedback)
{
/*      予約処理    */
return 0x00;       
} 

/******************************************************************************
    @fn         DCC_CalcFreqPi
    @brief      PI制御により駆動周波数を算出する
    @details    誤差から比例・積分項を算出し、制限付き周波数を出力する
                飽和時はアンチワインドアップ処理を行う
    @param[in]  lf32_target   目標値[V]または[A]
    @param[in]  lf32_feedback  フィードバック値 [V] or [A]
                差分IP方式用変数・マクロ
                lf32_const_a    : Tustin変換係数A
                lf32_const_b    : Tustin変換係数B
                lf32_freq_min   : 出力下限
                lf32_freq_max   : 出力上限
                pst_pi_state    : PI状態(err_old, ope)へのポインタ
    @par Refer  
    @par Modify gf32_I_freq
    @return     uint32_t 駆動周波数 [kHz]
 ******************************************************************************/
#if 1                           /*  差分IP方式          */
float32_t DCC_CalcFreqPi(float32_t lf32_target,
                         float32_t lf32_feedback,
                         float32_t lf32_freq_min,
                         float32_t lf32_freq_max)
{
    st_Dcc_DiffPiData *p_state;
    float32_t lf32_const_a;
    float32_t lf32_const_b;
    float32_t lf32_err;
    float32_t lf32_freq_hz;
    float32_t lf32_freq_min_hz;
    float32_t lf32_freq_max_hz;

    /* kHz → Hz */
    lf32_freq_min_hz = lf32_freq_min * 1000.0f;		/*	周波数下限値	*/
    lf32_freq_max_hz = lf32_freq_max * 1000.0f;		/*	周波数上限値	*/

    /* モードに応じた状態・係数選択 */
    switch (gu16_dcc_sub_mode)
    {
        case E_DCC_SUBMODE_CAP_CHARGE:
            p_state      = &gst_dcc_pi_state_cap;
            lf32_const_a = D_DCC_CONST_A_CAP_CV;		/*	制御係数A	*/
            lf32_const_b = D_DCC_CONST_B_CAP_CV;		/*	制御係数B	*/
            break;

        case E_DCC_SUBMODE_CV_CHARGE:
            p_state      = &gst_dcc_pi_state_cv;
            lf32_const_a = D_DCC_CONST_A_CV;			/*	制御係数A	*/
            lf32_const_b = D_DCC_CONST_B_CV;			/*	制御係数B	*/
            break;

        case E_DCC_SUBMODE_CC_CHARGE:
            p_state      = &gst_dcc_pi_state_cc;
            lf32_const_a = D_DCC_CONST_A_CC;			/*	制御係数A	*/
            lf32_const_b = D_DCC_CONST_B_CC;			/*	制御係数B	*/
            break;

        default:
            return gf32_Dcc_Freq;						/*	更新なし		*/
    }

    /* ① 今回誤差 */
    lf32_err = lf32_target - lf32_feedback;				/*	フィードバック値(実測値）[V]	*/

    /* ② 差分型PI演算(Hz) */
    /*	出力値[Hz]     = (制御係数A × 誤差)- (制御係数B × 前回誤差)+ 前回出力値	*/

    lf32_freq_hz =
          (lf32_const_a * lf32_err)
        - (lf32_const_b * p_state->f32_ErrOld)
        +  p_state->f32_OpeOld;

    /* ③ 前回誤差更新 */
    p_state->f32_ErrOld = lf32_err;

    /* ④～⑥ 周波数リミット(Hz) */
    if (lf32_freq_hz > lf32_freq_max_hz)
    {
        lf32_freq_hz = lf32_freq_max_hz;
    }
    else if (lf32_freq_hz < lf32_freq_min_hz)
    {
        lf32_freq_hz = lf32_freq_min_hz;
    }

    /* ⑦ 前回出力更新(Hz) */
    p_state->f32_OpeOld = lf32_freq_hz;

    /* ⑧ 戻り値用に kHz 変換 */
    gf32_Dcc_Freq = lf32_freq_hz / 1000.0f;

    return gf32_Dcc_Freq;
}
#else
/******************************************************************************
    @fn         DCC_CalcFreqPi
    @brief      PI制御により駆動周波数を算出する
    @details    誤差から比例・積分項を算出し、制限付き周波数を出力する
                飽和時はアンチワインドアップ処理を行う
    @param[in]  lf32_target   目標値[V]または[A]
    @param[in]  lf32_feedback  フィードバック値 [V] or [A]
                差分IP方式用変数・マクロ
                lf32_const_a    : Tustin変換係数A
                lf32_const_b    : Tustin変換係数B
                lf32_freq_min   : 出力下限
                lf32_freq_max   : 出力上限
                pst_pi_state    : PI状態(err_old, ope)へのポインタ
    @par Refer  
    @par Modify gf32_I_freq
    @return     uint32_t 駆動周波数 [kHz]
 ******************************************************************************/
uint32_t DCC_CalcFreqPi(float32_t lf32_target,
                        float32_t lf32_feedback,
                        float32_t lf32_freq_min,
                        float32_t lf32_freq_max)
{
    float32_t lf32_error;       /* 誤差                 */
    float32_t lf32_p;           /* 比例項               */
    float32_t lf32_freq;        /* PI出力周波数         */
    float32_t lf32_kp_freq;     /* 比例ゲイン           */
    float32_t lf32_ki_freq;     /* 積分ゲイン           */

    /* ① PIゲイン選択 */
    switch (gu16_dcc_sub_mode)
    {
        case E_DCC_SUBMODE_CAP_CHARGE:                          /*  コンデンサ充電  */
            lf32_kp_freq = D_DCC_KP_FREQ_CAP_CV;
            lf32_ki_freq = D_DCC_KI_FREQ_CAP_CV;
            break;

        case E_DCC_SUBMODE_CC_CHARGE:                          /*  CC充電(一定電流)    */
            lf32_kp_freq = D_DCC_KP_FREQ_CC;
            lf32_ki_freq = D_DCC_KI_FREQ_CC;
            break;

        case E_DCC_SUBMODE_CV_CHARGE:                   /*  CV充電(一定電流)    */
            lf32_kp_freq = D_DCC_KP_FREQ_CV;
            lf32_ki_freq = D_DCC_KI_FREQ_CV;
            break;

        default:                                       /* 想定外モード（フェールセーフ） */
            lf32_kp_freq = 0.0f;
            lf32_ki_freq = 0.0f;
            break;
    }

    /* ② 誤差算出 */
    lf32_error = lf32_target - lf32_feedback;

    /* ③ 比例項算出 */
    lf32_p = lf32_kp_freq * lf32_error;

    /* ④ 積分項更新 */
    gf32_I_freq += (lf32_ki_freq * lf32_error);

    /* 積分項制限（アンチワインドアップ） */
    if (gf32_I_freq > D_DCC_I_FREQ_MAX)
    {
        gf32_I_freq = D_DCC_I_FREQ_MAX;
    }
    else if (gf32_I_freq < D_DCC_I_FREQ_MIN)
    {
        gf32_I_freq = D_DCC_I_FREQ_MIN;
    }
    else
    {
        /* 制限なし：そのまま */
    }    

    /* ⑤ PI出力算出 */
    lf32_freq = lf32_p + gf32_I_freq;

    /* ⑥ 周波数制限 */
    if (lf32_freq > lf32_freq_max)
    {
        lf32_freq = lf32_freq_max;
    }
    else if (lf32_freq < lf32_freq_min)
    {
        lf32_freq = lf32_freq_min;
    }
    else
    {
        /* 制限なし：そのまま */
    }    

    /* ⑦ 整数型変換（四捨五入） */
    return (uint32_t)(lf32_freq + 0.5f);
}
#endif
/**********************************************************************
 * 関数名: DCC_CalcPhaseShift
 * 機能  : 位相シフト量をPI制御で算出（3相インターリーブ用）
 * 引数  : f32_target    - 目標値（電流/電圧）[A or V]
 *       : f32_feedback  - フィードバック値（電流/電圧）[A or V]
 * 戻り値: uint16_t - 位相シフト量 [0～2856カウント]
 **********************************************************************/
static int16_t DCC_CalcPhaseShift(
    float32_t f32_target,
    float32_t f32_feedback)
{
    float32_t lf32_error;             /* 偏差 */
    float32_t lf32_p_term;            /* 比例項 */
    float32_t lf32_i_term;            /* 積分項 */
    float32_t lf32_pi_output;         /* PI出力 */
    float32_t lf32_phase_float;       /* 位相シフト量(float) */
    int16_t   ls16_phase_shift;       /* 位相シフト量(符号付き16bit) */
    int32_t   ls32_phase_delta;       /* 変化量(符号付き32bit) */
    int32_t   ls32_phase_shift_calc;  /* スルーレート制限後の中間値(符号付き32bit) */

    /* ①入力パラメータ確認 */
    /* ①-1 目標値の有効性チェック */
    if ((f32_target > D_DCC_PHASE_TARGET_MAX) ||
        (f32_target < D_DCC_PHASE_TARGET_MIN))
    {
        /* 異常: 前回値を返却 */
        return gs16_PhaseShift_Prev;
    }

    /* ①-2 フィードバック値の有効性チェック */
    if ((f32_feedback > D_DCC_PHASE_FB_MAX) ||
        (f32_feedback < D_DCC_PHASE_FB_MIN))
    {
        /* 異常: 前回値を返却 */
        return gs16_PhaseShift_Prev;
    }

    /* ②偏差計算 */
    lf32_error = f32_target - f32_feedback;

    /* ③PI制御演算 */
    /* ③-1 比例項(P)の計算 */
    lf32_p_term = D_DCC_PHASE_KP * lf32_error;

    /* ③-2 積分項(I)の計算 */
    gf32_PhaseShift_Integral += D_DCC_PHASE_KI * lf32_error;

    /* ③-3 積分項のアンチワインドアップ処理 */
    if (gf32_PhaseShift_Integral > D_DCC_PHASE_INTEGRAL_MAX)
    {
        gf32_PhaseShift_Integral = D_DCC_PHASE_INTEGRAL_MAX;
    }
    else if (gf32_PhaseShift_Integral < D_DCC_PHASE_INTEGRAL_MIN)
    {
        gf32_PhaseShift_Integral = D_DCC_PHASE_INTEGRAL_MIN;
    }

    lf32_i_term = gf32_PhaseShift_Integral;

    /* ③-4 PI出力 = P項 + I項 */
    lf32_pi_output = lf32_p_term + lf32_i_term;

    /* ④位相シフト量への変換 */
    /* ④-1 PI出力を位相カウント値に変換 */
    /* 仮定: PI出力範囲 [-100, +100] → 位相範囲 [0, 2856] */
    /* 変換式: Phase = (PI出力 + 100) / 200 × 2856 */
    lf32_phase_float = ((lf32_pi_output + 100.0f) / 200.0f) *               /*  符号付き   */
                       (float32_t)D_DCC_PHASE_MAX_70K;

    /* ④-1´ 中心値を基準に符号付きへオフセット変換 */
    lf32_phase_float = lf32_phase_float - (float32_t)D_DCC_PHASE_CENTER;    /* 符号付き - (2856/2)    */

    /* ④-2 0° ～ 360° の範囲に制限 */
    if (lf32_phase_float > (float32_t)D_DCC_PHASE_SIGNED_MAX)
    {
        lf32_phase_float = (float32_t)D_DCC_PHASE_SIGNED_MAX;
    }
    else if (lf32_phase_float < (float32_t)D_DCC_PHASE_SIGNED_MIN)
    {
        lf32_phase_float = (float32_t)D_DCC_PHASE_SIGNED_MIN;
    }

    /* ④-3 float → uint16変換 */
    ls16_phase_shift  = (int16_t)lf32_phase_float;

    /* ④-4 前回値との変化量制限（スルーレート制限） */
    ls32_phase_delta = (int32_t)ls16_phase_shift -
                       (int32_t)gs16_PhaseShift_Prev;

    if (ls32_phase_delta > (int32_t)D_DCC_PHASE_SLEW_RATE)
    {
        /* 増加方向の制限 */
        ls32_phase_shift_calc = (int32_t)gs16_PhaseShift_Prev + (int32_t)D_DCC_PHASE_SLEW_RATE;
    }
    else if (ls32_phase_delta < -(int32_t)D_DCC_PHASE_SLEW_RATE)
    {
        /* 減少方向の制限 */
        ls32_phase_shift_calc = (int32_t)gs16_PhaseShift_Prev - (int32_t)D_DCC_PHASE_SLEW_RATE;
    }
    else
    {
        ls32_phase_shift_calc = (int32_t)ls16_phase_shift;
    }

    ls16_phase_shift = (int16_t)ls32_phase_shift_calc;

    /* ⑤戻り値設定 */
    /* ⑤-1 前回値を更新 */
    gs16_PhaseShift_Prev = ls16_phase_shift;

    /* ⑤-3 位相シフト量を返却 */
    return ls16_phase_shift;
}


void AQ_low(uint32_t epwm_base) 
{
    EPWM_setDeadBandDelayMode(epwm_base, EPWM_DB_RED, false);
    EPWM_setDeadBandDelayMode(epwm_base, EPWM_DB_FED, false);
    EPWM_setActionQualifierContSWForceAction(epwm_base, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_OUTPUT_LOW);
    EPWM_setActionQualifierContSWForceAction(epwm_base, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_OUTPUT_LOW);
}

void AQ_high(uint32_t epwm_base) 
{
    EPWM_setDeadBandDelayMode(epwm_base, EPWM_DB_RED, true);
    EPWM_setDeadBandDelayMode(epwm_base, EPWM_DB_FED, true);
    EPWM_setActionQualifierContSWForceAction(epwm_base, EPWM_AQ_OUTPUT_A, EPWM_AQ_SW_DISABLED);
    EPWM_setActionQualifierContSWForceAction(epwm_base, EPWM_AQ_OUTPUT_B, EPWM_AQ_SW_DISABLED);
}

/******************************************************************************
 * PWM出力停止
 ******************************************************************************/
static void DCC_DisableAllPWM(void)
{
    EPWM_forceTripZoneEvent(EPWM1_BASE,  EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(EPWM2_BASE,  EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(EPWM3_BASE,  EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(EPWM4_BASE,  EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(EPWM5_BASE,  EPWM_TZ_FORCE_EVENT_OST);

    EPWM_forceTripZoneEvent(EPWM7_BASE,  EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(EPWM8_BASE,  EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(EPWM9_BASE,  EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(EPWM10_BASE, EPWM_TZ_FORCE_EVENT_OST);

    EPWM_forceTripZoneEvent(EPWM13_BASE, EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(EPWM14_BASE, EPWM_TZ_FORCE_EVENT_OST);
    //EPWM_forceTripZoneEvent(EPWM15_BASE, EPWM_TZ_FORCE_EVENT_OST);
    EPWM_forceTripZoneEvent(EPWM17_BASE, EPWM_TZ_FORCE_EVENT_OST);

    AQ_low(EPWM15_BASE);
    
}
/******************************************************************************
 * PWM出力開始（充電）
 ******************************************************************************/
static void DCC_EnablePWM_Charge(void)
{
    //EPWM_clearTripZoneFlag(EPWM15_BASE, EPWM_TZ_FLAG_OST);
    AQ_high(EPWM15_BASE);
}

/******************************************************************************
 * PWM出力開始（放電）
 ******************************************************************************/
static void DCC_EnablePWM_DisCharge(void)
{
    EPWM_clearTripZoneFlag(EPWM1_BASE,  EPWM_TZ_FLAG_OST);
    EPWM_clearTripZoneFlag(EPWM2_BASE,  EPWM_TZ_FLAG_OST);
    EPWM_clearTripZoneFlag(EPWM3_BASE,  EPWM_TZ_FLAG_OST);
    EPWM_clearTripZoneFlag(EPWM4_BASE,  EPWM_TZ_FLAG_OST);
    EPWM_clearTripZoneFlag(EPWM5_BASE,  EPWM_TZ_FLAG_OST);

    EPWM_clearTripZoneFlag(EPWM7_BASE,  EPWM_TZ_FLAG_OST);
    EPWM_clearTripZoneFlag(EPWM8_BASE,  EPWM_TZ_FLAG_OST);
    EPWM_clearTripZoneFlag(EPWM9_BASE,  EPWM_TZ_FLAG_OST);
    EPWM_clearTripZoneFlag(EPWM10_BASE, EPWM_TZ_FLAG_OST);

    EPWM_clearTripZoneFlag(EPWM13_BASE, EPWM_TZ_FLAG_OST);
    EPWM_clearTripZoneFlag(EPWM14_BASE, EPWM_TZ_FLAG_OST);
    EPWM_clearTripZoneFlag(EPWM17_BASE, EPWM_TZ_FLAG_OST);
}

void ALL_TZ_DCclear(void)
{
    EPWM_clearOneShotTripZoneFlag(EPWM1_BASE, EPWM_TZ_OST_FLAG_DCAEVT1 |EPWM_TZ_OST_FLAG_DCBEVT1);
    EPWM_clearOneShotTripZoneFlag(EPWM2_BASE, EPWM_TZ_OST_FLAG_DCAEVT1 |EPWM_TZ_OST_FLAG_DCBEVT1);
    EPWM_clearOneShotTripZoneFlag(EPWM3_BASE, EPWM_TZ_OST_FLAG_DCAEVT1 |EPWM_TZ_OST_FLAG_DCBEVT1);
    EPWM_clearOneShotTripZoneFlag(EPWM4_BASE, EPWM_TZ_OST_FLAG_DCAEVT1 |EPWM_TZ_OST_FLAG_DCBEVT1);

    EPWM_clearOneShotTripZoneFlag(EPWM5_BASE, EPWM_TZ_OST_FLAG_DCAEVT1 |EPWM_TZ_OST_FLAG_DCBEVT1);
    EPWM_clearOneShotTripZoneFlag(EPWM7_BASE, EPWM_TZ_OST_FLAG_DCAEVT1 |EPWM_TZ_OST_FLAG_DCBEVT1);
    EPWM_clearOneShotTripZoneFlag(EPWM8_BASE, EPWM_TZ_OST_FLAG_DCAEVT1 |EPWM_TZ_OST_FLAG_DCBEVT1);
    EPWM_clearOneShotTripZoneFlag(EPWM9_BASE, EPWM_TZ_OST_FLAG_DCAEVT1 |EPWM_TZ_OST_FLAG_DCBEVT1);

    EPWM_clearOneShotTripZoneFlag(EPWM10_BASE, EPWM_TZ_OST_FLAG_DCAEVT1 |EPWM_TZ_OST_FLAG_DCBEVT1);
    EPWM_clearOneShotTripZoneFlag(EPWM13_BASE, EPWM_TZ_OST_FLAG_DCAEVT1 |EPWM_TZ_OST_FLAG_DCBEVT1);
    EPWM_clearOneShotTripZoneFlag(EPWM14_BASE, EPWM_TZ_OST_FLAG_DCAEVT1 |EPWM_TZ_OST_FLAG_DCBEVT1);
    EPWM_clearOneShotTripZoneFlag(EPWM17_BASE, EPWM_TZ_OST_FLAG_DCAEVT1 |EPWM_TZ_OST_FLAG_DCBEVT1);
}

void ALL_TZ_ISRclear(void)
{
    EPWM_clearTripZoneFlag(EPWM1_BASE, EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    EPWM_clearTripZoneFlag(EPWM2_BASE, EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    EPWM_clearTripZoneFlag(EPWM3_BASE, EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    EPWM_clearTripZoneFlag(EPWM4_BASE, EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 

    EPWM_clearTripZoneFlag(EPWM5_BASE, EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    EPWM_clearTripZoneFlag(EPWM7_BASE, EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    EPWM_clearTripZoneFlag(EPWM8_BASE, EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    EPWM_clearTripZoneFlag(EPWM9_BASE, EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 

    EPWM_clearTripZoneFlag(EPWM10_BASE, EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    EPWM_clearTripZoneFlag(EPWM13_BASE, EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    EPWM_clearTripZoneFlag(EPWM14_BASE, EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    EPWM_clearTripZoneFlag(EPWM17_BASE, EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    //EPWM_clearTripZoneFlag(EPWM1_BASE,EPWM_TZ_FLAG_OST |EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    //EPWM_clearTripZoneFlag(EPWM2_BASE,EPWM_TZ_FLAG_OST |EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    //EPWM_clearTripZoneFlag(EPWM3_BASE,EPWM_TZ_FLAG_OST |EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    //EPWM_clearTripZoneFlag(EPWM4_BASE,EPWM_TZ_FLAG_OST |EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 

    //EPWM_clearTripZoneFlag(EPWM5_BASE,EPWM_TZ_FLAG_OST |EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    //EPWM_clearTripZoneFlag(EPWM7_BASE,EPWM_TZ_FLAG_OST |EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    //EPWM_clearTripZoneFlag(EPWM8_BASE,EPWM_TZ_FLAG_OST |EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    //EPWM_clearTripZoneFlag(EPWM9_BASE,EPWM_TZ_FLAG_OST |EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 

    //EPWM_clearTripZoneFlag(EPWM10_BASE,EPWM_TZ_FLAG_OST |EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    //EPWM_clearTripZoneFlag(EPWM13_BASE,EPWM_TZ_FLAG_OST |EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    //EPWM_clearTripZoneFlag(EPWM14_BASE,EPWM_TZ_FLAG_OST |EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 
    //EPWM_clearTripZoneFlag(EPWM17_BASE,EPWM_TZ_FLAG_OST |EPWM_TZ_FLAG_DCAEVT1 |EPWM_TZ_FLAG_DCBEVT1); 

}

/******************************************************************************
 * 状態取得関数
 ******************************************************************************/
/******************************************************************************
    @fn         Dcc_IsSlowStartActive
    @brief      スロースタート状態を確認する
    @details    スロースタート条件が成立しているか判定する。
                判定条件は仕様確定後に実装する。
    @par Refer  未定
    @par Modify なし
    @return     u16_result true:スロースタート中
                           false:スロースタートなし
 ******************************************************************************/
uint16_t Dcc_IsSlowStartActive(void)
{
    uint16_t lu16_result = false;

    /* TODO:
     * スロースタート判定条件未定
     * 仕様確定後に判定処理を実装する
     */

    return lu16_result;
}

/***********************************************************************************************************************
 *!
 * @fn         Dcc_IsDischargeCommandReceived
 * @brief      放電指令受信状態を取得する
 * @details
 * @par Refer
 * @par Modify
 * @return     true:放電指示受信 false:放電指示未受信
 **********************************************************************************************************************/
static uint16_t Dcc_IsDischargeCommandReceived(void)
{
    uint16_t lu16_is_discharge_command_received;

    lu16_is_discharge_command_received = 0U;

    return (lu16_is_discharge_command_received);
}
/******************************************************************************
 * Set・Get関数
 ******************************************************************************/
/***********************************************************************************************************************
 *!
 * @fn         Dcc_GetChargeCommand
 * @brief      充電指令を取得する
 * @details
 * @par Refer
 * @par Modify
 * @return     le_dcc_sub_mode
 **********************************************************************************************************************/
static e_Dcc_SubMode Dcc_GetChargeCommand(void)
{
    e_Dcc_SubMode le_dcc_sub_mode;

    return (le_dcc_sub_mode);
}
 /******************************************************************************
    @fn         DCC_GetConvMode
    @brief      サブモードから変換モードを取得するる
    @details    テーブル検索により周期可変/デューティ可変を返する
    @param[in]  le_sub_mode サブモード
    @par Refer  cst_DCC_ConvModeTable
    @par Modify なし
    @return     u16_conv_mode 0:周期可変 1:Duty可変 2:固定 3:フェーズシフト
    @retval D_DCC_CONV_MODE_PERIOD_VAR 周期可変モード
    @retval D_DCC_CONV_MODE_DUTY_VAR   Duty可変モード
 ******************************************************************************/
static const st_Dcc_PwmControlTable *DCC_GetConvMode(
    e_Dcc_SubMode le_sub_mode)
{
    uint16_t lu16_idx;
    uint16_t lu16_conv_mode;

    /* デフォルト値を設定   */
    lu16_conv_mode = D_DCC_CONV_MODE_PERIOD_VAR;    /*  周期可変モード  */

    /* テーブル検索     */
    for (lu16_idx = 0U; lu16_idx < D_DCC_CONV_MODE_TABLE_SIZE; lu16_idx++)
    {
        if (cst_Dcc_PwmControlTable[lu16_idx].e_sub_mode == le_sub_mode)          /*  サブモード一致  */
        {
            return &cst_Dcc_PwmControlTable[lu16_idx];
            break;
        }
    }

    return NULL;
}

 /******************************************************************************
    @fn         Dcc_SetPrechargeCompleted
    @brief      プリチャージ完了状態を設定する
    @details    引数で指定されたプリチャージ完了状態を更新する
    @param[in]  u16_PrechargeCompleted
                TRUE  : プリチャージ完了
                FALSE : プリチャージ未完了
    @par Refer  なし
    @par Modify gsu16_dcc_precharge_completed
    @return     なし
 ******************************************************************************/
void Dcc_SetPrechargeCompleted(uint16_t u16_PrechargeCompleted)
{
    gsu16_dcc_precharge_completed = u16_PrechargeCompleted;
}
/******************************************************************************
    @fn         Dcc_GetPrechargeCompleted
    @brief      プリチャージ完了状態を取得する
    @details    現在のプリチャージ完了状態を取得する
    @par Refer  gsu16_dcc_precharge_completed
    @par Modify なし
    @return     TRUE  : プリチャージ完了
                FALSE : プリチャージ未完了
 ******************************************************************************/
uint16_t Dcc_GetPrechargeCompleted(void)
{
    return gsu16_dcc_precharge_completed;
}

/***********************************************************************************************************************
 *!
 * @fn         Dcc_GetIsoRelayRequest
 * @brief      アイソレーション指令を取得する
 * @details
 * @par Refer
 * @par Modify
 * @return     lu16_iso_relay_request
 *             1U : アイソレーション指令 = ON
 *             0U : アイソレーション指令 = OFF
 **********************************************************************************************************************/
static uint16_t Dcc_GetIsoRelayRequest(void)
{
    uint16_t lu16_iso_relay_request;

    lu16_iso_relay_request = 0U;

    return (lu16_iso_relay_request);
}



/******************************************************************************
    @fn         Dcc_SetState
    @brief      DCC状態を設定する
    @details    DCC状態管理変数を更新する
    @param[in]  le_state 設定するDCC状態
    @par Refer  なし
    @par Modify gu16_dcc_state
    @return     なし
 ******************************************************************************/
void Dcc_SetState(e_Dcc_State lu16_state)
{
    gu16_dcc_state = (e_Dcc_State)lu16_state;
}
/******************************************************************************
    @fn         Dcc_SetSubMode
    @brief      DCCサブモードを設定する
    @details    DCCサブモード管理変数を更新する
    @param[in]  le_sub_mode 設定するサブモード
    @par Refer  なし
    @par Modify gu16_dcc_sub_mode
    @return     なし
 ******************************************************************************/
void Dcc_SetSubMode(e_Dcc_SubMode lu16_sub_mode)
{
    gu16_dcc_sub_mode = (e_Dcc_SubMode)lu16_sub_mode;
}


/******************************************************************************
    @fn         Dcc_GetPrechargeStart
    @brief      プリチャージ遷移状態を返す
    @details    
    @param[in] 
    @par Refer  gu16_Dcc_PrechargeStart プリチャージ遷移状態
    @par Modify gu16_Dcc_PrechargeStart
    @return     なし
 ******************************************************************************/
uint16_t Dcc_GetPrechargeStart()
{
    return gu16_Dcc_PrechargeStart;
}

/******************************************************************************
    @fn         Dcc_SetPrechargeStart
    @brief      プリチャージ遷移状態を更新する
    @details    true:遷移後未初期化　false:その他
    @param[in]  le_sub_mode 設定するサブモード
    @par Refer  なし
    @par Modify gu16_Dcc_PrechargeStart
    @return     なし
 ******************************************************************************/
void  Dcc_SetPrechargeStart(uint16_t lu_PrechageStart)
{
    gu16_Dcc_PrechargeStart = lu_PrechageStart;
}

