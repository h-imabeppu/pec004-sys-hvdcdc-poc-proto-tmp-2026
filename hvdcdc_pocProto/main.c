//#############################################################################
//
// FILE:   adc_ex1_soc_software.c
//
// TITLE:  ADC Software Triggering
//
//! \addtogroup driver_example_listS
//! <h1>ADC Software Triggering</h1>
//!
//! This example converts some voltages on ADCA and ADCC based on a software
//! trigger.
//!
//! The ADCC will not convert until ADCA is complete, so the ADCs will not run
//! asynchronously. However, this is much less efficient than allowing the ADCs
//! to convert synchronously in parallel (for example, by using an ePWM 
//! trigger).
//!
//! \b External \b Connections \n
//!  - A0, A1, C2, and C3 should be connected to signals to convert
//!
//! \b Watch \b Variables \n
//! - \b myADC0Result0 - Digital representation of the voltage on pin A0
//! - \b myADC0Result1 - Digital representation of the voltage on pin A1
//! - \b myADC1Result0 - Digital representation of the voltage on pin C2
//! - \b myADC1Result1 - Digital representation of the voltage on pin C3
//!
//
//#############################################################################
//
//
// //
//	Copyright: Copyright (C) Texas Instruments Incorporated
//	All rights reserved not granted herein.
//
//  Redistribution and use in source and binary forms, with or without 
//  modification, are permitted provided that the following conditions 
//  are met:
//
//  Redistributions of source code must retain the above copyright 
//  notice, this list of conditions and the following disclaimer.
//
//  Redistributions in binary form must reproduce the above copyright
//  notice, this list of conditions and the following disclaimer in the 
//  documentation and/or other materials provided with the   
//  distribution.
//
//  Neither the name of Texas Instruments Incorporated nor the names of
//  its contributors may be used to endorse or promote products derived
//  from this software without specific prior written permission.
//
//  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS 
//  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT 
//  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
//  A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT 
//  OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, 
//  SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT 
//  LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
//  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
//  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT 
//  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE 
//  OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//

//#############################################################################
//

// #define ptEnable

//
// Included Files
//
#include "driverlib.h"
#include "device.h"
#include "board.h"

#include "MID\STM\StatusManagement.h"
#include "MID\DCC\DcdcConverterController.h"
#include "MID\DTM\DataManagement.h"
#include "MID\ERM\ErrorManagement.h"

//__attribute__((interrupt("INT"))) void DisCHG_TZ_ISR(void);
//__attribute__((interrupt("INT"))) void INT_EPWM6_ISR(void);

// hvdcdc_300v_poc_20260724\MID\DCC\DcdcConverterController.h
//
// Globals
//

/*  uint16_t myADC0Result0;
uint16_t myADC0Result1;
uint16_t myADC1Result0;

uint16_t myADC1Result1;         */

static const uint32_t dabPwmBaseInit[] =
{
    DisCHG_Pri_PWM1_Leg1_BASE,
    DisCHG_Pri_PWM2_Leg1_BASE,
    DisCHG_Pri_PWM3_Leg1_BASE
};

volatile uint16_t startphase_finish = 0U;
volatile uint16_t start_flag = 0U;
volatile uint16_t end_flag = 0U;
static bool gb_discharge_run_started = false;

/****************************************************************************************************/
/*! @fn         DAB_EnableDischargeControlInterrupts
    @brief      選択した全DABの起動完了後に、放電の位相反映・計測・保護用割り込みを許可する。
*****************************************************************************************************/
static void DAB_EnableDischargeControlInterrupts(void)
{
    Interrupt_enable(DAB_PWM_counter);
    Interrupt_enable(myADCA1_INT);
    Interrupt_enable(myADCB1_INT);
    Interrupt_enable(myADCB2_INT);
    Interrupt_enable(myADCC1_INT);
    Interrupt_enable(myADCC2_INT);
    Interrupt_enable(myADCC3_INT);
    Interrupt_enable(myCPUTIMER0_INT);
    Interrupt_enable(DisCHG_TZ);
}

static void DAB_Leg1HandleZeroCrossISR(uint16_t dab_num)
{
    static const uint32_t kLeg1Interrupts[] = {INT_EPWM1, INT_EPWM5, INT_EPWM10};
    const uint32_t lu32_base = dabPwmBaseInit[dab_num];
    const uint32_t lu32_int_num = kLeg1Interrupts[dab_num];

    EPWM_disableInterrupt(lu32_base); /* 起動時の一度だけ実行する。 */
    Interrupt_disable(lu32_int_num);
    EPWM_clearEventTriggerInterruptFlag(lu32_base);
    Interrupt_clearFlag(lu32_int_num);
    Interrupt_clearOverflowFlag(lu32_int_num);

    if (start_flag != 0U && end_flag == 0U)
    {
        if (!DAB_startphase_Release(dab_num))
        {
            start_flag = 0U;
            return;
        }
        ++startphase_finish;
        if (DCC_DischargeStartComplete())
        {
            DAB_EnableDischargeControlInterrupts();
        }
    }
}

__attribute__((interrupt("INT"))) void DAB1_Leg1ZeroCrossISR(void)
{
    DAB_Leg1HandleZeroCrossISR(0U);
}

__attribute__((interrupt("INT"))) void DAB2_Leg1ZeroCrossISR(void)
{
    DAB_Leg1HandleZeroCrossISR(1U);
}

__attribute__((interrupt("INT"))) void DAB3_Leg1ZeroCrossISR(void)
{
    DAB_Leg1HandleZeroCrossISR(2U);
}

void DAB_StartPhaseControl_init(void)
{
    uint16_t s;

    debug_off();
    startphase_finish = 0U;

    for (s = 0U; s < 3U; s++)
    {
        // CMPBは解除タイミング専用。シャドウを無効化し、書き込みが即座に有効レジスタへ反映されるようにする
        EPWM_disableInterrupt(dabPwmBaseInit[s]);
        EPWM_clearEventTriggerInterruptFlag( dabPwmBaseInit[s]);
        EPWM_disableCounterCompareShadowLoadMode(dabPwmBaseInit[s], EPWM_COUNTER_COMPARE_B);
        // cmp値・割込みソース/イベントカウントは、フリーラン中の古い一致を引きずらないよう放電信号到来時に設定する
    }
    // 各DABレグ1のCMPB一致割込みハンドラをベクタテーブルへ登録（この時点ではePWM側割込みは無効のまま）
    Interrupt_register(INT_EPWM1, &DAB1_Leg1ZeroCrossISR);
    Interrupt_register(INT_EPWM5, &DAB2_Leg1ZeroCrossISR);
    Interrupt_register(INT_EPWM10, &DAB3_Leg1ZeroCrossISR);
}

volatile uint16_t gCpuTimerISRFlg = 0;  /*　100μs割り込みフラグ */
volatile uint16_t nEN = 0U;

volatile uint16_t gErmTickCnt  = 0U;
volatile bool     gErm10msFlg  = false;
volatile uint32_t  mainCount;

// CV
const float32_t constA_cv = 1.4859; // pi Kp*(1+dT/Ti) dt:制御周期 Ti:積分時間
const float32_t constB_cv = 1.485; // pi Kp
// 単テ const float32_t constA_cv = 0.0011; // pi Kp*(1+dT/Ti) dt:制御周期 Ti:積分時間
// 単テ const float32_t constB_cv = 0.001; // pi Kp
float32_t cvErrOld = 0.f, cvOpeOld = 0.f; // 偏差、操作量
const float32_t cvTargetMin = 396.f; // 指令値最小リミット
const float32_t cvTargetMax = 404.f; // 指令値最大リミット
volatile float32_t cvTarget = 400.f; // 指令値（初期値）read/write
const float32_t forgetFactor = 0.f;
const float32_t forgetFactorInv = 1.f- forgetFactor;

// CC
const float32_t constA_cc = 0.07064; // pi Kp*(1+dT/Ti) dt:制御周期 Ti:積分時間
const float32_t constB_cc = 0.06938; // pi Kp
// 物理値単位 const float32_t constA_cc = 0.6963429; // pi Kp*(1+dT/Ti) dt:制御周期 Ti:積分時間
// 物理値単位 const float32_t constB_cc = 0.684; // pi Kp
// 単テ const float32_t constA_cc = 0.00011; // pi Kp*(1+dT/Ti) dt:制御周期 Ti:積分時間
// 単テ const float32_t constB_cc = 0.0001; // pi Kp
float32_t ccErrOld[3] = {0.f, 0.f, 0.f}; // 偏差
float32_t ccOpeOld[3] = {0.f, 0.f, 0.f}; // 操作量
float32_t i[3] = {0.f, 0.f, 0.f}; // 計測値

//
// Main
//
int main(void)
{
    //
    // Initialize device clock, peripheral clocks and interrupts
    //
    Device_init();

    //
    // Initializes Peripheral Interrupt Expansion module (PIE) and clears PIE registers. Disables CPU interrupts.
    //
    Interrupt_initModule();

    //
    // Initializes the PIE vector table with pointers to the shell Interrupt
    // Service Routines (ISR).
    //
    Interrupt_initVectorTable();

    //
    // Set up ADCs, initializing the SOCs to be triggered by software
    // Signal Mode           : single-ended
    // Conversion Resolution : 16-bit;
    //
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);

    Board_init();

    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);

    //開始位相制御初期設定
    DAB_StartPhaseControl_init();

    //
    // Enable PIPE Global Interrupt (for INTs and RTINTs) and INT enable in CPU.
    //
    
    /* User領域の初期化s*/
//    STM_init();
    DTM_init();
//    DCC_init();
//    debug_off();
    ERM_init();
    ALL_TZ_DCclear();
    ALL_TZ_ISRclear();
    EPWM_clearEventTriggerInterruptFlag(EPWM1_BASE);
    EPWM_clearEventTriggerInterruptFlag(EPWM5_BASE);
    EPWM_clearEventTriggerInterruptFlag(EPWM6_BASE);
    EPWM_clearEventTriggerInterruptFlag(EPWM7_BASE);
    EPWM_clearEventTriggerInterruptFlag(EPWM10_BASE);
    EPWM_clearEventTriggerInterruptFlag(EPWM16_BASE);

    ENINT;
    Interrupt_enableGlobal();  /*  割り込み機能を有効化する */

    while(1)
    {

    if(gErm10msFlg)
    {
        gErm10msFlg = false;
        ERM_main();
    }

    if((GPIO_readPin(DisCHG_output_current_OCP) == 0U)&&((GPIO_readPin(DisCHG_input_current_OCP) == 0U))){ 
        ALL_TZ_DCclear();
        ALL_TZ_ISRclear();
        EPWM_clearTripZoneFlag(EPWM1_BASE, EPWM_TZ_INTERRUPT); 
        ERRcode.bit.harderr = 0;
    }else{
        
    }
    
    if (ERRcode.all != 0)
    {
        debug_off(); //全PWM出力OFF
        start_flag = 0;
        gb_discharge_run_started = false;
    }
    else if(ERRcode.all == 0)
    {

    if(start_flag == 0U){
        //all_reset();
        debug_off(); //全PWM出力OFF
        gb_discharge_run_started = false;
        if(nEN == 0){
            GPIO_writePin(Dis_DRV_nEN, 0);
        }else if(nEN == 1){
            GPIO_writePin(Dis_DRV_nEN, 1);
        }
    }    
    if (start_flag == 1U && end_flag == 0U)
    {
        /* 起動要求時に運転相を確定する。同期が不要な従来経路はその場で出力を許可する。 */
        if (gb_discharge_run_started)
        {
            start_flag = 2U;
        }
        else if (!DCC_PrepareDischargeStart())
        {
            start_flag = 0U;
        }
        else
        {
            gb_discharge_run_started = true;
            if (!DCC_DischargeUsesStartupSync())
            {
                debug_on();
                start_flag = 2U;
            }
            else if (DCC_DischargeEpsMask() != 0U)
            {
                /* LUT運転では前回運転のCV・CC履歴を持ち越さない。 */
                cvErrOld = 0.0F;
                cvOpeOld = 0.0F;
                for (uint16_t lu16_dab = 0U; lu16_dab < 3U; ++lu16_dab)
                {
                    ccErrOld[lu16_dab] = 0.0F;
                    ccOpeOld[lu16_dab] = 0.0F;
                }
            }
        }
    }
    if (start_flag == 2U && end_flag == 0U)
    {
        /* 基準位相の同期後に出力許可へ進み、開始位相制御を使う場合はその完了を待つ。 */
        if (DCC_DischargeUsesStartupSync() && DCC_EpsTakeStartupReady())
        {
            debug_on();
            if (DCC_DischargeStartComplete())
            {
                DAB_EnableDischargeControlInterrupts();
            }
        }
        if (start_flag == 2U && DCC_DischargeStartComplete())
        {
            /* LUT運転中は手動位相を合成しない。LUT非選択時は従来の手動調整経路を使う。 */
            if (DCC_DischargeEpsMask() != 0U)
            {
                DCC_EpsPreparePhase();
            }
            else
            {
                phaseshift_test();
            }
        }
    }
    AD_get();

    if(end_flag == 1){
        debug_off();
        start_flag = 0;
        gb_discharge_run_started = false;
        Interrupt_disable(DAB_PWM_counter);
        Interrupt_disable(myADCA1_INT);
        Interrupt_disable(myADCB1_INT);
        Interrupt_disable(myADCB2_INT);
        Interrupt_disable(myADCC1_INT);
        Interrupt_disable(myADCC2_INT);
        Interrupt_disable(myADCC3_INT);
        Interrupt_disable(myCPUTIMER0_INT);
        Interrupt_disable(DisCHG_TZ);
        EPWM_clearTripZoneFlag(EPWM1_BASE, EPWM_TZ_INTERRUPT);
    }else{

    }

    }
    mainCount++;

//        ERM_main();
//        STM_main();                     /*  状態管理            */
//        DCC_main();
    }
}

/***************************************************************************************************/
/*! 割り込み処理                                                                                    */
/***************************************************************************************************/
/*  ADCA    仕様未定    */
__attribute__((interrupt("INT")));
void INT_myADCA_1_ISR(void)
{
#ifndef ptEnable
    DTM_adcaDataUpdate();                                     /* AD取得&平滑化          */
    DTM_adcaDataPhysicalConversion();                         /* ADデータ変換&オフセット */
#endif
    /* 実測値とCCSテスト値は同じ経路でLUTに渡す。ADC割り込みのオーバーフロー時は無効とする。 */
    if (DCC_DischargeEpsMask() != 0U)
    {
        const bool lb_overflow = ADC_getInterruptOverflowStatus(ADCA_BASE, ADC_INT_NUMBER1);
        DCC_EpsRecordSample(!lb_overflow);
        if (lb_overflow)
        {
            ADC_clearInterruptOverflowStatus(ADCA_BASE, ADC_INT_NUMBER1);
        }
    }
    DTM_SetAdcaInt1DataStatus(E_DTM_DATA_STATUS_READY);       /* 割り込み状態セット     */
    gu32_chrgeAccSum_count++;                                 /* AD取得カウンタ加算     */
    ADC_clearInterruptStatus(ADCA_BASE,ADC_INT_NUMBER1);      /* ADCBの割り込みフラグをクリア  */
    EPWM_clearEventTriggerInterruptFlag(EPWM7_BASE);
}

/*  ADCB    充電情報    */
__attribute__((interrupt("INT")));
void INT_myADCB_1_ISR(void)
{
#ifndef ptEnable
    DTM_adcb1DataUpdate();                                   /* AD取得&平滑化          */
    DTM_adcb1DataPhysicalConversion();                       /* ADデータ変換&オフセット */
#endif
    DTM_SetAdcbInt1DataStatus(E_DTM_DATA_STATUS_READY);       /* 割り込み状態セット     */
    gu32_chrgeAccSum_count++;                                 /* AD取得カウンタ加算     */
    ADC_clearInterruptStatus(ADCB_BASE,ADC_INT_NUMBER1);      /* ADCBの割り込みフラグをクリア  */
    EPWM_clearEventTriggerInterruptFlag(EPWM16_BASE);
}

/*  ADCB    バス電圧CV    */
__attribute__((interrupt("INT")));
void INT_myADCB_2_ISR(void)
{
    float32_t err,ope, target;

#ifndef ptEnable
    DTM_adcb2DataUpdate();                                    /* AD取得&平滑化          */
    DTM_adcb2DataPhysicalConversion();                        /* ADデータ変換&オフセット */
#endif

    cvTarget = 404.f - 0.18312 * DTM_getDischgOutCur(); // droop
    cvTarget = cvTarget < cvTargetMin ? cvTargetMin : cvTarget > cvTargetMax ? cvTargetMax :cvTarget; // cv指令値リミット
    target = DTM_getBusVolt() * forgetFactor + cvTarget * forgetFactorInv; // 忘却フィルタ
    err = target - DTM_getBusVolt(); // CV偏差
	ope = cvOpeOld + constA_cv * err - constB_cv * cvErrOld; // CV操作量
    /* 起動同期を使う場合は、選択した全DABの起動完了までCV履歴を更新しない。 */
    if (start_flag != 0U
        && (!DCC_DischargeUsesStartupSync() || (start_flag == 2U && DCC_DischargeStartComplete())))
    {
        cvErrOld = err;
        cvOpeOld = ope;
    }
    cvOpeOld = cvOpeOld > 90.f ? 90.f : cvOpeOld < -90.f ? -90.f :cvOpeOld; // cv操作量リミット

    DTM_SetAdcbInt2DataStatus(E_DTM_DATA_STATUS_READY);
    gu32_chrgeAccSum_count++;                                 /* AD取得カウンタ加算     */
    ADC_clearInterruptStatus(ADCB_BASE,ADC_INT_NUMBER2);      /* ADCBの割り込みフラグをクリア  */
    EPWM_clearEventTriggerInterruptFlag(EPWM1_BASE);
}

/****************************************************************************************************/
/*! @fn         DAB_UpdateSps
    @brief      相電流の偏差でCC補正を求め、3相の操作量の平均を引いてからCVに加える。
    @param[in]  lu16_dab DABの添字（0～2）。
    @par        Refer
                - i、start_flag、constA_cc、constB_cc、cvOpeOld
    @par        Modify
                - ccErrOld、ccOpeOld
    @return     制限後のSPS指令角度［度］。
*****************************************************************************************************/
static float32_t DAB_UpdateSps(uint16_t lu16_dab)
{
    const float32_t lf32_average = (i[0] + i[1] + i[2]) / 3.0F;
    const float32_t lf32_error = lf32_average - i[lu16_dab];
    const float32_t lf32_operation =
        ccOpeOld[lu16_dab] + constA_cc * lf32_error - constB_cc * ccErrOld[lu16_dab];
    const float32_t lf32_average_operation =
        ((lu16_dab == 0U ? lf32_operation : ccOpeOld[0])
         + (lu16_dab == 1U ? lf32_operation : ccOpeOld[1])
         + (lu16_dab == 2U ? lf32_operation : ccOpeOld[2])) / 3.0F;

    if (lu16_dab != 0U || start_flag != 0U)
    {
        ccErrOld[lu16_dab] = lf32_error;
    }
    if (start_flag != 0U)
    {
        ccOpeOld[lu16_dab] = lf32_operation - lf32_average_operation;
    }
    ccOpeOld[lu16_dab] = ccOpeOld[lu16_dab] > 10.0F
        ? 10.0F : (ccOpeOld[lu16_dab] < -10.0F ? -10.0F : ccOpeOld[lu16_dab]);
    const float32_t lf32_sps_deg = cvOpeOld + ccOpeOld[lu16_dab];
    return lf32_sps_deg > 90.0F ? 90.0F : (lf32_sps_deg < -90.0F ? -90.0F : lf32_sps_deg);
}

/****************************************************************************************************/
/*! @fn         DAB_UpdateDischargePhase
    @brief      相ごとのSPS指令を、運転モードに応じてLUT経路または従来経路へ渡す。
    @param[in]  lu16_dab DABの添字（0～2）。
    @par        Refer
                - start_flag、end_flag、cvOpeOld
*****************************************************************************************************/
static void DAB_UpdateDischargePhase(uint16_t lu16_dab)
{
    const uint16_t lu16_mask = DCC_DischargeEpsMask();

    if (lu16_mask != 0U)
    {
        /* LUT運転の単機時はCVのみ。3相時だけCC履歴を更新し、相ごとのSPS指令を渡す。 */
        if (start_flag == 2U && end_flag == 0U && DCC_DischargeStartComplete()
            && (lu16_mask & (1U << lu16_dab)) != 0U)
        {
            const float32_t lf32_sps_deg = lu16_mask == 0x7U ? DAB_UpdateSps(lu16_dab) : cvOpeOld;
            DCC_EpsSubmitSps(lu16_dab, lf32_sps_deg);
        }
    }
    else if (!DCC_DischargeUsesStartupSync() || DCC_DischargeStartComplete())
    {
        const float32_t lf32_sps_deg = DAB_UpdateSps(lu16_dab);
        switch (lu16_dab)
        {
            case 0U: set_pri_sec_Phase_DAB1(lf32_sps_deg); break;
            case 1U: set_pri_sec_Phase_DAB2(lf32_sps_deg); break;
            case 2U: set_pri_sec_Phase_DAB3(lf32_sps_deg); break;
        }
    }
}

/* ADCC SOC0 DAB1 電流バランスCC */
__attribute__((interrupt("INT")));
void INT_myADCC_1_ISR(void)
{
#ifndef ptEnable
    DTM_adcc1DataUpdate();                   /* AD取得&平滑化 */
    DTM_adcc1DataPhysicalConversion();       /* ADデータ変換&オフセット */
//    i[0] = DTM_getIin1(); // 物理値
    i[0] = (float32_t)ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER0); // レジスタ値
#endif
    DAB_UpdateDischargePhase(0U);

    DTM_SetAdccInt1DataStatus(E_DTM_DATA_STATUS_READY);
    gu32_chrgeAccSum_count++;                                 /* AD取得カウンタ加算     */
    ADC_clearInterruptStatus(ADCC_BASE, ADC_INT_NUMBER1);
    EPWM_clearEventTriggerInterruptFlag(EPWM1_BASE);
}

/* ADCC SOC1 DAB2電流バランスCC */
__attribute__((interrupt("INT")));
void INT_myADCC_2_ISR(void)
{
#ifndef ptEnable
    DTM_adcc2DataUpdate();                   /* AD取得&平滑化 */
    DTM_adcc2DataPhysicalConversion();       /* ADデータ変換&オフセット */
//    i[1] = DTM_getIin2(); // 物理値
    i[1] = (float32_t)ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER1); // レジスタ値
#endif
    DAB_UpdateDischargePhase(1U);

    DTM_SetAdccInt2DataStatus(E_DTM_DATA_STATUS_READY);
    gu32_chrgeAccSum_count++;                                 /* AD取得カウンタ加算     */
    ADC_clearInterruptStatus(ADCC_BASE, ADC_INT_NUMBER2);    
    EPWM_clearEventTriggerInterruptFlag(EPWM5_BASE);
}

/* ADCC SOC2 DAB3 電流バランスCC */
__attribute__((interrupt("INT")));
void INT_myADCC_3_ISR(void)
{
#ifndef ptEnable
    DTM_adcc3DataUpdate();                   /* AD取得&平滑化 */
    DTM_adcc3DataPhysicalConversion();       /* ADデータ変換&オフセット */
//    i[2] = DTM_getIin3(); // 物理値
    i[2] = (float32_t)ADC_readResult(ADCCRESULT_BASE, ADC_SOC_NUMBER2); // レジスタ値
#endif
    DAB_UpdateDischargePhase(2U);

    DTM_SetAdccInt3DataStatus(E_DTM_DATA_STATUS_READY);
    gu32_chrgeAccSum_count++;                                 /* AD取得カウンタ加算     */
    ADC_clearInterruptStatus(ADCC_BASE, ADC_INT_NUMBER3);
    EPWM_clearEventTriggerInterruptFlag(EPWM10_BASE);
}

/**
 * @brief CPUTimer0 割り込みハンドラ（100μs周期）
 */
void INT_myCPUTIMER0_ISR(void)
{
    /* 100μsタスクフラグをセット          */
    gCpuTimerISRFlg = true;             /*  設定時間を経過した */

    if(++gErmTickCnt >= 100U){
        gErmTickCnt = 0U;
        gErm10msFlg = true;
    }
    
    /* デバッグカウンタインクリメント       */
/*    g_timerIntCount++;        */
    
}

//デバッグ用
volatile uint16_t  debugcount = 0U;
//void INT_EPWM6_ISR(void)
//{
//        DCC_ISRPhaseShift();  //書き込みのタイミングを考慮するならここでレジスタにセットする。反映タイミングング は同時
//        debugcount++;
//        EPWM_clearEventTriggerInterruptFlag(EPWM6_BASE);
        //Interrupt_clearFlag(EPWM6_BASE);
//}

void INT_DisCHG_base_ISR(void)
{
        DCC_ISRPhaseShift();  //書き込みのタイミングを考慮するならここでレジスタにセットする。反映タイミングング は同時
        debugcount++;
        EPWM_clearEventTriggerInterruptFlag(EPWM6_BASE);
}

//TZ確認用
volatile uint16_t g_tzDetected = 0U;
volatile uint32_t  epwm1TZIntCount;


void DisCHG_TZ_ISR(void)
{
    epwm1TZIntCount++;

    ERR.bit.harderr = 1;
    start_flag = 0;

}

/**********  End of main.c */