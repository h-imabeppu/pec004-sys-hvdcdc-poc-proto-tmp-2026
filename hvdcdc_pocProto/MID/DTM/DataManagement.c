/*
 * DataManagement.c
 * Measurement and communication data management.
 *  Created on: 2024/10/01
 *      Author: 7004009
 */

#include "device.h"
#include "driverlib.h"
#include "DataManagement.h"

/* structures   */
typedef struct {
    float32_t   gain;               /* AD値→物理値変換係数 */
    float32_t   offset;             /* オフセット値         */
    float32_t   forgetFactor;       /*  忘却係数            */
    uint16_t    adcValue;           /*  フィル平滑後取得値   */
    float32_t   physicalValue;      /*  フィルタ後AD値      */
}stMeasure;

/* 測定値変換情報構造体 */
const stMeasure cst_Dtm_MeasureTable[E_DTM_MEASURE_SIZE] =
{
    /*gain      offset      forgetFactor    adcValue physicalValue */
    { 0.01031f, 0.00f,      0.0F,        0U,      0.0f },    /* E_DTM_CHG_OUT_VOLT       充電出力電圧  */
    { 0.00006f, 0.00f,      0.0F,        0U,      0.0f },    /* E_DTM_CHG_OUT_CURRENT    充電出力電流  */
    { 0.00006f, 0.00f,      0.0F,        0U,      0.0f },    /* E_DTM_BUS_CURRENT        BUS入力電流   */
    { 0.01032f, 0.00f,      0.0F,        0U,      0.0f },    /* E_DTM_BUS_VOLT           BUS電圧       */

    { 0.002282276f, -24.92930131f,    0.0F,        0U,      0.0f },    /* E_DTM_DCHG_OUT_CURRENT  */
    { 0.01031f, 0.00f,      0.0F,        0U,      0.0f },    /* E_DTM_DCHG_OUT_VOLT     */
    { 0.01031f, 0.00f,      0.0F,        0U,      0.0f },    /* E_DTM_DCHG_IN_VOLT      */

    {  0.10172f, -208.32f,   0.0F,        0U,      0.0f },    /* E_DTM_DCHG_IN_CURRENT1  */
    {  0.10172f, -208.32f,   0.0F,        0U,      0.0f },    /* E_DTM_DCHG_IN_CURRENT2  極性反転対応（gain/offset符号反転） */
    {  0.10172f, -208.32f,   0.0F,        0U,      0.0f }     /* E_DTM_DCHG_IN_CURRENT3  */
};
/*  Static変数                   */
volatile stMeasure measureInfo[E_DTM_MEASURE_SIZE];
/*  変数                   */
volatile uint32_t gu32_precharge_step1_acc_count; /* DTMプリチャージStep1用累積カウンタ */
volatile uint32_t gu32_precharge_step2_acc_count; /* DTMプリチャージStep2用累積カウンタ */
volatile uint32_t gu32_precharge_step3_acc_count; /* DTMプリチャージStep3用累積カウンタ */
volatile uint32_t gu32_precharge_step4_acc_count; /* DTMプリチャージStep4用累積カウンタ */
volatile uint32_t gu32_chrgeAccSum_count;                /* 充電累積カウンタ */

/******************************************************************************
 * ADデータ更新状態初期化
 ******************************************************************************/
static volatile e_Dtm_DataStatus ge_adca_int1_data_status = E_DTM_DATA_STATUS_EMPTY;
static volatile e_Dtm_DataStatus ge_adcb_int1_data_status = E_DTM_DATA_STATUS_EMPTY;
static volatile e_Dtm_DataStatus ge_adcb_int2_data_status = E_DTM_DATA_STATUS_EMPTY;
static volatile e_Dtm_DataStatus ge_adcc_int1_data_status = E_DTM_DATA_STATUS_EMPTY;
static volatile e_Dtm_DataStatus ge_adcc_int2_data_status = E_DTM_DATA_STATUS_EMPTY;
static volatile e_Dtm_DataStatus ge_adcc_int3_data_status = E_DTM_DATA_STATUS_EMPTY;

/*  prottype                  */
static void DTM_UpdateFilteredAdcValue(e_Dtm_Measure le_measure_idx,
                               uint32_t       lu32_adc_base,
                               ADC_SOCNumber  le_soc_number);
static void DTM_UpdatePhysicalValue(e_Dtm_Measure le_measure_idx);   

/******************************************************************************
 * DataManagement Process
 ******************************************************************************/
void DTM_init(void)
{
    memcpy(measureInfo, cst_Dtm_MeasureTable, sizeof(measureInfo));
}

void DTM_main(){

}


/****************************************************************************************************/
/*  AD取得＋平滑化                                              */
/****************************************************************************************************/

/****************************************************************************************************/
/*! @fn         
    @brief      AD値を取得して平滑化する
    @internal   
    @par        
    @par       
    @internal   @return @endinternal
*****************************************************************************************************/
void DTM_adcaDataUpdate(void)
{
    /*  仕様未定    */
    DTM_UpdateFilteredAdcValue(E_DTM_DCHG_OUT_CURRENT,     ADCARESULT_BASE, ADC_SOC_NUMBER0);      /* 放電出力電流取得&平滑化 */
    DTM_UpdateFilteredAdcValue(E_DTM_DCHG_OUT_VOLT,  ADCARESULT_BASE, ADC_SOC_NUMBER1);         /* 放電出力電圧取得&平滑化 */
    DTM_UpdateFilteredAdcValue(E_DTM_DCHG_IN_VOLT,      ADCARESULT_BASE, ADC_SOC_NUMBER2);      /* 放電入力電圧取得&平滑化 */
}
void DTM_adcb1DataUpdate(void)
{
    DTM_UpdateFilteredAdcValue(E_DTM_CHG_OUT_VOLT,      ADCBRESULT_BASE,  ADC_SOC_NUMBER0);      /* 充電出力電圧取得&平滑化 */
    DTM_UpdateFilteredAdcValue(E_DTM_CHG_OUT_CURRENT,   ADCBRESULT_BASE,  ADC_SOC_NUMBER1);      /* 充電出力電流取得&平滑化 */
}

void DTM_adcb2DataUpdate (void)
{
    DTM_UpdateFilteredAdcValue(E_DTM_BUS_CURRENT,       ADCBRESULT_BASE,  ADC_SOC_NUMBER2);      /* バス入力電流取得&平滑化 */
    DTM_UpdateFilteredAdcValue(E_DTM_BUS_VOLT,          ADCBRESULT_BASE,  ADC_SOC_NUMBER3);      /* バス電圧取得&平滑化(仮) */
}

void DTM_adcc1DataUpdate(void)
{
    DTM_UpdateFilteredAdcValue(E_DTM_DCHG_IN_CURRENT1,  ADCCRESULT_BASE,  ADC_SOC_NUMBER0);      /* 放電入力1電流取得&平滑化 */
}

void DTM_adcc2DataUpdate(void)
{
    DTM_UpdateFilteredAdcValue(E_DTM_DCHG_IN_CURRENT2,  ADCCRESULT_BASE,  ADC_SOC_NUMBER1);      /* 放電入力2電流取得&平滑化 */
}

void DTM_adcc3DataUpdate(void)
{
    DTM_UpdateFilteredAdcValue(E_DTM_DCHG_IN_CURRENT3,  ADCCRESULT_BASE,  ADC_SOC_NUMBER2);      /* 放電入力3電流取得&平滑化 */
}


/****************************************************************************************************/
/*  平均後のADを分解能。オフセットで加工する                                              */
/****************************************************************************************************/
/****************************************************************************************************/
/*! @fn         ADCA_DtmAdcaPhysicalConversion
    @brief      ADCAモジュールの物理値変換処理を実行する
    @details    各測定項目（放電出力電圧、放電出力電流、放電入力電圧）について
                物理値変換処理を順次実施する
    @par Refer  measureInfo
    @par Modify measureInfo
    @return     なし
*****************************************************************************************************/
void DTM_adcaDataPhysicalConversion(void)
{
    DTM_UpdatePhysicalValue(E_DTM_DCHG_OUT_VOLT);       /* 放電出力電圧変換完了 */
    DTM_UpdatePhysicalValue(E_DTM_DCHG_OUT_CURRENT);    /* 放電出力電流変換完了 */
    DTM_UpdatePhysicalValue(E_DTM_DCHG_IN_VOLT);        /* 放電入力電圧変換完了 */
    DTM_SetAdcaInt1DataStatus(E_DTM_DATA_STATUS_READY); /* ADCA INT1データ更新状態 = 新規データあり   */  

}

/****************************************************************************************************/
/*! @fn         ADCB_DtmAdcaPhysicalConversion
    @brief      ADCBモジュールの物理値変換処理を実行する
    @details    各測定項目（放電出力電圧、放電出力電流、放電入力電圧）について
                物理値変換処理を順次実施する
    @par Refer  measureInfo
    @par Modify measureInfo
    @return     なし
*****************************************************************************************************/
void DTM_adcb1DataPhysicalConversion(void)
{
    DTM_UpdatePhysicalValue(E_DTM_CHG_OUT_VOLT);        /* 充電出力電圧変換完了 */
    DTM_UpdatePhysicalValue(E_DTM_CHG_OUT_CURRENT);     /* 充電出力電流変換完了 */
    DTM_SetAdcbInt1DataStatus(E_DTM_DATA_STATUS_READY); /* ADCB INT1データ更新状態 = 新規データあり   */
}

void DTM_adcb2DataPhysicalConversion(void)
{
    DTM_UpdatePhysicalValue(E_DTM_BUS_CURRENT);         /* バス入力電流変換完了 */
    DTM_UpdatePhysicalValue(E_DTM_BUS_VOLT);            /* バス電圧変換完了(仮） */
    DTM_SetAdcbInt2DataStatus(E_DTM_DATA_STATUS_READY); /* ADCB INT2データ更新状態 = 新規データあり   */  
}

/****************************************************************************************************/
/*! @fn         ADCC_DtmAdcaPhysicalConversion
    @brief      ADCCモジュールの物理値変換処理を実行する
    @details    各測定項目（放電出力電圧、放電出力電流、放電入力電圧）について
                物理値変換処理を順次実施する
    @par Refer  measureInfo
    @par Modify measureInfo
    @return     なし
*****************************************************************************************************/
void DTM_adcc1DataPhysicalConversion(void)
{
    DTM_UpdatePhysicalValue(E_DTM_DCHG_IN_CURRENT1);    /* 放電入力1電流変換完了 */
    DTM_SetAdccInt1DataStatus(E_DTM_DATA_STATUS_READY); /* ADCc INT1データ更新状態 = 新規データあり   */
}
void DTM_adcc2DataPhysicalConversion(void)
{
    DTM_UpdatePhysicalValue(E_DTM_DCHG_IN_CURRENT2);    /* 放電入力2電流変換完了 */
    DTM_SetAdccInt2DataStatus(E_DTM_DATA_STATUS_READY); /* ADCc INT1データ更新状態 = 新規データあり   */
}
void DTM_adcc3DataPhysicalConversion(void)
{
    DTM_UpdatePhysicalValue(E_DTM_DCHG_IN_CURRENT3);    /* 放電入力3電流変換完了 */
    DTM_SetAdccInt3DataStatus(E_DTM_DATA_STATUS_READY); /* ADCc INT1データ更新状態 = 新規データあり   */
}
/****************************************************************************************************/
/*  共通関数                                              */
/****************************************************************************************************/
//****************************************************************************************************/
/*! @fn         dtm_UpdateFilteredAdcValue
    @brief      ADC測定値に忘却フィルタを適用し、フィルタ後の値を更新する
    @details    現在のADC変換結果と過去の保持値に対して忘却係数を用いた加重平均を算出し、
                測定インデックスに対応するADC値を更新する
    @param[in]  le_measure_idx 測定対象インデックス
    @param[in]  lu32_adc_base ADCベースアドレス
    @param[in]  le_soc_number ADC SOC番号
    @par Refer  measureInfo
    @par Modify measureInfo
    @return     なし
*****************************************************************************************************/
static void DTM_UpdateFilteredAdcValue( e_Dtm_Measure le_measure_idx,
                                        uint32_t       lu32_adc_base,
                                        ADC_SOCNumber  le_soc_number)
{
    float32_t lf32_adc_raw;                     /* AD生値 */
    float32_t lf32_new_weight;                  /* 新値寄与のウェイト(1.0f - 忘却係数) */
    float32_t lf32_old_weight;                  /* 新過去値寄与のウェイト(忘却係数) */
    float32_t lf32_updated_value;               /* 新規値と過去値の加重平均*/
    uint16_t  lu16_new_value;                   /* 最終算出結果                */

    /* ADC変換結果を取得する */
    lf32_adc_raw =
        (float32_t)ADC_readResult(lu32_adc_base, le_soc_number);

    /* 忘却フィルタの重みを算出する */
    lf32_old_weight = measureInfo[le_measure_idx].forgetFactor;
    /* (1.0f - 忘却係数) × 新規寄与率   */
    lf32_new_weight = (1.0f - lf32_old_weight);

    /* 新規値と過去値の加重平均を算出する */
    /* ((1.0f - 忘却係数)　×　今回取得値(AD生値)) +　(忘却係数 ×　前回取得値(AD生値))  */
    lf32_updated_value =
          (lf32_new_weight * lf32_adc_raw)
        + (lf32_old_weight
        * (float32_t)measureInfo[le_measure_idx].adcValue);

    /* uint16_tの上下限値にクリップする(予約) */
    /* フィルタ結果を保存する */
    measureInfo[le_measure_idx].adcValue = lf32_updated_value;
}

/****************************************************************************************************/
/*! @fn         DTM_UpdatePhysicalValue
    @brief      指定された測定インデックスの物理値を更新する
    @details    ADC値にゲインを乗算しオフセットを加算することで物理値を算出し、
                対応する構造体メンバに格納する
    @param[in]  le_measure_idx 測定対象インデックス
    @par Refer  measureInfo
    @par Modify measureInfo
    @return     なし
*****************************************************************************************************/
static void DTM_UpdatePhysicalValue(e_Dtm_Measure le_measure_idx)
{
    float32_t lf32_physical_value;
    /* フィルタ後AD取得値×ADゲイン値  */
    lf32_physical_value =  measureInfo[le_measure_idx].gain * (float32_t)measureInfo[le_measure_idx].adcValue;
    /* 算出結果 + オフセット値        */
    lf32_physical_value += measureInfo[le_measure_idx].offset;

    measureInfo[le_measure_idx].physicalValue = lf32_physical_value;
}
/****************************************************************************************************/
/*  Get関数                                              */
/****************************************************************************************************/

/* ADCA    */
/****************************************************************************************************/
/*! @fn         DTM_getDischgOutCur(ADCA SOC0)
    @brief      フィルタ後の放電出力電流を渡す
    @details    放電出力電流の物理値を返す
    @par Refer  measureInfo
    @return     float32_t 放電出力電流の物理値
*****************************************************************************************************/
float32_t DTM_getDischgOutCur(void)
{
    return measureInfo[E_DTM_DCHG_OUT_CURRENT].physicalValue;
}

/****************************************************************************************************/
/*! @fn         DTM_getDischgOutVolt(ADCA SOC1)
    @brief      フィルタ後の放電出力電圧を渡す
    @details    放電出力電圧の物理値を返す
    @par Refer  measureInfo
    @return     float32_t 放電出力電圧の物理値
*****************************************************************************************************/
float32_t DTM_getDischgOutVolt(void)
{
    return measureInfo[E_DTM_DCHG_OUT_VOLT].physicalValue;
}

/****************************************************************************************************/
/*! @fn         DTM_getDischgInVolt(ADCA SOC2)
    @brief      フィルタ後の放電入力電圧を渡す
    @details    放電入力電圧の物理値を返す
    @par Refer  measureInfo
    @return     float32_t 放電入力電圧の物理値
*****************************************************************************************************/
float32_t DTM_getDischgInVolt(void)
{
    return measureInfo[E_DTM_DCHG_IN_VOLT].physicalValue;
}

/* ADCB    */
/****************************************************************************************************/
/*! @fn         DTM_getIout(ADCB SOC0)
    @brief      フィルタ後の充電出力電圧を渡す
    @details    充電出力電圧の物理値を返す
    @par Refer  measureInfo
    @return     float32_t 充電出力電圧の物理値
*****************************************************************************************************/
float32_t DTM_getVout(void)
{
    return measureInfo[E_DTM_CHG_OUT_VOLT].physicalValue;
}

/****************************************************************************************************/
/*! @fn         DTM_getIout(ADCB SOC1)
    @brief      フィルタ後の充電出力電流を渡す
    @details    充電出力電流の物理値を返す
    @par Refer  measureInfo
    @return     float32_t 充電出力電流の物理値
*****************************************************************************************************/
float32_t DTM_getIout(void)
{
    return measureInfo[E_DTM_CHG_OUT_CURRENT].physicalValue;
}

/****************************************************************************************************/
/*! @fn         DTM_getBusVolt(ADCB SOC2)
    @brief      フィルタ後のバス電圧を渡す
    @details    バス電圧の物理値を返す
    @par Refer  measureInfo
    @return     float32_t バス電圧の物理値
*****************************************************************************************************/
float32_t DTM_getBusVolt(void)
{
    return measureInfo[E_DTM_BUS_VOLT].physicalValue;
}

/****************************************************************************************************/
/*! @fn         DTM_getBusInCur(ADCB SOC3)
    @brief      フィルタ後のバス入力電流を渡す
    @details    バス入力電流の物理値を返す
    @par Refer  measureInfo
    @return     float32_t バス入力電流の物理値
*****************************************************************************************************/
float32_t DTM_getBusInCur(void)
{
    return measureInfo[E_DTM_BUS_CURRENT].physicalValue;
}

/*  ADCC    */
/****************************************************************************************************/
/*! @fn         DTM_getIin1(ADCC SOC0)
    @brief      フィルタ後の放電入力1電流を渡す
    @details    放電入力1電流の物理値を返す
    @par Refer  measureInfo
    @return     float32_t 放電入力1電流の物理値
*****************************************************************************************************/
float32_t DTM_getIin1(void)
{
    return measureInfo[E_DTM_DCHG_IN_CURRENT1].physicalValue;
}

/****************************************************************************************************/
/*! @fn         DTM_getIin2(ADCC SOC1)
    @brief      放電入力2電流を取得する
    @details    放電入力2電流の物理値を返す
    @par Refer  measureInfo
    @return     float32_t 放電入力2電流の物理値
*****************************************************************************************************/
float32_t DTM_getIin2(void)
{
    return measureInfo[E_DTM_DCHG_IN_CURRENT2].physicalValue;
}

/****************************************************************************************************/
/*! @fn         DTM_getIin3(ADCC SOC2)
    @brief      放電入力3電流を取得する
    @details    放電入力3電流の物理値を返す
    @par Refer  measureInfo
    @return     float32_t 放電入力3電流の物理値
*****************************************************************************************************/
float32_t DTM_getIin3(void)
{
    return measureInfo[E_DTM_DCHG_IN_CURRENT3].physicalValue;
}

/***********************************************************************************************************************
 *!
 * @fn         DTM_GetBatteryVoltage(仮)
 * @brief      バッテリー電圧を取得する
 * @details
 * @par Refer
 * @par Modify
 * @return     lf32_volt_bat バッテリー電圧[V]
 **********************************************************************************************************************/
float DTM_GetBatteryVoltage(void)
{
    float lf32_volt_bat;

    lf32_volt_bat = 0.0F;

    return (lf32_volt_bat);
}
/*  Get関数 */
/******************************************************************************
 * ADCA INT1 データ状態取得
 ******************************************************************************/
 e_Dtm_DataStatus DTM_GetAdcaInt1DataStatus(void){
    return ge_adca_int1_data_status;
 }
/******************************************************************************
 * ADCB INT1 データ状態取得(充電)
 ******************************************************************************/
 e_Dtm_DataStatus DTM_GetAdcbInt1DataStatus(void){
    return ge_adcb_int1_data_status;
 }
/******************************************************************************
 * ADCB INT2 データ状態取得
 ******************************************************************************/
 e_Dtm_DataStatus DTM_GetAdcbInt2DataStatus(void){
    return ge_adcb_int2_data_status;
 }
/******************************************************************************
 * ADCC INT1 データ状態取得(放電)
 ******************************************************************************/
 e_Dtm_DataStatus DTM_GetAdccInt1DataStatus(void){
    return ge_adcc_int1_data_status;
 }
/******************************************************************************
 * ADCC INT2 データ状態取得(放電)
 ******************************************************************************/
 e_Dtm_DataStatus DTM_GetAdccInt2DataStatus(void){
    return ge_adcc_int2_data_status;
 }
/******************************************************************************
 * ADCC INT3 データ状態取得(放電)
 ******************************************************************************/
 e_Dtm_DataStatus DTM_GetAdccInt3DataStatus(void){
    return ge_adcc_int3_data_status;
 }
/*  Set関数 */
/******************************************************************************
 * ADCA INT1 データ状態設定
 ******************************************************************************/
void DTM_SetAdcaInt1DataStatus(e_Dtm_DataStatus le_status)
{
    ge_adca_int1_data_status = le_status;
}

/******************************************************************************
 * ADCB INT1 データ状態設定(充電)
 ******************************************************************************/
void DTM_SetAdcbInt1DataStatus(e_Dtm_DataStatus le_status)
{
    ge_adcb_int1_data_status = le_status;
}

/******************************************************************************
 * ADCB INT2 データ状態設定
 ******************************************************************************/
void DTM_SetAdcbInt2DataStatus(e_Dtm_DataStatus le_status)
{
    ge_adcb_int2_data_status = le_status;
}

/******************************************************************************
 * ADCC INT1 データ状態設定(放電)
 ******************************************************************************/
void DTM_SetAdccInt1DataStatus(e_Dtm_DataStatus le_status)
{
    ge_adcc_int1_data_status = le_status;
}

/******************************************************************************
 * ADCC INT1 データ状態設定(放電)
 ******************************************************************************/
void DTM_SetAdccInt2DataStatus(e_Dtm_DataStatus le_status)
{
    ge_adcc_int2_data_status = le_status;
}

/******************************************************************************
 * ADCC INT3 データ状態設定(放電)
 ******************************************************************************/
void DTM_SetAdccInt3DataStatus(e_Dtm_DataStatus le_status)
{
    ge_adcc_int3_data_status = le_status;
}
 /* EOF */

