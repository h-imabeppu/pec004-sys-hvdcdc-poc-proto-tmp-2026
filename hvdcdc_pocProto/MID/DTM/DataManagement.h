/*
 * DataManagement.h
 * Measurement and communication data management.
 *  Created on: 2024/10/01
 *      Author: 7004009
 */
#ifndef MID_DATAMANAGEMENT_H_
#define MID_DATAMANAGEMENT_H_

/*  AD割り付け  */
typedef enum
{
    /* ADC_B */
    E_DTM_CHG_OUT_VOLT,         /* ADC_B SOC0 : 充電出力電圧 */
    E_DTM_CHG_OUT_CURRENT,      /* ADC_B SOC1 : 充電出力電流 */
    E_DTM_BUS_CURRENT,          /* ADC_B SOC2 : バス入力電流 */
    E_DTM_BUS_VOLT,             /* ADC_B SOC3 : バス電圧 */

    /* ADC_A */
    E_DTM_DCHG_OUT_CURRENT,     /* ADC_A SOC0 : 放電出力電流 */
    E_DTM_DCHG_OUT_VOLT,        /* ADC_A SOC1 : 放電出力電圧 */
    E_DTM_DCHG_IN_VOLT,         /* ADC_A SOC2 : 放電入力電圧 */

    /* ADC_C */
    E_DTM_DCHG_IN_CURRENT1,     /* ADC_C SOC0 : 放電入力1電流 */
    E_DTM_DCHG_IN_CURRENT2,     /* ADC_C SOC1 : 放電入力2電流 */
    E_DTM_DCHG_IN_CURRENT3,     /* ADC_C SOC2 : 放電入力3電流 */

    E_DTM_MEASURE_SIZE
} e_Dtm_Measure;

/*  データ更新状態  */
typedef enum
{
    E_DTM_DATA_STATUS_EMPTY = 0,    /* 未受信 */
    E_DTM_DATA_STATUS_READY,        /* 受信済み */
    E_DTM_DATA_STATUS_BUSY          /* 使用中 */
} e_Dtm_DataStatus;

extern volatile uint32_t gu32_chrgeAccSum_count;                /* 充電累積カウンタ */

/*  プロトタイプ  */
void DTM_main();
void DTM_init();

extern void DTM_adcaDataUpdate(void);
extern void DTM_adcaDataPhysicalConversion(void);

extern void DTM_adcb1DataUpdate(void);
extern void DTM_adcb1DataPhysicalConversion(void);

extern void DTM_adcb2DataUpdate(void);
extern void DTM_adcb2DataPhysicalConversion(void);

extern void DTM_adcc1DataUpdate(void);
extern void DTM_adcc1DataPhysicalConversion(void);

extern void DTM_adcc2DataUpdate(void);
extern void DTM_adcc2DataPhysicalConversion(void);

extern void DTM_adcc3DataUpdate(void);
extern void DTM_adcc3DataPhysicalConversion(void);

/*  ADCA   */
extern float32_t DTM_getDischgOutCur(void);
extern float32_t DTM_getDischgOutVolt(void);
extern float32_t DTM_getDischgInVolt(void);

/*  ADCB    */
extern float32_t DTM_getVout(void);
extern float32_t DTM_getIout(void);
extern float32_t DTM_getBusVolt(void);
extern float32_t DTM_getBusInCur(void);
/*  ADCC    */
extern float32_t DTM_getIin1(void);
extern float32_t DTM_getIin2(void);
extern float32_t DTM_getIin3(void);

extern e_Dtm_DataStatus DTM_GetAdcaInt1DataStatus(void);
extern e_Dtm_DataStatus DTM_GetAdcbInt1DataStatus(void);
extern e_Dtm_DataStatus DTM_GetAdcbInt2DataStatus(void);
extern e_Dtm_DataStatus DTM_GetAdccInt1DataStatus(void);
extern e_Dtm_DataStatus DTM_GetAdccInt2DataStatus(void);
extern e_Dtm_DataStatus DTM_GetAdccInt3DataStatus(void);

extern void DTM_SetAdcaInt1DataStatus(e_Dtm_DataStatus le_status);
extern void DTM_SetAdcbInt1DataStatus(e_Dtm_DataStatus le_status);
extern void DTM_SetAdcbInt2DataStatus(e_Dtm_DataStatus le_status);
extern void DTM_SetAdccInt1DataStatus(e_Dtm_DataStatus le_status);
extern void DTM_SetAdccInt2DataStatus(e_Dtm_DataStatus le_status);
extern void DTM_SetAdccInt3DataStatus(e_Dtm_DataStatus le_status);

/*  仮定義  （使用未定）*/
extern float32_t DTM_GetBatteryVoltage(void);
#endif /* MID_DATAMANAGEMENT_H_ */
