/*
 * ErrorManagement.h
 * Error handling and Management.
 *  Created on: 2024/10/01
 *      Author: 7004009
 */
#ifndef MID_ERM_ERRORMANAGEMENT_H_
#define MID_ERM_ERRORMANAGEMENT_H_

#include "device.h"

//prototype
void ERM_init();
void ERM_main();
void ERM_setError();
//uint16_t ERM_getError();

/*====================================================================
 * エラー名定義
 *====================================================================*/
typedef enum
{
    NONE                    , /* 異常なし                                   */
    TZ_OVERCURRENT          , /* 例）過電流保護（TZ検知、即座停止）         */
    TEMP_ABNORMAL           , /* 温度異常（I2C検知、複数センサ、時限判定）  */
    AD_DISCHGOUTCUR_OVER    , /* 放電出力電流異常（AD値、時限判定）         */
    AD_DISCHGOUTVOLT_OVER   , /* 放電出力電圧異常（AD値、時限判定）         */
    AD_DISCHGINVOLT_OVER    , /* 放電入力電圧異常（AD値、時限判定）         */
    AD_CHGOUTVOLT_OVER      , /* 充電出力電圧異常（AD値、時限判定）         */
    AD_CHGOUTCUR_OVER       , /* 充電出力電流異常（AD値、時限判定）         */
    AD_BUSVOLT_OVER         , /* バス電圧異常（AD値、時限判定）             */
    AD_BUSINCUR_OVER        , /* バス入力電流異常（AD値、時限判定）         */
    AD_DISCHGINCUR1_OVER    , /* 放電入力電流１異常（AD値、時限判定）       */
    AD_DISCHGINCUR2_OVER    , /* 放電入力電流２異常（AD値、時限判定）       */
    AD_DISCHGINCUR3_OVER    , /* 放電入力電流３異常（AD値、時限判定）       */
    /* TODO: 対象エラー確定後、必要なエラー種別をここに追加する */
    ERM_ERR_NUM
} ErrorFlag_t;

//====================================================
// 異常検知トリガー用ビットフィールド
//====================================================
typedef struct {
    uint16_t harderr        :1;  // TZ(TripZone)によるハード過電流
    uint16_t temperr        :1;  // I2Cによる温度異常
    uint16_t dischgoutcur   :1;  // 放電出力電流異常（AD値、時限判定）
    uint16_t dischgoutvolt  :1;  // 放電出力電圧異常（AD値、時限判定）
    uint16_t dischginvolt   :1;  // 放電入力電圧異常（AD値、時限判定）
    uint16_t chgoutvolt     :1;  // 充電出力電圧異常（AD値、時限判定）
    uint16_t chgoutcur      :1;  // 充電出力電流異常（AD値、時限判定）
    uint16_t busvolt        :1;  // バス電圧異常（AD値、時限判定）
    uint16_t busincur       :1;  // バス入力電流異常（AD値、時限判定）

    uint16_t dischgincur1   :1;  // 放電入力電流１異常（AD値、時限判定）
    uint16_t dischgincur2   :1;  // 放電入力電流２異常（AD値、時限判定）
    uint16_t dischgincur3   :1;  // 放電入力電流３異常（AD値、時限判定）
    uint16_t rsvd           :4;
} ERM_ERR_BITS;

typedef union {
    uint16_t     all;
    ERM_ERR_BITS bit;
} ERM_ERR_REG;

extern ERM_ERR_REG ERR;         // 異常検知トリガー（一時ビット）。実体はErrorManagement.cで定義
extern ERM_ERR_REG ERRcode;     // 確定した異常フラグ（保持用）。実体はErrorManagement.cで定義

//====================================================
// AD値異常判定用タイムカウンタ（時限判定のカウンタのみ保持）
//====================================================
typedef struct {
    uint16_t i2ctemp;        // I2C温度異常（複数センサ共通）
    uint16_t dischgoutcur;   // 放電出力電流
    uint16_t dischgoutvolt;  // 放電出力電圧
    uint16_t dischginvolt;   // 放電入力電圧
    uint16_t chgoutvolt;     // 充電出力電圧
    uint16_t chgoutcur;      // 充電出力電流
    uint16_t busvolt;        // バス電圧
    uint16_t busincur;       // バス入力電流
    uint16_t dischgincur1;   // 放電入力電流１
    uint16_t dischgincur2;   // 放電入力電流２
    uint16_t dischgincur3;   // 放電入力電流３
} ERM_TIMECOUNTER_T;

#endif /* MID_ERM_ERRORMANAGEMENT_H_ */