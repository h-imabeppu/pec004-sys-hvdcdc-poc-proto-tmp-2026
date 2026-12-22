/*
 * ErrorManagement.c
 * Error handling and Management.
 *  Created on: 2024/10/01
 *      Author: 7004009
 */

#include "device.h"
#include "ErrorManagement.h"
#include "..\DTM\DataManagement.h"
#include "board.h"

//variable
ERM_ERR_REG ERR;                      // 異常検知トリガー（一時ビット）※他モジュールからextern参照
ERM_ERR_REG ERRcode;                  // 確定した異常フラグ（保持用）※STM等の他モジュールからextern参照
ERM_TIMECOUNTER_T timecounter; // AD値異常判定用の時限カウンタ


//typedef struct {
//    const char* errName;        // ERR.bit.○○ の名称
//    ERM_ERRCODE errCode;        // エラーコード
//    uint16_t    escalationCount;// 昇格回数　※詳細未定（枠のみ）
//    uint16_t    counter;        // カウンタ　※詳細未定（枠のみ）
//    uint16_t    afterProcess;   // 異常後の処理　※詳細未定（枠のみ）
//} ERM_ERROR_TABLE_ITEM;

//static ERM_ERROR_TABLE_ITEM ermErrorTable[ERM_ERR_NUM] = {
    /* errName          errCode                  escalationCount  counter  afterProcess */
//    { "harderr",        ERM_ERR_TZ_OVERCURRENT,  0,               0,       0 },
//    { "temperr",        ERM_ERR_TEMP_ABNORMAL,   0,               0,       0 },
//    { "adovercurrent",  ERM_ERR_AD_OVERCURRENT,  0,               0,       0 },
//    { "adovervoltage",  ERM_ERR_AD_OVERVOLTAGE,  0,               0,       0 },
//};

volatile float32_t ERM_adDischgOutCur = 0.0F;
volatile float32_t ERM_adDischgOutVolt = 0.0F;
volatile float32_t ERM_adDischgInVolt = 0.0F;
volatile float32_t ERM_adChgOutVolt = 0.0F;
volatile float32_t ERM_adChgOutCur = 0.0F;
volatile float32_t ERM_adBusVolt = 0.0F;
volatile float32_t ERM_adBusInCur = 0.0F;
volatile float32_t ERM_adDischgInCur1 = 0.0F;
volatile float32_t ERM_adDischgInCur2 = 0.0F;
volatile float32_t ERM_adDischgInCur3 = 0.0F;

volatile float32_t debugval = 0.0F;

void ERM_init(){
    ERR.all = 0;
    ERRcode.all = 0;

    timecounter.i2ctemp       = 0;
    timecounter.dischgoutcur  = 0;
    timecounter.dischgoutvolt = 0;
    timecounter.dischginvolt  = 0;
    timecounter.chgoutvolt    = 0;
    timecounter.chgoutcur     = 0;
    timecounter.busvolt       = 0;
    timecounter.busincur      = 0;
    timecounter.dischgincur1  = 0;
    timecounter.dischgincur2  = 0;
    timecounter.dischgincur3  = 0;
}


void ERM_main(){
//---------------------------------------
    // 0.AD値取得部
    //   TODO: 各get関数は仮名称のため、実機の関数名に置き換えること
    //---------------------------------------
    ERM_adDischgOutCur  = DTM_getDischgOutCur();   // 放電出力電流
    ERM_adDischgOutVolt = DTM_getDischgOutVolt();  // 放電出力電圧
    ERM_adDischgInVolt  = DTM_getDischgInVolt();   // 放電入力電圧
    ERM_adChgOutVolt    = DTM_getVout();           // 充電出力電圧
    ERM_adChgOutCur     = DTM_getIout();           // 充電出力電流
    ERM_adBusVolt       = DTM_getBusVolt();        // バス電圧
    ERM_adBusInCur      = DTM_getBusInCur();       // バス入力電流
    ERM_adDischgInCur1  = DTM_getIin1();           // 放電入力電流１
    ERM_adDischgInCur2  = DTM_getIin2();           // 放電入力電流２
    ERM_adDischgInCur3  = DTM_getIin3();           // 放電入力電流３

    // I2C経由の温度センサ値（同一品を複数個、アドレス違いで搭載）
    // TODO: 各get関数は仮名称のため、実機の関数名に置き換えること
    // TODO: センサ搭載数が未定のため、暫定で2個分を記載
    int16_t i2cTemp1 = 0;//TMP_getTemp1();  // 温度センサ１（I2Cアドレス１）
    int16_t i2cTemp2 = 0;//TMP_getTemp2();  // 温度センサ２（I2Cアドレス２）

//---------------------------------------
    // 1.異常検知部
    //   異常ごとに個別の条件で判定を行う
    //   ※判定条件・閾値・時限は現段階で未決定のため仮値
    //---------------------------------------
    
    // I2Cによる温度異常（複数センサのいずれかが閾値超過した場合に異常とする）
    if(i2cTemp1 > 0/* 閾値　仮値 */ || i2cTemp2 > 0/* 閾値　仮値 */){
        if(timecounter.i2ctemp <= 0/* 時限　仮値 */){
            timecounter.i2ctemp++;
        }
    } else if(timecounter.i2ctemp > 0){
        timecounter.i2ctemp--;
    }
    if(timecounter.i2ctemp > 0/* 時限　仮値 */){
        ERR.bit.temperr = 1;
    }
    if(timecounter.i2ctemp == 0){
        ERRcode.bit.temperr = 0;
    }

    //---------------------------------------
    // 2.AD値による異常判定（閾値＋時限カウンタ）
    //   閾値・時限は現段階で未決定のため仮値0
    //   運転状態等による判定条件は仕様未定のため保留
    //---------------------------------------
    //ERM_adDischgOutVolt = debugval;

    #if 0
    // 放電出力電流
    if((ERM_adDischgOutCur < 0.0F) || (ERM_adDischgOutCur > 180.0F)){
        if(timecounter.dischgoutcur <= 100/* 時限　仮値 */){
            timecounter.dischgoutcur++;
        }
    } else if(timecounter.dischgoutcur > 0){
        timecounter.dischgoutcur--;
    }
    if(timecounter.dischgoutcur > 100/* 時限　仮値 */){
        ERR.bit.dischgoutcur = 1;
    }
    if(timecounter.dischgoutcur == 0){
        ERRcode.bit.dischgoutcur = 0;
    }
    #endif

   
    // 放電出力電圧
    if((ERM_adDischgOutVolt < 0.0F) || (ERM_adDischgOutVolt > 430.0F)){
        if(timecounter.dischgoutvolt <= 100/* 時限　仮値 */){
            timecounter.dischgoutvolt++;
        }
    } else if(timecounter.dischgoutvolt > 0){
        timecounter.dischgoutvolt--;
    }
    if(timecounter.dischgoutvolt > 100/* 時限　仮値 */){
        ERR.bit.dischgoutvolt = 1;
    }
    if(timecounter.dischgoutvolt == 0){
        ERRcode.bit.dischgoutvolt = 0;
    }

    #if 0

    // 放電入力電圧
    if((ERM_adDischgInVolt < 0.0F) || (ERM_adDischgInVolt > 330.0F)){
        if(timecounter.dischginvolt <= 100/* 時限　仮値 */){
            timecounter.dischginvolt++;
        }
    } else if(timecounter.dischginvolt > 0){
        timecounter.dischginvolt--;
    }
    if(timecounter.dischginvolt > 100/* 時限　仮値 */){
        ERR.bit.dischginvolt = 1;
    }
    if(timecounter.dischginvolt == 0){
        ERRcode.bit.dischginvolt = 0;
    }

    // 充電出力電圧
    if((ERM_adChgOutVolt < 170.0F) || (ERM_adChgOutVolt > 330.0F)){
        if(timecounter.chgoutvolt <= 100/* 時限　仮値 */){
            timecounter.chgoutvolt++;
        }
    } else if(timecounter.chgoutvolt > 0){
        timecounter.chgoutvolt--;
    }
    if(timecounter.chgoutvolt > 100/* 時限　仮値 */){
        ERR.bit.chgoutvolt = 1;
    }
    if(timecounter.chgoutvolt == 0){
        ERRcode.bit.chgoutvolt = 0;
    }

    // 充電出力電流
    if((ERM_adChgOutCur < 0.0F) || (ERM_adChgOutCur > 2.0F)){
        if(timecounter.chgoutcur <= 100/* 時限　仮値 */){
            timecounter.chgoutcur++;
        }
    } else if(timecounter.chgoutcur > 0){
        timecounter.chgoutcur--;
    }
    if(timecounter.chgoutcur > 100/* 時限　仮値 */){
        ERR.bit.chgoutcur = 1;
    }
    if(timecounter.chgoutcur == 0){
        ERRcode.bit.chgoutcur = 0;
    }

    // バス電圧
    if((ERM_adBusVolt < 350.0F) || (ERM_adBusVolt > 430.0F)){
        if(timecounter.busvolt <= 100/* 時限　仮値 */){
            timecounter.busvolt++;
        }
    } else if(timecounter.busvolt > 0){
        timecounter.busvolt--;
    }
    if(timecounter.busvolt > 100/* 時限　仮値 */){
        ERR.bit.busvolt = 1;
    }
    if(timecounter.busvolt == 0){
        ERRcode.bit.busvolt = 0;
    }

    // バス入力電流
    if((ERM_adBusInCur < 0.0F) || (ERM_adBusInCur > 2.0F)){
        if(timecounter.busincur <= 100/* 時限　仮値 */){
            timecounter.busincur++;
        }
    } else if(timecounter.busincur > 0){
        timecounter.busincur--;
    }
    if(timecounter.busincur > 100/* 時限　仮値 */){
        ERR.bit.busincur = 1;
    }
    if(timecounter.busincur == 0){
        ERRcode.bit.busincur = 0;
    }

    // 放電入力電流１
    if((ERM_adDischgInCur1 < -180.0F) || (ERM_adDischgInCur1 > 180.0F)){
        if(timecounter.dischgincur1 <= 100/* 時限　仮値 */){
            timecounter.dischgincur1++;
        }
    } else if(timecounter.dischgincur1 > 0){
        timecounter.dischgincur1--;
    }
    if(timecounter.dischgincur1 > 100/* 時限　仮値 */){
        ERR.bit.dischgincur1 = 1;
    }
    if(timecounter.dischgincur1 == 0){
        ERRcode.bit.dischgincur1 = 0;
    }

    // 放電入力電流２
    if((ERM_adDischgInCur2 < -180.0F) || (ERM_adDischgInCur2 > 180.0F)){
        if(timecounter.dischgincur2 <= 100/* 時限　仮値 */){
            timecounter.dischgincur2++;
        }
    } else if(timecounter.dischgincur2 > 0){
        timecounter.dischgincur2--;
    }
    if(timecounter.dischgincur2 > 100/* 時限　仮値 */){
        ERR.bit.dischgincur2 = 1;
    }
    if(timecounter.dischgincur2 == 0){
        ERRcode.bit.dischgincur2 = 0;
    }

    // 放電入力電流３
    if((ERM_adDischgInCur3 < -180.0F) || (ERM_adDischgInCur3 > 180.0F)){
        if(timecounter.dischgincur3 <= 100/* 時限　仮値 */){
            timecounter.dischgincur3++;
        }
    } else if(timecounter.dischgincur3 > 0){
        timecounter.dischgincur3--;
    }
    if(timecounter.dischgincur3 > 100/* 時限　仮値 */){
        ERR.bit.dischgincur3 = 1;
    }
    if(timecounter.dischgincur3 == 0){
        ERRcode.bit.dischgincur3 = 0;
    }
    #endif

    ERM_setError();
}

void ERM_setError(){
    // それぞれのERR.bit.○○を確認し、対応するエラーコードを
    // 確定（flgHardErrorにセット）させたらERR側のビットをクリアする

    if(ERR.bit.harderr == 1){
        ERRcode.bit.harderr = 1;
        ERR.bit.harderr = 0;
        
    }

    if(ERR.bit.temperr == 1){
        ERRcode.bit.temperr = 1;
        ERR.bit.temperr = 0;
    }

    if(ERR.bit.dischgoutcur == 1){
        ERRcode.bit.dischgoutcur = 1;
        ERR.bit.dischgoutcur = 0;
    }

    if(ERR.bit.dischgoutvolt == 1){
        ERRcode.bit.dischgoutvolt = 1;
        ERR.bit.dischgoutvolt = 0;
    }

    if(ERR.bit.dischginvolt == 1){
        ERRcode.bit.dischginvolt = 1;
        ERR.bit.dischginvolt = 0;
    }

    if(ERR.bit.chgoutvolt == 1){
        ERRcode.bit.chgoutvolt = 1;
        ERR.bit.chgoutvolt = 0;
    }

    if(ERR.bit.chgoutcur == 1){
        ERRcode.bit.chgoutcur = 1;
        ERR.bit.chgoutcur = 0;
    }

    if(ERR.bit.busvolt == 1){
        ERRcode.bit.busvolt = 1;
        ERR.bit.busvolt = 0;
    }

    if(ERR.bit.busincur == 1){
        ERRcode.bit.busincur = 1;
        ERR.bit.busincur = 0;
    }

    if(ERR.bit.dischgincur1 == 1){
        ERRcode.bit.dischgincur1 = 1;
        ERR.bit.dischgincur1 = 0;
    }

    if(ERR.bit.dischgincur2 == 1){
        ERRcode.bit.dischgincur2 = 1;
        ERR.bit.dischgincur2 = 0;
    }

    if(ERR.bit.dischgincur3 == 1){
        ERRcode.bit.dischgincur3 = 1;
        ERR.bit.dischgincur3 = 0;
    }
}

//uint16_t ERM_getError(){
//    return flgHardError;
//}
