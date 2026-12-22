/*
 * StatusManagement.h
 * State machine handling and status management.
 *  Created on: 2024/10/01
 *      Author: 7004009
 */

#ifndef MID_STM_STATUSMANAGEMENT_H_
#define MID_STM_STATUSMANAGEMENT_H_

// enum
typedef enum{
    E_STM_POWER_OFF = 0,
    E_STM_STANDBY,
    E_STM_RUN, 
    E_STM_FAULT
}e_Stm_State;

typedef enum{
    adjCharge,  //充電調整
    perCharge,  //充電許可
    finCharge,  //充電終了
    staDischarge,  //放電開始
    perDischarge,  //放電許可
    adjDischargePassive, //調整Passive放電
    forceCommand,  //強制コマンド
    adjDischargeActive, //調整Active放電
    startSOH,   //SOH開始
    adjStandby, //調整待機
    notCharge,  //充電不可
    FWUpdate,   //FW更新
    staDischargePassive, //Passive放電開始
    staDischargePulse,   //Pulse放電開始
    finDischargePassive, //Passive放電終了
    finDischarge, //放電終了
    notDiscahrge, //放電不可
    forceDischargeCommand, //強制放電コマンド
    forceDetachCommand, //強制Detachコマンド
    forceCommandDisable, //強制コマンド解除
    notChargeINforceCharging, //強制充電中充電不可
    notDischargeINforceDischarging, //強制充電中充電不可
    finSOH, //SOH完了
    stopSOH, //SOH中止
    finOCV2 //OCV2完了
}order;

/******************************************************************************
 * プロトタイプ宣言
 *****************************************************************************/
void STM_init();
void STM_main();
e_Stm_State STM_getStat();

#endif /* MID_STM_STATUSMANAGEMENT_H_ */
