/*
 * StatusManagement.c
 * State machine handling and status management.
 *  Created on: 2024/10/01
 *      Author: 7004009
 */

#include "device.h"
#include "StatusManagement.h"
#include "..\DCC\DcdcConverterController.h"
#include "..\ERM\ErrorManagement.h"
/*  static変数定義    */
static e_Stm_State gu16_stm_state = E_STM_POWER_OFF;        /*  現在システム状態    */
/******************************************************************************
 * プロトタイプ宣言
 *****************************************************************************/
static uint16_t Stm_IsStartCommandReceived(void);
static uint16_t Stm_IsStopCommandReceived(void);
static uint16_t Stm_IsFaultDetected(void);
static uint16_t Stm_IsFaultCleared(void);
static void Stm_InitStatus(void);

/******************************************************************************
 * 関数定義
 *****************************************************************************/
/******************************************************************************
    @fn         STM_main
    @brief      システム状態管理を実行する
    @details    現在のSTM状態に応じた状態遷移判定を行い、
                STM状態およびDCC状態の遷移要求を実施する
    @par Refer  gu16_stm_state
    @par Modify gu16_stm_state
    @return     なし
 ******************************************************************************/
 void STM_main(void)
{
    /* 異常検出時は無条件で異常状態に遷移する（予約） */
    uint16_t lu16_PrechargeStart = 0;

    switch (gu16_stm_state)
    {
    /* -------------------- */
    case E_STM_POWER_OFF:                           /* システム停止状態 */
        /* システム起動 */
        /* 動作指令ON */
        if (Stm_IsStartCommandReceived() == true)
        {
            lu16_PrechargeStart = 1;
            gu16_stm_state = E_STM_STANDBY;
            Dcc_SetState(E_DCC_STATE_PRECHARGE);    /* DCC状態更新 */
            Dcc_SetPrechargeStart(lu16_PrechargeStart);
         }
        break;

    /* -------------------- */
    case E_STM_STANDBY:                                         /* 待機状態 */

        /* 動作指令OFF */
        if (Stm_IsStopCommandReceived() == true)
        {
            gu16_stm_state = E_STM_POWER_OFF;

            Dcc_SetState(E_DCC_STATE_STANDBY);      /* DCC状態更新 */
            Dcc_SetSubMode(E_DCC_SUBMODE_INIT);     /* DCCサブモード更新 */

            break;
        }

        /* プリチャージ完了 */
        /* DCC状態=READYおよびDCCサブモード=CAP_CHARGEはDcc_UpdateState()にて設定済み */
        if (Dcc_GetPrechargeCompleted() == true)
        {
            gu16_stm_state = E_STM_RUN;             /*  システム状態遷移    */
        }

        break;


    /* -------------------- */
    case E_STM_RUN:                         /* 動作中状態 */

        /* 異常検出（予約） */
        
        if (Stm_IsFaultDetected())
        {
            gu16_stm_state = E_STM_FAULT;

            //Dcc_SetState(E_DCC_STATE_STANDBY);
            //Dcc_SetSubMode(E_DCC_SUBMODE_INIT);
            break;
        }
        

        /* 動作指令OFF */
        if (Stm_IsStopCommandReceived() == true)
        {
            gu16_stm_state = E_STM_POWER_OFF;

            Dcc_SetState(E_DCC_STATE_STANDBY);              /* DCC状態更新          */
            Dcc_SetSubMode(E_DCC_SUBMODE_INIT);             /* DCCサブモード更新    */
        }
        break;

    /* -------------------- */
    case E_STM_FAULT:                       /* 異常状態（予約） */

        /* 異常解除（未定） */
        /* ゲートイネーブルを閉じたのち、全PWM出力を停止する */
        DCC_StopAllPwmOutput();

        if (Stm_IsFaultCleared())
        {
            gu16_stm_state = E_STM_STANDBY;

            Dcc_SetState(E_DCC_STATE_STANDBY);
            Dcc_SetSubMode(E_DCC_SUBMODE_INIT);
        }
        
        break;

    /* -------------------- */
    default:
        /* フォールバック */
        gu16_stm_state = E_STM_POWER_OFF;
        break;
    }
}
/******************************************************************************
    @fn         STM_init
    @brief      STM初期化処理
    @details    STM管理情報およびDCC状態を初期化する
    @par Refer  なし
    @par Modify gu16_stm_state
    @return     なし
 ******************************************************************************/
void STM_init()
{
    /* STM管理情報初期化 */
    Stm_InitStatus();

    /* STM状態初期化 */
    gu16_stm_state = E_STM_POWER_OFF;

    /* DCC状態初期化 */
    Dcc_SetState(E_DCC_STATE_STANDBY);

    /* DCCサブモード初期化 */
    Dcc_SetSubMode(E_DCC_SUBMODE_INIT);

    /* プリチャージ開始要求クリア */
    Dcc_SetPrechargeStart(false);

    /* プリチャージ完了状態クリア */
    Dcc_SetPrechargeCompleted(false); 
}



/******************************************************************************
 * static 関数
 *****************************************************************************/
/*!
    @fn         Stm_InitStatus
    @brief      STM管理情報を初期化する
    @details    初期化内容は今後実装する
    @par Refer  なし
    @par Modify STM管理情報
    @return     なし
 */
static void Stm_InitStatus(void)
{
    /* TODO: STM管理情報初期化処理 */
}

/******************************************************************************
 * Set/Get関数
 *****************************************************************************/
e_Stm_State STM_getStat(){
   return gu16_stm_state;
}

/******************************************************************************
    @fn         Stm_IsStartCommandReceived
    @brief      動作開始指令を確認する
    @details    入力元仕様確定後に動作開始指令の受信判定処理を実装する
    @par Refer  未定
    @par Modify なし
    @return     u16_result true:動作開始指令受信 / false:未受信
 ******************************************************************************/
static uint16_t Stm_IsStartCommandReceived(void)
{
    /*debug*/
    uint16_t lu16_result = true;

    /* TODO:
     * 動作開始指令入力元未定
     * 仕様確定後にエッジ判定処理を実装する
     */

    return lu16_result;
}

/******************************************************************************
    @fn         Stm_IsStopCommandReceived
    @brief      動作停止指令を確認する
    @details    入力元仕様確定後に動作停止指令の受信判定処理を実装する
    @par Refer  未定
    @par Modify なし
    @return     u16_result true:動作停止指令受信 / false:未受信
 ******************************************************************************/
static uint16_t Stm_IsStopCommandReceived(void)
{
    uint16_t lu16_result = false;

    /* TODO:
     * 動作停止指令入力元未定
     * 仕様確定後にエッジ判定処理を実装する
     */

    return lu16_result;
}

/******************************************************************************
    @fn         Stm_IsFaultDetected
    @brief      異常発生を確認する
    @details    ERRcode（ErrorManagement.cで確定した異常フラグ）が
                いずれか1ビットでも立っている場合に異常発生と判定する
    @par Refer  ERRcode
    @par Modify なし
    @return     u16_result true:異常発生 / false:異常なし
 ******************************************************************************/
static uint16_t Stm_IsFaultDetected(void)
{
    uint16_t lu16_result = false;

    if (ERRcode.all != 0)
    {
        lu16_result = true;
    }

    return lu16_result;
}

/******************************************************************************
    @fn         Stm_IsFaultCleared
    @brief      異常解除を確認する
    @details    ERRcode（ErrorManagement.cで確定した異常フラグ）の
                全ビットが0（異常なし）の場合に異常解除と判定する
    @par Refer  ERRcode
    @par Modify なし
    @return     u16_result true:異常解除 / false:異常継続
 ******************************************************************************/
static uint16_t Stm_IsFaultCleared(void)
{
    uint16_t lu16_result = false;

    if (ERRcode.all == 0)
    {
        lu16_result = true;
    }

    return lu16_result;
}