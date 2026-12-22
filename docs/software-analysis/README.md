# HV DC-DC コンバータ ソフトウェア設計書（既存ソースコード解析）

## 目次

1. [本資料の目的と位置づけ](#1-本資料の目的と位置づけ)
2. [対象プロジェクト概要](#2-対象プロジェクト概要)
3. [資料一覧](#3-資料一覧)
4. [図一覧](#4-図一覧)
5. [資料を読む推奨順序](#5-資料を読む推奨順序)
6. [記載上の表記ルール](#6-記載上の表記ルール)

---

## 1. 本資料の目的と位置づけ

本資料群は、既存プロジェクト `hvdcdc_pocProto_cvSpsCcDabBallaceManEps_ver3` のソースコードおよび設定ファイルから、ソフトウェアの構造・機能・制御仕様・ハードウェアとの関係を復元・整理したソフトウェア設計書である。

本リポジトリ内には設計書・仕様書ファイル（Markdown/PDF/Excel等）が存在しないため、**実際のソースコード・SysConfig設定・生成コードのみを根拠**として解析を行っている。推測による補完は行わず、実装から確認できない仕様や矛盾点については [90_不明点・仕様不整合.md](./90_不明点・仕様不整合.md) に集約している。

---

## 2. 対象プロジェクト概要

| 項目 | 内容 | 根拠 |
| --- | --- | --- |
| プロジェクト名 | `hvdcdc_pocProto_cvSpsCcDabBallaceManEps_ver3` | `.project` |
| 対象MCU | Texas Instruments `TMS320F29H850TU9`（F29H85xファミリ、C29x CPU1、144ピン `144RFS` パッケージ） | `hvdcdc.syscfg`, `targetConfigs/F29H850TU9.ccxml` |
| 使用SDK / ツール | `MCU_SDK_F29H85x@26.00.00`、SysConfig `1.28.1+4785`、Code Composer Studio（CCS） | `hvdcdc.syscfg`, `.project` |
| システムクロック | `SYSCLK = 200 MHz`（外部20 MHz XTAL × PLL 40 / 分周）、`EPWMCLK = 200 MHz` | `RAM/syscfg/clocktree.h`, `hvdcdc.syscfg` |
| 現行動作の主機能 | 3並列インターリーブDAB（Dual Active Bridge）放電コンバータの原理試作（PoC）制御<br>・開始位相制御（ゼロクロス同期解除）<br>・バス電圧CV垂下制御＋差分形PI制御<br>・3並列DAB入力電流バランスCC制御（差分形PI＋平均除去）<br>・位相シフト合成・スルーレート制限・ePWM同期反映<br>・ハードウェア過電流（TripZone）保護およびソフトウェアAD時限監視 | `main.c`, `MID/DCC/DcdcConverterController.c`, `MID/DTM/DataManagement.c`, `MID/ERM/ErrorManagement.c` |
| 未有効化（コメントアウト）機能 | 状態管理（STM）＋本実装相当の充電（プリチャージ4ステップ / コンデンサ充電 / CC充電 / CV充電）・放電制御（DCC） | `main.c`, `MID/STM/StatusManagement.c`, `MID/DCC/DcdcConverterController.c` |

> **重要**：本プロジェクトは原理試作（PoC Proto）段階の実装であり、`main.c` において `STM_init()` / `STM_main()` / `DCC_init()` / `DCC_main()` はコメントアウトされている。本資料では**現行動作しているコード**と**コメントアウト／未使用のコード**を明確に区別して記載している。

---

## 3. 資料一覧

### 設計資料（01〜12）

| No. | ファイル | 主な記載内容 |
| --- | --- | --- |
| 01 | [01_ソフトウェア概要.md](./01_ソフトウェア概要.md) | ソフトウェアの役割、主要機能、動作環境・MCU・ビルド構成、外部回路・デバイスとの関係 |
| 02 | [02_ソフトウェアアーキテクチャ.md](./02_ソフトウェアアーキテクチャ.md) | モジュール構成、各モジュールの責務、依存関係、データフロー、ファイル一覧と役割 |
| 03 | [03_起動・初期化・実行シーケンス.md](./03_起動・初期化・実行シーケンス.md) | エントリーポイント、初期化順序、`Board_init()`、開始位相制御シーケンス、メインループ、停止処理 |
| 04 | [04_状態遷移設計.md](./04_状態遷移設計.md) | 現行PoC動作の状態遷移と、未有効化（コメントアウト）のSTM/DCC 2階層状態遷移 |
| 05 | [05_機能仕様.md](./05_機能仕様.md) | 各機能の目的・入出力・処理内容・実行条件・関連関数・パラメータ（現行有効機能および未有効化機能） |
| 06 | [06_制御処理・アルゴリズム.md](./06_制御処理・アルゴリズム.md) | バス電圧CV制御（垂下＋PI）、DAB電流バランスCC制御、位相シフト合成・2°スルーレート制限、ADフィルタ・物理値変換、未有効化制御アルゴリズム |
| 07 | [07_ペリフェラル・ハードウェア制御.md](./07_ペリフェラル・ハードウェア制御.md) | クロックツリー、ePWM 15ch設定・同期チェーン、ADC A/B/C 11 SOC設定、CPUTimer0、GPIO 12本、XBAR、DAC、XCLKOUT |
| 08 | [08_通信・外部インターフェース.md](./08_通信・外部インターフェース.md) | I2C/MCANの初期化設定と未実装状況、デバッグ変数による操作I/F、外部デジタルI/O信号 |
| 09 | [09_異常検出・保護処理.md](./09_異常検出・保護処理.md) | ハードウェアOCP→TZ即時遮断、ソフトウェアAD時限監視（有効／`#if 0`項目）、保護動作、復帰条件 |
| 10 | [10_タスク・割込み・周期処理.md](./10_タスク・割込み・周期処理.md) | 全割り込み一覧・優先度・発火周期・呼び出し関係、共有データ、排他制御の有無 |
| 11 | [11_主要データ・パラメータ.md](./11_主要データ・パラメータ.md) | 主要構造体・共用体・列挙体、グローバル／デバッグ変数、制御ゲイン・定数一覧 |
| 12 | [12_処理フローチャート.md](./12_処理フローチャート.md) | `main()` 初期化・`while(1)` メインループ、主要ミドル層関数（ERM/DCC/DTM）、全12種割り込みの詳細フローチャート |

### 設計本文とは別枠の資料（90番台）

| No. | ファイル | 主な記載内容 |
| --- | --- | --- |
| 90 | [90_不明点・仕様不整合.md](./90_不明点・仕様不整合.md) | 実装と設定・コメントの不整合（ADCB SOC逆転、ADCA EOC0発火等）、未確定仕様、バグ懸念事項 |
| 91 | [91_補足.md](./91_補足.md) | 実機評価の結果や解析後に判明した事項の追記先（放電PWMの歯抜けと初回起動時のパルス異常など） |

---

## 4. 図一覧

すべての図は `docs/software-analysis/figures/` 配下に draw.io 編集データ埋め込み済みの SVG 形式（`.drawio.svg`）で一元管理しており、各資料への埋め込み表示と draw.io での直接編集の両方に対応している。

| 図ファイル（`.drawio.svg`） | 参照先資料 | 概要 |
| --- | --- | --- |
| [figures/architecture.drawio.svg](./figures/architecture.drawio.svg) | [02_ソフトウェアアーキテクチャ.md](./02_ソフトウェアアーキテクチャ.md) | ソフトウェア階層・モジュール依存・外部HW接続概要 |
| [figures/startup-sequence.drawio.svg](./figures/startup-sequence.drawio.svg) | [03_起動・初期化・実行シーケンス.md](./03_起動・初期化・実行シーケンス.md) | リセットから初期化、開始位相制御、通常制御移行までのシーケンス |
| [figures/state-transition-poc.drawio.svg](./figures/state-transition-poc.drawio.svg) | [04_状態遷移設計.md](./04_状態遷移設計.md) | 現行PoC動作モードの状態遷移 |
| [figures/state-transition-stm-dcc.drawio.svg](./figures/state-transition-stm-dcc.drawio.svg) | [04_状態遷移設計.md](./04_状態遷移設計.md) | 未有効化（コメントアウト）STM/DCCの状態遷移 |
| [figures/control-block-diagram.drawio.svg](./figures/control-block-diagram.drawio.svg) | [06_制御処理・アルゴリズム.md](./06_制御処理・アルゴリズム.md) | バス電圧CV制御・3並列DAB電流バランスCC制御・位相シフト反映の制御ブロック図 |
| [figures/hw-trigger-protection.drawio.svg](./figures/hw-trigger-protection.drawio.svg) | [07_ペリフェラル・ハードウェア制御.md](./07_ペリフェラル・ハードウェア制御.md), [09_異常検出・保護処理.md](./09_異常検出・保護処理.md) | ePWM同期チェーン、ADC SOCトリガ、OCP→XBAR→TZ保護経路 |
| [figures/timing-normal-operation.drawio.svg](./figures/timing-normal-operation.drawio.svg) | [10_タスク・割込み・周期処理.md](./10_タスク・割込み・周期処理.md) | 定常運転時のePWM/CPUTimer0のこぎり波・ADC変換・各ISR・メインループのタイミングチャート |
| [figures/timing-startphase-cmpb.drawio.svg](./figures/timing-startphase-cmpb.drawio.svg) | [10_タスク・割込み・周期処理.md](./10_タスク・割込み・周期処理.md) | 起動時（開始位相制御）のCMPBコンペアマッチ割り込み・各DAB OST解除タイミングチャート |
| [figures/flowchart-main-loop.drawio.svg](./figures/flowchart-main-loop.drawio.svg) | [12_処理フローチャート.md](./12_処理フローチャート.md) | `main()` 初期化〜`while(1)` メインループ全体の処理フローチャート |
| [figures/flowchart-main-submodules.drawio.svg](./figures/flowchart-main-submodules.drawio.svg) | [12_処理フローチャート.md](./12_処理フローチャート.md) | メインループ呼出の主要ミドル層関数（`ERM_main`/`debug_on`/`debug_off`/`phaseshift_test`/`ALL_TZ_*`/`AD_get`）詳細フローチャート |
| [figures/flowchart-isr-adc-cv.drawio.svg](./figures/flowchart-isr-adc-cv.drawio.svg) | [12_処理フローチャート.md](./12_処理フローチャート.md) | `INT_myADCA_1_ISR` / `INT_myADCB_1_ISR` / `INT_myADCB_2_ISR`（バス電圧CV制御）＆ DTM共通処理フローチャート |
| [figures/flowchart-isr-adc-cc.drawio.svg](./figures/flowchart-isr-adc-cc.drawio.svg) | [12_処理フローチャート.md](./12_処理フローチャート.md) | `INT_myADCC_1_ISR` / `2` / `3`（3並列DAB電流バランスCC制御＋`set_pri_sec_Phase_DAB*`）フローチャート |
| [figures/flowchart-isr-timer-pwm-tz.drawio.svg](./figures/flowchart-isr-timer-pwm-tz.drawio.svg) | [12_処理フローチャート.md](./12_処理フローチャート.md) | `INT_myCPUTIMER0_ISR` / `INT_DisCHG_base_ISR`（`DCC_ISRPhaseShift`） / `DisCHG_TZ_ISR` フローチャート |
| [figures/flowchart-isr-startphase.drawio.svg](./figures/flowchart-isr-startphase.drawio.svg) | [12_処理フローチャート.md](./12_処理フローチャート.md) | 起動時開始位相制御（`DAB1/2/3_Leg1ZeroCrossISR` → `DAB_Leg1HandleZeroCrossISR` → `DAB_startphase_Release`）フローチャート |

---

## 5. 資料を読む推奨順序

新規参画エンジニアが効率よく全体像から詳細へ理解するための推奨読書順は以下の通り。

1. **[01_ソフトウェア概要.md](./01_ソフトウェア概要.md)** — システムと対象MCU、現行PoC動作と未有効化機能の全体像をつかむ。
2. **[02_ソフトウェアアーキテクチャ.md](./02_ソフトウェアアーキテクチャ.md)** — 4つのミドルウェア（DCC/DTM/ERM/STM）と `main.c`・SysConfig生成コードの役割分担を把握する。
3. **[03_起動・初期化・実行シーケンス.md](./03_起動・初期化・実行シーケンス.md)** と **[12_処理フローチャート.md](./12_処理フローチャート.md)** — 起動からPWM出力開始（開始位相制御）、メインループおよび全12割り込みの処理フローを追う。
4. **[04_状態遷移設計.md](./04_状態遷移設計.md)** — 現行PoCでの操作フラグ（`start_flag`, `debug_flag`, `ERRcode`等）による状態遷移と、将来のSTM/DCC構成を理解する。
5. **[06_制御処理・アルゴリズム.md](./06_制御処理・アルゴリズム.md)** と **[05_機能仕様.md](./05_機能仕様.md)** — CV垂下制御、DAB電流バランスCC制御、位相シフト合成の詳細を確認する。
6. **[07_ペリフェラル・ハードウェア制御.md](./07_ペリフェラル・ハードウェア制御.md)** と **[09_異常検出・保護処理.md](./09_異常検出・保護処理.md)** — ePWM 15ch・ADC 11ch・TripZone保護・GPIO割当を確認する。
7. **[10_タスク・割込み・周期処理.md](./10_タスク・割込み・周期処理.md)**・**[08_通信・外部インターフェース.md](./08_通信・外部インターフェース.md)**・**[11_主要データ・パラメータ.md](./11_主要データ・パラメータ.md)** — 割り込みタイミング、共有変数、パラメータ一覧を確認する。
8. **[90_不明点・仕様不整合.md](./90_不明点・仕様不整合.md)** — 開発・評価前に必ず確認すべき仕様不整合（ADCチャネル逆転や割り込みタイミング等）を把握する。

---

## 6. 記載上の表記ルール

本資料では、仕様の確度を以下のラベルで区別する。

- **【実装確認】**：ソースコードまたは `hvdcdc.syscfg` / 生成コードから直接確認できた事実。
- **【推定】**：変数名・コメント・回路用語（DAB, SPS, EPS, BBU等）から合理的に推定される意図・背景。確定仕様としては扱わない。
- **【未有効化／参考】**：コードとして存在するが、現行ビルドでは呼び出し元がコメントアウトまたは `#if 0` で無効化されている処理。
- **【不整合／不明】**：コメント・設定・実装間で矛盾がある箇所、またはソースコードから仕様を確定できない箇所。
