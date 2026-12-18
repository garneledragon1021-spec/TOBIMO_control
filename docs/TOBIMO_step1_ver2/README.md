# TOBIMO_step1_ver2

提供された `TOBIMO_step1_ver1.zip` のSTM32G474RE用CubeIDEプロジェクトをベースに、左右の実機構成を統合した単体試験版です。

## CubeIDE / CubeMX

CubeIDEで **File → Import → General → Existing Projects into Workspace** を選び、[TOBIMO_step1_ver2](../../TOBIMO_step1_ver2) をインポートします。CubeMXでは同じフォルダの `TOBIMO_step1_ver2.ioc` を編集できます。周辺機器ごとのC/Hファイル生成とKeep User Codeは有効です。制御本体は `app.c`、`board.c`、`bench.c`、`el05.c`、`encoder_speed.c`、`as5601.c` に配置してあります。

| 設定 | 値 |
|---|---|
| SYSCLK / APB1 / APB2 | 170 MHz、HSI 16 MHz + PLL、M=4、N=85、R=2 |
| シリアルコンソール | LPUART1、PA2 TX / PA3 RX、115200 bps、8N1 |
| FDCAN1 | Classic CAN、1 Mbps、拡張29ビットID、Prescaler=5、Seg1=27、Seg2=6、SJW=6、自動再送有効 |
| I²C1 | ZIPのタイミング値 0x40B285C2、PB8 SCL / PB9 SDA |
| サーボPWM | TIM1、PSC=169、ARR=19999、50 Hz |
| ECエンコーダ | 左TIM2（32ビット）、右TIM4（16ビット）、A/B相 |
| エンコーダ読み取り割込み | 左TIM6、右TIM7、各1 ms（PSC=16999、ARR=9） |

`fdcan.c` で動作確認されていたCAN設定を `.ioc` にも反映しました。CAN通信の速度計算は170 MHz ÷ 5 ÷ (1+27+6) = 1 Mbpsです。

## 実機の構成と信号

| 機器 | 左 | 右 |
|---|---|---|
| maxon EC + DEC Module 50/5 | DAC1 PA4、Direction PB0、Enable PB2 | DAC2 PA6、Direction PB1、Enable PB10 |
| AS5601（A/B相） | PA0 A / PA1 B、TIM2 | PB6 A / PB7 B、TIM4 |
| AS5601設定用I²C | 共通 PB8 SCL / PB9 SDA | 同じI²C1 |
| 脚QDD（EL05） | FDCAN1 PA12 TX / PA11 RX | 共通CANバス、別のCAN ID |
| 股関節サーボ | TIM1_CH1 PA8 | TIM1_CH2 PA9 |
| IMU（LSM9DS1） | I²C1に1台 | 共用 |
| 試験許可スイッチ | PC0 | 共用 |

AS5601は2台とも同じI²Cアドレス0x36です。起動時にABNレジスタ0x09へ0x08を一度書き込んで両台の設定を合わせます。ACKは共通バスの返答であり、2台それぞれの書き込み成功を示すものではありません。左右の角度変化はそれぞれのTIM2/TIM4のA/B相で計数し、TIM6/TIM7の1 ms割込みで独立してサンプリングします。20 ms以上の実測時間窓から符号付きRPMを計算し、メイン処理では割込みと競合しないスナップショットを参照します。 [AS5601データシート](https://www.infineon.com/assets/row/public/documents/30/49/infineon-as5601-datasheet-en.pdf#page=17)

## ID、エンコーダ、試験値の設定

[Core/Inc/robot_config.h](../../TOBIMO_step1_ver2/Core/Inc/robot_config.h) に左右別の設定を集約しています。`QDD_LEFT_CAN_ID`、`QDD_RIGHT_CAN_ID` を実機のIDに合わせて記入して再ビルドします。左の初期値は `0x06`、右の初期値は `0x00`（未設定）、ホストIDは `0xFD` です。ZIPでの単体試験に使われたモーターIDは `0x06` でした。左右の同一IDやホストIDとの競合はコンパイル時に検出します。

`MAXON_LEFT_ENCODER_CPR` / `MAXON_RIGHT_ENCODER_CPR` はABN=0x08の2048カウント/回転を初期値としています。実機で1回転のカウント数を左右別に確認してください。`CPR L 2048` のようにUART経由でも変更できます。

QDDの試験はCSP位置モード（run_mode=5）です。[main.c](../../TOBIMO_step1_ver2/Core/Src/main.c) の RobStride_SetCSPJog で、モーターID、1回の移動幅（0.03 rad）、速度上限（0.50 rad/s）、電流上限（1.00 A）を左右別に登録します。起動時にQDDは駆動しません。CANタイムアウトは100 msです。 [EL05取扱説明書](https://files.seeedstudio.com/products/RobStride/Product%20Literature/EL05/EL05User%20Manual251112.pdf) · [RobStrideパラメータ定義](https://github.com/RobStride/Python_Sample/blob/main/robstride_dynamics/protocol.py)

## UARTコマンド

Tera TermでLPUART1の仮想COMポートを115200 bps・8N1で開きます。

| 指令 | 動作 |
|---|---|
| `STATUS` | 左右のカウント、RPM、QDD ID・CSPモード・速度上限・電流上限の確認、CANタイムアウト、AS5601共通書き込み結果、IMU |
| `QCFG L` / `QCFG R` | PC0を押した状態で対象QDDの停止、CSPモード、電流上限、通信タイムアウト、速度上限を書き込む |
| `ARM` | PC0を押している間、5秒以内の1回の試験指令を許可 |
| `WL+` / `WL-`、`WR+` / `WR-` | maxon ECの車輪電圧指令を最大150 ms出す |
| `SL+` / `SL-`、`SR+` / `SR-` | サーボの1500 µs（90°相当）を最大200 msだけ2500 / 500 µsへ変更する |
| `QL+` / `QL-`、`QR+` / `QR-` | QDD設定の読み戻しが成功した側に、現在位置から正負の移動幅を加えた目標位置を指令する（開始処理を含め最大120 ms） |
| `STOP` / Esc | 車輪Enableを下げる。サーボは1500 µsに戻る。駆動中のQDDは保留位置フレームを取り消し、停止フレームを送る |

QDDの使用時は先に該当する `QCFG` を実行し、`STATUS` の左右の `QDD_OK` が対象側で1になったことを確認します。PC0を押したままARMを入力し、5秒以内にQL+などの試験指令を送ります。現在位置（0x7019）を読み取って目標位置（0x7016）に設定し、Enableへの応答を確認後、速度上限（0x7017）を再設定して一定の目標位置を送ります。STATUSのQDD_LASTで直近の処理結果を確認できます。サーボとmaxon ECはQDDのCAN ID設定とは独立して試験できます。サーボは通常の待機時にも左右とも50 Hz、1500 µsを出力します。

サーボの試験パルス幅は提供ZIPの振幅1000 µsを採用しました。これはFT5325Mの仕様上の信号範囲の両端に相当します。関節の可動域に応じて `SERVO_JOG_OFFSET_US` を調整できます。 [FT5325M仕様書](https://akizukidenshi.com/goodsaffix/ft5325m_20250613.pdf#page=8)

配線や試験台の電源確認については[ver1の配線説明](../TOBIMO_step1_ver1/README.md)も参照してください。ver2ではシリアルのペリフェラルとクロックは上記の設定を使用します。

## 成果物

- [CubeIDEプロジェクト](../../TOBIMO_step1_ver2)
- [STM32CubeProgrammer用バイナリ](../../firmware/TOBIMO_step1_ver2.bin)
- [模擬ボードとホストテスト](../../tests/TOBIMO_step1_ver2)

Arm GNU ToolchainでのDebug・ReleaseとRAMリンク、ホストテストで確認しています。提供ZIPの単体動作確認はユーザーの実測結果です。ver2統合後の実機試験とCubeMXでの再生成は未実施です。
