# TOBIMO_step2_ver1

Step1 ver2の実機構成と単体試験に、LSM9DS1の相補フィルタ・姿勢推定を追加した独立のSTM32G474RE用CubeIDEプロジェクトです。Step1 ver2のプロジェクトは[こちら](../TOBIMO_step1_ver2/README.md)です。

## CubeIDE / CubeMX

CubeIDEで **File → Import → General → Existing Projects into Workspace** を選び、[TOBIMO_step2_ver1](../../TOBIMO_step2_ver1) をインポートします。CubeMXでは同じフォルダの `TOBIMO_step2_ver1.ioc` を編集できます。周辺機器ごとのC/Hファイル生成とKeep User Codeは有効です。制御本体は `app.c`、`board.c`、`bench.c`、`el05.c`、`encoder_speed.c`、`as5601.c`、`imu_attitude.c` に配置してあります。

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

[Core/Inc/robot_config.h](../../TOBIMO_step2_ver1/Core/Inc/robot_config.h) に左右別の設定を集約しています。`QDD_LEFT_CAN_ID`、`QDD_RIGHT_CAN_ID` を実機のIDに合わせて記入して再ビルドします。左の初期値は `0x06`、右の初期値は `0x00`（未設定）、ホストIDは `0xFD` です。ZIPでの単体試験に使われたモーターIDは `0x06` でした。左右の同一IDやホストIDとの競合はコンパイル時に検出します。

`MAXON_LEFT_ENCODER_CPR` / `MAXON_RIGHT_ENCODER_CPR` はABN=0x08の2048カウント/回転を初期値としています。実機で1回転のカウント数を左右別に確認してください。`CPR L 2048` のようにUART経由でも変更できます。

QDDの試験はCSP位置モード（run_mode=5）です。[main.c](../../TOBIMO_step2_ver1/Core/Src/main.c) の RobStride_SetCSPJog で、モーターID、1回の移動幅（0.03 rad）、速度上限（0.50 rad/s）、電流上限（1.00 A）を左右別に登録します。起動時にQDDは駆動しません。CANタイムアウトは100 msです。 [EL05取扱説明書](https://files.seeedstudio.com/products/RobStride/Product%20Literature/EL05/EL05User%20Manual251112.pdf) · [RobStrideパラメータ定義](https://github.com/RobStride/Python_Sample/blob/main/robstride_dynamics/protocol.py)

## PC0で繰り返すQDD往復試験

1. 起動時は通常モードです。PC0を離し、Tera Term（115200 bps、8N1）で `QTEST L` を入力してEnterを押します。右は実機IDの設定後に `QTEST R` で選べます。
2. `QTEST READY / HOLD PC0` を確認してPC0を押し続けます。設定、読み戻し、現在位置取得、Enableを自動で行います。手動の `QCFG` と `ARM` は不要です。すでに押していた場合は一度離します。
3. 選んだ側だけが、押した時点の位置を基準に＋2°と0°を1秒間隔で繰り返します。解放で直ちに停止指令を出し、200 ms間再送します。READYが出てから再び押すと、そのときの位置から再開します。解放時には原点へ戻しません。
4. `STOP`＋EnterまたはEscで試験を終了します。`QTEST EXIT / MODE=NORMAL` が出てから別のモードを選びます。通常モードでのPC0単独操作では駆動しません。

待機中は `STATUS` の `MODE` と `QDD_LAST` で状態を確認できます。未設定IDには `QTEST ID OR PARAMS NOT SET` と応答します。試験モード中は通常のアクチュエーター指令を受け付けません。車輪は無効、左右のサーボは中立PWMを維持します。UART受信異常時は通常モードに戻ります。CAN異常、フィードバック途絶、設定の読み戻し失敗時は、PC0を押し続けても自動再始動しません。

[main.c の USER CODE BEGIN 2](../../TOBIMO_step2_ver1/Core/Src/main.c#L112) で `outward` と `back` の `degrees`（開始位置に対する角度）と `delay_ms`（移動を含む指令間隔）を指定します。両点とも開始位置からの変位と2点間の距離を `QDD_MAX_STEP_RAD` 以内にしてください。初期上限は0.05 rad（約2.86°）。速度・電流の上限は同じ側の単発試験と共通です。試験前に関節の可動域と配線の余裕を確認してください。

## UARTコマンド

Tera TermでLPUART1の仮想COMポートを115200 bps・8N1で開きます。

| 指令 | 動作 |
|---|---|
| `STATUS` | 左右のカウント、RPM、QDD ID・CSPモード・速度上限・電流上限の確認、CANタイムアウト、AS5601共通書き込み結果、IMU |
| `STATUS MAG` | 通常のSTATUSに加え、単一AS5601のRAW_ANGLE、AGC、MAGNITUDE、MD/ML/MHを表示。通常モードでPC0を離して使用 |
| `IMU ON` / `IMU OFF` | 姿勢・角速度の10 Hz連続表示を開始／終了 |
| `IMU CAL` | ジャイロの静止時オフセットを再校正 |
| `IMU LEVEL` | センサの+Z軸を上向きにした水平・静止状態で、加速度3軸とジャイロを再校正 |
| `IMU X` | 水平移動の比較実験用。X軸速度・変位をゼロから積分して表示。`IMU OFF` で終了 |
| `QTEST L` / `QTEST R` | 片側の往復試験を選択。PC0で開始と停止、STOPまたはEscで通常モードへ |
| `QCFG L` / `QCFG R` | PC0を押した状態で対象QDDの停止、CSPモード、電流上限、通信タイムアウト、速度上限を書き込む |
| `ARM` | PC0を押している間、5秒以内の1回の試験指令を許可 |
| `WL+` / `WL-`、`WR+` / `WR-` | maxon ECの車輪電圧指令を最大150 ms出す |
| `SL+` / `SL-`、`SR+` / `SR-` | サーボの1500 µs（90°相当）を最大200 msだけ2500 / 500 µsへ変更する |
| `QL+` / `QL-`、`QR+` / `QR-` | QDD設定の読み戻しが成功した側に、現在位置から正負の移動幅を加えた目標位置を指令する（開始処理を含め最大120 ms） |
| `STOP` / Esc | 車輪Enableを下げる。サーボは1500 µsに戻る。駆動中のQDDは保留位置フレームを取り消し、停止フレームを送る |

通常モードでQDDを単発操作する場合は先に該当する `QCFG` を実行し、`STATUS` の左右の `QDD_OK` が対象側で1になったことを確認します。PC0を押したままARMを入力し、5秒以内にQL+などの試験指令を送ります。現在位置（0x7019）を読み取って目標位置（0x7016）に設定し、Enableへの応答を確認後、速度上限（0x7017）を再設定して一定の目標位置を送ります。STATUSのQDD_LASTで直近の処理結果を確認できます。サーボとmaxon ECはQDDのCAN ID設定とは独立して試験できます。サーボは通常の待機時にも左右とも50 Hz、1500 µsを出力します。

磁気干渉の実験では、駆動電源と制御電源を切ってから、測定対象のAS5601だけをI²C1に接続し、再起動後に `STATUS MAG` を入力します。左右2台を同じI²Cバスに接続した状態では固定アドレス0x36が重複して読み出しが混ざるため、このコマンドを使わないでください。RAW_ANGLEは12ビット（0〜4095）、AGCは8ビット、MAGNITUDEは12ビットです。磁石検出はMD、磁界が弱すぎる場合はML、強すぎる場合はMHが1になります。通常のSTATUSでは左右それぞれのENCを確認できます。

## IMU姿勢推定（相補フィルタ）

LSM9DS1のセンサ座標で重力方向を推定します。実測で使用した参考コードに合わせて取得は20 ms間隔を目標とし、両センサのデータ更新フラグを確認してから読み出し、実際の経過時間でジャイロを積分します。加速度の大きさが0.85〜1.15 gの場合に時定数0.5秒で重力方向へ補正します。Z軸回りの絶対方位は推定しません。感度は±2 gで0.061 mg/LSB、±245 dpsで8.75 mdps/LSBです。CTRL_REG8のIF_ADD_INC（0x44）により連続読出しを有効化し、加速度とジャイロのレジスタアドレスはそれぞれ0x28と0x18を使用します。[LSM9DS1データシート](https://www.st.com/resource/en/datasheet/lsm9ds1.pdf)

駆動電源を切り、PC0を離した通常モードで機体を静止させます。起動時は参考コードの加速度X軸オフセット（-122.442 LSB）を適用します。起動後または `IMU CAL` の後、約2秒間（100サンプル）の静止データでジャイロバイアスを校正します。水平な状態でセンサの+Zを上にして `IMU LEVEL` を実行すると、X/Y=0 g、Z=+1 gを基準に加速度3軸も校正します。水平が不明な場合は `IMU CAL` を使います。校正中に動くとサンプルの蓄積をやり直します。加速度校正結果は電源を切るまで保持します。`IMU ON` で10 Hz表示、`IMU OFF` で停止、`STATUS` でも最新値を確認できます。

- `ROLL_CDEG` / `PITCH_CDEG` は0.01度単位（3000は30度）。センサのX/Y軸に対する傾斜で、実機の取り付け方向との対応は実測してください。
- `GYRO_CDPS` はバイアス補正済みのX/Y/Z角速度（0.01度/秒単位）。
- `ACC_USED` は加速度による補正の有無。`IMU ATTITUDE INVALID` は校正中・読出し異常・データの途絶など。
- `ACC_RAW` は加速度のXYZ生値（LSB）、`ACC_MG` はオフセット補正後のXYZ加速度（mg）。

参考コードとの比較には `IMU X` を用います。水平で静止した状態から開始し、X軸方向への短い平行移動で `X_VEL_MMPS`（mm/s）、`X_POS_MM`（mm）を確認します。実時間で加速度を速度、速度を変位へ順に積分するため、姿勢のずれやノイズによる積分誤差が蓄積します。3度を超える傾斜やデータ途絶でX積分を終了します。倒立制御の位置にはこの診断値を使用しません。

既存の単体駆動試験との干渉を避けるため、PC0保持中やQTEST中は姿勢推定を一時停止します。倒立制御へ組み込む段階で制御周期とI²Cの遅延を評価します。

サーボの試験パルス幅は提供ZIPの振幅1000 µsを採用しました。これはFT5325Mの仕様上の信号範囲の両端に相当します。関節の可動域に応じて `SERVO_JOG_OFFSET_US` を調整できます。 [FT5325M仕様書](https://akizukidenshi.com/goodsaffix/ft5325m_20250613.pdf#page=8)

配線や試験台の電源確認については[ver1の配線説明](../TOBIMO_step1_ver1/README.md)も参照してください。ver2ではシリアルのペリフェラルとクロックは上記の設定を使用します。

## 成果物

- [CubeIDEプロジェクト](../../TOBIMO_step2_ver1)
- [STM32CubeProgrammer用バイナリ](../../firmware/TOBIMO_step2_ver1.bin)
- [模擬ボードとホストテスト](../../tests/TOBIMO_step2_ver1)

Step2ではArm GNU ToolchainのReleaseビルドと、姿勢推定・QDDのホストテストを確認しています。Step1の単体動作はユーザーの実測結果です。Step2の実機試験とCubeMXでの再生成は未実施です。
