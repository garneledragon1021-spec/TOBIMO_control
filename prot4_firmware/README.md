# PROT-4 NUCLEO-G474RE 単体試験ファームウェア

USBシリアルから左右の車輪、脚QDD、股関節サーボを1台ずつ短時間動かせます。IMUの生値、車輪エンコーダのカウント、ドライバの状態も読み取れます。倒立と二段跳躍の制御はIsaac Sim側にあります。この版で実機の信号・回転方向・停止を確認してから、倒立ループを設計します。

DEC Module 50/5は1象限の電圧／速度ドライバです。電流制限の端子は保護設定です。車輪の指令単位はDACコードで、実機では電圧として出ます。Isaac Simの車輪トルク指令（N·m）を再現するには、駆動と減速の応答を測って設計する必要があります。マニュアルではEnableとDirectionの入力遅延は各最大40 msで、方向変更時に停止を経て逆回転します。 [DEC Module 50/5取扱説明書](https://maxonjapan.com/wp-content/uploads/manual/dec/DEC_Module50_5_J.pdf#page=8)

## 配線

DECの番号は**380200モジュール本体**です。評価用基板を使う場合は、評価用基板の信号名とコネクタ番号をマニュアル10.8.3で照合してください。左右にDECを1台ずつ使います。 [DEC端子・評価用基板配線](https://maxonjapan.com/wp-content/uploads/manual/dec/DEC_Module50_5_J.pdf#page=4) · [NUCLEO-G474RE端子表](https://www.st.com/resource/en/user_manual/um2505-stm32g4-nucleo64-boards-mb1367-stmicroelectronics.pdf#page=30)

| 信号 | NUCLEO 左 | NUCLEO 右 | 接続先 |
|---|---|---|---|
| 車輪 電圧指令 | PA4 / DAC1_OUT1 | PA6 / DAC2_OUT1 | 各DEC 26 `Set value speed` |
| 車輪 回転方向 | PB0 | PB1 | 各DEC 23 `Direction` |
| 車輪 有効化 | PB2 | PB10 | 各DEC 22 `Enable`。DEC側で10 kΩのプルダウンを入れる |
| 車輪 状態 | PC2 | PC3 | 各DEC 19 `Ready` → 5 V入力対応の3.3 Vバッファ → NUCLEO |
| ECモーター軸の回転計測 | PA0 / PA1 | PB6 / PB7 | 左右のロータリーエンコーダのA / B。3.3 Vロジックと共通GNDで接続 |
| 股関節PWM | PA8 | PA9 | 各FT5325MのSignal。サーボ電源は別に取り、信号GNDを共通化 |
| 脚CAN | PA12 TX / PA11 RX | 共用 | 3.3 Vロジック対応CANトランシーバー経由で左右EL05。Classic CAN 1 Mbps、29 bit、左右ID 1 / 2。バス両端に120 Ω |
| IMU | PB8 SCL / PB9 SDA | 共用 | 秋月 AE-LSM9DS1-I2CのSCL / SDAと3.3 V / GND |
| 試験許可スイッチ | PC0 | 共用 | 保持している間だけ3.3 Vを入力する常開スイッチ。PC0はプルダウンで開放時Low |
| USBコンソール | PA2 TX / PA3 RX | 共用 | Nucleo内蔵ST-LINK仮想COM。115200 baud、8N1 |

- **車輪モードとGND**。各DECの20 `DigIN1` と21 `DigIN2` を24 `Gnd` につなぎ、電圧制御モードにします。DEC 24とNUCLEOの信号GNDを共有します。`+` のときDirectionはLow、`-` はHighです。左右とも、機体の前進方向との対応を実機で確認してください。 [DEC入力仕様](https://maxonjapan.com/wp-content/uploads/manual/dec/DEC_Module50_5_J.pdf#page=6)
- **車輪モーターと電源**。各maxon 200142の三相線を各DECのW1 / W2 / W3（1–2 / 3–4 / 5–6）、Hall線をH1 / H2 / H3（13 / 15 / 17）へ。Hallの電源とGNDはDECの11と14へ。モーターの定格は12 V、最大連続電流は2.16 Aです。DECの25–24には電流制限抵抗を入れます。初回無負荷試験では **1.2 kΩで0.5 A**。25を開放すると10 A設定になるので、抵抗と各電源を確認してから通電します。DEC側電源と保護部品の接続はマニュアル10.2.2と10.8.1を使用します。 [200142製品仕様](https://www.maxongroup.com/maxon/view/product/motor/ecmotor/ecflat/ecflat45/200142) · [DEC電流制限](https://maxonjapan.com/wp-content/uploads/manual/dec/DEC_Module50_5_J.pdf#page=9)
- **Ready変換**。各DECのReadyは0 / 5 Vで出力抵抗が47 kΩです。3.3 Vで給電したSN74LVC2G17などの高インピーダンスな変換器を使い、変換器の入力に弱いプルダウン（例 470 kΩ）を付けます。正常時にNUCLEO側3.3 V、DEC停止・Ready配線開放時に0 Vになることを計測します。 [DEC Ready仕様](https://maxonjapan.com/wp-content/uploads/manual/dec/DEC_Module50_5_J.pdf#page=11) · [バッファの仕様](https://www.ti.com/product/SN74LVC2G17)
- **電源を入れる前の確認**。車輪は浮かせ、脚とサーボの動く範囲を空け、各駆動電源を手元で遮断できる試験台で使います。PC0・STOPはソフトウェアへの停止入力です。無通電で信号線を確認し、初回はモーター電源を切った状態でEnableとPWMを測ってから、部活の先生や先輩と1台ずつ試します。

## 開発環境

STM32CubeMXで `prot4_firmware.ioc` を開くと、NUCLEO-G474RE用のピンと周辺機器を確認・編集できます。STM32CubeIDE用のプロジェクトを初めて使うときは、CubeMXの **Project Manager → Toolchain / IDE** が **STM32CubeIDE**、**Code Generator → Keep User Code** が有効であることを確認し、**Generate Code** を実行します。CubeIDEの **File → Import → Existing Projects into Workspace** でこのフォルダを選びます。 [STのプロジェクト生成手順](https://dev.st.com/stm32cube-docs/stm32cube-getting-started/1.1.1/en/markup/Ecosystem_Eval_Proto/Ecosystem_Eval_Proto.html)

PlatformIOでは、VS Codeで `platformio.ini` があるこのフォルダを開きます。CubeMXで初期化コードを更新した場合も、PlatformIOとCubeIDEは同じ `Core/Src`・`Core/Inc` を使います。制御とシリアルコマンドは `app.c`、入出力は `board.c`、回転数計算は `encoder_speed.c` にあります。初期化後のアプリ呼び出しは `main.c` の `USER CODE` 内にあります。 [PlatformIO Nucleo G474RE](https://docs.platformio.org/en/latest/boards/ststm32/nucleo_g474re.html)

再生成後に、TIM2が32ビット・TIM4が16ビットのA/B相モード、TIM1が50 Hz、FDCAN1がClassic CAN 1 Mbps、I²C1のタイミング値が `0x00303D5B` であることを確認してから使います。DECのEnableは起動時Lowです。

## ビルドと試験

NUCLEO-G474REをPCのST-LINK USBにつなぐと、次のコマンドでビルド・書き込み・コンソール表示を行えます。ビルド済みのバイナリをSTM32CubeProgrammerで使う場合は、ST-LINK接続でアドレス `0x08000000` に書き込みます。

```powershell
pio run
pio run --target upload
pio device monitor --echo
```

各指令は大文字で、Enterで送信します。先に `STATUS` で入力を確認し、PC0のスイッチを保持したまま `ARM` を単独で送ります。ARMは5秒以内の1回の駆動指令に有効です。

| コマンド | 動作 |
|---|---|
| `STATUS` | スイッチ、左右Ready、エンコーダの生カウントとモーター軸RPM、EL05設定の読取状態、IMUの加速度・ジャイロ生値を表示 |
| `CPR L <値>` / `CPR R <値>` | 左右のエンコーダの1回転あたりカウント数を設定（1～65535）。再起動まで有効 |
| `WL+` / `WL-`、`WR+` / `WR-` | 左右どちらかの車輪を短時間駆動。Readyと150 msのエンコーダ静止を確認し、Direction反映に45 ms待つ。Enableは最長150 ms、電圧はVREFが3.3 Vなら約0.56 V |
| `SL+` / `SL-`、`SR+` / `SR-` | 左右どちらかのサーボに1525 / 1475 µsのパルスを50 Hzで最大200 ms出す。治具上で中立付近を確認する用途。負荷を支えるサーボは信号断時の挙動も確認する |
| `QL+` / `QL-`、`QR+` / `QR-` | 左右どちらかのEL05に約±0.12 N·mの短時間指令を送る。各EL05がメーカー独自プロトコルのMotion Controlモードで、実機側CANタイムアウトが50–150 msに設定済みの場合だけ有効 |
| `STOP` またはEsc | 駆動指令を止め、再度ARMが必要になる。車輪はEnableを下げ、サーボはPWM送信を止め、駆動中のEL05には停止フレームを送る |

EL05のID、モード、保存済みタイムアウトはメーカーの設定ツールで確認します。このファームはその設定を読み取ります。STATUSで `QDD_OK=1` を確認してください。 [EL05取扱説明書](https://files.seeedstudio.com/products/RobStride/Product%20Literature/EL05/EL05User%20Manual251112.pdf) · [RobStrideのパラメータ定義](https://github.com/RobStride/Python_Sample/blob/main/robstride_dynamics/protocol.py)

## ECモーター軸のRPM

左右とも、減速機の手前のモーター軸を読み取ります。STM32のTIM2（左）とTIM4（右）がA/B相をカウントし、ファームウェアが約20 msのカウント差と実際の経過時間からRPMを計算します。

1. 駆動電源を切り、`STATUS` の `ENC` を記録します。モーター軸を手で1回転させ、`ENC` の変化の絶対値を求めます。0をまたぐときはタイマの周回分を補正します。左は32ビット、右は16ビットです。
2. 求めた値を `CPR L <値>` と `CPR R <値>` で左右に設定します。タイマはA相とB相の両エッジを数えるため、仕様書がA相のパルス数を示す場合はその4倍が設定値です。起動時から設定する場合は、PlatformIOの `build_flags` に `-DLEFT_MOTOR_ENCODER_CPR=<値>` と `-DRIGHT_MOTOR_ENCODER_CPR=<値>` を追加します。
3. `STATUS` は `MOTOR_RPM` に直近の左右の値を表示します。正はカウントが増える向き、負は減る向きです。CPR未設定なら `NA` になります。短時間の車輪駆動後は `JOG_PEAK_RPM` で実行中に観測した最大絶対値のサンプルを符号付きで確認できます。

以前の部品案にあるAS5601は、A/B相の連続回転上限が456 rpmです。maxon 200142は定格12 Vで無負荷4,390 rpmなので、モーター軸で全速域を読む場合は、その軸の最大回転数に対応するA/B相エンコーダを使います。 [AS5601データシート](https://www.infineon.com/assets/row/public/documents/30/49/infineon-as5601-datasheet-en.pdf#page=8) · [maxon 200142製品仕様](https://www.maxongroup.com/maxon/view/product/motor/ecmotor/ecflat/ecflat45/200142)

## 確認範囲

PlatformIOでNUCLEO-G474RE向けにビルドし、PCテストで出力制限、停止条件、方向切り替え、EL05パケット、RPM計算を検証しました。STM32CubeMXでのコード再生成、STM32CubeIDEでのビルド、実機への書き込みと測定は未確認です。
