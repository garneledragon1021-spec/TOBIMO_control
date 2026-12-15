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
| AS5601の設定用I²C | PB8 SCL / PB9 SDA | 共用 | AS5601 1台のSCL / SDAと共通GND。信号は3.3 V系 |
| 試験許可スイッチ | PC0 | 共用 | 保持している間だけ3.3 Vを入力する常開スイッチ。PC0はプルダウンで開放時Low |
| USBコンソール | PA2 TX / PA3 RX | 共用 | Nucleo内蔵ST-LINK仮想COM。115200 baud、8N1 |

- **車輪モードとGND**。各DECの20 `DigIN1` と21 `DigIN2` を24 `Gnd` につなぎ、電圧制御モードにします。DEC 24とNUCLEOの信号GNDを共有します。`+` のときDirectionはLow、`-` はHighです。左右とも、機体の前進方向との対応を実機で確認してください。 [DEC入力仕様](https://maxonjapan.com/wp-content/uploads/manual/dec/DEC_Module50_5_J.pdf#page=6)
- **車輪モーターと電源**。各maxon 200142の三相線を各DECのW1 / W2 / W3（1–2 / 3–4 / 5–6）、Hall線をH1 / H2 / H3（13 / 15 / 17）へ。Hallの電源とGNDはDECの11と14へ。モーターの定格は12 V、最大連続電流は2.16 Aです。DECの25–24には電流制限抵抗を入れます。初回無負荷試験では **1.2 kΩで0.5 A**。25を開放すると10 A設定になるので、抵抗と各電源を確認してから通電します。DEC側電源と保護部品の接続はマニュアル10.2.2と10.8.1を使用します。 [200142製品仕様](https://www.maxongroup.com/maxon/view/product/motor/ecmotor/ecflat/ecflat45/200142) · [DEC電流制限](https://maxonjapan.com/wp-content/uploads/manual/dec/DEC_Module50_5_J.pdf#page=9)
- **Ready変換**。各DECのReadyは0 / 5 Vで出力抵抗が47 kΩです。3.3 Vで給電したSN74LVC2G17などの高インピーダンスな変換器を使い、変換器の入力に弱いプルダウン（例 470 kΩ）を付けます。正常時にNUCLEO側3.3 V、DEC停止・Ready配線開放時に0 Vになることを計測します。 [DEC Ready仕様](https://maxonjapan.com/wp-content/uploads/manual/dec/DEC_Module50_5_J.pdf#page=11) · [バッファの仕様](https://www.ti.com/product/SN74LVC2G17)
- **電源を入れる前の確認**。車輪は浮かせ、脚とサーボの動く範囲を空け、各駆動電源を手元で遮断できる試験台で使います。PC0・STOPはソフトウェアへの停止入力です。無通電で信号線を確認し、初回はモーター電源を切った状態でEnableとPWMを測ってから、部活の先生や先輩と1台ずつ試します。

## 開発環境

STM32CubeIDEの **File → Import → General → Existing Projects into Workspace** を開き、`.project` が入っている [TOBIMO_step1_ver1](../../TOBIMO_step1_ver1) フォルダを選びます。Debug構成で **Project → Build Project** を実行すると `Debug/TOBIMO_step1_ver1.elf` が生成されます。CubeIDEは `Includes` と `Binaries` をプロジェクトツリーに表示します。 [STM32CubeIDEユーザーガイド](https://www.st.com/resource/en/user_manual/um2609-stm32cubeide-user-guide-stmicroelectronics.pdf)

プロジェクトには `Core`、`Drivers`、FLASH用・RAM用リンカスクリプト、`TOBIMO_step1_ver1.ioc`、`TOBIMO_step1_ver1 Debug.launch` が入っています。付属のDebug構成はFLASH用です。`Debug` と `Release` はビルド時に生成されます。

ピンや周辺機器を変更するときは、STM32CubeMXで `TOBIMO_step1_ver1.ioc` を開きます。**Toolchain / IDE** は **STM32CubeIDE**、**Keep User Code** と **Generate peripheral initialization as a pair of '.c/.h' files per peripheral** は有効です。制御とシリアルコマンドは `Core/Src/app.c`、入出力は `Core/Src/board.c`、回転数計算は `Core/Src/encoder_speed.c`、AS5601設定は `Core/Src/as5601.c` にあります。`main.c` の `USER CODE` にアプリ呼び出しと異常時の処理を入れています。 [STのプロジェクト生成手順](https://dev.st.com/stm32cube-docs/stm32cube-getting-started/1.1.1/en/markup/Ecosystem_Eval_Proto/Ecosystem_Eval_Proto.html)

再生成後に、TIM2が32ビット・TIM4が16ビットのA/B相モード、TIM1が50 Hz、FDCAN1がClassic CAN 1 Mbps、I²C1のタイミング値が `0x00303D5B` であることを確認してから使います。DECのEnableは起動時Lowです。

## ビルドと試験

NUCLEO-G474REをPCのST-LINK USBにつなぎ、CubeIDEの **Run → Debug Configurations** で **TOBIMO_step1_ver1 Debug** を選びます。[ビルド済みバイナリ](../../firmware/TOBIMO_step1_ver1.bin) をSTM32CubeProgrammerで使う場合は、ST-LINK接続でアドレス `0x08000000` に書き込みます。USBシリアル端末は115200 baud、8N1に設定します。

各指令は大文字で、Enterで送信します。先に `STATUS` で入力を確認し、PC0のスイッチを保持したまま `ARM` を単独で送ります。ARMは5秒以内の1回の駆動指令に有効です。

| コマンド | 動作 |
|---|---|
| `STATUS` | スイッチ、左右Ready、エンコーダの生カウントとモーター軸RPM、AS5601の起動設定結果、EL05設定の読取状態、IMUの加速度・ジャイロ生値を表示 |
| `CPR L <値>` / `CPR R <値>` | 左右のエンコーダの1回転あたりカウント数を設定（1～65535）。再起動まで有効 |
| `WL+` / `WL-`、`WR+` / `WR-` | 左右どちらかの車輪を短時間駆動。Readyと150 msのエンコーダ静止を確認し、Direction反映に45 ms待つ。Enableは最長150 ms、電圧はVREFが3.3 Vなら約0.56 V |
| `SL+` / `SL-`、`SR+` / `SR-` | 左右どちらかのサーボに1525 / 1475 µsのパルスを50 Hzで最大200 ms出す。治具上で中立付近を確認する用途。負荷を支えるサーボは信号断時の挙動も確認する |
| `QL+` / `QL-`、`QR+` / `QR-` | 左右どちらかのEL05に約±0.12 N·mの短時間指令を送る。各EL05がメーカー独自プロトコルのMotion Controlモードで、実機側CANタイムアウトが50–150 msに設定済みの場合だけ有効 |
| `STOP` またはEsc | 駆動指令を止め、再度ARMが必要になる。車輪はEnableを下げ、サーボはPWM送信を止め、駆動中のEL05には停止フレームを送る |

EL05のID、モード、保存済みタイムアウトはメーカーの設定ツールで確認します。このファームはその設定を読み取ります。STATUSで `QDD_OK=1` を確認してください。 [EL05取扱説明書](https://files.seeedstudio.com/products/RobStride/Product%20Literature/EL05/EL05User%20Manual251112.pdf) · [RobStrideのパラメータ定義](https://github.com/RobStride/Python_Sample/blob/main/robstride_dynamics/protocol.py)

## ECモーター軸のRPM

左右とも、減速機の手前のモーター軸を読み取ります。STM32のTIM2（左）とTIM4（右）がA/B相をカウントし、ファームウェアが約20 msのカウント差と実際の経過時間からRPMを計算します。

1. 駆動電源を切り、`STATUS` の `ENC` を記録します。モーター軸を手で1回転させ、`ENC` の変化の絶対値を求めます。0をまたぐときはタイマの周回分を補正します。左は32ビット、右は16ビットです。
2. 求めた値を `CPR L <値>` と `CPR R <値>` で左右に設定します。タイマはA相とB相の両エッジを数えるため、仕様書がA相のパルス数を示す場合はその4倍が設定値です。起動時の既定値を設定する場合は、CubeIDEの **Project → Properties → C/C++ Build → Settings → MCU GCC Compiler → Preprocessor** の **Defined symbols** に `LEFT_MOTOR_ENCODER_CPR=<値>` と `RIGHT_MOTOR_ENCODER_CPR=<値>` を追加します。
3. `STATUS` は `MOTOR_RPM` に直近の左右の値を表示します。正はカウントが増える向き、負は減る向きです。CPR未設定なら `NA` になります。短時間の車輪駆動後は `JOG_PEAK_RPM` で実行中に観測した最大絶対値のサンプルを符号付きで確認できます。

以前の部品案にあるAS5601は、A/B相の連続回転上限が456 rpmです。maxon 200142は定格12 Vで無負荷4,390 rpmなので、モーター軸で全速域を読む場合は、その軸の最大回転数に対応するA/B相エンコーダを使います。 [AS5601データシート](https://www.infineon.com/assets/row/public/documents/30/49/infineon-as5601-datasheet-en.pdf#page=8) · [maxon 200142製品仕様](https://www.maxongroup.com/maxon/view/product/motor/ecmotor/ecflat/ecflat45/200142)

## AS5601の起動設定

STM32の起動ごとに、A/B相のカウントを始める前にAS5601の電源立ち上がりを10 ms待ちます。I²C1の7ビットアドレス `0x36` にある `ABN` レジスタ `0x09` に `0x08` を書き、1 ms後に読み戻します。`0x08` はA/B相で2048カウント/回転に相当します。AS5601の揮発性レジスタを使うため、設定は起動ごとに行います。 [AS5601データシート](https://www.infineon.com/assets/row/public/documents/30/49/infineon-as5601-datasheet-en.pdf#page=18)

起動時と `STATUS` で `AS5601 ABN=0x08 OK` が表示されれば設定確認は成功です。書き込み失敗は `WRITE_ERR`、読み出し失敗は `READ_ERR`、値の不一致は読み戻した値と `MISMATCH` が表示されます。`CPR` はSTM32側のRPM換算値です。AS5601を接続した側で実測したカウント数を設定します。

現在の構成はI²C1上のAS5601を1台設定します。AS5601は固定アドレス `0x36` なので、左右2台を個別に設定・確認するにはI²Cバスまたはマルチプレクサーのチャンネルを分けます。 [AS5601のI²C仕様](https://www.infineon.com/assets/row/public/documents/30/49/infineon-as5601-datasheet-en.pdf#page=11)

## 確認範囲

CubeIDEプロジェクトに記載したソース、定義、インクルードパスとリンカスクリプトを使い、Arm GNU ToolchainでDebugとReleaseをビルドしました。RAM用スクリプトでのリンクも確認しました。書き込み用バイナリはReleaseの成果物です。PCテスト14件で出力制限、停止条件、方向切り替え、EL05パケット、RPM計算と、AS5601の書き込み・読み戻し・通信失敗時の扱いを確認しました。STM32CubeMXでの再生成、STM32CubeIDE上でのデバッグ起動、実機への書き込みと測定は未確認です。
