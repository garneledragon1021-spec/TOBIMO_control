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
| 車輪 回転計測 | PA0 / PA1 | PB6 / PB7 | 各AS5601のA / B。3.3 V信号で接続 |
| 股関節PWM | PA8 | PA9 | 各FT5325MのSignal。サーボ電源は別に取り、信号GNDを共通化 |
| 脚CAN | PA12 TX / PA11 RX | 共用 | 3.3 Vロジック対応CANトランシーバー経由で左右EL05。Classic CAN 1 Mbps、29 bit、左右ID 1 / 2。バス両端に120 Ω |
| IMU | PB8 SCL / PB9 SDA | 共用 | 秋月 AE-LSM9DS1-I2CのSCL / SDAと3.3 V / GND |
| 試験許可スイッチ | PC0 | 共用 | 保持している間だけ3.3 Vを入力する常開スイッチ。PC0はプルダウンで開放時Low |
| USBコンソール | PA2 TX / PA3 RX | 共用 | Nucleo内蔵ST-LINK仮想COM。115200 baud、8N1 |

- **車輪モードとGND**。各DECの20 `DigIN1` と21 `DigIN2` を24 `Gnd` につなぎ、電圧制御モードにします。DEC 24とNUCLEOの信号GNDを共有します。`+` のときDirectionはLow、`-` はHighです。左右とも、機体の前進方向との対応を実機で確認してください。 [DEC入力仕様](https://maxonjapan.com/wp-content/uploads/manual/dec/DEC_Module50_5_J.pdf#page=6)
- **車輪モーターと電源**。各maxon 200142の三相線を各DECのW1 / W2 / W3（1–2 / 3–4 / 5–6）、Hall線をH1 / H2 / H3（13 / 15 / 17）へ。Hallの電源とGNDはDECの11と14へ。モーターの定格は12 V、最大連続電流は2.16 Aです。DECの25–24には電流制限抵抗を入れます。初回無負荷試験では **1.2 kΩで0.5 A**。25を開放すると10 A設定になるので、抵抗と各電源を確認してから通電します。DEC側電源と保護部品の接続はマニュアル10.2.2と10.8.1を使用します。 [200142製品仕様](https://www.maxongroup.com/maxon/view/product/motor/ecmotor/ecflat/ecflat45/200142) · [DEC電流制限](https://maxonjapan.com/wp-content/uploads/manual/dec/DEC_Module50_5_J.pdf#page=9)
- **Ready変換**。各DECのReadyは0 / 5 Vで出力抵抗が47 kΩです。3.3 Vで給電したSN74LVC2G17などの高インピーダンスな変換器を使い、変換器の入力に弱いプルダウン（例 470 kΩ）を付けます。正常時にNUCLEO側3.3 V、DEC停止・Ready配線開放時に0 Vになることを計測します。 [DEC Ready仕様](https://maxonjapan.com/wp-content/uploads/manual/dec/DEC_Module50_5_J.pdf#page=11) · [バッファの仕様](https://www.ti.com/product/SN74LVC2G17)
- **電源を入れる前の確認**。車輪は浮かせ、脚とサーボの動く範囲を空け、各駆動電源を手元で遮断できる試験台で使います。PC0・STOPはソフトウェアへの停止入力です。無通電で信号線を確認し、初回はモーター電源を切った状態でEnableとPWMを測ってから、部活の先生や先輩と1台ずつ試します。

## ビルドと試験

PlatformIOでこのフォルダを開きます。NUCLEO-G474REをPCのST-LINK USBにつなぐと、以下のコマンドでビルド・書き込み・コンソール表示を行えます。ビルド済みのバイナリをSTM32CubeProgrammerで使う場合は、ST-LINK接続でアドレス `0x08000000` に書き込みます。 [PlatformIO Nucleo G474RE](https://docs.platformio.org/en/latest/boards/ststm32/nucleo_g474re.html)

```powershell
pio run
pio run --target upload
pio device monitor --echo
```

各指令は大文字で、Enterで送信します。先に `STATUS` で入力を確認し、PC0のスイッチを保持したまま `ARM` を単独で送ります。ARMは5秒以内の1回の駆動指令に有効です。

| コマンド | 動作 |
|---|---|
| `STATUS` | スイッチ、左右Ready、左右エンコーダ生カウント、EL05設定の読取状態、IMUの加速度・ジャイロ生値を表示。駆動出力を出さずに確認できる |
| `WL+` / `WL-`、`WR+` / `WR-` | 左右どちらかの車輪を短時間駆動。Readyと150 msのエンコーダ静止を確認し、Direction反映に45 ms待つ。Enableは最長150 ms、電圧はVREFが3.3 Vなら約0.56 V |
| `SL+` / `SL-`、`SR+` / `SR-` | 左右どちらかのサーボに1525 / 1475 µsのパルスを50 Hzで最大200 ms出す。治具上で中立付近を確認する用途。負荷を支えるサーボは信号断時の挙動も確認する |
| `QL+` / `QL-`、`QR+` / `QR-` | 左右どちらかのEL05に約±0.12 N·mの短時間指令を送る。各EL05がメーカー独自プロトコルのMotion Controlモードで、実機側CANタイムアウトが50–150 msに設定済みの場合だけ有効 |
| `STOP` またはEsc | 駆動指令を止め、再度ARMが必要になる。車輪はEnableを下げ、サーボはPWM送信を止め、駆動中のEL05には停止フレームを送る |

EL05のID、モード、保存済みタイムアウトはメーカーの設定ツールで確認します。このファームはその設定を読み取ります。STATUSで `QDD_OK=1` を確認してください。A/Bカウントは、手で各車輪を回して方向と変化を確認できます。車輪から手を離してから駆動指令を送ります。 [EL05取扱説明書](https://files.seeedstudio.com/products/RobStride/Product%20Literature/EL05/EL05User%20Manual251112.pdf) · [RobStrideのパラメータ定義](https://github.com/RobStride/Python_Sample/blob/main/robstride_dynamics/protocol.py)

## 確認範囲

PCテストは出力制限・時間切れ・Ready喪失・インターロック・方向切り替えの待ち時間・EL05パケットを検証します。対象MCU用のARMビルドは実行しました。実機への書き込み、電圧・PWM測定、モーター通電試験は未実施です。
