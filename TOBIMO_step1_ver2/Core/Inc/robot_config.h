#ifndef TOBIMO_ROBOT_CONFIG_H
#define TOBIMO_ROBOT_CONFIG_H

/* 実機のCAN IDが決まったら左右をそれぞれ記入する。0は未設定で送信対象外。
 * ZIPで単体試験に使ったIDは0x06。ホストIDは検証済みの0xFD。 */
#define QDD_HOST_CAN_ID        0xFDu
#ifndef QDD_LEFT_CAN_ID
#define QDD_LEFT_CAN_ID        0x00u
#endif
#ifndef QDD_RIGHT_CAN_ID
#define QDD_RIGHT_CAN_ID       0x00u
#endif

/* AS5601のABN=0x08。左右それぞれの実測CPRに合わせて変更できる。 */
#define MAXON_LEFT_ENCODER_CPR  2048u
#define MAXON_RIGHT_ENCODER_CPR 2048u

/* ZIPで調整されたFT5325Mの試験振幅。中立1500 µsの左右端は500 / 2500 µs。 */
#define SERVO_JOG_OFFSET_US     1000
_Static_assert(SERVO_JOG_OFFSET_US >= 0 && SERVO_JOG_OFFSET_US <= 1000,
               "FT5325M PWM range: 500-2500 us");

/* EL05速度モードの短時間試験値。単位はrad/s、A、50 µs。 */
#define QDD_TEST_SPEED_RAD_S    1.0f
#define QDD_TEST_CURRENT_A      1.0f
#define QDD_TEST_TIMEOUT_TICKS  2000u

/* IDの重複やホスト宛てへのモーター指令をビルド時に防ぐ。 */
_Static_assert(QDD_LEFT_CAN_ID <= 0xFEu && QDD_RIGHT_CAN_ID <= 0xFEu, "CAN ID range");
_Static_assert(QDD_LEFT_CAN_ID != QDD_HOST_CAN_ID && QDD_RIGHT_CAN_ID != QDD_HOST_CAN_ID,
               "Motor ID must differ from host ID");
_Static_assert(QDD_LEFT_CAN_ID == 0u || QDD_RIGHT_CAN_ID == 0u ||
               QDD_LEFT_CAN_ID != QDD_RIGHT_CAN_ID, "Use unique motor IDs");

#endif
