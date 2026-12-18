#ifndef TOBIMO_ROBOT_CONFIG_H
#define TOBIMO_ROBOT_CONFIG_H

/* 単体試験用にID 6を左に仮割当て。左右は実機に合わせる。0は未設定で送信対象外。
 * ZIPで単体試験に使ったIDは0x06。ホストIDは検証済みの0xFD。 */
#define QDD_HOST_CAN_ID        0xFDu
#ifndef QDD_LEFT_CAN_ID
#define QDD_LEFT_CAN_ID        0x06u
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

/* CSP単体試験の上限。実際の試験値はmain.cから左右別に指定する。 */
#define QDD_MAX_STEP_RAD       0.05f
#define QDD_MAX_SPEED_RAD_S    1.0f
#define QDD_MAX_CURRENT_A      1.0f
#define QDD_TEST_TIMEOUT_TICKS 2000u  /* 50 µs × 2000 = 100 ms */

/* IDの重複やホスト宛てへのモーター指令をビルド時に防ぐ。 */
_Static_assert(QDD_LEFT_CAN_ID <= 0xFEu && QDD_RIGHT_CAN_ID <= 0xFEu, "CAN ID range");
_Static_assert(QDD_LEFT_CAN_ID != QDD_HOST_CAN_ID && QDD_RIGHT_CAN_ID != QDD_HOST_CAN_ID,
               "Motor ID must differ from host ID");
_Static_assert(QDD_LEFT_CAN_ID == 0u || QDD_RIGHT_CAN_ID == 0u ||
               QDD_LEFT_CAN_ID != QDD_RIGHT_CAN_ID, "Use unique motor IDs");

#endif
