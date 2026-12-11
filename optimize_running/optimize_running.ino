// ============================================================
// optimize_running.ino
//   マッドレイザー（MA シャーシ）＋ XIAO MG24 Sense ＋ KEIMYO-001 用
//   シミュレーション（3dsim, MuJoCo / UE）で最速だった制御「lc_brake」を実機に移植したもの
//
//   1) MATLAB（runFastest.m）から BLE で走行開始を指示（引数は走行時間だけ、既定 10 秒）
//   2) 2 秒間ショートブレーキで静止しながらジャイロのゼロ点を測る
//   3) 全力で走り、レーンチェンジの登り口（機首上げ）を検出したらショートブレーキ 0.12 秒
//   4) 登り口の向き（ジャイロ Z の積分）を覚え、2 回目からは 30° 手前で先にブレーキ 0.12 秒
//
//   v2（2026-12-04）：実機の 1 回目の走行で、発進時の機首上げを登り口と誤検出し、その後一度もブレーキが
//   かからず 2 回目の登り坂でコースアウトしたため、次を追加
//     ・走り出してから 0.4 秒は登り口を探さない ・最初の登り口はスタートから -172° ±90° でだけ探す
//     ・判定のしきい値 120 → 200 dps、2 回目以降の探す範囲 ±120° → ±45°
//     ・静止中の重力の向きから基板の傾き（約 16°）を打ち消す
//   5) 走行時間が来たらショートブレーキで停止 → 0.5 秒後に記録を終え、IMU データを BLE で PC に転送
//
//   シミュレーションでの結果（ニッケル水素、135 g、3 周）
//     標準モーター 5.80 s（UE 6.08 s）／ マッハダッシュ PRO 5 周 6.43 s（いずれも完走）
//
//   v5（2026-12-04）：電池の電圧と IMU を入力にした車両モデルの制御を追加（SPEED_CTRL=1 で v4、0 で v2 の制御）
//   v4（2026-12-04）：カーブで速度を測り、速すぎるときだけブレーキする制御を追加（SPEED_CTRL=0 で前の制御に戻る）
//   v3（2026-12-04）：制御の数値をすべて BLE で変えられるようにした（下の PARAMS の表。書き込みは不要）
//   v6（2026-12-09）：記録の転送を速くした（プロトコル 6）。1 回の通知にサンプルを最大 13 個まとめる、
//     接続間隔を短くするよう PC に頼む、取りこぼしは範囲で再送する。PC が大きな通知を受け付けないときは
//     前と同じ 1 サンプルずつの送り方に自動で戻る（古い runFastest.m でも受け取れる）
//   v7（2026-12-09）：地図を作る制御を追加（SPEED_CTRL=3、シミュレーションの real_v7_map.py の方法 A）。
//     コースの形・回る向き・スタート位置を決め打ちせず、V_MAP でゆっくり 2 周して地図を作ってから表の上限で走る。
//     半径の補正は右カーブ R_SCALE_R、左カーブ R_SCALE_L を自動で使い分ける（逆走もそのまま走れる）。
//     地図の上の場所の取り違えを防ぐ：登り口とみなすのは、前の登り口から 720° ごと（±WINDOW_DEG）の機首上げだけ
//     （それ以外はブレーキだけ）。カーブごとに向きを地図と照らし、CHECK_DEG よりずれたら V_MAP に落として
//     次の登り口で合わせ直す（2026-12-09、交差を登り口と誤検出して横転したため）。
//     既定は今までどおり SPEED_CTRL=2。設定が 15 個増えたので、runFastest.m も v7 に合わせたものを使う
//
//   IMU の向き：シミュレーションと同じ「x 前、y 左、z 上」を前提にしています。
//   基板の付け方が違う場合は IMU_ROT_DEG を変えてください（確かめ方は runFastest.m の説明）。
// ============================================================
#include <Arduino.h>
#include <Wire.h>
#include <ArduinoBLE.h>
#include <LSM6DS3.h>
#include <math.h>

// ============================================================
// 設定（BLE で変えられる。書き込みは不要）
//   MATLAB から runFastest(10, BRAKE_S=0.10) のように渡す。渡さなかった値は、走行のたびに下の既定値に戻る。
//   行を足す・消す・並べ替えるときは、runFastest.m の paramNames も同じ順に直す（食い違うと走行を始めない）
// ============================================================
static const float START_WAIT_S = 2.0f;    // 走り出す前のブレーキ静止（ジャイロのゼロ点を測る）[s]。これだけは固定

static float RUN_DUTY, BRAKE_DUTY, BRAKE_S, CLIMB_DPS, REARM_S, LEAD_DEG, EARLY_S, WINDOW_DEG;
static float LAUNCH_IGNORE_S, FIRST_RAMP_DEG, FIRST_WINDOW_DEG, RAMP_PERIOD_DEG;
static float STUCK_S, STUCK_DEG, V_TARGET, V_CUTOFF, IMU_ROT_DEG;
static float SPEED_CTRL, V_RAMP, V_MAX, CAP_DUTY, A_BRAKE, MARGIN_DEG, ZONE_DEG, RADIUS, TAU_S;
static float HOME_V, HOME_DELAY_S, HOME_MAX_S;
static float V_OUT, V_X, V_IN, GAIN, R_OUT, R_IN, K_MOTOR, KAPPA, DRAG, LEARN;
static float V_MAP, V_STR, R_SPLIT, R_SCALE_R, R_SCALE_L, MARGIN_M, W_CURVE, CURVE_DEG, S_MAX_DEG;
static float WARN, KNOCK_G, ROLL_DPS, WATCH_S, DOWN, FLOOR, CHECK_DEG;
static const uint8_t SEG_N = 8;
static float SEG[SEG_N][3];                // 区間ごとの出力 {FROM, TO, DUTY}

struct Param { const char *name; float *value; float def, lo, hi; };
#define SEG_ROWS(n) {"SEG" #n "_FROM", &SEG[n - 1][0], 0.0f, 0.0f, 1440.0f}, \
                    {"SEG" #n "_TO",   &SEG[n - 1][1], 0.0f, 0.0f, 1440.0f}, \
                    {"SEG" #n "_DUTY", &SEG[n - 1][2], 1.0f, 0.0f, 1.0f}
static const Param PARAMS[] = {
  // 名前                 変数               既定値   最小     最大
  {"RUN_DUTY",         &RUN_DUTY,          1.0f,    0.0f,    1.0f},    // 巡航の出力（1 = 全力）
  {"BRAKE_DUTY",       &BRAKE_DUTY,        0.0f,    0.0f,    1.0f},    // ブレーキ中の出力（0 = 全力ショートブレーキ）
  {"BRAKE_S",          &BRAKE_S,           0.12f,   0.0f,    1.0f},    // 登り口を検出してからのブレーキ時間 [s]
  {"CLIMB_DPS",        &CLIMB_DPS,         350.0f,  50.0f,   1500.0f}, // 登り口と判定する機首上げ [dps]（実機の登り口 480〜750、発進 150、カーブ 160）
  {"REARM_S",          &REARM_S,           0.7f,    0.0f,    3.0f},    // 同じ坂の別の段差を無視する時間 [s]
  {"LEAD_DEG",         &LEAD_DEG,          30.0f,   -90.0f,  180.0f},  // 2 回目以降、登り口の何度手前でブレーキするか [deg]（-90 = 手前ブレーキなし）
  {"EARLY_S",          &EARLY_S,           0.12f,   0.0f,    1.0f},    // 手前ブレーキの長さ [s]
  {"WINDOW_DEG",       &WINDOW_DEG,        45.0f,   5.0f,    360.0f},  // 予測した登り口の ±この範囲の機首上げだけを登り口とみなす [deg]
  {"LAUNCH_IGNORE_S",  &LAUNCH_IGNORE_S,   0.4f,    0.0f,    3.0f},    // 走り出してからこの時間は登り口を探さない [s]
  {"FIRST_RAMP_DEG",   &FIRST_RAMP_DEG,    -172.0f, -1440.0f, 1440.0f},// スタートから見た最初の登り口の向き [deg]（右回りはマイナス）
  {"FIRST_WINDOW_DEG", &FIRST_WINDOW_DEG,  720.0f,  5.0f,    720.0f},  // 最初の登り口は FIRST_RAMP_DEG ±この範囲でだけ探す [deg]
  {"RAMP_PERIOD_DEG",  &RAMP_PERIOD_DEG,   720.0f,  90.0f,   1440.0f}, // 次の登り口までに回る角度 [deg]（このコースは 2 周に 1 回）
  {"STUCK_S",          &STUCK_S,           1.0f,    0.8f,    3.0f},    // この時間ほとんど向きが変わらなければ止める [s]（正常な走行では最長 0.72 秒）
  {"STUCK_DEG",        &STUCK_DEG,         15.0f,   5.0f,    45.0f},   // 「ほとんど変わらない」の範囲 [deg]
  {"V_TARGET",         &V_TARGET,          0.0f,    0.0f,    5.0f},    // 0 = 使わない。出力の上限を V_TARGET ÷ 静止時の電池電圧 にする [V]（LiPo 用）
  {"V_CUTOFF",         &V_CUTOFF,          0.0f,    0.0f,    5.0f},    // 0 = 使わない。走行中の電圧が 0.5 秒続けて下回ったら止める [V]（LiPo 用）
  {"IMU_ROT_DEG",      &IMU_ROT_DEG,       180.0f,  0.0f,    270.0f},  // 基板の付け方：0 / 90 / 180 / 270（90 = センサー y が前、x が右）
  // 速度を測りながら走る制御（シミュレーションの real_v3.py と同じ）：カーブの速度 = 曲がる速さ x RADIUS
  {"SPEED_CTRL",       &SPEED_CTRL,        2.0f,    0.0f,    3.0f},    // 3 = 地図を作る（表の最後）、2 = 車両モデルを使う、1 = カーブで測った速度だけ（V_MAX）、0 = 使わない（LEAD_DEG と EARLY_S）
  {"V_RAMP",           &V_RAMP,            3.2f,    0.5f,    10.0f},   // 登り口に入る速度の上限 [m/s]
  {"V_MAX",            &V_MAX,             4.0f,    0.5f,    20.0f},   // カーブの速度の上限 [m/s]（20 = 実質なし）
  {"CAP_DUTY",         &CAP_DUTY,          0.0f,    0.0f,    1.0f},    // V_MAX を超えている間の出力
  {"A_BRAKE",          &A_BRAKE,           8.0f,    1.0f,    30.0f},   // 見込むブレーキの強さ [m/s^2]（小さいほど早くかけ始める）
  {"MARGIN_DEG",       &MARGIN_DEG,        20.0f,   0.0f,    90.0f},   // 登り口の何度手前で V_RAMP まで落とし終えるか [deg]
  {"ZONE_DEG",         &ZONE_DEG,          170.0f,  10.0f,   360.0f},  // 登り口の何度手前から速度を見るか [deg]（直前のカーブは 180°）
  {"RADIUS",           &RADIUS,            0.45f,   0.1f,    2.0f},    // カーブの半径 [m]
  {"TAU_S",            &TAU_S,             0.015f,  0.001f,  0.2f},    // 曲がる速さをならす時間 [s]
  // 走行時間が終わったら、ゆっくり走ってスタートの直線に戻って止まる（SPEED_CTRL=1 のときだけ）
  {"HOME_V",           &HOME_V,            1.6f,    0.0f,    3.5f},    // 戻るときのカーブと登り口の速度 [m/s]（0 = 戻らず、その場で止まる）
  {"HOME_DELAY_S",     &HOME_DELAY_S,      0.0f,    0.0f,    2.0f},    // スタートの直線に入ってからブレーキまでの時間 [s]（手前で止まるなら増やす）
  {"HOME_MAX_S",       &HOME_MAX_S,        10.0f,   1.0f,    15.0f},   // この時間で戻れなければ、その場で止まる [s]
  // 車両モデルを使う制御（SPEED_CTRL=2、シミュレーションの real_v4.py と同じ）
  //   dv/dt = K_MOTOR x (出力 x 静止時の電圧 - v / KAPPA) - 抵抗。抵抗は走りながら学習する
  {"V_OUT",            &V_OUT,             4.2f,    0.5f,    10.0f},   // 外側レーンのカーブの速度の上限 [m/s]
  {"V_X",              &V_X,               4.4f,    0.5f,    10.0f},   // 登り口の反対側のレーンの交差を通る速度の上限 [m/s]
  {"V_IN",             &V_IN,              3.8f,    0.5f,    10.0f},   // 内側レーンのカーブの速度の上限 [m/s]
  {"GAIN",             &GAIN,              2.5f,    0.1f,    10.0f},   // 上限とのずれ 1 m/s あたりの出力の補正
  {"R_OUT",            &R_OUT,             0.56f,   0.1f,    2.0f},    // 外側レーンのカーブの半径 [m]
  {"R_IN",             &R_IN,              0.44f,   0.1f,    2.0f},    // 内側レーンのカーブの半径 [m]
  {"K_MOTOR",          &K_MOTOR,           2.9f,    0.1f,    20.0f},   // モデル：電圧 1 V あたりの加速 [m/s^2/V]
  {"KAPPA",            &KAPPA,             2.0f,    0.3f,    10.0f},   // モデル：電圧 1 V あたりの速度 [m/s/V]
  {"DRAG",             &DRAG,              0.3f,    -5.0f,   10.0f},   // モデル：抵抗の初期値 [m/s^2]
  {"LEARN",            &LEARN,             1.0f,    0.0f,    3.0f},    // 抵抗の学習の速さ（0 = 学習しない）
  // 区間ごとの出力：登り口を 0 とした向き（0〜RAMP_PERIOD_DEG）が FROM〜TO の間、RUN_DUTY の代わりに DUTY を使う
  //   スタートは 548。FROM > TO なら 0 をまたぐ。FROM = TO なら使わない。重なったら番号の小さい方
  SEG_ROWS(1), SEG_ROWS(2), SEG_ROWS(3), SEG_ROWS(4), SEG_ROWS(5), SEG_ROWS(6), SEG_ROWS(7), SEG_ROWS(8),
  // 地図を作る制御（SPEED_CTRL=3、シミュレーションの real_v7_map.py の方法 A と同じ）
  //   コースの形を決め打ちしない：V_MAP でゆっくり 2 周してカーブ・直線・登り口を覚え、覚えたら表で上限を決める
  //   上限の表：外側のカーブ V_OUT、内側のカーブ V_IN（半径 R_SPLIT で分ける）、登り口 V_RAMP、交差 V_X、直線 V_STR
  {"V_MAP",            &V_MAP,             2.6f,    0.5f,    5.0f},    // 地図を作る間の速度 [m/s]
  {"V_STR",            &V_STR,             9.0f,    0.5f,    20.0f},   // 直線の速度の上限 [m/s]（9 = 実質なし）
  {"R_SPLIT",          &R_SPLIT,           0.5f,    0.1f,    2.0f},    // この半径 [m]（R_SCALE_R / R_SCALE_L を掛けた後）以上のカーブを外側とみなす
  {"R_SCALE_R",        &R_SCALE_R,         1.17f,   0.5f,    2.0f},    // 加速度から測った半径に掛ける補正：右カーブ（実機は外側 0.48 m、内側 0.38 m と出て、R_OUT / R_IN の 0.86 倍）
  {"R_SCALE_L",        &R_SCALE_L,         0.85f,   0.5f,    2.0f},    // 同じく左カーブ（逆走では 0.50 / 0.70 m と大きく出た。走行中だけ横の加速度が一方にずれるため）
  {"MARGIN_M",         &MARGIN_M,          0.15f,   0.0f,    1.0f},    // 上限まで落とし終える余裕 [m]
  {"W_CURVE",          &W_CURVE,           1.5f,    0.3f,    10.0f},   // 曲がり始めとみなす曲がる速さ [rad/s]
  {"CURVE_DEG",        &CURVE_DEG,         55.0f,   10.0f,   170.0f},  // この角度を曲がったらカーブとみなす [deg]（レーンチェンジの S 字と分ける）
  {"S_MAX_DEG",        &S_MAX_DEG,         75.0f,   10.0f,   170.0f},  // レーンチェンジの近くでは、この角度までは S 字とみなす [deg]
  {"WARN",             &WARN,              0.0f,    0.0f,    1.0f},    // 1 = 危ない兆し（着地の衝撃、横転しかけ）が出た場所の上限を下げる
  {"KNOCK_G",          &KNOCK_G,           2.5f,    0.5f,    16.0f},   // 登り口のあと、上下の加速度がこの値 [g] より下（マイナス）なら兆し
  {"ROLL_DPS",         &ROLL_DPS,          1000.0f, 100.0f,  2000.0f}, // カーブと交差で、横転の回転がこの値 [dps] を超えたら兆し
  {"WATCH_S",          &WATCH_S,           0.7f,    0.1f,    3.0f},    // 登り口のあと、兆しを見る時間 [s]
  {"DOWN",             &DOWN,              0.2f,    0.0f,    2.0f},    // 兆しが出た場所の上限を下げる量 [m/s]
  {"FLOOR",            &FLOOR,             2.6f,    0.5f,    10.0f},   // 下げても、この速度 [m/s] より下にはしない
  {"CHECK_DEG",        &CHECK_DEG,         60.0f,   0.0f,    360.0f},  // カーブの向きが地図からこれ以上ずれたら、場所を見失ったとみなす [deg]（0 = 照らさない）
};
static const uint8_t PARAM_N = sizeof(PARAMS) / sizeof(PARAMS[0]);

// ============================================================
// 走行・記録の時間割
// ============================================================
static const uint16_t RUN_DEFAULT_MS = 10000;   // 走行時間の既定値（MATLAB から変えられる）
static const uint16_t RUN_TAIL_MS    = 500;     // 停止後も記録を続ける時間（減速の様子）
static const uint32_t CONTROL_HZ     = 400;     // 制御周期（IMU の出力 416 Hz に合わせる）
static const uint32_t CONTROL_INTERVAL_US = 1000000UL / CONTROL_HZ;
static const uint8_t  LOG_DECIMATION = 2;       // 記録は 2 回に 1 回 = 200 Hz
static const uint32_t SAMPLE_HZ      = CONTROL_HZ / LOG_DECIMATION;
static const uint16_t IMU_LOG_CAP    = 8000;    // 200 Hz で 40 秒分
static const uint32_t BLE_POLL_INTERVAL_MS = 5;
static const uint8_t  STREAM_BURST   = 4;       // 1 回の poll で送る通知の数（送り先がいっぱいなら HCI が待つ）
static const uint8_t  SAMPLE_BYTES   = 17;      // まとめて送るときの 1 サンプル（番号と種類を除いた分）
static const uint8_t  BLOCK_HEADER   = 4;       // [先頭の番号 u16][種類 = 4][個数 u8]
static const uint8_t  BULK_MAX       = 240;     // 通知 1 回の最大（ArduinoBLE の送信長は 8 bit なので 255 未満に抑える）
static const uint16_t CONN_MIN_INTERVAL = 6;    // 接続間隔の希望 7.5〜15 ms（1.25 ms 単位）。PC が断れば元のまま
static const uint16_t CONN_MAX_INTERVAL = 12;

// 転覆したら止める（コースアウトでひっくり返ったとき）
static const float    INVERTED_AZ_THRESHOLD_G  = -0.55f;
static const float    STILL_GYRO_THRESHOLD_DPS = 80.0f;
static const uint32_t INVERTED_STABLE_MS       = 700;

// 動けなくなったら止める（横倒し・引っかかり）：走行中に、STUCK_S の間ほとんど向きが変わらない
static float stuckPsi = 0.0f, stuckT = 0.0f;

// ============================================================
// Hardware
// ============================================================
static const uint8_t PWM_PIN      = PC2;   // KEIMYO-001：1 本の PWM で駆動／ショートブレーキ（0 = ブレーキ）
static const uint8_t IMU_EN_PIN   = PD5;
static const uint8_t VBAT_PIN     = PC0;   // KEIMYO-001 の VBAT_SENSE（電池電圧 ÷ 3.2、22k:10k 分圧）
static const uint8_t VBAT_DECIMATION = 4;  // 電池電圧は記録 4 回に 1 回読む（制御の周期を遅らせないため）
static const uint8_t RF_SW_PW_PIN = PB5;   // アンテナ切替器の電源
static const uint8_t RF_SW_PIN    = PB4;   // LOW = 内蔵アンテナ
#ifndef LED_BUILTIN
#define LED_BUILTIN LED_RED
#endif

LSM6DS3 myIMU(I2C_MODE, 0x6A);             // 既定：ジャイロ ±2000 dps・416 Hz、加速度 ±16 g・416 Hz（シミュレーションと同じ）
static bool imuReady = false;

// ============================================================
// Status / BLE commands（get_imu_with_run と同じ番号）
// ============================================================
static const uint8_t STATUS_ERROR = 0;
static const uint8_t STATUS_LOGGING = 1;     // 走行・記録中
static const uint8_t STATUS_DUMP_READY = 2;
static const uint8_t STATUS_DUMPING = 3;
static const uint8_t STATUS_IDLE = 4;        // 走行指示待ち

static const uint8_t CMD_LOG_REQUEST = 1;    // メタデータを送る
static const uint8_t CMD_LOG_GET = 2;        // 1 サンプル送る（取りこぼしの再要求）
static const uint8_t CMD_LOG_ABORT = 3;
static const uint8_t CMD_STREAM_START = 6;   // 連続送信 [6, 先頭(u16), 終わり(u16, 含まない。0 = 最後まで)]
static const uint8_t CMD_RUN_START = 7;      // 走行開始 [7, 走行ms(u16)]
static const uint8_t CMD_RUN_STOP = 8;       // すぐ止める
static const uint8_t CMD_PARAM_SET = 9;      // 設定を変える [9, 番号, float32]（走行中は無視）
static const uint8_t CMD_PARAM_RESET = 10;   // 設定をすべて既定値に戻す（走行中は無視）
static const uint8_t CMD_PARAM_GET = 11;     // 設定を読む [11, 番号]：番号から 4 個。番号 255 は個数と名前の照合値

// 止まった理由（メタデータで PC に送る）
enum StopReason : uint8_t { STOP_NONE = 0, STOP_TIME = 1, STOP_STUCK = 2, STOP_INVERTED = 3, STOP_COMMAND = 4,
                            STOP_LOW_VOLTAGE = 5, STOP_LOG_FULL = 6,
                            STOP_HOME = 7, STOP_HOME_TIMEOUT = 8 };

// 制御のモード（記録にも残す）
enum Mode : uint8_t { MODE_IDLE = 0, MODE_WAIT = 1, MODE_RUN = 2, MODE_EARLY = 3, MODE_BRAKE = 4,
                      MODE_AFTER = 5, MODE_STOP = 6 };

// ============================================================
// 記録（1 サンプル 18 byte）
//   時刻 ms、ジャイロ dps x 10、加速度 g x 1000（車体の軸）、デューティ 0..255、モード
// ============================================================
struct ImuLog {
  uint16_t tMs;
  int16_t gx, gy, gz;
  int16_t ax, ay, az;
  uint8_t duty;
  uint8_t mode;
  uint8_t vbat;                                    // 電池電圧 [20 mV]
};
static ImuLog imuBuf[IMU_LOG_CAP];
static uint16_t imuCount = 0;
static uint16_t imuOverflowCount = 0;

// ============================================================
// 状態
// ============================================================
static bool isLogging = false;
static bool dumpActive = false;
static bool dumpMetaPending = false;
static bool streamActive = false;
static uint16_t streamSequence = 0;
static uint16_t streamEnd = 0;          // ここまで送ったら終わり（この番号は含まない）
static uint8_t  blockSamples = 1;       // 通知 1 回のサンプル数（1 = 前と同じ 1 サンプルずつ）
static bool bleReady = false;
static bool bleConnected = false;
static uint8_t statusValue = STATUS_ERROR;
static uint32_t lastBlePollMs = 0;

// 走行の時間割
static uint32_t runStartUs = 0;        // 記録開始（= WAIT 開始）
static uint32_t runMs = RUN_DEFAULT_MS;
static uint32_t lastControlUs = 0;
static uint8_t  logPhase = 0;
static uint32_t invertedSinceMs = 0;

// 制御（lc_brake）
static Mode   mode = MODE_IDLE;
static float  tMode = 0.0f;            // モードに入った時刻 [s]
static double gSum[3] = {0, 0, 0}, aSum[3] = {0, 0, 0};
static uint32_t biasN = 0;
static float  gBias[3] = {0, 0, 0};       // ジャイロのゼロ点（静止中の平均）
static float  Rlev[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};  // 基板の傾きを打ち消す回転（静止中の重力の向きから）
static float  psi = 0.0f;              // 向き [deg]（左回り +）
static bool   rampKnown = false;
static float  psiRamp = 0.0f;          // 登り口の向き [deg]
static float  duty = 0.0f;
static float  vEst = 0.0f;             // 推定した速度 [m/s]（SPEED_CTRL=2）
static float  dragC = 0.0f, dragS[4] = {0, 0, 0, 0};   // 学習した抵抗：カーブ、4 つの直線
static float  tStraight = 0.0f;        // 直線に入ってからの時間 [s]
static bool   inCurve = false;
static uint8_t straightNo = 3;         // 0 登り口、1 奥の直線（外側）、2 交差、3 スタートの直線（内側）
static float  wFilt = 0.0f;            // ならした曲がる速さ [dps]
static uint8_t stopReason = STOP_NONE;
static float  homeT = -1.0f;           // 戻り始めた時刻 [s]（-1 = 戻っていない）
static float  homeIn = -1.0f;          // スタートの直線に入った時刻 [s]
static bool   homeArmed = false;       // 戻り始めてから、スタートの直線以外を走った
static float  vRest = 0.0f;            // 静止中の電池電圧 [V]
static float  vLowSince = -1.0f;       // 電圧が V_CUTOFF を下回り始めた時刻 [s]（-1 = 下回っていない）

// 地図を作る制御（SPEED_CTRL=3）。「区間」= 直線 1 本 + その後のカーブ 1 つ。長さは m、角度は deg、無いものは NAN
static const uint8_t MAP_MAX = 24;
static const float ZONE_LO = -0.15f, ZONE_HI = 0.80f;     // レーンチェンジ（登り口・交差）を見つけた所の前後 [m]
struct MapUnit { int8_t sgn; float ang, r, L, ramp, cross; };
static MapUnit mapU[MAP_MAX];
static uint8_t mapN = 0;               // 覚えた区間の数（0 = まだ最初のカーブに来ていない）
static bool   mapPlan = false;         // 地図ができて、表の上限で走っている
static bool   mapSync = false;         // 地図の上の場所を見失った：V_MAP で走り、次の登り口で合わせ直す
static float  mRampRef = NAN;          // 最後に登り口と認めた所の向き [deg]
static uint16_t mapLost = 0, mapReject = 0;   // 見失った回数、登り口と認めなかった機首上げの回数
static float  mapTotal = 0.0f;         // 覚えたカーブの角度の合計（右回りはマイナス）
static uint8_t mapIdx = 0;             // 今いる区間
static float  vcLim[MAP_MAX], vrLim[MAP_MAX], vxLim[MAP_MAX], vsLim[MAP_MAX];   // 上限：カーブ、登り口、交差、直線
static float  mDs[MAP_MAX], mDc = 0.0f, mTStr = 0.0f;     // 学習した抵抗：区間ごとの直線、カーブ
static bool   mTurn = false, mInCurve = false, mRampExit = false;
static int8_t mCsgn = 0;
static float  mC0 = 0.0f;              // 曲がり始めの向き [deg]
static float  mRsum = 0.0f, mWsum = 0.0f;  // 半径の推定：Σ横の加速度 / Σ曲がる速さ^2
static uint16_t mRn = 0;
static float  mX = 0.0f, mXTurn = 0.0f;    // 前のカーブが終わってからの距離、曲がり始めた所 [m]
static float  mRamp = NAN, mCross = NAN;   // 今の直線で見つけた登り口・交差の場所 [m]
static float  mTClimb = -9.0f;
static float  mRampPsi = NAN, mPsiCorr = 0.0f;   // 最初の登り口の向き、向きのずれの補正（スタート位置へ戻るため）
static int8_t wKind = 0;               // 兆しを見ている場所：0 なし、1 カーブ、2 交差、3 登り口のあと
static uint8_t wUnit = 0;
static float  wEnd = 0.0f, wWorst = 0.0f;
static uint16_t mapWarns = 0;

// ============================================================
// Utilities
// ============================================================
static uint16_t readU16LE(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static void writeU16LE(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)(v >> 8); }
static void writeU32LE(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)((v >> 8) & 0xFF);
  p[2] = (uint8_t)((v >> 16) & 0xFF); p[3] = (uint8_t)((v >> 24) & 0xFF);
}
static void writeI16LE(uint8_t *p, int16_t v) { writeU16LE(p, (uint16_t)v); }
static int16_t floatToI16(float value, float scale) {
  float s = value * scale;
  if (!isfinite(s)) return 0;
  if (s > 32767.0f) return 32767;
  if (s < -32768.0f) return -32768;
  return (int16_t)lroundf(s);
}
static void resetParams() { for (uint8_t i = 0; i < PARAM_N; i++) *PARAMS[i].value = PARAMS[i].def; }

// 範囲外・数でない値は受け付けない（MATLAB は読み返して気づく）
static void setParam(uint8_t id, float v) {
  if (id < PARAM_N && isfinite(v) && v >= PARAMS[id].lo && v <= PARAMS[id].hi) *PARAMS[id].value = v;
}

// 名前の並びの照合用（runFastest.m の paramHash と同じ計算）
static uint32_t paramHash() {
  uint32_t h = 0;
  for (uint8_t i = 0; i < PARAM_N; i++) {
    for (const char *c = PARAMS[i].name; *c; c++) h = h * 31u + (uint8_t)*c;
    h = h * 31u + (uint8_t)',';
  }
  return h;
}

static void ledSet(bool on) { digitalWrite(LED_BUILTIN, on ? LOW : HIGH); }

// BLE の値は Characteristic を後ろで宣言しているので、前方宣言
static void setStatus(uint8_t newStatus);

static float bodyAxis(const float s[3], uint8_t i) {
  // センサーの軸 → 車体の軸（x 前、y 左、z 上）。1 = センサー x、2 = y、3 = z、マイナスは逆向き
  static const int8_t MAP[4][3] = {{+1, +2, +3}, {+2, -1, +3}, {-1, -2, +3}, {-2, +1, +3}};
  int8_t m = MAP[((int)lroundf(IMU_ROT_DEG / 90.0f)) & 3][i];
  float v = s[(m > 0 ? m : -m) - 1];
  return m > 0 ? v : -v;
}

static void motorWrite(float d) {
  if (d < 0.0f) d = 0.0f;
  if (d > 1.0f) d = 1.0f;
  duty = d;
  analogWrite(PWM_PIN, (int)lroundf(d * 255.0f));
}

// ============================================================
// 走行の開始・終了
// ============================================================
static void startRun(uint16_t ms) {
  // 記録できる長さに収める（WAIT + 走行 + 余韻 + 余裕 200 ms）
  const uint32_t capMs = (uint32_t)IMU_LOG_CAP * 1000UL / SAMPLE_HZ;
  const uint32_t fixedMs = (uint32_t)(START_WAIT_S * 1000.0f) + RUN_TAIL_MS + 200;
  runMs = ms;
  if (fixedMs + runMs > capMs) runMs = (fixedMs >= capMs) ? 0 : capMs - fixedMs;

  imuCount = 0;
  imuOverflowCount = 0;
  dumpActive = dumpMetaPending = streamActive = false;
  streamSequence = streamEnd = 0;
  invertedSinceMs = 0;
  logPhase = 0;

  for (int i = 0; i < 3; i++) { gSum[i] = aSum[i] = 0.0; gBias[i] = 0.0f; }
  biasN = 0;
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) Rlev[i][j] = (i == j) ? 1.0f : 0.0f;
  psi = 0.0f; wFilt = 0.0f; rampKnown = false;
  homeT = homeIn = -1.0f; homeArmed = false;
  vEst = tStraight = 0.0f; inCurve = false; straightNo = 3;
  dragC = DRAG; for (int i = 0; i < 4; i++) dragS[i] = DRAG;
  mapReset();
  stopReason = STOP_NONE; vRest = 0.0f; vLowSince = -1.0f;
  mode = MODE_WAIT; tMode = 0.0f;
  motorWrite(0.0f);                      // 静止中はショートブレーキ

  runStartUs = micros();
  lastControlUs = runStartUs;
  isLogging = true;
  setStatus(STATUS_LOGGING);
}

static void stopRun() {
  if (!isLogging) return;
  isLogging = false;
  mode = MODE_IDLE;
  motorWrite(0.0f);                      // ショートブレーキ
  dumpActive = true;
  dumpMetaPending = true;                // 接続中なら serviceBle() がメタデータを送る → MATLAB が転送を始める
  setStatus(STATUS_DUMP_READY);
}

// ============================================================
// 制御（lc_brake.py の step() と同じ流れ）
// ============================================================
static void setMode(Mode m, float t) { mode = m; tMode = t; }
static void requestStop(uint8_t why, float t) {
  if (mode == MODE_STOP) return;
  stopReason = why;
  setMode(MODE_STOP, t);
}

// カーブで測った速度 [m/s]（直線ではほぼ 0 になる）
static float curveSpeed() { return RADIUS * fabsf(wFilt) * 0.0174533f; }

// 登り口を 0 とした、今のコース上の場所 [deg]（0〜RAMP_PERIOD_DEG）
static float rampPhase() {
  const float ramp = rampKnown ? psiRamp : FIRST_RAMP_DEG;
  float ph = fmodf((ramp < 0.0f ? -1.0f : 1.0f) * (psi - ramp), RAMP_PERIOD_DEG);
  return (ph < 0.0f) ? ph + RAMP_PERIOD_DEG : ph;
}

// 戻っている間は、登り口とカーブの上限を HOME_V まで下げる
static float limitV(float v) { return (homeT >= 0.0f && v > HOME_V) ? HOME_V : v; }

// スタートの直線（走り出したときと同じ向き・同じレーン）に入ったら止める
static void homeStep(float t) {
  float e = fmodf(rampPhase() + fabsf(FIRST_RAMP_DEG), RAMP_PERIOD_DEG);      // スタートから見た向き
  if (e > 0.5f * RAMP_PERIOD_DEG) e -= RAMP_PERIOD_DEG;
  if (fabsf(e) > 100.0f) homeArmed = true;
  if (homeIn < 0.0f && homeArmed && fabsf(e) < 25.0f && fabsf(wFilt) < 150.0f) homeIn = t;
  if (homeIn >= 0.0f && t - homeIn >= HOME_DELAY_S) requestStop(STOP_HOME, t);
  else if (t - homeT > HOME_MAX_S) requestStop(STOP_HOME_TIMEOUT, t);
}

// ---- 車両モデルを使う制御（real_v4.py と同じ流れ）。スタート位置へ戻る間は使わない
static bool mapOn() { return SPEED_CTRL >= 2.5f; }
static bool modelOn() { return SPEED_CTRL >= 1.5f && !mapOn() && homeT < 0.0f; }
static float mapDuty();
static float clampF(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static float modelVolt() { return vRest > 1.0f ? vRest : 2.7f; }
static float modelDrag() { return inCurve ? dragC : dragS[straightNo]; }

// 速度の推定：カーブでは曲がる速さ x 半径、直線ではモデル
static void estimateSpeed(float dt) {
  const float ph = rampPhase();
  vEst += dt * (K_MOTOR * (duty * modelVolt() - vEst / KAPPA) - modelDrag());
  if (vEst < 0.0f) vEst = 0.0f;
  const float w = fabsf(wFilt) * 0.0174533f;
  const bool curve = fabsf(fmodf(ph + 82.0f, 180.0f) - 90.0f) > 28.0f && w > 1.5f;
  if (curve) {
    const float e = (ph < 368.0f ? R_OUT : R_IN) * w - vEst;
    if (!inCurve && tStraight > 0.1f)              // 直線の間にモデルがずれた分
      dragS[straightNo] = clampF(dragS[straightNo] - LEARN * 0.6f * e / tStraight, -8.0f, 8.0f);
    vEst += e * (dt < 0.03f ? dt / 0.03f : 1.0f);
    dragC = clampF(dragC - LEARN * 15.0f * e * dt, -8.0f, 8.0f);
    tStraight = 0.0f;
  } else {
    tStraight += dt;
    straightNo = (uint8_t)(fmodf(ph + 82.0f, 720.0f) / 180.0f) & 3;
  }
  inCurve = curve;
}

// 先の上限 v に、残り degLeft [deg] で落とし切れる速度
static float beforeLimit(float v, float degLeft, float r) {
  float left = degLeft - MARGIN_DEG;
  if (left < 0.0f) left = 0.0f;
  return sqrtf(v * v + 2.0f * A_BRAKE * r * left * 0.0174533f);
}

// 今の場所の速度の上限を守る出力
static float modelDuty() {
  const float ph = rampPhase();
  float lim;
  if (ph < 190.0f)      lim = V_OUT;
  else if (ph < 365.0f) lim = fminf(V_OUT, beforeLimit(V_X, 360.0f - ph, R_OUT));
  else if (ph < 385.0f) lim = V_X;
  else if (ph < 550.0f) lim = V_IN;
  else                  lim = fminf(V_IN, beforeLimit(V_RAMP, 720.0f - ph, R_IN));
  return clampF((lim / KAPPA + modelDrag() / K_MOTOR) / modelVolt() + GAIN * (lim - vEst), 0.0f, 1.0f);
}

// 走行中の出力：区間の指定があればそれ、なければ RUN_DUTY。V_TARGET を使うときは電池電圧で上限をかける
static float driveDuty() {
  float d = RUN_DUTY;
  const float ph = rampPhase();
  for (uint8_t i = 0; i < SEG_N; i++) {
    const float from = SEG[i][0], to = SEG[i][1];
    if (from == to) continue;
    if (from < to ? (ph >= from && ph < to) : (ph >= from || ph < to)) { d = SEG[i][2]; break; }
  }
  if (V_TARGET > 0.0f) {
    float lim = V_TARGET / (vRest > 1.0f ? vRest : 4.2f);       // 電圧を測れなければ LiPo の満充電とみなす
    if (d > lim) d = lim;
  }
  // 地図の制御でも、戻っている間は下の「カーブで測った速度が HOME_V を超えたら CAP_DUTY」で走る
  //   （モデルの出力だと、学習した抵抗のずれで出力が足りず、直線の途中で止まった：2026-12-09 22:20）
  if (mapOn() && homeT < 0.0f) return fminf(d, mapDuty());
  if (modelOn()) return fminf(d, modelDuty());
  if (SPEED_CTRL >= 0.5f && d > CAP_DUTY && curveSpeed() > limitV(V_MAX)) d = CAP_DUTY;
  return d;
}

// 速度を測りながら走る（MODE_RUN と MODE_EARLY の両方で呼ぶ）
//   登り口までの残りの向きから「今出してよい速度」を計算し、超えている間だけブレーキ（MODE_EARLY）
static void speedStep(float t, float pitchRate) {
  const float ramp = rampKnown ? psiRamp : FIRST_RAMP_DEG;
  const float d = (ramp < 0.0f) ? -1.0f : 1.0f;                // 右回りのコースでは向きがマイナスに進む
  const float toGo = d * (ramp - psi) + (rampKnown ? RAMP_PERIOD_DEG : 0.0f);
  const bool launchOver = (t - START_WAIT_S) > LAUNCH_IGNORE_S;
  if (pitchRate > CLIMB_DPS && launchOver && fabsf(toGo) < (rampKnown ? WINDOW_DEG : FIRST_WINDOW_DEG)) {
    psiRamp = psi; rampKnown = true;
    motorWrite(BRAKE_DUTY);
    setMode(MODE_BRAKE, t);
    return;
  }
  float left = toGo - MARGIN_DEG;
  if (left < 0.0f) left = 0.0f;
  const float vr = limitV(V_RAMP);
  const float vOk = sqrtf(vr * vr + 2.0f * A_BRAKE * RADIUS * left * 0.0174533f);
  const bool fast = !modelOn() && toGo > -90.0f && toGo < ZONE_DEG && curveSpeed() > vOk;
  if (fast != (mode == MODE_EARLY)) setMode(fast ? MODE_EARLY : MODE_RUN, t);
  motorWrite(fast ? BRAKE_DUTY : driveDuty());
}

// ============================================================
// 地図を作る制御（SPEED_CTRL=3）：シミュレーションの real_v7_map.py（PLAN=table）と同じ流れ
//   地図：V_MAP で走りながら、カーブごとに角度と半径（Σ横の加速度 / Σ曲がる速さ^2）、カーブの間の直線の長さ
//   （推定した速度の積分）と、その上の登り口（機首上げ）・交差（登らない S 字）の場所を覚える。
//   カーブの角度の合計が 720°（2 周。レーンチェンジで反対のレーンに移るので、2 周で元に戻る）になったら完成。
//   右回り・左回り、スタート位置、コースの形を前提にしない。
//   走り方：先の上限まで v^2 = v_lim^2 + 2 A_BRAKE (d - MARGIN_M) で落とし切れる速度を守る（出力は real_v4 と同じ）
// ============================================================
static const float GRAV = 9.80665f;
static float wrapDeg(float a, float period) {          // (-period/2, period/2] に入れる
  a = fmodf(a, period);
  if (a > 0.5f * period) a -= period;
  if (a <= -0.5f * period) a += period;
  return a;
}

// 今のカーブの向きに合わせた半径の補正（横の加速度のずれは、右回りと左回りで逆向きに効く）
static float rScale() { return mCsgn < 0 ? R_SCALE_R : R_SCALE_L; }

static void mapReset() {
  mapN = 0; mapPlan = false; mapSync = false; mapTotal = 0.0f; mapIdx = 0;
  mRampRef = NAN; mapLost = mapReject = 0;
  for (uint8_t i = 0; i < MAP_MAX; i++) mDs[i] = DRAG;
  mDc = DRAG; mTStr = 0.0f;
  mTurn = mInCurve = mRampExit = false; mCsgn = 0; mC0 = 0.0f;
  mRsum = mWsum = 0.0f; mRn = 0;
  mX = mXTurn = 0.0f; mRamp = mCross = NAN; mTClimb = -9.0f;
  mRampPsi = NAN; mPsiCorr = 0.0f;
  wKind = 0; mapWarns = 0;
}

static float mapRadius() {
  if (mapPlan && mInCurve) return mapU[mapIdx].r;
  return mRn >= 20 ? rScale() * mRsum / mWsum : NAN;
}

static void mapDone() {                                  // 表で上限を決める
  for (uint8_t i = 0; i < mapN; i++) {
    const MapUnit &u = mapU[i];
    vcLim[i] = (u.r >= R_SPLIT) ? V_OUT : V_IN;
    vsLim[i] = V_STR;
    vrLim[i] = isnan(u.ramp) ? NAN : V_RAMP;
    vxLim[i] = isnan(u.cross) ? NAN : V_X;
  }
  mapPlan = true;
}

static int firstRampUnit();

// このカーブの曲がり始めの向きを地図と照らす：最後の登り口の向き + 登り口の区間から今の区間までのカーブの角度
static void checkHeading() {
  if (CHECK_DEG <= 0.0f || isnan(mRampRef)) return;
  const int r = firstRampUnit();
  if (r < 0) return;
  float expect = mRampRef;
  for (uint8_t k = r; k != mapIdx; k = (k + 1) % mapN) expect += mapU[k].sgn * mapU[k].ang;
  if (fabsf(wrapDeg(mC0 - expect, 720.0f)) > CHECK_DEG) { mapSync = true; mapLost++; }   // 見失った
}

static void curveStart() {
  if (mapPlan) {                                         // 走り方の段階では、カーブは今の区間に属する（番号は変えない）
    if (!mapSync) checkHeading();
    return;
  }
  if (mapN == 0) {
    mapU[0] = {mCsgn, NAN, NAN, NAN, NAN, NAN};
    mapN = 1; mapTotal = 0.0f;
  } else if (fabsf(mapTotal) >= 690.0f) {                // 最初のカーブに戻った：地図の完成
    mapU[0].L = mXTurn; mapU[0].ramp = mRamp; mapU[0].cross = mCross;
    mapIdx = 0;
    mapDone();
    return;
  } else if (mapN < MAP_MAX) {
    mapU[mapN] = {mCsgn, NAN, NAN, mXTurn, mRamp, mCross};
    mapN++;
  } else {
    return;                                              // カーブが多すぎる：地図はあきらめ、V_MAP のまま走る
  }
  mapIdx = mapN - 1;
}

static void curveEnd(float ang, float r) {
  if (!mapPlan && mapN > 0) {
    mapU[mapIdx].ang = ang; mapU[mapIdx].r = r;
    mapTotal += mCsgn * ang;
  } else if (mapPlan && !mapSync) {
    mapIdx = (mapIdx + 1) % mapN;                        // 次のカーブの前の直線
  }
  mX = 0.0f; mRamp = mRampExit ? 0.0f : NAN; mCross = NAN;
  mRampExit = false;
}

static bool nearLc() {                                   // レーンチェンジの近くで曲がり始めた
  const MapUnit &u = mapU[mapIdx];
  return (!isnan(u.ramp) && u.ramp - 0.3f <= mXTurn && mXTurn <= u.ramp + 1.0f) ||
         (!isnan(u.cross) && u.cross - 0.3f <= mXTurn && mXTurn <= u.cross + 1.0f);
}

static bool inCross() {
  const MapUnit &u = mapU[mapIdx];
  return !mInCurve && !isnan(u.cross) && u.cross + ZONE_LO <= mX && mX <= u.cross + ZONE_HI;
}

// カーブ・直線・S 字を見分ける（ay_g：横の加速度 [g]）
static void mapTrack(float ay_g) {
  const float w = wFilt * 0.0174533f;
  const int8_t sg = (w > 0.0f) ? 1 : -1;
  const bool turning = fabsf(w) > W_CURVE && (!mTurn || sg == mCsgn);
  if (turning && !mTurn) {
    mTurn = true; mCsgn = sg; mC0 = psi;
    mRsum = mWsum = 0.0f; mRn = 0; mXTurn = mX;
  } else if (mTurn && !turning && (fabsf(w) < 0.6f * W_CURVE || sg != mCsgn)) {
    mTurn = false;
    if (mInCurve && mapPlan && !mapSync && fabsf(psi - mC0) < 0.6f * mapU[mapIdx].ang) {
      mTurn = true;                                      // カーブの中で曲がる速さが少し落ちただけ
      return;
    }
    if (mInCurve) {
      mInCurve = false;
      curveEnd(fabsf(psi - mC0), mRn >= 5 ? rScale() * mRsum / mWsum : 0.5f);
    } else if (fabsf(psi - mC0) > 5.0f && isnan(mCross) && isnan(mRamp)) {
      mCross = mXTurn;                                   // 登らない S 字：平らな交差
    }
  }
  if (!mTurn) return;
  const float ang = fabsf(psi - mC0);
  if (fabsf(w) > 3.0f && ang > 15.0f) {
    mRsum += fabsf(ay_g) * GRAV; mWsum += w * w; mRn++;
  }
  if (!mInCurve && ang > CURVE_DEG) {
    if (mapPlan && !mapSync && ang < S_MAX_DEG && nearLc()) return;  // レーンチェンジの近くで、まだあまり曲がっていない：S 字
    mInCurve = true;
    curveStart();
  }
}

static float mapDrag() { return mInCurve ? mDc : mDs[mapIdx]; }

// 速度の推定（real_v4 と同じ）と、進んだ距離
static void mapEstimate(float dt) {
  vEst += dt * (K_MOTOR * (duty * modelVolt() - vEst / KAPPA) - mapDrag());
  if (vEst < 0.0f) vEst = 0.0f;
  const float w = fabsf(wFilt) * 0.0174533f;
  const float r = mapRadius();
  if (mInCurve && w > 3.0f && !isnan(r)) {
    const float e = r * w - vEst;
    if (mTStr > 0.1f) mDs[mapIdx] = clampF(mDs[mapIdx] - LEARN * 0.6f * e / mTStr, -8.0f, 8.0f);
    mTStr = 0.0f;
    vEst += e * (dt < 0.03f ? dt / 0.03f : 1.0f);
    mDc = clampF(mDc - LEARN * 15.0f * e * dt, -8.0f, 8.0f);
  } else if (!mInCurve) {
    mTStr += dt;
  }
  mX += vEst * dt;
}

static void lowerLim(float *lim, uint8_t i) {
  if (isnan(lim[i])) return;
  lim[i] = fmaxf(FLOOR, lim[i] - DOWN);
  mapWarns++;
}

// 危ない兆しを見て、出た場所の上限を下げる（WARN=1）
static void mapWarnStep(float t, float rollDps, float az_g) {
  if (WARN < 0.5f || !mapPlan || mapSync) return;
  const float roll = fabsf(rollDps);
  if (wKind == 3) {                                      // 登り口のあと：着地の衝撃
    wWorst = fminf(wWorst, az_g);
    if (t > wEnd) {
      if (wWorst < -KNOCK_G) lowerLim(vrLim, wUnit);
      wKind = 0;
    }
    return;
  }
  if (wKind != 0) {                                      // カーブ・交差：横転しかけ
    wWorst = fmaxf(wWorst, roll);
    const bool still = (wKind == 1) ? (mInCurve && mapIdx == wUnit) : inCross();
    if (!still) {
      if (wWorst > ROLL_DPS) lowerLim(wKind == 1 ? vcLim : vxLim, wUnit);
      wKind = 0;
    }
    return;
  }
  if (mInCurve) { wKind = 1; wUnit = mapIdx; wWorst = roll; }
  else if (inCross()) { wKind = 2; wUnit = mapIdx; wWorst = roll; }
}

static int firstRampUnit() {
  for (uint8_t i = 0; i < mapN; i++) if (!isnan(mapU[i].ramp)) return i;
  return -1;
}

// 登り口を登った：地図ができていれば、今いる場所を合わせ直す
static void mapClimbed() {
  if (!mapPlan) return;
  const int r = firstRampUnit();
  if (r < 0) return;
  if (mInCurve && mapU[r].ramp < 0.3f) {                 // 登り口がカーブの出口：まだカーブの中
    const uint8_t p = (r + mapN - 1) % mapN;
    if (mapSync) mC0 = psi - mCsgn * 0.9f * mapU[p].ang;
    mapIdx = p;
  } else if (!mInCurve) {
    mapIdx = r; mX = mapU[r].ramp; mTurn = false;
  } else {
    return;                                              // 合わせられない：見失ったまま
  }
  mapSync = false;
}

// 今の場所の速度の上限 [m/s]：今いる所の上限と、この先（カーブ 2 つ先まで）の上限に落とし切れる速度の小さい方
static float mapLimit() {
  float lim;
  if (!mapPlan || mapSync) lim = V_MAP;
  else {
    auto brake = [](float v, float d) { const float l = fmaxf(0.0f, d - MARGIN_M); return sqrtf(v * v + 2.0f * A_BRAKE * l); };
    uint8_t i = mapIdx;
    float d;
    if (mInCurve) {
      const MapUnit &u = mapU[i];
      lim = vcLim[i];
      d = u.r * 0.0174533f * fmaxf(0.0f, u.ang - fabsf(psi - mC0));
    } else {
      const MapUnit &u = mapU[i];
      lim = vsLim[i];
      const float pos[2] = {u.ramp, u.cross};
      const float vl[2] = {vrLim[i], vxLim[i]};
      for (int k = 0; k < 2; k++) {
        if (isnan(pos[k]) || isnan(vl[k])) continue;
        if (pos[k] + ZONE_LO <= mX && mX <= pos[k] + ZONE_HI) lim = fminf(lim, vl[k]);
        else if (mX < pos[k]) lim = fminf(lim, brake(vl[k], pos[k] + ZONE_LO - mX));
      }
      lim = fminf(lim, brake(vcLim[i], u.L - mX));
      d = u.L - mX + u.r * 0.0174533f * u.ang;
    }
    uint8_t j = (i + 1) % mapN;
    for (int n = 0; n < 2; n++) {                        // カーブ 2 つ先まで
      const MapUnit &u = mapU[j];
      if (!isnan(u.ramp) && !isnan(vrLim[j])) lim = fminf(lim, brake(vrLim[j], d + u.ramp + ZONE_LO));
      if (!isnan(u.cross) && !isnan(vxLim[j])) lim = fminf(lim, brake(vxLim[j], d + u.cross + ZONE_LO));
      lim = fminf(lim, brake(vcLim[j], d + u.L));
      d += u.L + u.r * 0.0174533f * u.ang;
      j = (j + 1) % mapN;
    }
  }
  return limitV(lim);                                    // 戻っている間は HOME_V まで
}

static float mapDuty() {
  const float lim = mapLimit();
  return clampF((lim / KAPPA + mapDrag() / K_MOTOR) / modelVolt() + GAIN * (lim - vEst), 0.0f, 1.0f);
}

// 走行中（MODE_RUN）：登り口でブレーキ、それ以外は上限を守る出力
static void mapRunStep(float t, float pitchRate) {
  const bool launchOver = (t - START_WAIT_S) > LAUNCH_IGNORE_S;
  if (pitchRate > CLIMB_DPS && launchOver && t - mTClimb > 1.0f) {
    mTClimb = t;
    // 登り口とみなすのは、前の登り口から 720° ごと（±WINDOW_DEG）の所だけ。それ以外（交差の段差など）はブレーキだけ
    if (isnan(mRampRef) || fabsf(wrapDeg(psi - mRampRef, 720.0f)) < WINDOW_DEG) {
      mRampRef = psi;
      if (mInCurve || mTurn) mRampExit = true;
      else if (isnan(mRamp)) mRamp = mX;
      mapClimbed();
      if (isnan(mRampPsi)) mRampPsi = psi;               // 登り口は 720° ごと：向きのずれを合わせ直す
      else mPsiCorr = psi - (mRampPsi + 720.0f * roundf((psi - mRampPsi) / 720.0f));
      if (WARN >= 0.5f && mapPlan && !mapSync) {
        const int r = firstRampUnit();
        if (r >= 0) { wKind = 3; wUnit = r; wEnd = t + WATCH_S; wWorst = 9.0f; }
      }
    } else {
      mapReject++;
    }
    motorWrite(BRAKE_DUTY);
    setMode(MODE_BRAKE, t);
    return;
  }
  motorWrite(driveDuty());
}

// スタート位置へ戻る：走り出したときと同じ向き（720° ごと、登り口でずれを補正）で、直線に入ったら止める
static void mapHomeStep(float t) {
  const float e = wrapDeg(psi - mPsiCorr, 720.0f);
  if (fabsf(e) > 100.0f) homeArmed = true;
  if (homeIn < 0.0f && homeArmed && fabsf(e) < 25.0f && fabsf(wFilt) < 150.0f) homeIn = t;
  if (homeIn >= 0.0f && t - homeIn >= HOME_DELAY_S) requestStop(STOP_HOME, t);
  else if (t - homeT > HOME_MAX_S) requestStop(STOP_HOME_TIMEOUT, t);
}

// 静止中に測った重力の向き（基板の傾き）から、重力が真下（z）に来る回転 Rlev を作る
//   実機では静止中に ax = -0.13 g、ay = +0.28 g（約 16° 横、7° 前に傾いている）。
//   傾いたままだと、カーブの旋回（ジャイロ Z）が機首上げ（ジャイロ Y）に混ざる。
static void computeLeveling(const float a[3]) {
  float n = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  if (n < 0.5f) return;                            // 重力が測れていない → 回転しない
  float u[3] = {a[0] / n, a[1] / n, a[2] / n};
  float v[3] = {u[1], -u[0], 0.0f};                // u × z
  float s2 = v[0] * v[0] + v[1] * v[1];
  float c = u[2];
  if (s2 < 1e-8f || c < 0.5f) return;              // ほぼ水平、または 60° 以上の傾き（付け方の設定違い）→ 回転しない
  float k = (1.0f - c) / s2;
  float V[3][3] = {{0, -v[2], v[1]}, {v[2], 0, -v[0]}, {-v[1], v[0], 0}};
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      float vv = 0;
      for (int m = 0; m < 3; m++) vv += V[i][m] * V[m][j];
      Rlev[i][j] = (i == j ? 1.0f : 0.0f) + V[i][j] + vv * k;
    }
}

static void controlStep(float t, float dt, const float g[3], const float a[3]) {
  const float tRun = START_WAIT_S + runMs / 1000.0f;
  // ゼロ点を引き、傾きを打ち消した角速度（車体の水平基準：x 前、y 左、z 上）
  float gc[3] = {g[0] - gBias[0], g[1] - gBias[1], g[2] - gBias[2]};
  float gl[3];
  for (int i = 0; i < 3; i++) gl[i] = Rlev[i][0] * gc[0] + Rlev[i][1] * gc[1] + Rlev[i][2] * gc[2];
  const float pitchRate = -gl[1];                  // 機首上げ = ジャイロ Y がマイナス
  const float yawRate = gl[2];
  wFilt += (yawRate - wFilt) * (dt < TAU_S ? dt / TAU_S : 1.0f);

  if (mode != MODE_WAIT && mode != MODE_STOP && t >= tRun && homeT < 0.0f) {   // 走行時間が来た
    if (HOME_V > 0.0f && SPEED_CTRL >= 0.5f) homeT = t;                         // → スタート位置へ戻る
    else requestStop(STOP_TIME, t);                                             // → ショートブレーキで止める
  }
  if (homeT >= 0.0f && mode != MODE_STOP) { if (mapOn()) mapHomeStep(t); else homeStep(t); }
  if (mode != MODE_WAIT) {
    if (mapOn()) {
      float al[3];                                 // 傾きを打ち消した加速度
      for (int i = 0; i < 3; i++) al[i] = Rlev[i][0] * a[0] + Rlev[i][1] * a[1] + Rlev[i][2] * a[2];
      mapTrack(al[1]);
      mapEstimate(dt);
      mapWarnStep(t, gl[0], al[2]);
    } else {
      estimateSpeed(dt);
    }
  }
  if (mode != MODE_WAIT && mode != MODE_STOP && mode != MODE_IDLE) {
    if (fabsf(psi - stuckPsi) > STUCK_DEG) { stuckPsi = psi; stuckT = t; }
    else if (t - stuckT > STUCK_S) requestStop(STOP_STUCK, t);        // 動けなくなった → 止める
  }
  const float el = t - tMode;                      // 今のモードに入ってからの時間（切り替えの後で計算する）

  switch (mode) {
    case MODE_WAIT:                                // 静止：ジャイロのゼロ点と重力の向きを平均
      for (int i = 0; i < 3; i++) { gSum[i] += g[i]; aSum[i] += a[i]; }
      biasN++;
      motorWrite(0.0f);
      if (el > START_WAIT_S) {
        if (biasN > 0) {
          float am[3];
          for (int i = 0; i < 3; i++) { gBias[i] = (float)(gSum[i] / biasN); am[i] = (float)(aSum[i] / biasN); }
          computeLeveling(am);
        }
        psi = 0.0f; wFilt = 0.0f;
        stuckPsi = 0.0f; stuckT = t;
        if (V_CUTOFF > 0.0f && vRest < V_CUTOFF) requestStop(STOP_LOW_VOLTAGE, t);   // 走り出す前から電圧が低い
        else setMode(MODE_RUN, t);
      }
      break;
    case MODE_RUN: {
      if (mapOn()) { mapRunStep(t, pitchRate); break; }
      if (SPEED_CTRL >= 0.5f) { speedStep(t, pitchRate); break; }
      motorWrite(driveDuty());
      bool haveToGo = false;
      float toGo = 0.0f;
      if (rampKnown) {
        float d = (psiRamp < 0.0f) ? -1.0f : 1.0f; // 右回りのコースでは向きがマイナスに進む
        toGo = d * (psiRamp + d * RAMP_PERIOD_DEG - psi);   // 次に登り口が来るまでの残りの向き
        haveToGo = true;
      }
      // 登り口とみなす条件：発進直後でない、かつ登り口があり得る向き
      //   まだ一度も見つけていない → FIRST_RAMP_DEG ±FIRST_WINDOW_DEG、見つけた後 → 次の登り口 ±WINDOW_DEG
      bool launchOver = (t - START_WAIT_S) > LAUNCH_IGNORE_S;
      bool where = haveToGo ? (fabsf(toGo) < WINDOW_DEG) : (fabsf(psi - FIRST_RAMP_DEG) < FIRST_WINDOW_DEG);
      if (pitchRate > CLIMB_DPS && launchOver && where) {
        psiRamp = psi; rampKnown = true;
        setMode(MODE_BRAKE, t);
      } else if (haveToGo && toGo > -90.0f && toGo < LEAD_DEG) {
        setMode(MODE_EARLY, t);
      }
      break;
    }
    case MODE_EARLY:                               // 登り口の手前でブレーキ
      if (SPEED_CTRL >= 0.5f) { speedStep(t, pitchRate); break; }
      motorWrite(BRAKE_DUTY);
      if (pitchRate > CLIMB_DPS) {
        psiRamp = psi; rampKnown = true;
        setMode(MODE_BRAKE, t);
      } else if (el > EARLY_S) {
        setMode(MODE_RUN, t);
      }
      break;
    case MODE_BRAKE:
      motorWrite(BRAKE_DUTY);
      if (el > (homeT >= 0.0f ? 0.0f : BRAKE_S)) setMode(MODE_AFTER, t);
      break;
    case MODE_AFTER:                               // 全力、同じ坂ではもうブレーキしない
      motorWrite(driveDuty());
      if (el > REARM_S) setMode(MODE_RUN, t);
      break;
    case MODE_STOP:                                // ショートブレーキで停止し、余韻を記録してから終了
      motorWrite(0.0f);
      if (el > RUN_TAIL_MS / 1000.0f) stopRun();
      break;
    default:
      motorWrite(0.0f);
      break;
  }

  if (mode != MODE_WAIT && mode != MODE_IDLE) psi += yawRate * dt;
}

// ============================================================
// IMU 読み取り → 制御 → 記録（CONTROL_HZ）
// ============================================================
static uint8_t vbatLast = 0;                       // 最後に読んだ電池電圧 [20 mV]

static uint8_t readVbat() {
  float v = analogRead(VBAT_PIN) * 3.3f / 4095.0f * 3.2f;
  long n = lroundf(v / 0.02f);
  return (uint8_t)(n < 0 ? 0 : (n > 255 ? 255 : n));
}

static void appendLog(uint32_t nowUs, const float g[3], const float a[3]) {
  if (imuCount >= IMU_LOG_CAP) {                   // いっぱい：上書きせずに止める
    if (imuOverflowCount < 0xFFFF) imuOverflowCount++;
    requestStop(STOP_LOG_FULL, (nowUs - runStartUs) / 1e6f);
    return;
  }
  if (imuCount % VBAT_DECIMATION == 0) {
    vbatLast = readVbat();
    const float v = vbatLast * 0.02f, t = (nowUs - runStartUs) / 1e6f;
    if (mode == MODE_WAIT) vRest = (vRest > 0.0f) ? vRest + 0.1f * (v - vRest) : v;
    else if (V_CUTOFF > 0.0f && v < V_CUTOFF) {
      if (vLowSince < 0.0f) vLowSince = t;
      else if (t - vLowSince > 0.5f) requestStop(STOP_LOW_VOLTAGE, t);
    } else vLowSince = -1.0f;
  }
  ImuLog &r = imuBuf[imuCount++];
  uint32_t ms = (nowUs - runStartUs) / 1000UL;
  r.tMs = (uint16_t)(ms > 0xFFFF ? 0xFFFF : ms);
  r.gx = floatToI16(g[0], 10.0f); r.gy = floatToI16(g[1], 10.0f); r.gz = floatToI16(g[2], 10.0f);
  r.ax = floatToI16(a[0], 1000.0f); r.ay = floatToI16(a[1], 1000.0f); r.az = floatToI16(a[2], 1000.0f);
  r.duty = (uint8_t)lroundf(duty * 255.0f);
  r.mode = (uint8_t)mode | ((homeT >= 0.0f && mode != MODE_STOP) ? 8 : 0);      // 戻っている間は +8
  r.vbat = vbatLast;
}

static void serviceControl() {
  if (!isLogging || !imuReady) return;
  uint32_t nowUs = micros();
  uint32_t lag = nowUs - lastControlUs;
  if (lag < CONTROL_INTERVAL_US) return;
  float dt = lag / 1e6f;
  lastControlUs = nowUs;

  float gs[3] = {myIMU.readFloatGyroX(), myIMU.readFloatGyroY(), myIMU.readFloatGyroZ()};
  float as[3] = {myIMU.readFloatAccelX(), myIMU.readFloatAccelY(), myIMU.readFloatAccelZ()};
  if (!isfinite(gs[0]) || !isfinite(gs[1]) || !isfinite(gs[2])) return;
  float g[3] = {bodyAxis(gs, 0), bodyAxis(gs, 1), bodyAxis(gs, 2)};
  float a[3] = {bodyAxis(as, 0), bodyAxis(as, 1), bodyAxis(as, 2)};

  float t = (nowUs - runStartUs) / 1e6f;
  controlStep(t, dt, g, a);
  if (!isLogging) return;                          // controlStep の中で終了した

  if (++logPhase >= (homeT >= 0.0f ? 4 * LOG_DECIMATION : LOG_DECIMATION)) { logPhase = 0; appendLog(nowUs, g, a); }

  // 転覆して止まっている → 止める（走行中のみ）
  if (mode != MODE_WAIT) {
    float gm = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
    uint32_t nowMs = millis();
    if (a[2] <= INVERTED_AZ_THRESHOLD_G && gm <= STILL_GYRO_THRESHOLD_DPS) {
      if (invertedSinceMs == 0) invertedSinceMs = nowMs;
      if ((uint32_t)(nowMs - invertedSinceMs) >= INVERTED_STABLE_MS) { if (mode != MODE_STOP) stopReason = STOP_INVERTED; stopRun(); }
    } else {
      invertedSinceMs = 0;
    }
  }
}

// ============================================================
// BLE
// ============================================================
BLEService imuService("12345678-1234-5678-1234-56789abcdef0");
BLECharacteristic commandChar("12345678-1234-5678-1234-56789abcdef4", BLERead | BLEWrite, 8);
BLEByteCharacteristic statusChar("12345678-1234-5678-1234-56789abcdef5", BLERead | BLENotify);
BLECharacteristic bulkChar("12345678-1234-5678-1234-56789abcdefc", BLERead | BLENotify, BULK_MAX);

static void setStatus(uint8_t newStatus) {
  if (newStatus == statusValue) return;            // 同じ値は送らない（転送中にサンプルごとに通知が増えないように）
  statusValue = newStatus;
  if (bleReady) statusChar.writeValue(statusValue);
}

// メタデータは BULK_MAX バイトに 0 を足して送る。通知は PC と決めた大きさ（MTU - 3）で切られ、
// writeValue は実際に送った長さを返すので、それで 1 回にまとめられるサンプル数を決める（PC は 16 バイト目までだけ読む）
static void sendDumpMeta() {
  if (!bleReady || isLogging) return;
  uint8_t p[BULK_MAX] = {0};
  writeU16LE(&p[0], 0xFFFE);
  p[2] = stopReason;
  writeU16LE(&p[3], imuCount);
  writeU16LE(&p[5], imuOverflowCount);
  p[7] = 1;
  p[8] = 16;
  p[9] = 6;                                        // プロトコル 6：まとめ送り（type 4）、範囲の再送。1 サンプルずつは 5 と同じ type 3
  writeU16LE(&p[10], IMU_LOG_CAP);
  writeU32LE(&p[12], SAMPLE_HZ);
  const int sent = bulkChar.writeValue(p, sizeof(p));
  const int n = (sent - BLOCK_HEADER) / SAMPLE_BYTES;
  blockSamples = (n >= 2) ? (uint8_t)n : 1;
  dumpMetaPending = false;
}

static void sendDumpTerminator() {
  if (!bleReady) return;
  uint8_t p[7] = {0};
  writeU16LE(&p[0], 0xFFFF);
  writeU16LE(&p[3], imuCount);
  writeU16LE(&p[5], imuOverflowCount);
  bulkChar.writeValue(p, sizeof(p));
  dumpActive = false;
  streamActive = false;
  setStatus(STATUS_DUMP_READY);
}

// サンプル（20 byte）：[seq u16][type=3][tMs u16][gx gy gz ax ay az : i16 x6][duty u8][mode u8][vbat u8, 20 mV]
static bool sendDumpSequence(uint16_t seq) {
  if (!dumpActive || !bleReady || isLogging || seq >= imuCount) return false;
  const ImuLog &r = imuBuf[seq];
  uint8_t p[20];
  writeU16LE(&p[0], seq);
  p[2] = 3;
  writeU16LE(&p[3], r.tMs);
  writeI16LE(&p[5], r.gx);  writeI16LE(&p[7], r.gy);  writeI16LE(&p[9], r.gz);
  writeI16LE(&p[11], r.ax); writeI16LE(&p[13], r.ay); writeI16LE(&p[15], r.az);
  p[17] = r.duty;
  p[18] = r.mode;
  p[19] = r.vbat;
  bulkChar.writeValue(p, sizeof(p));               // 取りこぼしは MATLAB が CMD_LOG_GET で再要求する
  setStatus(STATUS_DUMPING);
  return true;
}

// まとめ送り：[先頭の番号 u16][type=4][個数 u8] + 個数 x [tMs u16][gx gy gz ax ay az : i16 x6][duty][mode][vbat]
//   送った長さが足りなければ（PC が大きな通知を受け付けない）、1 サンプルずつに切り替えて同じ番号から送り直す
static bool sendDumpBlock(uint16_t seq, uint16_t end) {
  uint8_t p[BULK_MAX];
  uint8_t n = 0;
  for (; n < blockSamples && seq + n < end; n++) {
    const ImuLog &r = imuBuf[seq + n];
    uint8_t *q = &p[BLOCK_HEADER + SAMPLE_BYTES * n];
    writeU16LE(&q[0], r.tMs);
    writeI16LE(&q[2], r.gx);  writeI16LE(&q[4], r.gy);  writeI16LE(&q[6], r.gz);
    writeI16LE(&q[8], r.ax);  writeI16LE(&q[10], r.ay); writeI16LE(&q[12], r.az);
    q[14] = r.duty; q[15] = r.mode; q[16] = r.vbat;
  }
  writeU16LE(&p[0], seq);
  p[2] = 4;
  p[3] = n;
  const int len = BLOCK_HEADER + SAMPLE_BYTES * n;
  if (bulkChar.writeValue(p, len) < len) { blockSamples = 1; return false; }
  setStatus(STATUS_DUMPING);
  streamSequence = seq + n;
  return true;
}

static void serviceStream() {
  if (!streamActive || !bleConnected || isLogging) return;
  const uint16_t end = (streamEnd > 0 && streamEnd < imuCount) ? streamEnd : imuCount;
  for (uint8_t i = 0; i < STREAM_BURST; i++) {
    if (streamSequence >= end) { sendDumpTerminator(); return; }
    if (blockSamples >= 2) {
      if (!sendDumpBlock(streamSequence, end)) continue;     // 1 サンプルずつに切り替えた → 次の周回で送り直す
    } else {
      if (!sendDumpSequence(streamSequence)) { streamActive = false; return; }
      streamSequence++;
    }
    BLE.poll();
  }
}

// 設定の読み返し：[0xFFFD][番号 u8][float32 x 最大 4]、番号 255 は [0xFFFD][255][個数 u8][照合値 u32]
static void sendParams(uint8_t start) {
  uint8_t p[19] = {0};
  writeU16LE(&p[0], 0xFFFD);
  p[2] = start;
  if (start == 255) {
    p[3] = PARAM_N;
    writeU32LE(&p[4], paramHash());
    bulkChar.writeValue(p, 8);
    return;
  }
  uint8_t n = 0;
  for (; n < 4 && start + n < PARAM_N; n++) memcpy(&p[3 + 4 * n], PARAMS[start + n].value, 4);
  if (n > 0) bulkChar.writeValue(p, 3 + 4 * n);
}

static void onConnected(BLEDevice central) {
  (void)central;
  bleConnected = true;
  statusChar.writeValue(statusValue);
}

static void onDisconnected(BLEDevice central) {
  (void)central;
  bleConnected = false;
  streamActive = false;
  BLE.advertise();                                 // 切断後に電波を出し直す（次の接続のため）
}

static void onCommandWritten(BLEDevice central, BLECharacteristic characteristic) {
  (void)central; (void)characteristic;
  uint8_t b[8] = {0};
  int len = commandChar.valueLength();
  if (len < 1) return;
  if (len > (int)sizeof(b)) len = sizeof(b);
  commandChar.readValue(b, len);

  switch (b[0]) {
    case CMD_RUN_START:
      if (!isLogging) startRun((len >= 3) ? readU16LE(&b[1]) : RUN_DEFAULT_MS);
      break;
    case CMD_RUN_STOP:
      if (isLogging) { stopReason = STOP_COMMAND; stopRun(); }
      break;
    case CMD_PARAM_SET:
      if (!isLogging && len >= 6) { float v; memcpy(&v, &b[2], 4); setParam(b[1], v); }
      break;
    case CMD_PARAM_RESET:
      if (!isLogging) resetParams();
      break;
    case CMD_PARAM_GET:
      if (!isLogging && len >= 2) sendParams(b[1]);
      break;
    case CMD_LOG_REQUEST:
      if (!isLogging && imuCount > 0) { dumpActive = true; sendDumpMeta(); }
      break;
    case CMD_LOG_GET:
      if (!isLogging && len >= 3) {
        dumpActive = true;
        if (!sendDumpSequence(readU16LE(&b[1]))) sendDumpTerminator();
      }
      break;
    case CMD_LOG_ABORT:
      dumpActive = dumpMetaPending = streamActive = false;
      setStatus(STATUS_DUMP_READY);
      break;
    case CMD_STREAM_START:
      if (!isLogging && imuCount > 0) {
        streamSequence = (len >= 3) ? readU16LE(&b[1]) : 0;
        streamEnd = (len >= 5) ? readU16LE(&b[3]) : 0;
        dumpActive = true;
        sendDumpMeta();                                // 今の通知の大きさを測り直す（まとめる個数を決める）
        streamActive = true;
        setStatus(STATUS_DUMPING);
      }
      break;
    default:
      break;
  }
}

// ============================================================
// Initialization
// ============================================================
static bool initImu() {
  pinMode(IMU_EN_PIN, OUTPUT);
  digitalWrite(IMU_EN_PIN, HIGH);
  delay(30);
  Wire.begin();
  imuReady = (myIMU.begin() == 0);
  if (!imuReady) return false;
  Wire.setClock(400000);                           // 6 軸を 400 Hz で読むため I2C を 400 kHz に
  delay(80);
  return true;
}

static void initAntenna() {
  pinMode(RF_SW_PW_PIN, OUTPUT);
  digitalWrite(RF_SW_PW_PIN, HIGH);
  delay(100);
  pinMode(RF_SW_PIN, OUTPUT);
  digitalWrite(RF_SW_PIN, LOW);                    // 内蔵アンテナ
}

static bool initBle() {
  initAntenna();
  if (!BLE.begin()) { delay(100); if (!BLE.begin()) return false; }
  bleReady = true;
  BLE.setConnectionInterval(CONN_MIN_INTERVAL, CONN_MAX_INTERVAL);   // 接続したときに PC へ頼む
  BLE.setLocalName("Mini4AI-IMU");
  BLE.setDeviceName("Mini4AI-IMU");
  imuService.addCharacteristic(commandChar);
  imuService.addCharacteristic(statusChar);
  imuService.addCharacteristic(bulkChar);
  BLE.addService(imuService);
  BLE.setAdvertisedService(imuService);
  commandChar.setEventHandler(BLEWritten, onCommandWritten);
  BLE.setEventHandler(BLEConnected, onConnected);
  BLE.setEventHandler(BLEDisconnected, onDisconnected);
  commandChar.writeValue((uint8_t)0);
  statusChar.writeValue(STATUS_IDLE);
  uint8_t emptyBulk[3] = {0xFF, 0xFF, 0};
  bulkChar.writeValue(emptyBulk, sizeof(emptyBulk));
  BLE.advertise();
  lastBlePollMs = millis();
  return true;
}

// ============================================================
// Periodic
// ============================================================
static void serviceBle() {
  uint32_t nowMs = millis();
  if (!bleReady) return;
  if (!streamActive && (uint32_t)(nowMs - lastBlePollMs) < BLE_POLL_INTERVAL_MS) return;   // 転送中は毎回
  lastBlePollMs = nowMs;
  BLE.poll();
  if (bleConnected && dumpMetaPending) sendDumpMeta();
  serviceStream();
}

static void updateStatusLed() {
  uint32_t nowMs = millis();
  switch (statusValue) {
    case STATUS_LOGGING:    ledSet((nowMs / 100) % 2 == 0); break;  // 走行・記録中：速い点滅
    case STATUS_DUMPING:    ledSet((nowMs / 250) % 2 == 0); break;  // 転送中
    case STATUS_DUMP_READY: ledSet((nowMs / 600) % 2 == 0); break;  // 転送待ち
    case STATUS_IDLE:       ledSet((nowMs % 2000) < 100); break;    // 走行指示待ち：2 秒に 1 回短く
    default:                ledSet(true); break;                    // エラー：点灯
  }
}

void setup() {
  resetParams();
  pinMode(LED_BUILTIN, OUTPUT);
  ledSet(false);
  analogReadResolution(12);
  pinMode(PWM_PIN, OUTPUT);
  digitalWrite(PWM_PIN, LOW);
  motorWrite(0.0f);                                // 起動中はショートブレーキ（走り出さない）
  if (!initImu() || !initBle()) {
    statusValue = STATUS_ERROR;
    return;
  }
  setStatus(STATUS_IDLE);
}

void loop() {
  serviceControl();
  serviceBle();
  updateStatusLed();
}
