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
//   IMU の向き：シミュレーションと同じ「x 前、y 左、z 上」を前提にしています。
//   基板の付け方が違う場合は BODY_FROM_SENSOR を直してください（確かめ方は runFastest.m の説明）。
// ============================================================
#include <Arduino.h>
#include <Wire.h>
#include <ArduinoBLE.h>
#include <LSM6DS3.h>
#include <math.h>

// ============================================================
// 制御パラメーター（シミュレーションの lc_brake.py と同じ値・同じ意味）
// ============================================================
static const float START_WAIT_S = 2.0f;    // 走り出す前のブレーキ静止（ジャイロのゼロ点を測る）[s]
static const float RUN_DUTY     = 1.0f;    // 巡航デューティ 0..1（1 = 全力）
static const float BRAKE_DUTY   = 0.0f;    // ブレーキ中のデューティ（0 = 全力ショートブレーキ）
static const float BRAKE_S      = 0.12f;   // 登り口を検出してからのブレーキ時間 [s]
static const float CLIMB_DPS    = 200.0f;  // 登り口と判定する機首上げの角速度 [dps]
                                           //   v1 は 120。実機では発進時 150、カーブ 160 dps 前後の機首上げが出るため 200 に
                                           //   （実機の登り口は 480〜750 dps、シミュレーションは 290〜370 dps）
static const float REARM_S      = 0.7f;    // 同じ坂の別の段差を無視する時間 [s]
static const float LEAD_DEG     = 30.0f;   // 2 回目以降、登り口の何度手前でブレーキするか [deg]
static const float EARLY_S      = 0.12f;   // 手前ブレーキの長さ [s]
static const float WINDOW_DEG   = 45.0f;   // 登り口の向きから ±この範囲の機首上げだけを登り口とみなす [deg]
                                           //   v1 は 120。実機では 2 周後の向きのずれが約 30°、登り口の 60° 手前のカーブにも
                                           //   段差の揺れがあるため 45 に

// v2 で追加：発進時・カーブの段差での誤検出対策
static const float LAUNCH_IGNORE_S  = 0.4f;    // 走り出してからこの時間は登り口を探さない（発進の機首上げを無視）[s]
static const float FIRST_RAMP_DEG   = -172.0f; // スタート位置から見た最初の登り口の向き [deg]
                                               //   （実機 -171°、シミュレーション -173°。スタート位置を変えたら直す）
static const float FIRST_WINDOW_DEG = 90.0f;   // 最初の登り口は FIRST_RAMP_DEG ±この範囲でだけ探す [deg]

// IMU（センサーの軸）→ 車体の軸（x 前、y 左、z 上）。1 = センサー x、2 = y、3 = z、マイナスは逆向き
//   例：基板を 90° 回して付けた（センサー y が前、センサー x が右）なら {+2, -1, +3}
static const int8_t BODY_FROM_SENSOR[3] = {-1, -2, +3};   // 実機は基板が 180° 回った向き（2026-12-04 の全走行で確認）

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
static const uint8_t  STREAM_BURST   = 4;

// 転覆したら止める（コースアウトでひっくり返ったとき）
static const float    INVERTED_AZ_THRESHOLD_G  = -0.55f;
static const float    STILL_GYRO_THRESHOLD_DPS = 80.0f;
static const uint32_t INVERTED_STABLE_MS       = 700;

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
static const uint8_t CMD_STREAM_START = 6;   // 全サンプルを連続送信
static const uint8_t CMD_RUN_START = 7;      // 走行開始 [7, 走行ms(u16)]
static const uint8_t CMD_RUN_STOP = 8;       // すぐ止める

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
static void ledSet(bool on) { digitalWrite(LED_BUILTIN, on ? LOW : HIGH); }

// BLE の値は Characteristic を後ろで宣言しているので、前方宣言
static void setStatus(uint8_t newStatus);

static float bodyAxis(const float s[3], uint8_t i) {
  int8_t m = BODY_FROM_SENSOR[i];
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
  streamSequence = 0;
  invertedSinceMs = 0;
  logPhase = 0;

  for (int i = 0; i < 3; i++) { gSum[i] = aSum[i] = 0.0; gBias[i] = 0.0f; }
  biasN = 0;
  for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) Rlev[i][j] = (i == j) ? 1.0f : 0.0f;
  psi = 0.0f; rampKnown = false;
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

  if (mode != MODE_WAIT && mode != MODE_STOP && t >= tRun) {
    setMode(MODE_STOP, t);                         // 走行時間が来た → ショートブレーキで止める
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
        psi = 0.0f;
        setMode(MODE_RUN, t);
      }
      break;
    case MODE_RUN: {
      motorWrite(RUN_DUTY);
      bool haveToGo = false;
      float toGo = 0.0f;
      if (rampKnown) {
        float d = (psiRamp < 0.0f) ? -1.0f : 1.0f; // 右回りのコースでは向きがマイナスに進む
        toGo = d * (psiRamp + d * 720.0f - psi);   // 次に登り口が来るまでの残りの向き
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
      if (el > BRAKE_S) setMode(MODE_AFTER, t);
      break;
    case MODE_AFTER:                               // 全力、同じ坂ではもうブレーキしない
      motorWrite(RUN_DUTY);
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
    setMode(MODE_STOP, (nowUs - runStartUs) / 1e6f);
    return;
  }
  if (imuCount % VBAT_DECIMATION == 0) vbatLast = readVbat();
  ImuLog &r = imuBuf[imuCount++];
  uint32_t ms = (nowUs - runStartUs) / 1000UL;
  r.tMs = (uint16_t)(ms > 0xFFFF ? 0xFFFF : ms);
  r.gx = floatToI16(g[0], 10.0f); r.gy = floatToI16(g[1], 10.0f); r.gz = floatToI16(g[2], 10.0f);
  r.ax = floatToI16(a[0], 1000.0f); r.ay = floatToI16(a[1], 1000.0f); r.az = floatToI16(a[2], 1000.0f);
  r.duty = (uint8_t)lroundf(duty * 255.0f);
  r.mode = (uint8_t)mode;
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

  if (++logPhase >= LOG_DECIMATION) { logPhase = 0; appendLog(nowUs, g, a); }

  // 転覆して止まっている → 止める（走行中のみ）
  if (mode != MODE_WAIT) {
    float gm = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
    uint32_t nowMs = millis();
    if (a[2] <= INVERTED_AZ_THRESHOLD_G && gm <= STILL_GYRO_THRESHOLD_DPS) {
      if (invertedSinceMs == 0) invertedSinceMs = nowMs;
      if ((uint32_t)(nowMs - invertedSinceMs) >= INVERTED_STABLE_MS) stopRun();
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
BLECharacteristic bulkChar("12345678-1234-5678-1234-56789abcdefc", BLERead | BLENotify, 32);

static void setStatus(uint8_t newStatus) {
  statusValue = newStatus;
  if (bleReady) statusChar.writeValue(statusValue);
}

static void sendDumpMeta() {
  if (!bleReady || isLogging) return;
  uint8_t p[16] = {0};
  writeU16LE(&p[0], 0xFFFE);
  writeU16LE(&p[3], imuCount);
  writeU16LE(&p[5], imuOverflowCount);
  p[7] = 1;
  p[8] = 16;
  p[9] = 4;                                        // プロトコル 4：サンプルにデューティ・モード・電池電圧を含む（type 3）
  writeU16LE(&p[10], IMU_LOG_CAP);
  writeU32LE(&p[12], SAMPLE_HZ);
  bulkChar.writeValue(p, sizeof(p));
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

static void serviceStream() {
  if (!streamActive || !bleConnected || isLogging) return;
  for (uint8_t i = 0; i < STREAM_BURST; i++) {
    if (streamSequence >= imuCount) { sendDumpTerminator(); return; }
    if (!sendDumpSequence(streamSequence)) { streamActive = false; return; }
    streamSequence++;
    BLE.poll();
  }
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
      if (isLogging) stopRun();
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
        dumpActive = true;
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
  if (!bleReady || (uint32_t)(nowMs - lastBlePollMs) < BLE_POLL_INTERVAL_MS) return;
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
