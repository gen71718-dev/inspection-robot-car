// ============================================================
// 巡检避障车 下位机固件 v0
// 板卡：ESP32 DevKit V1 (30pin, ESP32-D0WD-V3, CP2102, COM3)
// ============================================================
// 接线（30 针排针，电机/编码器全部走右侧一列 + D23）：
//   TB6612  A路: PWMA=25  AIN1=26  AIN2=27
//           B路: PWMB=13  BIN1=32  BIN2=33
//           STBY=23
//   编码器 左: A=34  B=35     右: A=36  B=39   (VCC 接 3V3，不要 5V)
//   OLED  左列排针: VCC->3V3  GND->GND  SCL->D22  SDA->D21
//   板载 LED = 2
// ============================================================
// 串口协议 921600 8N1，按行（\n 结尾）：
//   上位机 -> ESP32:  C,<v_mm_s>,<w_mrad_s>   20Hz 目标速度（闭环：编码器 PI）
//                     M,0|1                  电机输出总开关（上电默认 0）
//                     Z                      清零里程计与编码器
//                     P                      ping -> PONG
//                     B,0|1                  雷达透传模式开关（1=原始字节直通）
//                     D                      3 秒原始引脚电平采样，排查编码器 A/B
//                     ?                      版本信息
//   ESP32 -> 上位机:  O,<x_mm>,<y_mm>,<th_mrad>,<v>,<w>   20Hz 里程计（普通模式）
//                     E,<cntL>,<cntR>                       5Hz 原始计数（普通模式）
//   桥模式 B,1：雷达原始字节直通，同时每 50ms 插入 20 字节二进制里程计包：
//                     A5 5A 01 x(i32) y(i32) th(i32) v(i16) w(i16) crc8
//                     （与 0x54 0x2C 雷达帧在接收端按各自帧头分流）
// 安全：超过 500ms 没收到 C 指令，电机输出归零；上电默认不使能。
// 921600 是必需的：LD06 持续输出约 21KB/s，115200 只有约 11.5KB/s 会丢字节。

#include <Arduino.h>
#include <Wire.h>
#include <stdarg.h>

// ---------------- 配置区 ----------------
static const int PIN_PWMA = 25, PIN_AIN1 = 26, PIN_AIN2 = 27;
static const int PIN_PWMB = 13, PIN_BIN1 = 32, PIN_BIN2 = 33;
static const int PIN_STBY = 23;
static const int PIN_LA = 34, PIN_LB = 35;
static const int PIN_RA = 36, PIN_RB = 39;
static const int PIN_LED = 2;

// 雷达转接板数据脚损坏后，LD06 直连 UART2，由本机转发原始字节
static const int PIN_LIDAR_RX = 16;
static const int PIN_LIDAR_TX = 17;
// 本机雷达实测波特率为 222222（8MHz/36），标准 LD06 为 230400：
// 用 230400 接收时每字节约 6% 误码、CRC 通过率只有 5%，222222 下接近 100%
static const uint32_t LIDAR_BAUD = 222222;

static const float WHEEL_D_MM = 65.0f;       // 轮径，实测后用卷尺核对
static const float TRACK_MM   = 145.0f;      // 两轮中心距，实测
static const float COUNTS_PER_REV = 576.0f;  // 电机 3PPR × 减速比 48 × 4 倍频
static const int SIGN_L = -1;                // 前进时计数为负，取反
static const int SIGN_R = -1;
static const int DIR_A = -1;                 // 左电机物理反装，输出取反
static const int DIR_B = 1;
// 前馈模型：2026-12-12 空载两点 PWM68→264、PWM128→581，带载实测低 PWM 欠速，
// 2026-12-13 按地面工况重标为 20 + |v|/4.3（让两轮同时挣脱静摩擦）
static const float PWM_DEADBAND = 20.0f;     // 起转死区（带载）
static const float MM_S_PER_PWM = 4.3f;      // 每 1 PWM 的轮速增量

// 轮速闭环：C 指令给的是目标轮速，编码器实测轮速做 PI
static const float CTRL_KP = 0.15f;          // PWM per mm/s
static const float CTRL_KI = 0.9f;           // PWM per (mm/s·s)
static const float CTRL_I_LIMIT = 140.0f;    // 积分限幅（PWM）
static const float CTRL_MAX_V = 1000.0f;     // 目标轮速上限 mm/s
static const float CTRL_ACC = 600.0f;        // 目标轮速斜率 mm/s²，压起步冲击
static const unsigned long CTRL_MS = 20;

static const unsigned long CMD_TIMEOUT_MS = 500;
static const unsigned long ODOM_MS = 50;
static const unsigned long ENC_MS = 200;
// ----------------------------------------

volatile long cntL = 0, cntR = 0;
volatile unsigned long isrCount = 0;
static void IRAM_ATTR isrLA() { isrCount++; cntL += (digitalRead(PIN_LA) == digitalRead(PIN_LB)) ? 1 : -1; }
static void IRAM_ATTR isrLB() { isrCount++; cntL += (digitalRead(PIN_LA) != digitalRead(PIN_LB)) ? 1 : -1; }
static void IRAM_ATTR isrRA() { isrCount++; cntR += (digitalRead(PIN_RA) == digitalRead(PIN_RB)) ? 1 : -1; }
static void IRAM_ATTR isrRB() { isrCount++; cntR += (digitalRead(PIN_RA) != digitalRead(PIN_RB)) ? 1 : -1; }

float x_mm = 0, y_mm = 0, th_rad = 0;
float lastV_mm = 0, lastW_mrad = 0;
long lastL = 0, lastR = 0;
unsigned long lastOdomMs = 0, lastEncMs = 0, lastCmdMs = 0, lastBlinkMs = 0;
unsigned long lastBridgeOdoMs = 0;

bool motorEnabled = false;
bool bridgeMode = false;
float cmdV = 0, cmdW = 0;
float integL = 0, integR = 0;               // 闭环积分项
float tgtLCur = 0, tgtRCur = 0;             // 斜率限制后的当前目标轮速
int pwmOutL = 0, pwmOutR = 0;               // 闭环输出，OLED 可查
long lastCtrlCntL = 0, lastCtrlCntR = 0;
unsigned long lastCtrlMs = 0;
// 低速时 20ms 窗口只有 2~3 个计数（1 计数≈29mm/s），用 5 步 100ms 窗口平滑量化
static const uint8_t ACT_WIN = 5;
long cntHistL[ACT_WIN], cntHistR[ACT_WIN];
uint8_t histIdx = 0, histCnt = 0;
char lineBuf[64];
uint8_t lineLen = 0;
unsigned long lastOledMs = 0;

// ---------------- OLED 状态屏（SSD1306 128x64, I2C 400kHz） ----------------
// 8 页 × 128 列帧缓冲，每页一行 5x7 文字（21 字符）。地址 0x3C/0x3D 自动探测。
static const int PIN_OLED_SDA = 21;
static const int PIN_OLED_SCL = 22;
static uint8_t oledAddr = 0;
static bool oledOk = false;
static uint8_t oledBuf[8][128];

// 5x7 字库（列优先，bit0 在顶部），只收 ASCII 32..90，小写显示时自动转大写
static const uint8_t FONT5X7[59][5] = {
  {0x00,0x00,0x00,0x00,0x00}, // ' '
  {0x00,0x00,0x5F,0x00,0x00}, // !
  {0x00,0x07,0x00,0x07,0x00}, // "
  {0x14,0x7F,0x14,0x7F,0x14}, // #
  {0x24,0x2A,0x7F,0x2A,0x12}, // $
  {0x23,0x13,0x08,0x64,0x62}, // %
  {0x36,0x49,0x55,0x22,0x50}, // &
  {0x00,0x05,0x03,0x00,0x00}, // '
  {0x00,0x1C,0x22,0x41,0x00}, // (
  {0x00,0x41,0x22,0x1C,0x00}, // )
  {0x14,0x08,0x3E,0x08,0x14}, // *
  {0x08,0x08,0x3E,0x08,0x08}, // +
  {0x00,0x50,0x30,0x00,0x00}, // ,
  {0x08,0x08,0x08,0x08,0x08}, // -
  {0x00,0x60,0x60,0x00,0x00}, // .
  {0x20,0x10,0x08,0x04,0x02}, // /
  {0x3E,0x51,0x49,0x45,0x3E}, // 0
  {0x00,0x42,0x7F,0x40,0x00}, // 1
  {0x42,0x61,0x51,0x49,0x46}, // 2
  {0x21,0x41,0x45,0x4B,0x31}, // 3
  {0x18,0x14,0x12,0x7F,0x10}, // 4
  {0x27,0x45,0x45,0x45,0x39}, // 5
  {0x3C,0x4A,0x49,0x49,0x30}, // 6
  {0x01,0x71,0x09,0x05,0x03}, // 7
  {0x36,0x49,0x49,0x49,0x36}, // 8
  {0x06,0x49,0x49,0x29,0x1E}, // 9
  {0x00,0x36,0x36,0x00,0x00}, // :
  {0x00,0x56,0x36,0x00,0x00}, // ;
  {0x08,0x14,0x22,0x41,0x00}, // <
  {0x14,0x14,0x14,0x14,0x14}, // =
  {0x00,0x41,0x22,0x14,0x08}, // >
  {0x02,0x01,0x51,0x09,0x06}, // ?
  {0x32,0x49,0x79,0x41,0x3E}, // @
  {0x7E,0x11,0x11,0x11,0x7E}, // A
  {0x7F,0x49,0x49,0x49,0x36}, // B
  {0x3E,0x41,0x41,0x41,0x22}, // C
  {0x7F,0x41,0x41,0x22,0x1C}, // D
  {0x7F,0x49,0x49,0x49,0x41}, // E
  {0x7F,0x09,0x09,0x09,0x01}, // F
  {0x3E,0x41,0x49,0x49,0x7A}, // G
  {0x7F,0x08,0x08,0x08,0x7F}, // H
  {0x00,0x41,0x7F,0x41,0x00}, // I
  {0x20,0x40,0x41,0x3F,0x01}, // J
  {0x7F,0x08,0x14,0x22,0x41}, // K
  {0x7F,0x40,0x40,0x40,0x40}, // L
  {0x7F,0x02,0x0C,0x02,0x7F}, // M
  {0x7F,0x04,0x08,0x10,0x7F}, // N
  {0x3E,0x41,0x41,0x41,0x3E}, // O
  {0x7F,0x09,0x09,0x09,0x06}, // P
  {0x3E,0x41,0x51,0x21,0x5E}, // Q
  {0x7F,0x09,0x19,0x29,0x46}, // R
  {0x46,0x49,0x49,0x49,0x31}, // S
  {0x01,0x01,0x7F,0x01,0x01}, // T
  {0x3F,0x40,0x40,0x40,0x3F}, // U
  {0x1F,0x20,0x40,0x20,0x1F}, // V
  {0x3F,0x40,0x38,0x40,0x3F}, // W
  {0x63,0x14,0x08,0x14,0x63}, // X
  {0x07,0x08,0x70,0x08,0x07}, // Y
  {0x61,0x51,0x49,0x45,0x43}, // Z
};

static void oledCmd(uint8_t c) {
  Wire.beginTransmission(oledAddr);
  Wire.write((uint8_t)0x00);
  Wire.write(c);
  Wire.endTransmission();
}

static void oledInit() {
  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL);
  Wire.setClock(400000);
  // 上电瞬间屏可能还没就绪，探测失败会重试，避免一次失败整场黑屏
  const uint8_t cand[2] = {0x3C, 0x3D};
  for (uint8_t attempt = 0; attempt < 3 && !oledOk; attempt++) {
    if (attempt) delay(30);
    for (uint8_t i = 0; i < 2 && !oledOk; i++) {
      Wire.beginTransmission(cand[i]);
      if (Wire.endTransmission() == 0) { oledAddr = cand[i]; oledOk = true; }
    }
  }
  if (!oledOk) return;
  static const uint8_t seq[] = {
    0xAE, 0x20, 0x00, 0xB0, 0xC8, 0x00, 0x10, 0x40, 0x81, 0xCF,
    0xA1, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3, 0x00, 0xD5, 0x80, 0xD9,
    0xF1, 0xDA, 0x12, 0xDB, 0x40, 0x8D, 0x14, 0xAF };
  for (uint8_t v : seq) oledCmd(v);
  memset(oledBuf, 0, sizeof(oledBuf));
}

static void oledText(uint8_t x, uint8_t page, const char *s) {
  while (*s && x <= 122) {
    char c = *s++;
    if (c >= 'a' && c <= 'z') c -= 32;
    const uint8_t *g = (c >= 32 && c <= 90) ? FONT5X7[c - 32] : FONT5X7[0];
    for (uint8_t i = 0; i < 5; i++) oledBuf[page][x + i] = g[i];
    oledBuf[page][x + 5] = 0;
    x += 6;
  }
}

static void oledRow(uint8_t page, const char *fmt, ...) {
  memset(oledBuf[page], 0, 128);
  char t[24];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(t, sizeof(t), fmt, ap);
  va_end(ap);
  oledText(0, page, t);
}

// 页 0 链路模式 / 1 使能与看门狗 / 2 速度指令 / 3 编码器 / 4 里程计 /
// 页 5 航向 / 6 标定参数与雷达波特率 / 7 运行时长
static void oledUpdate() {
  if (!oledOk) return;
  bool wdStop = motorEnabled && (millis() - lastCmdMs > CMD_TIMEOUT_MS);
  oledRow(0, "LINK %s", bridgeMode ? "BRIDGE" : "USB");
  oledRow(1, "M:%d WD:%s", motorEnabled ? 1 : 0, wdStop ? "STOP" : "OK");
  oledRow(2, "V%+d W%+d", (int)cmdV, (int)cmdW);
  oledRow(3, "L%+ld R%+ld", (long)cntL, (long)cntR);
  oledRow(4, "X%+ld Y%+ld", (long)x_mm, (long)y_mm);
  oledRow(5, "TH%+ldmR", (long)(th_rad * 1000.0f));
  oledRow(6, "CPR%d LDR%lu", (int)COUNTS_PER_REV, (unsigned long)LIDAR_BAUD);
  unsigned long up = millis() / 1000;
  oledRow(7, "UP %02lu:%02lu:%02lu", up / 3600, (up / 60) % 60, up % 60);
}

static void oledFlush() {
  if (!oledOk) return;
  for (uint8_t page = 0; page < 8; page++) {
    oledCmd(0xB0 | page);
    oledCmd(0x00);
    oledCmd(0x10);
    for (uint8_t half = 0; half < 2; half++) {
      Wire.beginTransmission(oledAddr);
      Wire.write((uint8_t)0x40);
      Wire.write(&oledBuf[page][half * 64], 64);
      Wire.endTransmission();
    }
  }
}

void setMotorA(int p) {
  p *= DIR_A;
  digitalWrite(PIN_AIN1, p >= 0 ? HIGH : LOW);
  digitalWrite(PIN_AIN2, p >= 0 ? LOW : HIGH);
  ledcWrite(PIN_PWMA, abs(p));
}
void setMotorB(int p) {
  p *= DIR_B;
  digitalWrite(PIN_BIN1, p >= 0 ? HIGH : LOW);
  digitalWrite(PIN_BIN2, p >= 0 ? LOW : HIGH);
  ledcWrite(PIN_PWMB, abs(p));
}

void stopMotors() {
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, LOW);
}

void setEnabled(bool on) {
  motorEnabled = on;
  digitalWrite(PIN_STBY, on ? HIGH : LOW);
  if (!on) stopMotors();
}

// 单轮 PI：前馈打底 + 比例 + 积分。err 按目标方向归一，>0 表示偏慢。
// 输出幅值限制在 [0,255]，方向由目标符号决定（反向过冲时只降到 0，不反拖）。
static int wheelPwm(float tgt, float act, float dt, float *integ) {
  if (fabsf(tgt) < 2.0f) { *integ = 0; return 0; }
  float dir = (tgt > 0) ? 1.0f : -1.0f;
  float err = (tgt - act) * dir;
  float ff = PWM_DEADBAND + fabsf(tgt) / MM_S_PER_PWM;
  *integ += err * dt;
  *integ = constrain(*integ, -CTRL_I_LIMIT, CTRL_I_LIMIT);
  float p = ff + CTRL_KP * err + CTRL_KI * (*integ);
  if (p < 0) p = 0;
  if (p > 255) p = 255;
  return (int)(dir * p);
}

// 每 CTRL_MS 调一次：目标轮速 <- C 指令，实际轮速 <- 编码器增量
static void controlStep(unsigned long dtMs) {
  float dt = dtMs / 1000.0f;
  long l, r;
  noInterrupts(); l = cntL; r = cntR; interrupts();
  long dl = l - lastCtrlCntL, dr = r - lastCtrlCntR;
  lastCtrlCntL = l; lastCtrlCntR = r;

  if (!motorEnabled) {
    integL = integR = 0;
    tgtLCur = tgtRCur = 0;
    pwmOutL = pwmOutR = 0;
    histCnt = 0;
    stopMotors();
    return;
  }
  // 实测 a(正 w) 右转：电机 A/B 与编码器左右通道互换，差速取反
  float w = -cmdW / 1000.0f;
  float desL = constrain(cmdV - w * TRACK_MM / 2.0f, -CTRL_MAX_V, CTRL_MAX_V);
  float desR = constrain(cmdV + w * TRACK_MM / 2.0f, -CTRL_MAX_V, CTRL_MAX_V);
  float step = CTRL_ACC * dt;
  tgtLCur += constrain(desL - tgtLCur, -step, step);
  tgtRCur += constrain(desR - tgtRCur, -step, step);
  if (fabsf(desL) < 2.0f) tgtLCur = 0;
  if (fabsf(desR) < 2.0f) tgtRCur = 0;

  float actL, actR;
  if (histCnt >= ACT_WIN) {
    float win = ACT_WIN * CTRL_MS / 1000.0f;
    actL = (float)((l - cntHistL[histIdx]) * SIGN_L) / COUNTS_PER_REV * PI * WHEEL_D_MM / win;
    actR = (float)((r - cntHistR[histIdx]) * SIGN_R) / COUNTS_PER_REV * PI * WHEEL_D_MM / win;
  } else {
    actL = (float)(dl * SIGN_L) / COUNTS_PER_REV * PI * WHEEL_D_MM / dt;
    actR = (float)(dr * SIGN_R) / COUNTS_PER_REV * PI * WHEEL_D_MM / dt;
  }
  cntHistL[histIdx] = l;
  cntHistR[histIdx] = r;
  histIdx = (histIdx + 1) % ACT_WIN;
  if (histCnt < ACT_WIN) histCnt++;

  pwmOutL = wheelPwm(tgtLCur, actL, dt, &integL);
  pwmOutR = wheelPwm(tgtRCur, actR, dt, &integR);
  setMotorA(pwmOutL);
  setMotorB(pwmOutR);
}

static uint8_t crc8(const uint8_t *d, uint8_t n) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < n; i++) {
    crc ^= d[i];
    for (uint8_t j = 0; j < 8; j++)
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x4D) : (uint8_t)(crc << 1);
  }
  return crc;
}

static void updateOdom(float dt) {
  long l, r;
  noInterrupts(); l = cntL; r = cntR; interrupts();
  long dl = l - lastL, dr = r - lastR;
  lastL = l; lastR = r;

  float dL = (float)(dl * SIGN_L) / COUNTS_PER_REV * PI * WHEEL_D_MM;
  float dR = (float)(dr * SIGN_R) / COUNTS_PER_REV * PI * WHEEL_D_MM;
  float ds = (dL + dR) / 2.0f;
  float dth = (dL - dR) / TRACK_MM;   // 与差速取反配套，保证 odom 正=逆时针

  x_mm += ds * cos(th_rad + dth / 2.0f);
  y_mm += ds * sin(th_rad + dth / 2.0f);
  th_rad += dth;

  lastV_mm = ds / dt;
  lastW_mrad = dth / dt * 1000.0f;
}

// 桥模式专用：20 字节二进制里程计包，插在雷达字节流里
// A5 5A | 01 | x_mm(i32) y_mm(i32) th_mrad(i32) v_mm_s(i16) w_mrad_s(i16) | crc8(0x4D)
static void sendOdomPacket() {
  uint8_t p[20];
  p[0] = 0xA5; p[1] = 0x5A; p[2] = 0x01;
  int32_t xi = (int32_t)x_mm, yi = (int32_t)y_mm, ti = (int32_t)(th_rad * 1000.0f);
  int16_t v = (int16_t)lastV_mm, w = (int16_t)lastW_mrad;
  memcpy(p + 3, &xi, 4);
  memcpy(p + 7, &yi, 4);
  memcpy(p + 11, &ti, 4);
  memcpy(p + 15, &v, 2);
  memcpy(p + 17, &w, 2);
  p[19] = crc8(p + 2, 17);
  Serial.write(p, sizeof(p));
}

void handleLine(char *s) {
  while (*s == ' ') s++;
  char c = s[0];
  if (c == 'C' && s[1] == ',') {
    char *p1 = s + 2;
    char *p2 = strchr(p1, ',');
    if (!p2) return;
    *p2 = 0;
    cmdV = atof(p1);
    cmdW = atof(p2 + 1);
    lastCmdMs = millis();
  } else if (c == 'M' && s[1] == ',') {
    setEnabled(atoi(s + 2) != 0);
    Serial.printf("OK,M,%d\n", motorEnabled ? 1 : 0);
    oledUpdate(); oledFlush();
  } else if (c == 'Z') {
    noInterrupts();
    cntL = 0;
    cntR = 0;
    interrupts();
    x_mm = y_mm = th_rad = 0;
    lastL = lastR = 0;
    lastCtrlCntL = lastCtrlCntR = 0;
    integL = integR = 0;
    histCnt = 0;
    Serial.println("OK,Z");
    oledUpdate(); oledFlush();
  } else if (c == 'P') {
    Serial.println("PONG");
  } else if (c == 'D') {
    unsigned long t0 = millis();
    while (millis() - t0 < 3000) {
      Serial.printf("D,%d,%d,%d,%d\n",
                    digitalRead(PIN_LA), digitalRead(PIN_LB),
                    digitalRead(PIN_RA), digitalRead(PIN_RB));
      delay(4);
    }
    Serial.printf("OK,D,%ld,%ld\n", cntL, cntR);
  } else if (c == 'B' && s[1] == ',') {
    bool on = atoi(s + 2) != 0;
    if (on != bridgeMode) {
      bridgeMode = on;
      if (on) {
        setEnabled(false); stopMotors(); cmdV = 0; cmdW = 0;
        lastBridgeOdoMs = millis();
      } else {
        lastOdomMs = millis();
      }
    }
    Serial.printf("OK,B,%d\n", bridgeMode ? 1 : 0);
    oledUpdate(); oledFlush();
  } else if (c == 'X') {
    detachInterrupt(digitalPinToInterrupt(PIN_LA));
    detachInterrupt(digitalPinToInterrupt(PIN_LB));
    detachInterrupt(digitalPinToInterrupt(PIN_RA));
    detachInterrupt(digitalPinToInterrupt(PIN_RB));
    Serial.println("OK,X");
  } else if (c == 'Y') {
    attachInterrupt(digitalPinToInterrupt(PIN_LA), isrLA, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_LB), isrLB, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_RA), isrRA, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_RB), isrRB, CHANGE);
    Serial.println("OK,Y");
  } else if (c == 'I') {
    unsigned long c0 = isrCount, t0 = millis();
    while (millis() - t0 < 100) {}
    Serial.printf("I,%lu\n", isrCount - c0);
  } else if (c == 'R' && s[1] == ',') {
    long b = atol(s + 2);
    if (b >= 9600 && b <= 2000000) {
      Serial2.end();
      Serial2.setRxBufferSize(4096);
      Serial2.begin((uint32_t)b, SERIAL_8N1, PIN_LIDAR_RX, PIN_LIDAR_TX);
      Serial.printf("OK,R,%ld\n", b);
    }
  } else if (c == 'L') {
    // 本机自检：直接统计 UART2 收到的 LD06 帧与 CRC，排除 USB 链路影响
    while (Serial2.available()) Serial2.read();
    uint8_t f[47];
    int n = 0, total = 0, ok = 0;
    unsigned long t0 = millis();
    while (millis() - t0 < 1000) {
      if (!Serial2.available()) continue;
      uint8_t b = Serial2.read();
      if (n == 0) { if (b == 0x54) f[n++] = b; continue; }
      if (n == 1) { if (b == 0x2C) f[n++] = b; else n = 0; continue; }
      f[n++] = b;
      if (n == 47) {
        uint8_t crc = 0;
        for (int i = 0; i < 46; i++) {
          crc ^= f[i];
          for (int j = 0; j < 8; j++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x4D) : (uint8_t)(crc << 1);
        }
        total++;
        if (crc == f[46]) ok++;
        n = 0;
      }
    }
    Serial.printf("L,%d,%d\n", total, ok);
  } else if (c == '?') {
    Serial.printf("INFO,v3,CPR=%d,WD=%lu,EN=%d,CTRL=PI\n", (int)COUNTS_PER_REV,
                  CMD_TIMEOUT_MS, motorEnabled ? 1 : 0);
  }
}

void setup() {
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_LED, OUTPUT);

  ledcAttach(PIN_PWMA, 20000, 8);
  ledcAttach(PIN_PWMB, 20000, 8);
  stopMotors();

  pinMode(PIN_LA, INPUT); pinMode(PIN_LB, INPUT);
  pinMode(PIN_RA, INPUT); pinMode(PIN_RB, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_LA), isrLA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_LB), isrLB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_RA), isrRA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_RB), isrRB, CHANGE);

  Serial2.setRxBufferSize(4096);
  Serial2.begin(LIDAR_BAUD, SERIAL_8N1, PIN_LIDAR_RX, PIN_LIDAR_TX);

  Serial.setTxBufferSize(4096);
  Serial.begin(921600);

  oledInit();
  Serial.printf("OLED,%d,0x%02X\n", oledOk ? 1 : 0, oledAddr);
  oledUpdate(); oledFlush();

  Serial.println("BOOT,esp32_robot,v1");
  Serial.printf("PINS,PWMA=%d,PWMB=%d,LA=%d,RA=%d,SDA=%d,SCL=%d\n",
                PIN_PWMA, PIN_PWMB, PIN_LA, PIN_RA, PIN_OLED_SDA, PIN_OLED_SCL);
  lastCmdMs = millis();
  lastOledMs = millis();
  lastCtrlMs = millis();
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (lineLen > 0) { lineBuf[lineLen] = 0; handleLine(lineBuf); lineLen = 0; }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = ch;
    }
  }

  unsigned long now = millis();

  // 看门狗与闭环控制在两种模式下都要工作（建图/遥控时雷达透传与电机并存）
  if (now - lastCmdMs > CMD_TIMEOUT_MS) { cmdV = 0; cmdW = 0; }
  if (now - lastCtrlMs >= CTRL_MS) {
    controlStep(now - lastCtrlMs);
    lastCtrlMs = now;
  }

  if (bridgeMode) {
    int space = Serial.availableForWrite();
    while (space > 0 && Serial2.available()) {
      uint8_t buf[128];
      int n = Serial2.read(buf, space < (int)sizeof(buf) ? space : (int)sizeof(buf));
      if (n <= 0) break;
      Serial.write(buf, n);
      space -= n;
    }
    // 雷达约 21KB/s 几乎占满串口，插入包大概率落在某一帧中间，
    // 该帧 CRC 失败后接收端会自行重同步，只损失一帧（约 0.5 个点）
    if (now - lastBridgeOdoMs >= ODOM_MS) {
      float dt = (now - lastBridgeOdoMs) / 1000.0f;
      lastBridgeOdoMs = now;
      updateOdom(dt);
      sendOdomPacket();
    }
    if (now - lastOledMs >= (oledOk ? 500 : 5000)) {
      lastOledMs = now;
      if (!oledOk) {
        oledInit();
        if (oledOk) Serial.printf("OLED,1,0x%02X\n", oledAddr);
      }
      oledUpdate(); oledFlush();
    }
    if (now - lastBlinkMs >= 500) {
      lastBlinkMs = now;
      digitalWrite(PIN_LED, !digitalRead(PIN_LED));
    }
    return;
  }

  if (now - lastOdomMs >= ODOM_MS) {
    float dt = (now - lastOdomMs) / 1000.0f;
    lastOdomMs = now;
    updateOdom(dt);
    Serial.printf("O,%ld,%ld,%ld,%d,%d\n", (long)x_mm, (long)y_mm,
                  (long)(th_rad * 1000.0f), (int)lastV_mm, (int)lastW_mrad);
  }

  if (now - lastEncMs >= ENC_MS) {
    lastEncMs = now;
    long l, r;
    noInterrupts(); l = cntL; r = cntR; interrupts();
    Serial.printf("E,%ld,%ld\n", l, r);
  }

  if (now - lastOledMs >= (oledOk ? 250 : 5000)) {
    lastOledMs = now;
    if (!oledOk) {
      oledInit();
      if (oledOk) Serial.printf("OLED,1,0x%02X\n", oledAddr);
    }
    oledUpdate(); oledFlush();
  }

  if (now - lastBlinkMs >= 500) {
    lastBlinkMs = now;
    digitalWrite(PIN_LED, !digitalRead(PIN_LED));
  }
}
