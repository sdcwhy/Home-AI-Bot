/**
 * HOME_AI_BOT.ino — Arduino UNO Q 一体化固件
 * = UNOQ_SERVO (HW-170 PCA9685 舵机) + UNOQ_MX1508 (坦克 4 轮)
 *   + UNOQ_147TFT (1.47寸 GC9307 屏) + SEN0628 (8x8 矩阵超声波, I2C 0x33)
 *
 * 硬件 (同一块 UNO Q):
 *   [舵机] HW-170 (PCA9685): Qwiic 座 pin3=SDA(PD13) pin4=SCL(PD12) I2C4, VCC=+5V, GND
 *     CH1/CH2 = S90 180度 (OUT1/OUT2 脚), CH3 = 20kg 360度 (OUT3 脚), I2C 默认地址 0x40
 *   [电机] MX1508 4通道: D2=IN1 前轴正, D3=IN2 前轴反, D4=IN3 后轴正, D5=IN4 后轴反, +5V/GND 共地
 *     (IN 3.3V 可直驱; 轴不对应 MAP 命令改, 不用重烧)
 *   [屏] 1.47寸 GC9307 172x320, 8针软件位灌 SPI:
 *     SCK=D12 MOSI=D11 CS=D8 DC=D7 RST=D6 BL=D9 (PWM), GND, VCC=3V3 或 5V (看屏背面标注)
 *   [超声波] SEN0628 8x8 矩阵: 与 HW-170 共用 Qwiic/I2C4 总线 (SDA/SCL), +5V/GND 共地, I2C 地址 0x33
 *
 * 上电行为:
 *   舵机 -> 安全位置 (CH3 停止点 1500us, CH1/CH2 限幅中间)
 *   SEN0628 -> 8x8 模式初始化 (5 秒稳定时间)
 *   屏 -> v17 原布局: Digikey(红粗) / 2026 / Home AI Bot(白) 三行 + 四圈循环边框,
 *          底部距离条 "D <min> mm" (低于阈值变红), 每 500ms 刷新
 *   避障: 最小距离 < 阈值 (默认 100, 传感器原始单位, U 命令改) -> F 前进不发
 *
 * 串口 115200 8N1 命令 (每行一条, 单字符命令收到立即执行无需回车):
 *   [通用] S=全停 (电机停 + 舵机安全位)  S <ch>=停该舵机通道
 *          I=总状态 (电机/舵机/超声波/背光)  H=帮助
 *   [电机] F <ms> 前进 IN1+IN4 (受避障拦截)  B <ms> 后退 IN2+IN3
 *          N <ms> 左转 IN1+IN3  E <ms> 右转 IN2+IN4 (默认500ms, 全自动停, S 提前停)
 *          1-4 <ms> 单轴  MAP <1-4> <pin0-13> 改轮->引脚映射
 *   [舵机] A <ch> <角度> [速度%] 180度舵机 (钳位到限幅, 速度省略=当前速度)
 *          P <ch> <us> 原始脉宽 (CH3 同时设为停止点)
 *          T 3 <ms> CH3 50%速度定时旋转  R 3 <+/-角度> [速度%] CH3 角度旋转
 *          C 3 <-50..-100> CH3 上方向速度 (正方向已禁用)
 *          M <度/秒> CH3 标定速度  Z <us> CH3 50%偏移 (死区余量, 默认300)
 *          V <ch> <速度%> 设通道速度  L <ch> <lo> <hi> 设限幅  W <ch> 空载扫描
 *          O <脚0-15> <us> [ms] 直接驱动任意输出脚
 *          K=CH3 窗口扫描  G=全通道扫描  X=CH3/CH1/CH2 寄存器回读
 *          D=扫描 I2C 总线 (自动识别 PCA9685)
 *   [超声波] U <阈值> 设避障阈值 (默认 100; 最小距离 < 阈值 -> F 前进不发)
 *   [屏] Q=背光全亮  Q <0-255>=背光亮度 (0=灭, 默认 153=60%)
 *
 * 变更记录:
 *   2026-12-06 v1 首次合并版:
 *     - SERVO/MX1508 逻辑原样继承 (SERVO 命令字母不变)
 *     - MX1508 左转/右转 L/R -> N/E (L/R 被 SERVO 限幅/CH3 角度旋转占用), 前进F 后退B 单轴1-4 不变
 *     - 147TFT 调试命令全删 (填色/色条/MADCTL/偏移/翻转/红蓝交换/反显/上电闪5次/颜色循环),
 *       只留背光 Q + 自动距离显示; 校准参数固定为常量
 *       (MADCTL=0x28 横屏, X镜像开, R/B交换+反显补偿开, 短边偏移34, 背光默认153=60%)
 *     - SEN0628 新增: I2C4 0x33, 8x8 矩阵, 500ms 轮询, 最小距离 < 阈值 拦 F 前进
 *       (未检测到传感器 -> 不拦前进, 屏显 --, I 显示未检测到)
 *     - 小臂 STM32G474 新增: USART3 (D21=TX/D20=RX, 115200, Serial3), J 命令透传
 *       (G474 命令: S 启动[rpm] P 停 I <A> 转矩 ST 状态 R 自动上报 CLR 清故障 H 帮助,
 *        1s 自动状态行 -> I 命令显示, UI/MQTT 可取)
 */
#include <Arduino.h>
#include <Wire.h>
#include <zephyr/devicetree.h>

/* ========== 1.47寸 GC9307 屏 (调试命令已删, 校准参数固定为常量) ========== */
#define TFT_SCK 12
#define TFT_MOSI 11
#define TFT_CS   8
#define TFT_DC   7
#define TFT_RST  6
#define TFT_BL   9

#define SCREEN_W 320
#define SCREEN_H 172

// 2026-12-06 实机标定参数 (原 147TFT v10~v17 调试命令, 现固定):
static const uint8_t  TFT_MADCTL   = 0x28; // 横屏 (0x48=竖屏)
static const uint16_t TFT_OFFSET_Y = 34;   // 短边有效区偏移 (0x2B = 图像Y + 34)
static const bool     TFT_FLIP_X   = true; // 软件左右镜像 (实机确认正确朝向)
static const bool     TFT_SWAP_RB  = true; // 实机 = 红蓝互换 + 反显 双重错位, 写像素双补偿
static const bool     TFT_INV_COL  = true; // 反显补偿 (0x0000 显示成白)
static uint8_t        blLevel = 153;      // 背光亮度 (D9=PB8 TIM4_CH3 500Hz PWM, Q 命令改, 默认 60%=153)

static void spiBegin() {
  pinMode(TFT_SCK, OUTPUT); pinMode(TFT_MOSI, OUTPUT);
  pinMode(TFT_CS, OUTPUT);  pinMode(TFT_DC, OUTPUT);
  pinMode(TFT_RST, OUTPUT); pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_CS, HIGH);
  digitalWrite(TFT_DC, HIGH);
  digitalWrite(TFT_SCK, LOW);
}

static void spiByte(uint8_t b) {
  for (int i = 7; i >= 0; i--) {
    digitalWrite(TFT_MOSI, (b >> i) & 1);
    digitalWrite(TFT_SCK, HIGH);
    digitalWrite(TFT_SCK, LOW);
  }
}

static void tftCmd(uint8_t c) {
  digitalWrite(TFT_DC, LOW);
  digitalWrite(TFT_CS, LOW);
  spiByte(c);
  digitalWrite(TFT_CS, HIGH);
}

static void tftData1(uint8_t d) {
  digitalWrite(TFT_DC, HIGH);
  digitalWrite(TFT_CS, LOW);
  spiByte(d);
  digitalWrite(TFT_CS, HIGH);
}

static void tftData2(uint16_t v) {
  digitalWrite(TFT_DC, HIGH);
  digitalWrite(TFT_CS, LOW);
  spiByte((uint8_t)(v >> 8));
  spiByte((uint8_t)(v & 0xFF));
  digitalWrite(TFT_CS, HIGH);
}

static uint16_t tftColor(uint16_t c) {
  if (TFT_SWAP_RB) c = (uint16_t)(((c & 0x001F) << 11) | (c & 0x07E0) | ((c >> 11) & 0x001F));
  if (TFT_INV_COL) c = (uint16_t)~c;
  return c;
}

static void tftPixel(uint16_t c) { tftData2(tftColor(c)); }

// 0x2A = 图像 X (0..319), 0x2B = 图像 Y + 34
// 软件镜像只改窗口坐标 (绘制全是纯色 fillRect, 流内顺序无关)
static void setWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
  uint16_t ax0 = TFT_FLIP_X ? (uint16_t)(SCREEN_W - 1 - x1) : x0;
  uint16_t ax1 = TFT_FLIP_X ? (uint16_t)(SCREEN_W - 1 - x0) : x1;
  tftCmd(0x2A);
  tftData2(ax0); tftData2(ax1);
  tftCmd(0x2B);
  tftData2((uint16_t)(y0 + TFT_OFFSET_Y)); tftData2((uint16_t)(y1 + TFT_OFFSET_Y));
  tftCmd(0x2C);
}

static void fillRect(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h, uint16_t color) {
  setWindow(x0, y0, (uint16_t)(x0 + w - 1), (uint16_t)(y0 + h - 1));
  for (uint32_t i = 0; i < (uint32_t)w * h; i++) tftPixel(color);
}

/* ---------- 5x7 点阵字体 (每字5字节, 每字节一列, bit7=最上) ---------- */
static const uint8_t* glyph5x7(char c) {
  switch (c) {
    case '0': return (const uint8_t[]){0x7C,0x82,0x82,0x82,0x7C};
    case '1': return (const uint8_t[]){0x01,0x41,0x83,0x01,0x01};
    case '2': return (const uint8_t[]){0x42,0x86,0x8A,0x92,0x62};
    case '3': return (const uint8_t[]){0x44,0x92,0x92,0x92,0x44};
    case '4': return (const uint8_t[]){0x10,0x48,0xB2,0xFE,0x76};
    case '5': return (const uint8_t[]){0xF0,0x90,0x90,0x78,0x78};
    case '6': return (const uint8_t[]){0x7C,0x92,0x92,0x92,0x0C};
    case '7': return (const uint8_t[]){0x80,0x78,0xFF,0x80,0x80};
    case '8': return (const uint8_t[]){0x66,0x92,0x92,0x92,0x66};
    case '9': return (const uint8_t[]){0x60,0x92,0x92,0x7A,0x76};
    case 'D': return (const uint8_t[]){0xFE,0x82,0x82,0x44,0x38};
    case 'i': return (const uint8_t[]){0x00,0x22,0xBE,0x02,0x00};
    case 'g': return (const uint8_t[]){0x30,0x4A,0x4A,0x4A,0x7C};
    case 'k': return (const uint8_t[]){0xFE,0x08,0x14,0x22,0x00};
    case 'e': return (const uint8_t[]){0x1C,0x2A,0x2A,0x2A,0x18};
    case 'y': return (const uint8_t[]){0x30,0x0A,0x0A,0x0A,0x3C};
    case 'H': return (const uint8_t[]){0xFE,0x10,0x10,0x10,0xFE};
    case 'o': return (const uint8_t[]){0x1C,0x22,0x22,0x22,0x1C};
    case 'm': return (const uint8_t[]){0x3E,0x20,0x18,0x20,0x1E};
    case 'A': return (const uint8_t[]){0x7E,0x88,0x88,0x88,0x7E};
    case 'I': return (const uint8_t[]){0x00,0x82,0xFE,0x82,0x00};
    case 'B': return (const uint8_t[]){0xFE,0x92,0x92,0x92,0x6C};
    case 't': return (const uint8_t[]){0x20,0xFC,0x22,0x02,0x04};
    case ' ': return (const uint8_t[]){0x00,0x00,0x00,0x00,0x00};
    default:  return (const uint8_t[]){0x00,0x00,0x00,0x00,0x00};
  }
}

static const int GLYPH_W = 5;    // 字模宽
static const int GLYPH_GAP = 1;  // 字间距 1 像素

static int glyphWidth(int scale, bool bold) { return GLYPH_W * scale + (bold ? 1 : 0); }

static void putChar(int x, int y, char c, uint16_t fg, int scale, bool bold) {
  const uint8_t* g = glyph5x7(c);
  int bw = scale + (bold ? 1 : 0);
  for (int col = 0; col < GLYPH_W; col++)
    for (int row = 0; row < 7; row++)
      if (g[col] & (0x80 >> row))
        fillRect((uint16_t)(x + col * scale), (uint16_t)(y + row * scale), (uint16_t)bw, (uint16_t)scale, fg);
}

static void putStr(int x, int y, const char* s, uint16_t fg, int scale, bool bold) {
  int cx = x;
  int adv = glyphWidth(scale, bold) + GLYPH_GAP * scale;
  for (; *s; s++) { putChar(cx, y, *s, fg, scale, bold); cx += adv; }
}

static int textWidth(const char* s, int scale, bool bold) {
  int n = 0;
  for (; s[n]; n++);
  if (n == 0) return 0;
  return n * glyphWidth(scale, bold) + (n - 1) * GLYPH_GAP * scale;
}

/* ---------- v17 原布局: 三行文字 + 四圈循环边框 + 底部距离条 ---------- */
#define PANEL_X0 18
#define PANEL_Y0 14
#define PANEL_W  284
#define PANEL_H  144
#define PANEL_BG 0x0000

static const uint16_t colors[8] = {
  0x0000, 0xF800, 0x07E0, 0x001F, 0x07FF, 0xF81F, 0xFFE0, 0xFFFF
};

// v13: 三行 — Digikey(红/加粗) / 2026 / Home AI Bot(白), 画在固定黑底上
static void drawText() {
  const char* lines[3] = { "Digikey", "2026", "Home AI Bot" };
  int len[3] = { 7, 4, 11 };
  int y0[3] = { 24, 72, 120 };   // 面板 y14..157
  int scale = 4;
  for (int i = 0; i < 3; i++) {
    bool bold = (i == 0);
    uint16_t fg = bold ? 0xF800 : 0xFFFF;
    int w = len[i] * glyphWidth(scale, bold) + (len[i] - 1) * GLYPH_GAP * scale;
    int x = (SCREEN_W - w) / 2;
    putStr(x, y0[i], lines[i], fg, scale, bold);
  }
}

// v13: 只画四周"四圈"边框 (不碰中间字体区)
static void drawFrame(uint16_t color) {
  fillRect(0, 0, SCREEN_W, PANEL_Y0, color);
  fillRect(0, PANEL_Y0 + PANEL_H, SCREEN_W, SCREEN_H - (PANEL_Y0 + PANEL_H), color);
  fillRect(0, PANEL_Y0, PANEL_X0, PANEL_H, color);
  fillRect(PANEL_X0 + PANEL_W, PANEL_Y0, SCREEN_W - (PANEL_X0 + PANEL_W), PANEL_H, color);
}

// 底部距离条 (画在下边框上, 黑底保证可读): "D 1234 mm", 低于阈值变红
static void drawDistBar(uint16_t minDist, bool hasData, bool blocked) {
  char num[16];
  fillRect(104, 158, 112, 14, 0x0000);
  if (hasData) sprintf(num, "D %u mm", (unsigned)minDist);
  else         strcpy(num, "D --");
  int w = textWidth(num, 2, false);
  putStr((SCREEN_W - w) / 2, 158, num, blocked ? 0xF800 : 0xFFFF, 2, false);
}

static void showScreen(uint16_t bg) {
  drawFrame(bg);
  fillRect(PANEL_X0, PANEL_Y0, PANEL_W, PANEL_H, PANEL_BG);
  drawText();
}

static bool autoLoop = true;    // v17 原行为: 四圈边框颜色循环 (2秒一色, 字体区不动)
static uint32_t nextColorMs = 0;
static int colorIdx = 0;

/* ---------- GC9307 vendor init (GC9307-1.47init.txt 原序, MADCTL=0x28 横屏) ---------- */
static void tftInit() {
  digitalWrite(TFT_RST, LOW);  delay(10);
  digitalWrite(TFT_RST, HIGH); delay(120);
  tftCmd(0xFE);                                // 页选择 (GC9307 扩展寄存器入口)
  tftCmd(0xEF);
  tftCmd(0x36); tftData1(TFT_MADCTL);         // MADCTL = 0x28 横屏
  tftCmd(0x3A); tftData1(0x05);               // COLMOD 16bit
  tftCmd(0x85); tftData1(0xC0);
  tftCmd(0x86); tftData1(0x98);
  tftCmd(0x87); tftData1(0x28);
  tftCmd(0x89); tftData1(0x33);
  tftCmd(0x8B); tftData1(0x84);
  tftCmd(0x8D); tftData1(0x3B);
  tftCmd(0x8E); tftData1(0x0F);
  tftCmd(0x8F); tftData1(0x70);
  tftCmd(0xE8); tftData1(0x13); tftData1(0x17);
  tftCmd(0xEC); tftData1(0x57); tftData1(0x07); tftData1(0xFF);
  tftCmd(0xED); tftData1(0x18); tftData1(0x09);
  tftCmd(0xC9); tftData1(0x10);
  tftCmd(0xFF); tftData1(0x61);
  tftCmd(0x99); tftData1(0x3A);
  tftCmd(0x9D); tftData1(0x43);
  tftCmd(0x98); tftData1(0x3E);
  tftCmd(0x9C); tftData1(0x4B);
  tftCmd(0xF0); tftData1(0x06); tftData1(0x08); tftData1(0x08); tftData1(0x06); tftData1(0x05); tftData1(0x1D);
  tftCmd(0xF2); tftData1(0x00); tftData1(0x01); tftData1(0x09); tftData1(0x07); tftData1(0x04); tftData1(0x23);
  tftCmd(0xF1); tftData1(0x3B); tftData1(0x68); tftData1(0x66); tftData1(0x36); tftData1(0x35); tftData1(0x2F);
  tftCmd(0xF3); tftData1(0x37); tftData1(0x6A); tftData1(0x66); tftData1(0x37); tftData1(0x35); tftData1(0x35);
  tftCmd(0xFA); tftData1(0x80); tftData1(0x0F);
  tftCmd(0xBE); tftData1(0x11);
  tftCmd(0xCB); tftData1(0x02);
  tftCmd(0xCD); tftData1(0x22);
  tftCmd(0x9B); tftData1(0xFF);
  tftCmd(0x35); tftData1(0x00);
  tftCmd(0x44); tftData1(0x00); tftData1(0x0A);
  tftCmd(0x11); delay(200);                   // SLPOUT
  tftCmd(0x29);                                // Display ON
}

static void tftSetup() {
  spiBegin();
  tftInit();
  fillRect(0, 0, SCREEN_W, SCREEN_H, 0x0000);
  showScreen(0x07E0);
  drawDistBar(0, false, false);
  analogWrite(TFT_BL, blLevel);
}

/* ========== MX1508 4通道电机 (坦克模式, 3.3V 直驱) ========== */
static uint8_t dirPin[4] = { 2, 3, 4, 5 };            // 轮1/2/3/4 -> D2/D3/D4/D5 (IN1~IN4)
static uint8_t  motorMask = 0;   // bit0=IN1 bit1=IN2 bit2=IN3 bit3=IN4, 0=停止
static uint32_t motorStopMs = 0;

static void motorAllOff() {
  for (int i = 0; i < 4; i++) digitalWrite(dirPin[i], LOW);
  motorMask = 0;
  motorStopMs = 0;
}

static void goMask(uint8_t mask, uint32_t ms) {
  if (ms < 50)    ms = 50;
  if (ms > 60000) ms = 60000;
  for (int i = 0; i < 4; i++) digitalWrite(dirPin[i], (mask >> i) & 1);
  motorMask = mask;
  motorStopMs = millis() + ms;
}

/* ========== HW-170 (PCA9685) 舵机 ========== */
// UNO Q 默认 Wire 绑定 I2C2 (PB10/PB11, 不在 UNO 排针上); Qwiic 座走 I2C4 (PD12=SCL / PD13=SDA)
static arduino::ZephyrI2C pcaI2c(DEVICE_DT_GET(DT_NODELABEL(i2c4)));

#define NUM_CHANNELS   16
#define CH_CONTINUOUS  3      // CH3 = 20kg 360度连续旋转 (通道号=物理脚号)
#define CONT_STOP_US   1500   // CH3 停止点 (P 3 <us> 可调, S/T/R/C 停位都用它)
#define CONT_UP_MAX_US 2000   // 上方向脉宽封顶
#define S90_MIN_US     500    // 0度
#define S90_MAX_US     2500   // 180度
#define DEF_SPEED_PCT  30     // S90 默认 = 最低速 (缓动 30us/步)
#define DEF_SPEED_PCT_CONT 50 // CH3 默认 = 能带动的最低速 (偏移300us 出死区)
#define MIN_SPEED_PCT  10
#define CONT_MIN_PCT   50     // CH3 <50% (偏移<300us) 落死区不转

static uint8_t  pcaAddr = 0x40;    // PCA9685 I2C 地址 (D 命令可重扫)
static bool     pcaReady = false;
static uint16_t curUs[NUM_CHANNELS] = {0};
static uint16_t stopUs = CONT_STOP_US; // CH3 停止点
static uint16_t zOff50 = 300;         // CH3 50% 速度偏移us (Z 命令运行时设; 偏移(pct) = pct*zOff50/50)
static const uint8_t ch2out[NUM_CHANNELS] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15 };
// 2026-12-07 实机修复 (对齐 UNOQ_SERVO): 通道寄存器基址 = 0x06 + 4*通道号;
//   写 0x04 时本通道 OFF 永不更新 -> CH3 无输出
static inline uint8_t outRegBase(uint8_t ch) { return (uint8_t)(0x06 + 4 * ch2out[ch]); }
static float    calRate = 12.0f;      // CH3 标定速度 (50% 脉宽下度/秒, M 命令调整)
static uint8_t  speedPct[NUM_CHANNELS]; // 每通道速度% (V 设置, A/R 默认)
static uint16_t limLo[NUM_CHANNELS] = {0};
static uint16_t limHi[NUM_CHANNELS] = {180, 180, 180, 10, 180, 180, 180, 180,
                                        180, 180, 180, 180, 180, 180, 180, 180};
// CH3(20kg) 默认 ±10度; 其他 = 角度范围 0~180

/* ---------- PCA9685 底层 ---------- */
static bool i2cWriteReg(uint8_t reg, uint8_t data) {
  pcaI2c.beginTransmission(pcaAddr);
  pcaI2c.write(reg);
  pcaI2c.write(data);
  return pcaI2c.endTransmission() == 0;
}

static bool i2cReadReg(uint8_t reg) {
  pcaI2c.beginTransmission(pcaAddr);
  pcaI2c.write(reg);
  if (pcaI2c.endTransmission(false) != 0) return false;
  pcaI2c.requestFrom((int)pcaAddr, (int)1);
  return pcaI2c.available() > 0;
}

// 读寄存器值, 失败返回 -1 (先查 available 再 read: 该核心 read 空缓冲返回垃圾值)
static int i2cReadRegVal(uint8_t reg) {
  pcaI2c.beginTransmission(pcaAddr);
  pcaI2c.write(reg);
  if (pcaI2c.endTransmission(false) != 0) return -1;
  pcaI2c.requestFrom((int)pcaAddr, (int)1);
  if (pcaI2c.available() <= 0) return -1;
  return (int)pcaI2c.read();
}

// 初始化序列 (对齐 Adafruit 官方库, 已验证):
// RESTART -> SLEEP (prescale 只在睡眠时可改) -> 写 PRESCALE -> 唤醒 RESTART+AUTOINC -> MODE2
// 关键: AUTOINC(MODE1 bit5=0x20) 必须为 1, 否则 setPulse 的 4 字节连续写全部落到同一寄存器!
static bool pca9685Init() {
  i2cWriteReg(0x00, 0x80);   // RESTART
  delay(10);
  i2cWriteReg(0x00, 0x10);   // SLEEP
  delay(5);
  i2cWriteReg(0xFE, 131);    // PRESCALE: 27MHz晶振->49.9Hz
  delay(5);
  i2cWriteReg(0x00, 0xA0);   // 唤醒: RESTART(0x80) + AUTOINC(0x20)
  i2cWriteReg(0x01, 0x04);   // MODE2: SCALE=1, STOP=0
  delay(5);
  int m1 = i2cReadRegVal(0x00);
  if (m1 < 0) return false;
  if ((m1 & 0x20) == 0) Serial.println(F("[警告] AUTOINC 位未生效, 通道写可能无效"));
  return true;
}

// 设置通道脉宽 (us), 20ms 周期 = 4096 步
// 2026-12-07 实机修复 (对齐 UNOQ_SERVO): 标准写法 ON=0 / OFF=steps -> 输出高电平 = steps (同 Adafruit 官方库)
static void setPulse(uint8_t ch, uint16_t us) {
  if (!pcaReady || ch >= NUM_CHANNELS) return;
  uint32_t steps = (uint32_t)us * 4096 / 20000;
  if (steps > 4095) steps = 4095;
  uint16_t off = (uint16_t)steps;           // 标准: ON=0, OFF=steps -> 高电平 = steps
  pcaI2c.beginTransmission(pcaAddr);
  pcaI2c.write(outRegBase(ch));            // 物理输出脚的 CHn_ON_L 起, 连续写 4 字节 (ON_L/ON_H/OFF_L/OFF_H)
  pcaI2c.write(0x00);                       // CHn_ON_L = 0
  pcaI2c.write(0x00);                       // CHn_ON_H = 0
  pcaI2c.write((uint8_t)(off & 0xFF));      // CHn_OFF_L (低字节在前)
  pcaI2c.write((uint8_t)(off >> 8));        // CHn_OFF_H
  pcaI2c.endTransmission();
  curUs[ch] = us;
}

/* ---------- 换算 ---------- */
static uint16_t angleToUs(int angle) {
  if (angle < 0)   angle = 0;
  if (angle > 180) angle = 180;
  return (uint16_t)(S90_MIN_US + (uint32_t)angle * (S90_MAX_US - S90_MIN_US) / 180);
}

// 连续旋转: 上下对称偏移 (pct*zOff50/50); 死区随温度/负载漂移 (P 3 <us> 重设停止点)
static uint16_t speedToUs(int speed) {
  if (speed > 100)  speed = 100;
  if (speed < -100) speed = -100;
  if (speed == 0) return stopUs;
  if (speed < CONT_MIN_PCT)  speed = -CONT_MIN_PCT;
  if (speed > CONT_MIN_PCT)  speed = CONT_MIN_PCT;
  int off = (speed < 0 ? -speed : speed) * (int)zOff50 / 50;
  int us = (speed > 0) ? (int)stopUs - off : (int)stopUs + off;
  if (us < 100) us = 100;
  if (us > CONT_UP_MAX_US) us = CONT_UP_MAX_US;
  return (uint16_t)us;
}

static uint8_t findPca9685() {
  uint8_t old = pcaAddr;
  for (uint8_t a = 0x40; a <= 0x47; a++) {
    pcaAddr = a;
    if (i2cReadReg(0x00)) return a;
  }
  pcaAddr = old;
  return 0;
}

static void printHex(uint8_t v) {
  char buf[8];
  sprintf(buf, "0x%02X", v);
  Serial.println(buf);
}

static void doSafePos() {
  setPulse(CH_CONTINUOUS, stopUs);
  setPulse(1, angleToUs(((int)limLo[1] + (int)limHi[1]) / 2));
  setPulse(2, angleToUs(((int)limLo[2] + (int)limHi[2]) / 2));
}
// Home 位: CH1 -> 90° CH2 -> 0° (云台 home, 不挡超声波) CH3 -> 停止点
// 2026-12-07: 原来开机 doSafePos 把云台拉到中间 90° 挡住 SEN0628 → 前进被误拦
// 2026-12-07: home 位 = CH1 保持 90° + CH2 保持 0° (此组合才不挡超声波)
static void doHomePos() {
  setPulse(CH_CONTINUOUS, stopUs);
  setPulse(1, angleToUs(90));   // CH1 保持 90° (home)
  setPulse(2, angleToUs(0));    // CH2 保持 0° (不挡 SEN0628)
}

static void scanAll() {
  Serial.println(F("扫描 I2C 总线 (0x03-0x77) ..."));
  uint8_t old = pcaAddr;
  int n = 0;
  for (uint8_t a = 0x03; a <= 0x77; a++) {
    pcaAddr = a;
    if (i2cReadReg(0x00)) {
      Serial.print(F("  发现器件 "));
      printHex(a);
      n++;
    }
  }
  pcaAddr = old;
  if (n == 0) {
    Serial.println(F("未找到任何器件: 检查 SDA/SCL 接线与 5V/GND 供电"));
    return;
  }
  uint8_t pca = findPca9685();
  if (pca != 0) {
    pcaAddr = pca;
    if (!pcaReady) {
      if (pca9685Init()) {
        pcaReady = true;
        doSafePos();
        Serial.println(F("PCA9685 初始化完成, CH3/CH1/CH2 已回安全位置"));
      } else {
        Serial.println(F("PCA9685 初始化失败"));
      }
    }
    Serial.print(F("PCA9685 地址 = "));
    printHex(pcaAddr);
  } else {
    Serial.println(F("找到器件但不在 PCA9685 地址范围 (0x40-0x47), 请核对 HW-170 地址跳线"));
  }
}

/* ========== SEN0628 8x8 矩阵超声波 (I2C4 共用总线, 地址 0x33) ========== */
// 协议 (DFRobot_MatrixLidar 参考):
//   发 {0x55, argsNumH, argsNumL, cmd, args...} (argsNum 含 cmd 字节)
//   cmd1=SETMODE args{0,0,0,matrix} (8=8x8)   cmd2=ALLDATA 无参
//   响应 {0x53成功/0x63失败, cmd, lenL, lenH, data...}
//   8x8 = 64 x uint16 距离 (传感器原始单位), 0 = 无数据
static const uint8_t SEN_ADDR = 0x33;
static bool     senFound = false;   // 传感器已检测到
static uint16_t senMat[64];         // 8x8 距离矩阵
static uint16_t senThresh = 100;    // 避障阈值 (U 命令改)
static uint16_t senMin = 0;         // 最小非零距离
static bool     senHasData = false; // 是否有有效数据
static uint32_t senNextPoll = 0;
static uint8_t  senChMode = 4;      // 通道模式: 4=中间4列(默认, 避开边缘列角度大不准) 8=全8列 (Y 命令切)
static uint16_t senChMin[8];        // 每列(8列)最小距离

/* ========== 小臂 STM32G474 (FOC 主控, USART3 = D20=RX/PB11, D21=TX/PB10, 115200, Serial3) ========== */
// G474 侧命令 (不区分大小写, CR/LF 结束, 参考 F:\STM32G474_2026Digikey\Core\Inc\uart_cmd.h):
//   S [rpm] 启动/变速 (默认300)  P 停止  I <A> 转矩电流  ST 状态
//   R 切换1s自动上报 (默认开)  CLR 清故障  H 帮助
// 状态行 (1s 自动): state=.. flt=.. | ma=.. tgt=.. | spd=../+.. rpm | ... irm=.. mA | ...
static bool     g474Got = false;       // 收到过状态行
static int      g474State = 0, g474Flt = 0, g474Tgt = 0, g474Rpm = 0, g474Ma = 0;
static int      g474RefRpm = 0, g474Irm = 0;   // 指令转速 / 实际总电流 (mA, RMS)
static uint32_t g474LastMs = 0;
static char     g474Line[128] = {0};   // 最后一条状态行 (显示/桥接用)

static void g474Send(const char* s) {
  Serial3.print(s);
  Serial3.print("\r\n");
  Serial.print(F("[小臂] 已发 "));
  Serial.println(s);
}
// J = 查状态 (ST); J<其余> = 原样透传: JS <rpm>/JP/JI <A>/JCLR/JR/JH
static void g474Command(const char* line) {
  if (line[1] == '\0') { g474Send("ST"); return; }
  char tmp[32];
  int n = (int)strlen(line + 1);
  if (n > 31) n = 31;
  memcpy(tmp, line + 1, n);
  tmp[n] = '\0';
  g474Send(tmp);
}
// G474 v175 状态行: state=%d flt=%d | ma=%d tgt=%d | spd=%d/%+d rpm | ia=.. ib=.. iref=.. id=.. iq=.. irm=%d mA | pwm=.. | vd=.. vq=..
//   state: 0=停止 1=运行 2=故障 | ma=实际机械角(0-359°) tgt=目标角 | spd=指令/实际 rpm | irm=总电流 mA (RMS)
static void g474Parse(const char* line) {
  int st, fl, ma, tg, r1, r2, ia, ib, iref, id, iq, irm;
  if (sscanf(line, "state=%d flt=%d | ma=%d tgt=%d | spd=%d/%d rpm | ia=%d ib=%d iref=%d id=%d iq=%d irm=%d mA",
             &st, &fl, &ma, &tg, &r1, &r2, &ia, &ib, &iref, &id, &iq, &irm) >= 12) {
    g474State = st; g474Flt = fl; g474Tgt = tg; g474Rpm = r2;
    g474RefRpm = r1; g474Ma = ma; g474Irm = irm;
    g474Got = true;
    g474LastMs = millis();
  } else if (sscanf(line, "state=%d flt=%d | ma=%d tgt=%d | spd=%d/%d rpm",
                    &st, &fl, &ma, &tg, &r1, &r2) >= 6) {
    g474State = st; g474Flt = fl; g474Tgt = tg; g474Rpm = r2;
    g474RefRpm = r1; g474Ma = ma;
    g474Got = true;
    g474LastMs = millis();
  }
  strncpy(g474Line, line, sizeof(g474Line) - 1);
  g474Line[sizeof(g474Line) - 1] = '\0';
}
static void g474PollRx() {
  static char lb[150];
  static int li = 0;
  while (Serial3.available() > 0) {
    int c = Serial3.read();
    if (c < 0) continue;
    char ch = (char)c;
    if (ch == '\r' || ch == '\n') {
      if (li > 5 && strstr(lb, "state=")) {
        lb[li] = '\0';
        g474Parse(lb);
      }
      li = 0;
    } else if (li < 149) {
      lb[li++] = ch;
    } else {
      li = 0;  // 行超长丢弃, 等下一行
    }
  }
}

static bool senSendCmd(uint8_t cmd, const uint8_t* args, int argLen) {
  uint8_t pkt[8];
  int n = 1 + argLen;
  pkt[0] = 0x55;
  pkt[1] = (n >> 8) & 0xFF;
  pkt[2] = n & 0xFF;
  pkt[3] = cmd;
  for (int i = 0; i < argLen && i < 4; i++) pkt[4 + i] = args[i];
  pcaI2c.beginTransmission(SEN_ADDR);
  for (int i = 0; i < 4 + argLen; i++) pcaI2c.write(pkt[i]);
  return pcaI2c.endTransmission() == 0;
}

// 读 len 字节 (32 字节分块请求, 从机响应流跨事务续发), 总超时 timeoutMs
static bool senReadN(uint8_t* buf, int len, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  int got = 0;
  while (got < len) {
    if ((uint32_t)(millis() - t0) > timeoutMs) break;
    if (pcaI2c.available() > 0) {
      buf[got++] = (uint8_t)pcaI2c.read();
    } else {
      int chunk = len - got;
      if (chunk > 32) chunk = 32;
      pcaI2c.requestFrom((int)SEN_ADDR, (int)chunk);
      delay(2);
    }
  }
  return got == len;
}

// 轮询一次: cmd2 全数据 64xuint16, 成功返回 true
static bool senPoll() {
  if (!senFound) return false;
  if (!senSendCmd(2, NULL, 0)) return false;
  uint8_t hdr[4];
  if (!senReadN(hdr, 4, 600)) return false;
  if (hdr[0] != 0x53 || hdr[1] != 2) return false;
  uint16_t len = hdr[2] | ((uint16_t)hdr[3] << 8);
  if (len != 128) return false;
  return senReadN((uint8_t*)senMat, 128, 1000);
}

// 初始化: 探测 0x33 -> 设 8x8 模式 (官方库要求成功后 5 秒稳定)
static void senInit() {
  bool found = false;
  for (int i = 0; i < 3 && !found; i++) {
    pcaI2c.beginTransmission(SEN_ADDR);
    found = (pcaI2c.endTransmission() == 0);
    delay(50);
  }
  if (!found) {
    Serial.println(F("[警告] SEN0628 未检测到 (0x33): 检查 Qwiic/I2C4 接线与 5V 供电, 避障停用"));
    return;
  }
  uint8_t args[4] = { 0, 0, 0, 8 };   // cmd1=SETMODE 8x8
  bool modeOk = false;
  for (int i = 0; i < 3 && !modeOk; i++) {
    if (senSendCmd(1, args, 4)) {
      uint8_t hdr[4];
      if (senReadN(hdr, 4, 3000) && hdr[0] == 0x53) {
        int len = hdr[2] | ((hdr[3] << 8) & 0xFF);
        if (len > 0) {
          uint8_t tmp[128];
          int c = (len > 128) ? 128 : len;
          senReadN(tmp, c, 1000);   // 丢弃响应载荷
        }
        modeOk = true;
      }
    }
    delay(500);
  }
  if (!modeOk) {
    Serial.println(F("[错误] SEN0628 未进入 8x8 模式 (检查供电/接线), 避障停用"));
    return;
  }
  delay(5000);   // 稳定时间
  senFound = true;
  senNextPoll = 0;
  Serial.println(F("SEN0628 就绪 (8x8 矩阵, 0x33, 已稳定5秒)"));
  senPoll();
}

// 最小距离: 先算每列最小, 再取【中间 senChMode 列】的最小 (4ch=中间4列, 边缘列大角度测距不准, 默认排除)
// 避障判定 (senMin < 阈值 拦 F) 也用这个值
static void senUpdateMin() {
  for (int c = 0; c < 8; c++) {
    uint16_t mn = 0;
    bool any = false;
    for (int r = 0; r < 8; r++) {
      uint16_t v = senMat[r * 8 + c];
      if (v == 0) continue;
      if (!any || v < mn) { mn = v; any = true; }
    }
    senChMin[c] = any ? mn : 0;
  }
  uint16_t mn = 0;
  bool any = false;
  int cs = (8 - senChMode) / 2;
  for (int c = cs; c < 8 - cs; c++) {
    uint16_t v = senChMin[c];
    if (v == 0) continue;
    if (!any || v < mn) { mn = v; any = true; }
  }
  senHasData = any;
  senMin = mn;
}

/* ========== 统一串口命令 ========== */
static void servoCommand(const char* line, int n, int v1, int v2, int v3);
static void printHelp(void);

// 命令行校验: 单字符 (白名单, 1-4 含默认500ms) 或 "字母+空格/数字" 或 MAP 开头
// 回显免疫: 固件自打印行 (OK/状态/拦截...) 第二字符不是空格/数字 -> 静默丢弃
static bool isCommand(const char* line) {
  if (line[0] == '\0') return false;
  if (line[1] == '\0') {
    char c = (char)toupper((unsigned char)line[0]);
    if (c >= '1' && c <= '4') return true;
    return (c=='S'||c=='H'||c=='D'||c=='I'||c=='X'||c=='K'||c=='G'||
            c=='Q'||c=='F'||c=='B'||c=='N'||c=='E'||c=='Y');
  }
  if (line[0] == 'M' && line[1] == 'A' && line[2] == 'P') return true;
  if (line[0] == 'J' || line[0] == 'j') return true;   // 小臂 G474 透传 (J/JS/JP/JI/...)
  return line[1] == ' ' || line[1] == '\t' || isdigit((unsigned char)line[1]);
}

static void handleCommand(const char* line) {
  char cmd = (char)toupper((unsigned char)line[0]);
  int v1 = 0, v2 = 0, v3 = 0;
  int n = (line[0] != '\0') ? sscanf(line + 1, "%d %d %d", &v1, &v2, &v3) : 0;

  switch (cmd) {
    /* ---------- 电机 (MX1508, 全部自动停) ---------- */
    case 'F': case 'B': case 'N': case 'E':
    case '1': case '2': case '3': case '4': {
      uint8_t mask;
      const char* name;
      if (cmd == 'F')      { mask = 9;  name = "前进 IN1+IN4"; }
      else if (cmd == 'B') { mask = 6;  name = "后退 IN2+IN3"; }
      else if (cmd == 'N') { mask = 5;  name = "左转 IN1+IN3"; }
      else if (cmd == 'E') { mask = 10; name = "右转 IN2+IN4"; }
      else                 { mask = (uint8_t)(1 << (cmd - '1')); name = "单轴"; }
      if (cmd == 'F' && senHasData && senMin < senThresh) {
        Serial.print(F("拦截: 最小距离 ")); Serial.print(senMin);
        Serial.print(F(" < 阈值 ")); Serial.print((int)senThresh);
        Serial.println(F(" -> 前进不执行 (U <val> 改阈值)"));
        break;
      }
      goMask(mask, (n >= 1) ? (uint32_t)v1 : 500);
      Serial.print(F("OK ")); Serial.print(name);
      Serial.print(F(" ")); Serial.print((int)(motorStopMs - millis()));
      Serial.println(F("ms 后自动停 (S 提前停)"));
      break;
    }
    case 'M': {
      if (strncmp(line, "MAP", 3) == 0) {
        // MAP <1-4> <pin0-13>  改轮->引脚映射
        const char* p = strchr(line, ' ');
        const char* p2 = p ? strchr(p + 1, ' ') : 0;
        if (!p || !p2) { Serial.println(F("格式: MAP <1-4> <pin0-13>, 例: MAP 1 3")); break; }
        char d = p[1];
        int pin = atoi(p2 + 1);
        if (d < '1' || d > '4') { Serial.println(F("轮号必须是 1-4")); break; }
        if (pin < 0 || pin > 13) { Serial.println(F("引脚范围 0-13")); break; }
        dirPin[d - '1'] = (uint8_t)pin;
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
        Serial.print(F("OK MAP 轮 ")); Serial.print(d);
        Serial.print(F(" -> D")); Serial.println(pin);
        break;
      }
      // M <度/秒> = CH3 标定速度
      if (n < 1) { Serial.println(F("格式: M <度/秒>, 例: M 15")); break; }
      if (v1 <= 0)   { Serial.println(F("标定速度必须大于0")); break; }
      if (v1 > 720)  v1 = 720;
      if (calRate == (float)v1) break;
      calRate = (float)v1;
      Serial.print(F("OK 标定速度=")); Serial.print(calRate, 1);
      Serial.println(F(" 度/秒 (50%脉宽下; 标定: R 3 ±10 50 实测度数d 时长t(日志), 发 M d/t)"));
      break;
    }
    case 'S': {
      if (n >= 1) {
        // S <ch> = 停该舵机通道
        if (v1 < 0 || v1 >= NUM_CHANNELS) { Serial.println(F("通道超范围 0-15")); break; }
        if (!pcaReady) { Serial.println(F("PCA9685 未就绪, 先发 D")); break; }
        if (v1 == CH_CONTINUOUS) setPulse((uint8_t)v1, stopUs);
        else setPulse((uint8_t)v1, angleToUs(((int)limLo[v1] + (int)limHi[v1]) / 2));
        Serial.print(F("OK CH")); Serial.print(v1);
        Serial.print(F(" 停止 脉宽=")); Serial.print(curUs[v1]);
        Serial.println(F("us"));
        break;
      }
      // S 单独 = 全停 (电机 + 舵机安全位 + 小臂 G474 停, 2026-12-07 补: 原来 G474 位环还在跑)
      motorAllOff();
      if (pcaReady) doSafePos();
      g474Send("P");
      Serial.println(F("OK 全部停止 (电机停 + 舵机回安全位 + 小臂停)"));
      break;
    }
    case 'U': {
      if (n < 1) { Serial.println(F("格式: U <阈值> (默认100, 传感器原始单位), 例: U 150")); break; }
      int v = v1;
      if (v < 0) v = 0;
      if (v > 60000) v = 60000;
      if (v == (int)senThresh) { Serial.println(F("阈值已是该值")); break; }
      senThresh = (uint16_t)v;
      Serial.print(F("OK 阈值=")); Serial.print(v);
      Serial.println(F(" (最小距离 < 阈值 -> F 前进不发)"));
      break;
    }
    case 'Y': {
      if (n < 1) {
        Serial.print(F("超声波通道模式=")); Serial.print(senChMode);
        Serial.println(F("ch (Y 4=中间4列 默认 / Y 8=全8列; 最小距离与避障取中间 N 列的最小)"));
        break;
      }
      if (v1 != 4 && v1 != 8) { Serial.println(F("Y 参数须 4 或 8")); break; }
      if (v1 == (int)senChMode) { Serial.println(F("通道模式已是该值")); break; }
      senChMode = (uint8_t)v1;
      Serial.print(F("OK 超声波通道模式=")); Serial.print(senChMode);
      Serial.println(F("ch (最小距离/避障取中间 N 列的最小, 4ch 排除边缘列)"));
      break;
    }
    case 'Q': {
      int v = (n >= 1) ? v1 : 255;
      if (v < 0) v = 0;
      if (v > 255) v = 255;
      blLevel = (uint8_t)v;
      analogWrite(TFT_BL, blLevel);
      Serial.print(F("OK 背光亮度=")); Serial.println(v);
      break;
    }
    case 'I': {
      Serial.print(F("电机: "));
      if (motorMask != 0) {
        Serial.print(F("组合=IN"));
        Serial.print(motorMask & 1 ? "1" : "");
        Serial.print(motorMask & 2 ? "+2" : "");
        Serial.print(motorMask & 4 ? "+3" : "");
        Serial.print(motorMask & 8 ? "+4" : "");
        Serial.print(F(" 剩余 "));
        Serial.print((int)(motorStopMs > millis() ? motorStopMs - millis() : 0));
        Serial.print(F("ms "));
      } else {
        Serial.print(F("停止 "));
      }
      Serial.print(F("映射: 1=D")); Serial.print(dirPin[0]);
      Serial.print(F(" 2=D")); Serial.print(dirPin[1]);
      Serial.print(F(" 3=D")); Serial.print(dirPin[2]);
      Serial.print(F(" 4=D")); Serial.println(dirPin[3]);
      if (pcaReady) {
        static const int chs[3] = { CH_CONTINUOUS, 1, 2 };
        for (int ci = 0; ci < 3; ci++) {
          int i = chs[ci];
          Serial.print(F("CH")); Serial.print(i);
          Serial.print(F("=")); Serial.print((int)curUs[i]);
          Serial.print(F("us ")); Serial.print((int)speedPct[i]);
          Serial.print(F("% ["));
          if (i == CH_CONTINUOUS) {
            Serial.print(F("+/-")); Serial.print((int)limHi[i]);
          } else {
            Serial.print((int)limLo[i]);
            Serial.print(F("~")); Serial.print((int)limHi[i]);
          }
          Serial.println(F("度]"));
        }
        Serial.print(F("CH3 停止点=")); Serial.print((int)stopUs);
        Serial.print(F("us  50%偏移=")); Serial.print((int)zOff50);
        Serial.print(F("us  标定=")); Serial.print(calRate, 1);
        Serial.println(F(" 度/秒"));
      } else {
        Serial.println(F("舵机: PCA9685 未就绪 (发 D)"));
      }
      Serial.print(F("SEN0628: "));
      if (senFound) {
        if (senHasData) {
          Serial.print(F("min=")); Serial.print((int)senMin);
          Serial.print(F(" mode=")); Serial.print(senChMode);
          Serial.print(F("ch ch="));
          int cs = (8 - senChMode) / 2;
          for (int c = cs; c < 8 - cs; c++) {
            if (c > cs) Serial.print(F(","));
            Serial.print((int)senChMin[c]);
          }
          Serial.print(F(" 阈值=")); Serial.print((int)senThresh);
          Serial.println((senMin < senThresh) ? F(" (前进被拦)") : F(" (前进OK)"));
        } else {
          Serial.print(F("就绪, 无数据 (最小距离=--) 阈值="));
          Serial.println((int)senThresh);
        }
      } else {
        Serial.println(F("未检测到 (避障停用, F 不拦截)"));
      }
      Serial.print(F("背光: ")); Serial.print((int)blLevel);
      Serial.println(F("/255 (Q 命令调)"));
      Serial.print(F("小臂G474: "));
      if (g474Got && (uint32_t)(millis() - g474LastMs) < 5000) {
        Serial.print(F("state=")); Serial.print(g474State);
        Serial.print(F(" flt=")); Serial.print(g474Flt);
        Serial.print(F(" ma=")); Serial.print(g474Ma); Serial.print(F("° "));
        Serial.print(F("tgt=")); Serial.print(g474Tgt); Serial.print(F("° "));
        Serial.print(F("spd=")); Serial.print(g474RefRpm); Serial.print(F("/"));
        Serial.print(g474Rpm); Serial.print(F(" rpm "));
        Serial.print(F("irm=")); Serial.print(g474Irm); Serial.println(F(" mA"));
      } else {
        Serial.println(F("无状态行 (未接线或 G474 的 R 自动上报关闭)"));
      }
      break;
    }
    case 'J':
      g474Command(line);
      break;
    case 'H':
      printHelp();
      break;
    case 'A': case 'C': case 'P': case 'T': case 'W': case 'R':
    case 'Z': case 'V': case 'L': case 'X': case 'O': case 'K':
    case 'G': case 'D':
      servoCommand(line, n, v1, v2, v3);
      break;
    default: {
      static uint32_t lastSpamMs = 0;
      if ((uint32_t)(millis() - lastSpamMs) >= 2000) {  // 限速: 防噪声刷屏
        lastSpamMs = millis();
        Serial.println(F("未知命令, 发 H 查看帮助"));
      }
      break;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println(F(""));
  Serial.println(F("=== HOME_AI_BOT (UNO Q) 舵机 + 4轮 + 1.47屏 + SEN0628 超声波 + 小臂G474 ==="));
  // 电机
  for (int i = 0; i < 4; i++) {
    pinMode(dirPin[i], OUTPUT);
    digitalWrite(dirPin[i], LOW);
  }
  Serial.println(F("电机: D2/D3/D4/D5 -> IN1/IN2/IN3/IN4 (MAP 命令可改, F 前进受避障拦截)"));
  // 舵机默认速度
  for (int ch = 0; ch < NUM_CHANNELS; ch++)
    speedPct[ch] = (ch == CH_CONTINUOUS) ? DEF_SPEED_PCT_CONT : DEF_SPEED_PCT;
  // I2C4 (Qwiic 座)
  if (DEVICE_DT_GET(DT_NODELABEL(i2c4)) == NULL) {
    Serial.println(F("[错误] devicetree i2c4 节点未启用: 舵机 + 超声波不可用"));
  } else {
    pcaI2c.begin();
    uint8_t a = findPca9685();
    if (a != 0) {
      pcaAddr = a;
      if (pca9685Init()) {
        pcaReady = true;
        doHomePos();
        Serial.print(F("PCA9685 就绪, 地址 = "));
        printHex(pcaAddr);
        Serial.println(F("CH1=90°/CH2=0° home位(不挡超声波) CH3(20kg)=停止点; 限幅 CH3=±10度 CH1/CH2=0~180度 (L 调整)"));
      } else {
        Serial.println(F("PCA9685 初始化失败, 检查接线"));
      }
    } else {
      Serial.println(F("[警告] PCA9685 未检测到: 检查 HW-170 是否插在 Qwiic 座 (3=SDA 4=SCL), 5V/GND 接好, 接上后发 D 重扫"));
    }
    senInit();   // SEN0628 与 HW-170 共用 I2C4
  }
  // 小臂 G474: USART3 (板级 devicetree 已配 115200, D21=TX/D20=RX)
  // R 自动上报 (默认关) 由【应用端看门狗】统一开: 状态行 8s 不到就连发两发 JR 必落"开"。
  // 固件这里不再自己发 R —— R 是切换开关, 固件+看门狗各发一次会互相抵消 (2026-12-07 实机踩坑)。
  Serial3.begin(115200);
  Serial.println(F("小臂G474 就绪: Serial3=D21(TX)/D20(RX) 115200; J 查状态 JS <rpm> 启动 JP 停 JI <A> 转矩 JCLR 清故障 (J 透传, 见 H)"));
  tftSetup();
  Serial.println(F("屏就绪: Digikey/2026/Home AI Bot 三行 + 四圈循环边框 + 底部距离条 (500ms 刷新)"));
  Serial.println(F("发 H 查看命令; F 前进(避障拦) B 后退 N 左转 E 右转 S 停 I 状态 U 阈值 Q 背光"));
}

void loop() {
  // 电机自动停止
  if (motorMask != 0 && millis() >= motorStopMs) motorAllOff();

  // 串口命令 (纯字符缓冲解析; UNO Q 的 read() 空缓冲返回垃圾值, 必须先查 available)
  static char buf[64];
  static int blen = 0;
  static uint32_t lastCharMs = 0;
  int c;
  bool got = false;
  while (Serial.available() > 0) {
    c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (blen > 0) {
        buf[blen] = '\0';
        if (isCommand(buf)) handleCommand(buf);
        blen = 0;
      }
    } else if (blen == 0 && (c == ' ' || c == '\t')) {
      // 跳过行首空白
    } else if (blen < 63) {
      buf[blen++] = (char)c;
      lastCharMs = millis();
      got = true;
    }
  }
  // 兜底: 缓冲有内容且 500ms 无新输入则直接执行 (兼容不发换行的终端)
  if (blen > 0 && !got && (uint32_t)(millis() - lastCharMs) >= 500) {
    buf[blen] = '\0';
    if (isCommand(buf)) handleCommand(buf);
    blen = 0;
  }

  // 边框循环 (v17 原行为, 2秒一色) + 距离条 (轮询后/边框变色后重画)
  bool chip = false;
  if (autoLoop && (uint32_t)(millis() - nextColorMs) >= 2000) {
    nextColorMs = millis() + 2000;
    drawFrame(colors[colorIdx]);
    colorIdx = (colorIdx + 1) & 7;
    chip = true;
  }
  if (senFound && (uint32_t)(millis() - senNextPoll) >= 500) {
    senNextPoll = millis();
    if (senPoll()) {
      senUpdateMin();
      chip = true;
    }
  }
  if (chip) drawDistBar(senMin, senHasData, senHasData && senMin < senThresh);

  // 小臂 G474 RX (1s 自动状态行)
  g474PollRx();
}

/* ---------- 帮助 ---------- */
static void printHelp(void) {
  Serial.println(F("=== HOME_AI_BOT 命令 (每行一条, 单字符命令无需回车) ==="));
  Serial.println(F("[电机] (默认500ms, 全自动停, S 提前停)"));
  Serial.println(F("  F <ms> 前进 IN1+IN4 (最小距离 < 阈值时不发)   B <ms> 后退 IN2+IN3"));
  Serial.println(F("  N <ms> 左转 IN1+IN3   E <ms> 右转 IN2+IN4"));
  Serial.println(F("  (左转/右转原 MX1508 的 L/R, 被舵机 L 限幅 / R CH3旋转 占用, 故改 N/E)"));
  Serial.println(F("  1-4 <ms> 单轴 (1前轴正 2前轴反 3后轴正 4后轴反)"));
  Serial.println(F("  MAP <1-4> <pin0-13> 改轮->引脚映射, 例: MAP 1 3"));
  Serial.println(F("[舵机] (通道号=物理脚号, CH3=20kg连续旋转, CH1/CH2=S90)"));
  Serial.println(F("  A <ch> <角度> [速度%] 180度舵机 (钳位到限幅, 速度省略=当前速度)"));
  Serial.println(F("  P <ch> <us> 原始脉宽 (CH3 同时设为停止点)   S <ch> 停该通道"));
  Serial.println(F("  T 3 <ms> CH3 50%速度定时旋转   R 3 <+/-角度> [速度%] CH3 角度旋转 (正=下 负=上)"));
  Serial.println(F("  C 3 <-50..-100> CH3 上方向速度 (下方向已禁用, 用 R)"));
  Serial.println(F("  M <度/秒> CH3 标定速度   Z <us> CH3 50%偏移 (死区余量, 默认300)"));
  Serial.println(F("  V <ch> <速度%> 设通道速度   L <ch> <lo> <hi> 设限幅 (CH3=单次最大±角度)"));
  Serial.println(F("  W <ch> 空载扫描   O <脚0-15> <us> [ms] 直接驱动任意输出脚"));
  Serial.println(F("  K CH3 窗口扫描   G 全通道扫描   D 扫描 I2C 总线   X 寄存器回读"));
  Serial.println(F("[小臂 G474] (J 命令透传到 D20/D21 串口, G474 不区分大小写)"));
  Serial.println(F("  J 查状态 (ST)   JS <rpm> 启动/变速 (默认300)   JP 停止"));
  Serial.println(F("  JI <A> 转矩电流 (如 JI 1.5)   JCLR 清故障   JR 自动上报开关   JH G474 帮助"));
  Serial.println(F("[通用/超声波/屏]"));
  Serial.println(F("  S 全停 (电机 + 舵机安全位)   H 本帮助"));
  Serial.println(F("  I 总状态 (含 电机/舵机/超声波最小距离+阈值/背光)"));
  Serial.println(F("  超声波距离: 发 I 看 最小距离=XXX; 屏底部距离条 (红=超阈值, F 被拦)"));
  Serial.println(F("  U <阈值> 避障阈值 (默认100, 最小距离 < 阈值 -> F 前进不发)"));
  Serial.println(F("  Q 背光全亮   Q <0-255> 背光亮度 (默认153=60%)"));
}

/* ---------- 舵机命令 (SERVO 原样继承) ---------- */
static void servoCommand(const char* line, int n, int v1, int v2, int v3) {
  char cmd = (char)toupper((unsigned char)line[0]);
  switch (cmd) {
    case 'A': {
      if (!pcaReady) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 2)  { Serial.println(F("格式: A <通道0-15> <角度0-180> [速度%], 例: A 1 90 (速度%省略=当前速度, 默认最低速)")); return; }
      if (v1 < 0 || v1 >= NUM_CHANNELS) { Serial.println(F("通道超范围 0-15")); return; }
      if (v1 == CH_CONTINUOUS) {
        Serial.println(F("CH3 是360度连续旋转舵机, 无绝对角度, 用 C/P/T/R 命令"));
        return;
      }
      int ang = v2;
      int pct = (n >= 3) ? v3 : speedPct[v1];
      if (pct < MIN_SPEED_PCT) pct = MIN_SPEED_PCT;
      if (pct > 100) pct = 100;
      if (ang < (int)limLo[v1]) ang = (int)limLo[v1];
      if (ang > (int)limHi[v1]) ang = (int)limHi[v1];
      int targetUs = angleToUs(ang);
      int startUs = (int)curUs[v1];
      int delta = targetUs - startUs;
      if (delta == 0) {
        Serial.print(F("CH")); Serial.print(v1);
        Serial.print(F(" 已在 ")); Serial.print(ang);
        Serial.println(F("度, 不动"));
        break;
      }
      // 速度% -> 缓动步长 (us/步): 100%=100us/步最快, 30%=30us/步最低速
      int stepUs = pct;
      if (stepUs < 1) stepUs = 1;
      int dir = (delta > 0) ? 1 : -1;
      int ad = delta; if (ad < 0) ad = -ad;
      int steps = (ad + stepUs - 1) / stepUs;
      if (steps > 400) steps = 400;
      Serial.print(F("CH")); Serial.print(v1);
      Serial.print(F(" -> ")); Serial.print(ang);
      if (ang != v2) Serial.print(F("(限幅"));
      Serial.print(F("度 @ ")); Serial.print(pct);
      Serial.print(F("%, ")); Serial.print(steps);
      Serial.println(F(" 步x20ms ..."));
      int cur = startUs;
      for (int s = 0; s < steps; s++) {
        cur += dir * stepUs;
        if ((dir > 0 && cur > targetUs) || (dir < 0 && cur < targetUs)) cur = targetUs;
        setPulse((uint8_t)v1, (uint16_t)cur);
        delay(20);
      }
      setPulse((uint8_t)v1, (uint16_t)targetUs);
      curUs[v1] = (uint16_t)targetUs;
      Serial.println(F(" 完成"));
      break;
    }
    case 'C': {
      if (!pcaReady) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 2)  { Serial.println(F("格式: C <通道3> <速度-100..-50>, 例: C 3 -50 (正方向已禁用, 用R)")); return; }
      if (v1 < 0 || v1 >= NUM_CHANNELS) { Serial.println(F("通道超范围 0-15")); return; }
      if (v1 != CH_CONTINUOUS) { Serial.println(F("C 命令只支持 CH3 (连续旋转), 角度舵机用 A/W")); return; }
      if (v2 > 0) {
        Serial.println(F("下方向已禁用: 950us以下=满速, 会顶限位 (2026-12-05 顶烂设备)"));
        Serial.println(F("往下请用 R 3 <≤10度> (限角度自动停) 或手动摆"));
        break;
      }
      int eff = (v2 < -CONT_MIN_PCT) ? -CONT_MIN_PCT : v2;
      if (eff != v2) {
        Serial.print(F("速度钳到 ")); Serial.print(-eff);
        Serial.println(F("% (<50% 落死区不转)"));
      }
      setPulse((uint8_t)v1, speedToUs(eff));
      Serial.print(F("OK CH")); Serial.print(v1);
      Serial.print(F(" 速度=")); Serial.print(-eff);
      Serial.print(F("% 脉宽=")); Serial.print((int)curUs[v1]);
      Serial.println(F("us, 0.5秒后自动停止 (续转再发C, 角度移动用R)"));
      delay(500);
      setPulse((uint8_t)v1, stopUs);
      break;
    }
    case 'P': {
      if (!pcaReady) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 2)  { Serial.println(F("格式: P <通道> <脉宽100-2500us>, 例: P 3 1500")); return; }
      if (v1 < 0 || v1 >= NUM_CHANNELS) { Serial.println(F("通道超范围 0-15")); return; }
      if (v1 == CH_CONTINUOUS) {
        if (v2 < 100)  v2 = 100;
        if (v2 > 2500) v2 = 2500;
        stopUs = (uint16_t)v2;   // CH3 停止点随 P 命令更新
      } else {
        int loUs = angleToUs((int)limLo[v1]);
        int hiUs = angleToUs((int)limHi[v1]);
        if (v2 < loUs) v2 = loUs;
        if (v2 > hiUs) v2 = hiUs;
      }
      setPulse((uint8_t)v1, (uint16_t)v2);
      Serial.print(F("OK CH")); Serial.print(v1);
      Serial.print(F(" 脉宽=")); Serial.print((int)curUs[v1]);
      Serial.println(F("us"));
      break;
    }
    case 'T': {
      if (!pcaReady) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 2)  { Serial.println(F("格式: T 3 <毫秒>, 例: T 3 3000")); return; }
      if (v1 != CH_CONTINUOUS) { Serial.println(F("T 命令只支持 CH3 (连续旋转)")); return; }
      int ms = v2;
      if (ms < 100) ms = 100;
      if (ms > 60000) ms = 60000;
      int msMax = ((int)limHi[CH_CONTINUOUS] * 1000) / ((int)calRate + 1);  // 限幅对应时间
      if (ms > msMax) {
        Serial.print(F("时间超出限幅, 自动缩短为 "));
        ms = msMax;
      }
      Serial.print(F("定时旋转 CH3 50%速度 (1200us) "));
      Serial.print(ms);
      Serial.println(F("ms ..."));
      setPulse(CH_CONTINUOUS, speedToUs(50));
      delay(ms);
      setPulse(CH_CONTINUOUS, stopUs);
      Serial.print(F("已停止 CH3 脉宽="));
      Serial.print((int)curUs[CH_CONTINUOUS]);
      Serial.println(F("us"));
      break;
    }
    case 'W': {
      if (!pcaReady) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 1)  { Serial.println(F("格式: W <通道1-2>, 例: W 1")); return; }
      if (v1 < 0 || v1 >= NUM_CHANNELS) { Serial.println(F("通道超范围 0-15")); return; }
      if (v1 == CH_CONTINUOUS) { Serial.println(F("CH3 为连续旋转舵机, 用 C/T/R 命令")); break; }
      int lo = (int)limLo[v1], hi = (int)limHi[v1];
      Serial.print(F("扫描 CH")); Serial.print(v1);
      Serial.print(F(" ")); Serial.print(lo);
      Serial.print(F("->")); Serial.print(hi);
      Serial.print(F("->")); Serial.print(lo);
      Serial.println(F(" (限幅内, 空载) ..."));
      for (int a = lo; a <= hi; a += 2) { setPulse((uint8_t)v1, angleToUs(a)); delay(15); }
      for (int a = hi; a >= lo; a -= 2) { setPulse((uint8_t)v1, angleToUs(a)); delay(15); }
      Serial.print(F("扫描完成 CH")); Serial.print(v1);
      Serial.print(F(" 回到 ")); Serial.print(lo);
      Serial.println(F("度"));
      break;
    }
    case 'R': {
      if (!pcaReady) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 2)  { Serial.println(F("格式: R 3 <±角度> [速度%], 例: R 3 10 (正=下, 负=上, 速度%省略=当前速度)")); return; }
      if (v1 != CH_CONTINUOUS) { Serial.println(F("R 命令只支持 CH3 (360度连续旋转)")); break; }
      int deg = v2;
      int pct = (n >= 3) ? v3 : speedPct[CH_CONTINUOUS];
      if (deg == 0) { Serial.println(F("角度为0, 不旋转")); break; }
      if (pct < CONT_MIN_PCT) {
        pct = CONT_MIN_PCT;
        Serial.print(F("速度钳到 ")); Serial.print(pct);
        Serial.println(F("% (<50% 落死区不转)"));
      }
      if (pct > 100) pct = 100;
      int sign = (deg > 0) ? 1 : -1;   // 正=下(停止点以下), 负=上(停止点以上)
      if (deg < 0) deg = -deg;
      if (deg > (int)limHi[CH_CONTINUOUS]) {
        Serial.print(F("角度超出限幅±")); Serial.print((int)limHi[CH_CONTINUOUS]);
        Serial.println(F("度, 自动钳位"));
        deg = (int)limHi[CH_CONTINUOUS];
      }
      // 上下对称偏移 (pct*zOff50/50, 默认50% = 300us: 下1200/上1800us, Z 命令改)
      int off = pct * (int)zOff50 / 50;
      uint16_t us = (sign > 0) ? (uint16_t)(stopUs - off) : (uint16_t)(stopUs + off);
      if (us < 100) us = 100;
      if (us > CONT_UP_MAX_US) us = CONT_UP_MAX_US;
      // 时长: 上下偏移对称=速度基本一致, 统一 deg/calRate (M 标定)
      int ms = (int)(((uint32_t)deg * 1000UL) / (calRate + 0.001f));
      if (ms > 60000) ms = 60000;
      Serial.print(F("旋转 CH3 ")); Serial.print(deg);
      Serial.print(F("度 @ ")); Serial.print(pct);
      Serial.print(F("% (~")); Serial.print(calRate, 1);
      Serial.print(F("度/秒, ")); Serial.print((int)us);
      Serial.print(F("us, 约 ")); Serial.print(ms);
      Serial.println(F("ms) ..."));
      setPulse(CH_CONTINUOUS, us);
      delay(ms);
      setPulse(CH_CONTINUOUS, stopUs);
      Serial.println(F("完成, 已停止"));
      break;
    }
    case 'Z': {
      if (!pcaReady) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 1) { Serial.println(F("格式: Z <us> 设CH3 50%速度偏移=死区安全余量 (默认300, 30~1000), 例: Z 200")); break; }
      int z = v1;
      if (z < 30) z = 30;
      if (z > 1000) z = 1000;
      if (z == (int)zOff50) break;
      zOff50 = (uint16_t)z;
      Serial.print(F("OK 50%偏移=")); Serial.print(z);
      Serial.println(F("us (R/T/C 50% = 停止点±此值, 100% = ±2倍; <当前死区半径+余量 会不转, 先O点测)"));
      break;
    }
    case 'V': {
      if (n < 2) { Serial.println(F("格式: V <通道0-15> <速度10-100%>, 例: V 3 50 (设通道速度, A/R 默认用它)")); return; }
      int ch = v1, pct = v2;
      if (ch < 0 || ch >= NUM_CHANNELS) { Serial.println(F("通道超范围 0-15")); return; }
      if (pct < MIN_SPEED_PCT) pct = MIN_SPEED_PCT;
      if (pct > 100) pct = 100;
      if (ch == CH_CONTINUOUS && pct < CONT_MIN_PCT) {
        pct = CONT_MIN_PCT;
        Serial.print(F("CH3 最低 ")); Serial.print(CONT_MIN_PCT);
        Serial.println(F("% (更低落死区不转), 已钳位"));
      }
      speedPct[ch] = (uint8_t)pct;
      Serial.print(F("OK CH")); Serial.print(ch);
      Serial.print(F(" 速度=")); Serial.print(pct);
      Serial.println(F("% (A/R 默认用此速度)"));
      break;
    }
    case 'L': {
      if (n < 2) { Serial.println(F("格式: L <通道> <lo> <hi>  例: L 1 10 170 / L 3 0 40")); break; }
      if (v1 < 0 || v1 >= NUM_CHANNELS) { Serial.println(F("通道超范围 0-15")); break; }
      if (v1 == CH_CONTINUOUS) {
        int hi = (n >= 3) ? v3 : v2;   // 支持 L 3 40 和 L 3 0 40 两种写法
        if (hi < 0) hi = 0;
        if (hi > 720) hi = 720;
        limLo[CH_CONTINUOUS] = 0;
        limHi[CH_CONTINUOUS] = (uint16_t)hi;
        Serial.print(F("OK CH3 限幅 = 单次R/T最大±"));
        Serial.print(hi);
        Serial.println(F("度"));
      } else {
        int lo = v2;
        int hi = (n >= 3) ? v3 : v2;
        if (lo < 0) lo = 0;
        if (hi > 180) hi = 180;
        if (lo > hi) { int t = lo; lo = hi; hi = t; }
        limLo[v1] = (uint16_t)lo;
        limHi[v1] = (uint16_t)hi;
        Serial.print(F("OK CH")); Serial.print(v1);
        Serial.print(F(" 限幅 = ")); Serial.print(lo);
        Serial.print(F("~")); Serial.print(hi);
        Serial.println(F("度 (A/P/W/S 命令自动钳位)"));
      }
      break;
    }
    case 'X': {
      if (!pcaReady) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      Serial.println(F("寄存器回读 (CH->OUT脚: LOW~OFF 实际值):"));
      static const int chs[3] = { CH_CONTINUOUS, 1, 2 };
      for (int ci = 0; ci < 3; ci++) {
        int ch = chs[ci];
        uint8_t base = outRegBase((uint8_t)ch);
        int lo = i2cReadRegVal(base);
        int hi = i2cReadRegVal((uint8_t)(base + 1));
        int olo = i2cReadRegVal((uint8_t)(base + 2));
        int oh = i2cReadRegVal((uint8_t)(base + 3));
        Serial.print(F("CH")); Serial.print(ch);
        Serial.print(F("(OUT")); Serial.print((int)ch2out[ch]);
        Serial.print(F(")"));
        if (olo < 0) { Serial.println(F(" 读取失败")); continue; }
        int off = olo | (oh << 8);
        int on = lo | (hi << 8);
        int eff = off * 20000 / 4096;  // 标准: 高电平 = OFF (ON 恒为 0)
        Serial.print(F(" LOW=0x"));
        char h[5];
        sprintf(h, "%04X", (unsigned)on);
        Serial.print(h);
        Serial.print(F(" OFF=0x"));
        sprintf(h, "%04X", (unsigned)off);
        Serial.print(h);
        Serial.print(F(" 有效高电平=")); Serial.print(eff);
        Serial.print(F("us  (命令=")); Serial.print((int)curUs[ch]);
        Serial.println(F("us)"));
      }
      break;
    }
    case 'O': {
      if (!pcaReady) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 2) { Serial.println(F("格式: O <脚0-15> <脉宽100-2500us> [ms], 不给ms=默认50ms自动回停, 0=保持(S停), 例: O 3 1600 (50ms) / O 3 1650 500 / O 3 1600 0 保持")); return; }
      int pin = v1;
      int us = v2;
      int ms = (n >= 3) ? v3 : 50;
      if (pin < 0 || pin > 15) { Serial.println(F("脚超范围 0-15")); return; }
      if (us < 100) us = 100;
      if (us > 2500) us = 2500;
      if (ms < 0) ms = 0;
      if (ms > 5000) ms = 5000;
      uint16_t oldUs = curUs[pin];
      uint32_t steps = (uint32_t)us * 4096 / 20000;
      if (steps > 4095) steps = 4095;
      uint16_t off = (uint16_t)steps;           // 标准: ON=0, OFF=steps -> 高电平 = us
      pcaI2c.beginTransmission(pcaAddr);
      pcaI2c.write(outRegBase((uint8_t)pin));   // 0x06 + 4*脚号 (同 setPulse, 不再错位)
      pcaI2c.write(0x00);
      pcaI2c.write(0x00);
      pcaI2c.write((uint8_t)(off & 0xFF));
      pcaI2c.write((uint8_t)(off >> 8));
      pcaI2c.endTransmission();
      curUs[pin] = (uint16_t)us;
      if (ms == 0) {
        Serial.print(F("OK OUT")); Serial.print(pin);
        Serial.print(F(" 高电平=")); Serial.print(us);
        Serial.println(F("us (保持, 敲 S 或 O <脚> <停止值> 停)"));
      } else {
        Serial.print(F("OK OUT")); Serial.print(pin);
        Serial.print(F(" 高电平=")); Serial.print(us);
        Serial.print(F("us 保持 ")); Serial.print(ms);
        Serial.println(F("ms 后自动回"));
        uint32_t t0 = millis();
        bool aborted = false;
        while ((uint32_t)(millis() - t0) < (uint32_t)ms) {
          if (Serial.available() > 0) {
            int c = Serial.read();
            if (c == 'S' || c == 's') { aborted = true; break; }
          }
        }
        // 自动回 — CH3 回停止点, 其他脚回原值; S 提前中断也立即回
        uint16_t retUs = (pin == CH_CONTINUOUS) ? stopUs : oldUs;
        setPulse((uint8_t)pin, retUs);
        Serial.print(F("已回到 ")); Serial.print((int)retUs);
        Serial.println(F("us"));
      }
      break;
    }
    case 'K': {
      if (!pcaReady) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      // CH3 速度窗口扫描: 上/下严格交替, 每段1秒, 停3秒, S 随时中断
      // (安全修复: 旧版回停止点后无延时+同向连发曾让 20kg 顶到底损坏设备)
      static const uint16_t testUs[] = { 1600, 1400, 1700, 1200, 1800, 1000 };
      Serial.println(F("CH3 窗口扫描(安全版): 上下交替, 每段转1秒, 停3秒, S 中断"));
      bool aborted = false;
      for (unsigned ti = 0; ti < sizeof(testUs) / sizeof(testUs[0]); ti++) {
        setPulse(CH_CONTINUOUS, testUs[ti]);
        Serial.print(F("CH3=")); Serial.print((int)testUs[ti]);
        Serial.println(F("us (转1秒, 看方向) ..."));
        uint32_t t0 = millis();
        while ((uint32_t)(millis() - t0) < 1000) {
          if (Serial.available() > 0) {
            int c = Serial.read();
            if (c == 'S' || c == 's') { aborted = true; break; }
          }
        }
        setPulse(CH_CONTINUOUS, stopUs);
        if (aborted) break;
        Serial.println(F("CH3 停止 (停3秒, 看它停没停住) ..."));
        uint32_t ts = millis();
        while ((uint32_t)(millis() - ts) < 3000) {
          if (Serial.available() > 0) {
            int c = Serial.read();
            if (c == 'S' || c == 's') { aborted = true; break; }
          }
        }
        if (aborted) break;
      }
      if (aborted) {
        Serial.println(F("S 中断, CH3 已停止"));
      } else {
        Serial.println(F("扫描完成, CH3 已停止. 告诉我哪个脉宽动了、往哪转; 更细脉宽用 O 3 <us> 逐个手测"));
      }
      break;
    }
    case 'G': {
      if (!pcaReady) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      Serial.println(F("全通道扫描: CH0-15 各 1650us 300ms, 自动回停止点, S 中断"));
      bool aborted = false;
      for (int ch = 0; ch < 16 && !aborted; ch++) {
        setPulse((uint8_t)ch, 1650);
        Serial.print(F("CH")); Serial.print(ch);
        Serial.println(F(" =1650us (观察) ..."));
        uint32_t t0 = millis();
        while ((uint32_t)(millis() - t0) < 300) {
          if (Serial.available() > 0) {
            int c = Serial.read();
            if (c == 'S' || c == 's') { aborted = true; break; }
          }
        }
        setPulse((uint8_t)ch, 1500);
        if (!aborted) delay(500);
      }
      if (aborted) {
        Serial.println(F("S 中断, 已回停止点"));
      } else {
        Serial.println(F("扫完, 全部停止. 告诉我哪个 CH 让 20kg 转了、往哪转 (都没转 = OUT3 脚无信号)"));
      }
      break;
    }
    case 'D':
      scanAll();
      break;
  }
}








