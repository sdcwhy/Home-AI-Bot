/*
 * UNO Q + HW-170 (PCA9685 16通道PWM) 舵机空载测试程序
 * =====================================================================
 * 硬件:
 *   - Arduino UNO Q (STM32U585, 3.3V板, D18/D19 为 5V 容忍引脚)
 *   - HW-170 16通道舵机驱动板 (板载 PCA9685, I2C 接口)
 *   - CH3:  20kg 360度连续旋转舵机 (线在 OUT3 脚, 通道号=脚号)
 *   - CH1:  S90 180度舵机 (OUT1 脚)
 *   - CH2:  S90 180度舵机 (OUT2 脚)
 *
 * 接线 (依据官方 devicetree boards/arduino/uno_q, 2026-12 查证):
 *   HW-170 VCC (5V)  -> UNO Q +5V OUT (UNO 排针)
 *   HW-170 GND       -> UNO Q GND
 *   HW-170 SDA       -> Qwiic 4针座 第3脚 (I2C4 SDA = PD13)
 *   HW-170 SCL       -> Qwiic 4针座 第4脚 (I2C4 SCL = PD12)
 *   !! 注意: UNO 排针 A4/D18 = PC1, A5/D19 = PC0, 是 ADC 引脚, 不是 I2C !!
 *   !! 默认 Wire 绑定的 I2C2 (PB10/PB11) 不在 UNO 排针上, 本程序改用 I2C4 !!
 *   舵机供电:
 *     CH1/CH2 S90:     由 HW-170 5V 供电 (空载测试够用)
 *     CH3 20kg 360度:  由 HW-170 PWRIN 外接电源 (建议 7.4~12V), GND 共地
 *   串口:
 *     PC USB-C 串口是 Linux 侧中继, 只能输出 (banner 可见), 输入到不了 MCU
 *     发命令: 用 USB 串口适配器 TX -> UNO Q D0, GND -> GND, 115200 8N1
 *     (可选: 适配器 RX <- D1, 在同一终端也能看输出)
 *
 * 串口命令 (每行一条, 通道号=物理脚号):
 *   A <ch> <角度> [速度%]  180度舵机 0..180 (钳位到限幅, 速度%省略=当前速度, 默认最低速), 例: A 1 90
 *   C 3 <-50..-100>   CH3(20kg) 上方向速度 (正速度已禁用, <50%落死区钳到50), 转0.5秒自动停止, 例: C 3 -50
 *   P <ch> <us>      原始脉宽 100..2500us (CH3 同时设为停止点), 例: P 3 1500
 *   T 3 <ms>         CH3 定时旋转: 50%速度(1200us)转 ms 毫秒后停止 (自动限幅, 供M标定), 例: T 3 3000
 *   R 3 <±角度> [速度%] CH3 角度旋转: 对称偏移(50%=300us: 下1200/上1800), 时长=角度/calRate (限幅, 正=下 负=上, 速度%省略=当前速度), 例: R 3 10
 *   M <度/秒>        CH3 标定速度 = 50%脉宽下度/秒 (默认12占位, 烧录后标定), 例: M 15
 *   Z <us>           CH3 50%速度偏移 = 死区安全余量 (默认300, 30~1000), 例: Z 200
 *   V <ch> <速度%>   设通道速度 (10-100%, 默认最低速30%, A/R 默认用它), 例: V 3 50
 *   L <ch> <lo> <hi> 设置限幅: CH3=单次最大±角度, 其他=角度范围, 例: L 3 0 40
 *   W <ch>           空载扫描: 限幅下限->上限->下限
 *   S <ch>           停止: CH3=停止点, 其他=限幅中间位置
 *   I                打印各通道当前脉宽与限幅
 *   D                扫描 I2C 总线, 自动识别 PCA9685 地址
 *   H                帮助
 *   K                CH3 窗口扫描(安全版): 上下交替(1600/1400/1700/1200/1800/1000us) 每段1秒, 段间停500ms, S 中断 (更细用 O 3 <us> 逐个)
 *   G                全通道扫描: CH0-15 各 1650us 300ms, 自动回停止点, S 中断 (探 OUT3 脚实际挂哪个 CH)
 *
 * 说明: 上电后 CH3/CH1/CH2 自动到安全位置 (停止点1500us / 限幅中间 / 限幅中间)。
 *       所有通道有软件限幅 (默认 CH3=±10度, CH1/CH2=0..180度), L 命令调整,
 *       超限命令自动钳位, 防止撞机械限位。
 *       CH3 为3线连续旋转舵机, 无位置反馈 (开环), 用 C / P / T / R 命令。
 *       2026-12-06晚 复测: 上下死区对称且随温度/负载漂移 (当日实测 ~1275-1600us 死区,
 *       1250/1600us 均转), 速度% 对称: 50% = 偏移300us (下1200/上1800us), 100% = 偏移600us (下900/上2000us钳)。
 *       停止点漂移: O 3 <us> 点测 (50ms) + P 3 <us> 重设 (S/T/R/C 均跟随)。
 *       速度用百分数 (V 命令设, CH3默认50%, S90默认30%), 程序自动换算脉宽。
 *       C 命令正速度已禁用 (下方向接近满速, 曾顶烂设备), 下方向用 R 3 <≤10度> 限角度自动停。
 *       20kg 舵机建议先小速度 (R 3 ±5 50), 再逐步加大, 别让它顶到机械限位。
 */

#include <Wire.h>              // 提供 arduino::ZephyrI2C 类
#include <zephyr/devicetree.h> // DEVICE_DT_GET / DT_NODELABEL

// UNO Q 默认 Wire 绑定 arduino_i2c = I2C2 (PB10/PB11, 不在 UNO 排针上)。
// Qwiic 座走 I2C4 (默认引脚 PD12=SCL / PD13=SDA), 所以自建一个绑定 i2c4 节点的实例。
static arduino::ZephyrI2C pcaI2c(DEVICE_DT_GET(DT_NODELABEL(i2c4)));

#define FW_VERSION     "1.1"   // 固件版本: 每次改动必升一位 (方便确认烧录的是新版)
#define NUM_CHANNELS   16
#define CH_CONTINUOUS  3      // CH3 = 20kg 360度连续旋转 (2026-12-05: 通道号统一=物理脚号, 20kg 线在 OUT3 脚)
#define CONT_STOP_US   1500   // 连续旋转停止点 (2026-12-05 实测: 20kg 在中间位置 1500us 纹丝不动; 停不干净用 P 0 <us> 微调)
// 2026-12-06晚: 上下死区对称且随温度/负载漂移 (当日实测 ~1275-1600us 死区, 1250/1600us 均转),
//   旧"下方向要离停止点远才转(800us)"与"1350/1425死区"结论为错 — 800us 基线过度保守
//   速度% -> 对称偏移: 偏移(pct) = pct * zOff50 / 50 (zOff50 = 50% 偏移, Z 命令运行时设, 默认300us)
#define CONT_UP_MAX_US   2000 // 上方向脉宽封顶 (标准360度舵机最大脉宽)
#define S90_MIN_US     500    // 0度
#define S90_MAX_US     2500   // 180度

static uint8_t  addr = 0x40;   // PCA9685 I2C 地址 (常见默认 0x40, D 命令可重扫)
static bool     ready = false;
static uint16_t curUs[NUM_CHANNELS] = {0};
static uint16_t stopUs = CONT_STOP_US; // CH3 停止点 (P 3 <us> 可校准, S/T/R/C 停位都用它)
static uint16_t zOff50 = 300;         // CH3 50% 速度偏移us (Z 命令运行时设; 默认300 = 实测死区~160us + 余量)
                                       // 偏移(pct) = pct * zOff50 / 50 (50% = zOff50, 100% = 2*zOff50)

// 逻辑通道 -> 物理输出脚 (2026-12-05: 通道号 = 物理脚号, 全部直通):
//   CH3(20kg, 线在 OUT3 脚) / CH1(S90a, OUT1 脚) / CH2(S90b, OUT2 脚)
// 所有命令 (A/C/P/S/R/T/W/L) 的通道号 = O 命令的脚号, 一个编号。
// 接线再改时只需改这张表 + 重烧。
static const uint8_t ch2out[NUM_CHANNELS] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15 };
// 2026-12-07 修复: PCA9685 通道寄存器基址是 LED0_ON_L = 0x06 (每通道 4 字节), 不是 0x04。
//   写 0x04 时: 每个通道实际写到"上一通道的 OFF + 本通道的 ON", 本通道 OFF 永不更新;
//   CH3 的 OFF 只有写 CH4 时才会被清零 → 开机后 CH3 一直是上电默认 0x1000(FULL_OFF), 无输出。
static inline uint8_t outRegBase(uint8_t ch) { return (uint8_t)(0x06 + 4 * ch2out[ch]); }
static float    calRate = 12.0f;      // CH3 标定速度 (50% 脉宽下度/秒, M 命令调整; 默认占位, 烧录后标定)
// 2026-12-06: 每通道速度百分比 (10~100%), 默认 = 最低速
//   CH3(20kg): pct -> 对称偏移 = pct*CONT_PCT_SCALE (50% = ±300us = 1800/1200us)
//   CH1/CH2(S90): pct -> 缓动步长 (us/步), 100% = 100us/步最快, 30% = 30us/步最低速
//   V 命令设置, 角度命令 A/R 默认用它, 也可用 pct 参数单次覆盖
#define DEF_SPEED_PCT 30   // S90 默认 = 最低速 (缓动 30us/步)
#define DEF_SPEED_PCT_CONT 50  // CH3(20kg) 默认 = 能带动的最低速 (偏移300us = 1800/1200us, 出死区)
#define MIN_SPEED_PCT 10   // 最低速下限 (S90 用)
#define CONT_MIN_PCT 50    // CH3(20kg) 最低速下限: <50%(偏移<300us)落死区不转, 钳位防"啥都不转"
static uint8_t speedPct[NUM_CHANNELS];   // 每通道当前速度% (V 设置, A/R 默认)
static uint16_t limLo[NUM_CHANNELS] = {0};
static uint16_t limHi[NUM_CHANNELS] = {180, 180, 180, 10, 180, 180, 180, 180,
                                       180, 180, 180, 180, 180, 180, 180, 180};
// 每通道限幅 (度): A/P/W/S 命令自动钳位, L 命令调整
// CH3(20kg) 默认 ±10度 (2026-12-05: C 3 10=950us=满速顶烂设备, 下方向禁 C 只用 R 小角度)
// 其他通道 = 角度范围 0~180

/* ---------- PCA9685 底层 ---------- */

static bool i2cWriteReg(uint8_t reg, uint8_t data) {
  pcaI2c.beginTransmission(addr);
  pcaI2c.write(reg);
  pcaI2c.write(data);
  return pcaI2c.endTransmission() == 0;
}

static bool i2cReadReg(uint8_t reg) {
  pcaI2c.beginTransmission(addr);
  pcaI2c.write(reg);
  if (pcaI2c.endTransmission(false) != 0) return false;
  pcaI2c.requestFrom((int)addr, (int)1);
  return pcaI2c.available() > 0;
}

// 读寄存器值, 失败返回 -1 (先查 available 再 read: 该核心 read 空缓冲返回垃圾值)
static int i2cReadRegVal(uint8_t reg) {
  pcaI2c.beginTransmission(addr);
  pcaI2c.write(reg);
  if (pcaI2c.endTransmission(false) != 0) return -1;
  pcaI2c.requestFrom((int)addr, (int)1);
  if (pcaI2c.available() <= 0) return -1;
  return (int)pcaI2c.read();
}

// 初始化序列 (对齐 Adafruit 官方库, 已验证):
// 1. RESTART  2. SLEEP (prescale 只在睡眠时可改)  3. 写 PRESCALE
// 4. 唤醒: SLEEP=0 + RESTART=1 + **AUTOINC=1**
// 5. MODE2: totempole, 输出在 STOP 时变化
// 关键: AUTOINC(MODE1 bit5=0x20) 必须为 1, 否则 setPulse 的 4 字节连续写
//       全部落到同一个寄存器, 通道 OFF 值永远不更新, 舵机不动!
static bool pca9685Init() {
  i2cWriteReg(0x00, 0x80);   // RESTART
  delay(10);
  i2cWriteReg(0x00, 0x10);   // SLEEP
  delay(5);
  i2cWriteReg(0xFE, 131);    // PRESCALE: 27MHz晶振->49.9Hz, 内置25MHz振荡器->45.9Hz (舵机都接受)
  delay(5);
  i2cWriteReg(0x00, 0xA0);   // 唤醒: RESTART(0x80) + AUTOINC(0x20)
  i2cWriteReg(0x01, 0x04);   // MODE2: SCALE=1, STOP=0
  delay(5);
  int m1 = i2cReadRegVal(0x00);
  if (m1 < 0) return false;
  if ((m1 & 0x20) == 0) {
    Serial.println(F("[警告] AUTOINC 位未生效, 通道写可能无效"));
  }
  return true;
}

// 设置通道脉宽 (us)。20ms 周期 = 4096 步
// 2026-12-07: 去掉"反相"补偿。旧结论(SCL 网络与 PWM 同网)是探头接在 I2C 线上测错了;
//   PCA9685 标准写法就是 ON=0 / OFF=steps, 输出高电平 = steps (同 Adafruit 官方库)。
static void setPulse(uint8_t ch, uint16_t us) {
  if (!ready || ch >= NUM_CHANNELS) return;
  uint32_t steps = (uint32_t)us * 4096 / 20000;
  if (steps > 4095) steps = 4095;
  uint16_t off = (uint16_t)steps;           // 标准: ON=0, OFF=steps → 高电平 = steps
  pcaI2c.beginTransmission(addr);
  pcaI2c.write(outRegBase(ch));            // CHn_ON_L 起连续写 4 字节 (ON_L/ON_H/OFF_L/OFF_H)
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

// 连续旋转: 速度 ±100 -> 上 stop+300~600us / 下 stop-300~600us, 0 -> 停止点
// 2026-12-06晚: 上下对称偏移 (pct*6us); 死区对称且随温度/负载漂移
//   (当日实测 ~1275-1600us 死区, 1250/1600us 转; 停止点漂了: O 点测 + P 3 <us> 重设, S/T/R/C 跟随)
static uint16_t speedToUs(int speed) {
  if (speed > 100)  speed = 100;
  if (speed < -100) speed = -100;
  if (speed == 0) return stopUs;  // C 3 0 回停止点
  if (speed < CONT_MIN_PCT)  speed = -CONT_MIN_PCT;   // <50% (偏移<300us) 落死区
  if (speed > CONT_MIN_PCT)  speed = CONT_MIN_PCT;
  int off = (speed < 0 ? -speed : speed) * (int)zOff50 / 50;   // 50% = zOff50, 100% = 2*zOff50
  int us = (speed > 0) ? (int)stopUs - off : (int)stopUs + off;
  if (us < 100) us = 100;
  if (us > CONT_UP_MAX_US) us = CONT_UP_MAX_US;
  return (uint16_t)us;
}

static uint8_t findPca9685() {
  uint8_t old = addr;
  for (uint8_t a = 0x40; a <= 0x47; a++) {   // PCA9685 地址范围
    addr = a;
    if (i2cReadReg(0x00)) return a;
  }
  addr = old;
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

static void scanAll() {
  Serial.println(F("扫描 I2C 总线 (0x03-0x77) ..."));
  uint8_t old = addr;
  int n = 0;
  for (uint8_t a = 0x03; a <= 0x77; a++) {
    addr = a;
    if (i2cReadReg(0x00)) {
      Serial.print(F("  发现器件 "));
      printHex(a);
      n++;
    }
  }
  addr = old;
  if (n == 0) {
    Serial.println(F("未找到任何器件: 检查 SDA/SCL 接线与 5V/GND 供电"));
    return;
  }
  uint8_t pca = findPca9685();
  if (pca != 0) {
    addr = pca;
    if (!ready) {
      if (pca9685Init()) {
        ready = true;
        doSafePos();
        Serial.println(F("PCA9685 初始化完成, CH3/CH1/CH2 已回安全位置"));
      } else {
        Serial.println(F("PCA9685 初始化失败"));
      }
    }
    Serial.print(F("PCA9685 地址 = "));
    printHex(addr);
  } else {
    Serial.println(F("找到器件但不在 PCA9685 地址范围 (0x40-0x47), 请核对 HW-170 地址跳线"));
  }
}

static void printHelp() {
  Serial.println(F("命令 (每行一条, 通道号=物理脚号):"));
  Serial.println(F("  A <ch> <角度> [速度%]  180度舵机 (钳位到限幅, 速度%省略=当前速度默认最低速), 例: A 1 90"));
  Serial.println(F("  C 3 <-50..-100>  20kg 上方向速度 (<50%落死区, 钳到50), 转0.5秒自动停, 例: C 3 -50"));
  Serial.println(F("  P <ch> <us>     原始脉宽 (CH3 同时设为停止点), 例: P 3 1500"));
  Serial.println(F("  T 3 <ms>        CH3 50%速度(1200us)定时旋转后停止 (限幅内, 供M标定), 例: T 3 3000"));
  Serial.println(F("  R 3 <±角度> [速度%]   CH3 转 N 度后停止 (对称偏移: 50%=300us 下1200/上1800, 时长=角度/calRate, 正=下 负=上, 速度%省略=当前速度), 例: R 3 10"));
  Serial.println(F("  M <度/秒>       CH3 标定速度 = 50%脉宽下度/秒 (默认12占位, 烧录后标定), 例: M 15"));
  Serial.println(F("  Z <us>          CH3 50%速度偏移=死区安全余量 (默认300, 30~1000), 例: Z 200"));
  Serial.println(F("  V <ch> <速度%>  设通道速度 (10-100%, CH3默认50%/S90默认30%, A/R 默认用它), 例: V 3 50"));
  Serial.println(F("  L <ch> <lo> <hi> 设置限幅: CH3=单次最大±角度, 其他=角度范围, 例: L 3 0 40"));
  Serial.println(F("  W <ch>          空载扫描: 限幅下限->上限->下限, 例: W 1"));
  Serial.println(F("  S <ch>          停止: CH3=停止点, 其他=限幅中间, 例: S 3"));
  Serial.println(F("  I               打印各通道当前脉宽与限幅"));
  Serial.println(F("  X               回读 CH3/CH1/CH2 寄存器实际值 (诊断用)"));
  Serial.println(F("  O <脚0-15> <us> [ms] 直接驱动任意输出脚; ms不给=默认50ms自动回停(CH3回停止点/其他回原值), 0=保持(S停), S 提前停 例: O 3 1650 500"));
  Serial.println(F("  K                CH3 窗口扫描(安全版): 上下交替(1600/1400/1700/1200/1800/1000us) 每段1秒, 段间停500ms, S 中断 (更细用 O 3 <us> 逐个)"));
  Serial.println(F("  G                全通道扫描: CH0-15 各 1650us 300ms, 自动回停止点, S 中断 (探 OUT3 脚实际挂哪个 CH)"));
  Serial.println(F("  D               扫描 I2C 总线并自动识别 PCA9685"));
  Serial.println(F("  H               本帮助"));
  Serial.println(F("通道: CH3(OUT3)=20kg 360度连续旋转(限幅±10度), CH1(OUT1)/CH2(OUT2)=S90 180度(0~180)"));
}

// 命令行校验: 真命令 = "单字母 + 空格/数字/结尾" 或 H/X/D/S/I 单独
// 回显免疫: 固件自己打印的行 (如 "CH3 标定速度=..."、"格式: ..."、"未知命令...")
// 若被终端回显/环路注回串口, 第二字符不是空格/数字 → 静默丢弃, 不再触发命令
static bool isCommandLine(const char *line) {
  if (line[0] == '\0') return false;
  if (line[1] == '\0') {
    char c = (char)toupper((unsigned char)line[0]);
    return (c=='H' || c=='X' || c=='D' || c=='S' || c=='I' || c=='K' || c=='G');  // 2026-12-06: K/G 补进白名单 (原单字母被防噪丢弃, K 实际不可达)
  }
  return line[1] == ' ' || line[1] == '\t' || isdigit((unsigned char)line[1]);
}

static void handleCommand(const char *line) {
  char cmd = (char)toupper((unsigned char)line[0]);
  int v1 = 0, v2 = 0, v3 = 0;
  int n = (line[0] != '\0') ? sscanf(line + 1, "%d %d %d", &v1, &v2, &v3) : 0;

  switch (cmd) {
    case 'A': {
      if (!ready) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 2)  { Serial.println(F("格式: A <通道0-15> <角度0-180> [速度%], 例: A 1 90 (速度%省略=当前速度, 默认最低速)")); return; }
      if (v1 < 0 || v1 >= NUM_CHANNELS) { Serial.println(F("通道超范围 0-15")); return; }
      if (v1 == CH_CONTINUOUS) {
        Serial.println(F("CH3 是360度连续旋转舵机, 无绝对角度, 用 C/P/T/R 命令"));
        return;
      }
      int ang = v2;
      int pct = (n >= 3) ? v3 : speedPct[v1];   // 2026-12-06: 速度% (省略=当前速度, 默认最低速)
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
      // 2026-12-06: 速度% -> 缓动步长 (us/步): 100%=100us/步最快, 30%=30us/步最低速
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
      if (!ready) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 2)  { Serial.println(F("格式: C <通道3> <速度-100..-50>, 例: C 3 -50 (正方向已禁用, 用R)")); return; }
      if (v1 < 0 || v1 >= NUM_CHANNELS) { Serial.println(F("通道超范围 0-15")); return; }
      if (v1 != CH_CONTINUOUS) { Serial.println(F("C 命令只支持 CH3 (连续旋转), 角度舵机用 A/W")); return; }
      if (v2 > 0) {
        Serial.println(F("下方向已禁用: 950us以下=满速, 会顶限位 (2026-12-05 顶烂设备)"));
        Serial.println(F("往下请用 R 3 <≤10度> (限角度自动停) 或手动摆"));
        break;
      }
      int eff = (v2 < -CONT_MIN_PCT) ? -CONT_MIN_PCT : v2;   // 2026-12-06晚: <50% (偏移<300us) 落死区, 钳位
      if (eff != v2) {
        Serial.print(F("速度钳到 ")); Serial.print(-eff);
        Serial.println(F("% (<50% 落死区不转)"));
      }
      setPulse(v1, speedToUs(eff));
      Serial.print(F("OK CH")); Serial.print(v1);
      Serial.print(F(" 速度=")); Serial.print(-eff);
      Serial.print(F("% 脉宽=")); Serial.print(curUs[v1]);
      Serial.println(F("us, 0.5秒后自动停止 (续转再发C, 角度移动用R)"));
      delay(500);
      setPulse(v1, stopUs);
      break;
    }
    case 'P': {
      if (!ready) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 2)  { Serial.println(F("格式: P <通道> <脉宽100-2500us>, 例: P 3 1500")); return; }
      if (v1 < 0 || v1 >= NUM_CHANNELS) { Serial.println(F("通道超范围 0-15")); return; }
      if (v1 == CH_CONTINUOUS) {
        if (v2 < 100)  v2 = 100;
        if (v2 > 2500) v2 = 2500;
        stopUs = (uint16_t)v2;   // CH3 停止点随 P 命令更新
      } else {
        int loUs = angleToUs(limLo[v1]);
        int hiUs = angleToUs(limHi[v1]);
        if (v2 < loUs) v2 = loUs;
        if (v2 > hiUs) v2 = hiUs;
      }
      setPulse(v1, (uint16_t)v2);
      Serial.print(F("OK CH")); Serial.print(v1);
      Serial.print(F(" 脉宽=")); Serial.print(curUs[v1]);
      Serial.println(F("us"));
      break;
    }
    case 'T': {
      if (!ready) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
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
      setPulse(CH_CONTINUOUS, speedToUs(50));   // 下方向 50% (=1200us, 与R默认同源, 供M标定)
      delay(ms);
      setPulse(CH_CONTINUOUS, stopUs);
      Serial.print(F("已停止 CH3 脉宽="));
      Serial.print(curUs[CH_CONTINUOUS]);
      Serial.println(F("us"));
      break;
    }
    case 'W': {
      if (!ready) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 1)  { Serial.println(F("格式: W <通道1-2>, 例: W 1")); return; }
      if (v1 < 0 || v1 >= NUM_CHANNELS) { Serial.println(F("通道超范围 0-15")); return; }
      if (v1 == CH_CONTINUOUS) { Serial.println(F("CH3 为连续旋转舵机, 用 C/T/R 命令")); break; }
      int lo = (int)limLo[v1], hi = (int)limHi[v1];
      Serial.print(F("扫描 CH")); Serial.print(v1);
      Serial.print(F(" ")); Serial.print(lo);
      Serial.print(F("->")); Serial.print(hi);
      Serial.print(F("->")); Serial.print(lo);
      Serial.println(F(" (限幅内, 空载) ..."));
      for (int a = lo; a <= hi; a += 2) { setPulse(v1, angleToUs(a)); delay(15); }
      for (int a = hi; a >= lo; a -= 2) { setPulse(v1, angleToUs(a)); delay(15); }
      Serial.print(F("扫描完成 CH")); Serial.print(v1);
      Serial.print(F(" 回到 ")); Serial.print(lo);
      Serial.println(F("度"));
      break;
    }
    case 'S': {
      if (!ready) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 1)  { Serial.println(F("格式: S <通道>, 例: S 0")); return; }
      if (v1 < 0 || v1 >= NUM_CHANNELS) { Serial.println(F("通道超范围 0-15")); return; }
      if (v1 == CH_CONTINUOUS) {
        setPulse(v1, stopUs);
      } else {
        int mid = ((int)limLo[v1] + (int)limHi[v1]) / 2;
        setPulse(v1, angleToUs(mid));
      }
      Serial.print(F("OK CH")); Serial.print(v1);
      Serial.print(F(" 停止 脉宽=")); Serial.print(curUs[v1]);
      Serial.println(F("us"));
      break;
    }
    case 'R': {
      if (!ready) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 2)  { Serial.println(F("格式: R 3 <±角度> [速度%], 例: R 3 10 (正=下, 负=上, 速度%省略=当前速度)")); return; }
      if (v1 != CH_CONTINUOUS) { Serial.println(F("R 命令只支持 CH3 (360度连续旋转)")); break; }
      int deg = v2;
      int pct = (n >= 3) ? v3 : speedPct[CH_CONTINUOUS];   // 2026-12-06: 速度% (省略=当前速度, 默认50%)
      if (deg == 0) { Serial.println(F("角度为0, 不旋转")); break; }
      if (pct < CONT_MIN_PCT) {
        pct = CONT_MIN_PCT;   // <50% (偏移<300us) 落死区不转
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
      // 2026-12-06晚: 上下对称偏移 (pct*zOff50/50, 默认50% = 300us: 下1200/上1800us, Z 命令改)
      int off = pct * (int)zOff50 / 50;
      uint16_t us = (sign > 0) ? (uint16_t)(stopUs - off) : (uint16_t)(stopUs + off);
      if (us < 100) us = 100;
      if (us > CONT_UP_MAX_US) us = CONT_UP_MAX_US;
      // 时长: 上下偏移对称=速度基本一致, 统一 deg/calRate (calRate = 50% 脉宽下度/秒, M 标定)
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
    case 'M': {
      if (n < 1) { Serial.println(F("格式: M <度/秒>, 例: M 15")); break; }
      if (v1 <= 0)   { Serial.println(F("标定速度必须大于0")); break; }
      if (v1 > 720)  v1 = 720;
      if (calRate == (float)v1) break;   // 已是该值: 静默接受 (终端重发同一 M 不再刷输出)
      calRate = (float)v1;
      Serial.print(F("OK 标定速度=")); Serial.print(calRate, 1);
      Serial.println(F(" 度/秒 (50%脉宽下; 标定: R 3 ±10 50 或 T 3 3000 实测度数d, 时长t(日志, 注意自动缩短), 发 M d/t)"));
      break;
    }
    case 'Z': {
      if (!ready) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 1) { Serial.println(F("格式: Z <us> 设CH3 50%速度偏移=死区安全余量 (默认300, 30~1000), 例: Z 200")); break; }
      int z = v1;
      if (z < 30) z = 30;
      if (z > 1000) z = 1000;
      if (z == (int)zOff50) break;   // 已是该值: 静默
      zOff50 = (uint16_t)z;
      Serial.print(F("OK 50%偏移=")); Serial.print(z);
      Serial.println(F("us (R/T/C 50% = 停止点±此值, 100% = ±2倍; <当前死区半径+余量 会不转, 先O点测)"));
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
    case 'I': {
      Serial.println(F("通道: 当前脉宽(us)  速度%  限幅"));
      static const int chs[3] = { CH_CONTINUOUS, 1, 2 };
      for (int ci = 0; ci < 3; ci++) {
        int i = chs[ci];
        Serial.print(F("CH")); Serial.print(i);
        Serial.print(F(" = ")); Serial.print(curUs[i]);
        Serial.print(F("  ")); Serial.print((int)speedPct[i]);
        Serial.print(F("%  ["));
        if (i == CH_CONTINUOUS) {
          Serial.print(F("±")); Serial.print((int)limHi[i]);
        } else {
          Serial.print((int)limLo[i]);
          Serial.print(F("~")); Serial.print((int)limHi[i]);
        }
        Serial.println(F("度]"));
      }
      Serial.print(F("CH3 停止点=")); Serial.print((int)stopUs);
      Serial.print(F("us  50%偏移=")); Serial.print((int)zOff50);
      Serial.print(F("us  标定速度=")); Serial.print(calRate, 1);
      Serial.println(F(" 度/秒"));
      break;
    }
    case 'X': {
      if (!ready) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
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
        Serial.print(F("us  (命令=")); Serial.print(curUs[ch]);
        Serial.println(F("us)"));
      }
      break;
    }
    case 'O': {
      if (!ready) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      if (n < 2) { Serial.println(F("格式: O <脚0-15> <脉宽100-2500us> [ms], 不给ms=默认50ms自动回停, 0=保持(S停), 例: O 3 1600 (50ms) / O 3 1650 500 / O 3 1600 0 保持")); return; }
      int pin = v1;
      int us = v2;
      int ms = (n >= 3) ? v3 : 50;  // 2026-12-06晚: 不给ms = 默认50ms自动回停; 显式0 = 保持(S停)
      if (pin < 0 || pin > 15) { Serial.println(F("脚超范围 0-15")); return; }
      if (us < 100) us = 100;
      if (us > 2500) us = 2500;
      if (ms < 0) ms = 0;
      if (ms > 5000) ms = 5000;
      uint16_t oldUs = curUs[pin];  // 原值, 自动回用
      uint32_t steps = (uint32_t)us * 4096 / 20000;
      if (steps > 4095) steps = 4095;
      uint16_t off = (uint16_t)steps;           // 标准: ON=0, OFF=steps → 高电平 = us
      pcaI2c.beginTransmission(addr);
      pcaI2c.write(outRegBase((uint8_t)pin));   // 0x06 + 4*脚号 (同 setPulse, 不再错位)
      pcaI2c.write(0x00);
      pcaI2c.write(0x00);
      pcaI2c.write((uint8_t)(off & 0xFF));
      pcaI2c.write((uint8_t)(off >> 8));
      pcaI2c.endTransmission();
      curUs[pin] = (uint16_t)us;   // 2026-12-06: O 命令同步更新 curUs, X 回读"命令="不再显示旧值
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
        // 2026-12-06: 自动回 — CH3(20kg) 回停止点, 其他脚回原值; S 提前中断也立即回
        uint16_t retUs = (pin == CH_CONTINUOUS) ? stopUs : oldUs;
        setPulse((uint8_t)pin, retUs);
        Serial.print(F("已回到 ")); Serial.print((int)retUs);
        Serial.println(F("us"));
      }
      break;
    }
    case 'V': {
      if (n < 2) { Serial.println(F("格式: V <通道0-15> <速度10-100%>, 例: V 3 50 (设通道速度, A/R 默认用它, 默认最低速)")); return; }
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
    case 'K': {
      if (!ready) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      // CH3 速度窗口扫描: 每个测试脉宽 1000ms, 停止点真保持 500ms, S 随时中断
      // 2026-12-06 安全修复: 旧版"回停止点"后无延时(仅~5ms, 舵机来不及停) + 前3个脉宽同向连发
      //   → 20kg 带限位机构一直同向转、顶到底损坏设备。现改为: 上/下严格交替、每段1秒、
      //   段间真停500ms, 看得过来、S 可中断。更细脉宽用 O 3 <us> 逐个手测(看着, S 停)。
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
        // 真停: 停止点保持 3000ms (20kg 有惯量, 500ms 停不住, 必须比停转时间长才看得见)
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
      if (!ready) { Serial.println(F("PCA9685 未就绪, 先发 D")); return; }
      // 2026-12-06: 全通道扫描 — 探 OUT 脚实际挂在哪个 CH (20kg 插着当传感器, 哪个 CH 让它转就是哪个)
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
    case 'H':
      printHelp();
      break;
    default: {
      static uint32_t lastSpamMs = 0;
      if ((uint32_t)(millis() - lastSpamMs) >= 2000) {  // 限速: 最多 2 秒一行, 防噪声刷爆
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
  for (int ch = 0; ch < NUM_CHANNELS; ch++)
    speedPct[ch] = (ch == CH_CONTINUOUS) ? DEF_SPEED_PCT_CONT : DEF_SPEED_PCT;  // CH3=50%(能带动的最低速), S90=30%
  Serial.println(F(""));
  Serial.print(F("=== UNO Q + HW-170 (PCA9685) 舵机空载测试 v"));
  Serial.print(FW_VERSION);
  Serial.println(F(" ==="));
  if (DEVICE_DT_GET(DT_NODELABEL(i2c4)) == NULL) {
    Serial.println(F("[错误] devicetree 未启用 i2c4 节点, 无法控制 PCA9685"));
    return;
  }
  pcaI2c.begin();   // 绑定 I2C4 (Qwiic 座, PD12=SCL / PD13=SDA)
  Serial.println(F("提示: 命令请用 USB 串口适配器发 (TX->D0, GND->GND), PC 的 USB-C 串口只出不进"));
  uint8_t a = findPca9685();
  if (a != 0) {
    addr = a;
    if (pca9685Init()) {
      ready = true;
      doSafePos();
      Serial.print(F("PCA9685 就绪, 地址 = "));
      printHex(addr);
      Serial.println(F("CH3(20kg)=停止点 CH1/CH2(S90)=限幅中间"));
      Serial.println(F("限幅: CH3=±10度 CH1/CH2=0~180度 (L 命令调整)"));
      Serial.println(F("速度: CH3默认50%(能带动的最低速,30%落死区) CH1/CH2默认30% (V <ch> <pct> 调整, A/R 默认用它)"));
      Serial.println(F("发 H 查看命令, 发 D 重扫 I2C"));
    } else {
      Serial.println(F("PCA9685 初始化失败, 检查接线"));
    }
  } else {
    Serial.println(F("[错误] 未检测到 PCA9685: 检查 HW-170 是否插在 Qwiic 座 (3=SDA 4=SCL 1=GND), 5V/GND 是否接好, 接好后发 D 重扫"));
  }
}

void loop() {
  // 纯字符缓冲解析, 不依赖 String / readStringUntil
  // blen 必须跨 loop() 保留: 字符可能分多个包到达 (如 'D' 和 '\n' 分两次)
  // 【重要】UNO Q 核心 (zephyrSerial.cpp) 的 Serial.read() 在缓冲为空时
  // 返回垃圾值而不是 -1, 所以每次 read 前必须先查 available(),
  // 否则会陷入读垃圾的死循环并饿死串口中断
  static char buf[64];
  static int blen = 0;
  static uint32_t lastCharMs = 0;
  int c;
  bool got = false;
  while (Serial.available() > 0) {         // 守卫: 有数据才读
    c = Serial.read();
    if (c == '\n' || c == '\r') {          // 两种回车都当结束符 (兼容各种终端)
      if (blen > 0) {
        buf[blen] = '\0';
        if (isCommandLine(buf)) handleCommand(buf);  // 回显/噪声行静默丢弃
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
    if (isCommandLine(buf)) handleCommand(buf);  // 单字母噪声 (如 'A') 不执行
    blen = 0;
  }
}
