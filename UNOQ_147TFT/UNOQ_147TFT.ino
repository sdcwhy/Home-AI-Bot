/**
 * UNOQ_147TFT.ino — Arduino UNO Q + 1.47寸 8针 SPI TFT 屏
 * 屏型号: 1.47寸 GC9307 172x320 (圆角, 短边方向有效区偏移 34)
 * 2026-12-06: 调试版 v17 — 实机结论: 屏是 "反显 + R/B 互换" 双重错位
 *      白/黑不受影响所以看着正常, 只有红色变蓝; swap_rb 与 inv_color 同时开才是正解
 * 2026-12-06: 调试版 v16 — 定位到 "颜色全反" (0x0000 显示成白, 红显示成青):
 *      写像素时取反补偿 (inv_color 默认开, I 命令可切), 并取消 v14 的 R/B 交换
 *      字体区固定黑底不参与循环, 外面"四圈"边框恢复颜色循环 (autoLoop 开)
 *      Digikey 红色加粗, 2026 / Home AI Bot 白色; 背光 PWM 最低 (BL_LEVEL=8/255)
 * 2026-12-06: 调试版 v15 — 背光 PWM 降到最低 (D9=PB8 在 UNO Q 上是 TIM4_CH3, 500Hz)
 * 2026-12-06: 调试版 v14 — 实机 "Digikey 不是红色" (0xF800 显示成蓝色):
 *      面板红/蓝通道与 RGB565 相反 -> 写像素时交换 R/B (swapRB, 默认开), V 命令可现场切换
 * 2026-12-06: 调试版 v13 — 布局/配色按实机反馈调整:
 *      1) 三行: Digikey(红 0xF800 加粗) / 2026(白) / Home AI Bot(白)
 *      2) 字体区固定黑底(PANEL_*), 颜色循环只改外面"四圈"边框, 字体区不再被重刷/闪
 * 2026-12-06: 调试版 v12 — 实机反馈 "2026 的 6 像 e", 字模细修:
 *      '6' 右侧上半段多了竖笔 (top counter 被封死) -> 改为 {0x7C,0x92,0x92,0x92,0x0C}
 *      第一行 "Digikey 2026" 改红色加粗 (bold = 每个点块横向多 1 像素)
 * 2026-12-06: 调试版 v11 — 修复 "方向对了但字看不清":
 *      1) 5x7 字模表原数据是错的 (o 没有上下横、H/m 画成实心竖条、e 只剩横杠…), 换成标准 GLCD 字模
 *      2) 字间距 1px (原来 5px 紧贴粘连); 亮底自动黑字 / 暗底白字 (绿底白字反差低, 看着"不清晰")
 *      3) flip_x 默认开 = 开机即正确朝向 (实机确认: 发 Q 镜像后方向才对)
 * 2026-12-06: 调试版 v10 — 要横屏: 0x48=竖屏 (驱动枚举 Portrait=0x40, Landscape=0x20)
 *      MADCTL 默认 0x48 -> 0x28 (Landscape 0x20 + 0x08, 与驱动实测 "0x2A=X(0..319), 0x2B=Y+34" 同源)
 *      flip_y 默认关 (0x28 坐标帧若上下颠倒发 Y, 左右镜像发 Q)
 *      串口控制台修复: 单字符命令 (B/L/X/N/T/Y/Q/H) 收到立即执行, 无需回车;
 *      带参命令 (F/M/O) 无回车时 300ms 自动执行 (修复 "发 Q/Y 不管事", 兼容监视器无行尾设置)
 * 2026-12-06: 调试版 v9 — v8 翻 MY 位 (0x08) 是错的, 撤销; 改软件翻转:
 *      MADCTL 回厂商值 0x48, setWindow 里图像 Y -> (171-Y)+34 (上下翻转)
 *      新增 Y 命令切软件上下翻转(默认开), Q 命令切软件左右镜像(默认关) — 串口组合出正确朝向, 不用再烧录
 * 2026-12-06: 调试版 v8 — 翻 MY 位 0x08 (已证明是错的, v9 撤销)
 * 2026-12-06: 调试版 v7 — 驱动源码确认 (gc9307_lib.rs + GC9307-1.47init.txt):
 *   1) 屏 172x320 (README 标题, 不是 170)
 *   2) 偏移 dy=34: 有效区在短边方向偏移 34 行 -> 图像Y(0..171) 写 0x2B+34 (34..205)
 *      (v6 直写 0..171 = 内容被切+错位, 是"不清晰"主因)
 *   3) 无转置: 0x2A=图像X(0..319), 0x2B=图像Y+34 (v5/v6 转置写入推翻)
 *   4) init 完全不同: GC9307 = 0xFE/0xEF 页选择 + 0x85~0x8F/0xE8/0xEC/0xED 电源 +
 *      0xF0~0xF3 gamma, MADCTL=0x48, 无 0x21 反显 (颜色不取反, inv() 移除)
 * 2026-12-06: 调试版 v6 — 有效区 172->170 + 转置写入 (v7 推翻)
 * 2026-12-06: 调试版 v5 — 0xC0 转置写入 (v7 推翻)
 * 2026-12-06: v1 ST7735 误写, v2 ST7789 猜, v3 厂商竖屏, v4 厂商横屏
 *
 * 8针接线 (屏侧标注 -> UNO Q 引脚):
 *   SCL(SCK) -> D12   SDA(MOSI) -> D11   CS -> D8   DC -> D7
 *   RES(RST) -> D6    BL -> D9 (背光, HIGH=亮)
 *   GND -> GND     VCC -> ? (此类圆角屏多为 5V 供电! 看屏背面标注, 标5V就接5V口)
 * 软件位灌 SPI (避开 UNO Q core10/13 针脚交叉坑)
 *
 * 行为: 上电 -> 背光闪5次(闪=BL接线OK) -> GC9307 vendor init -> 两行大字 "Digikey 2026 / Home AI Bot"
 *       + 背景色每 2 秒循环
 * 串口 115200 命令 (远程排障):
 *   B = 背光亮   L = 背光灭   X = 重发完整init   N = 颜色循环开/关
 *   F <0-7> = 填色 (0黑 1红 2绿 3蓝 4青 5品红 6黄 7白)
 *   T = 色条测试图案
 *   M <hex> = 改 MADCTL (仅诊断用! v10 按 0x28 标定, 换值会画乱, 乱了发 M 28 恢复; 0x48=竖屏)
 *   O <0-239> = 改短边偏移 dy (默认34, 翻转后内容偏移时微调)
 *   Y = 切软件上下翻转 (默认关)   Q = 切软件左右镜像 (v11 默认开)
 *   单字符命令收到立即执行无需回车; F/M/O 带参数, 无回车 300ms 自动执行
 *   H = 帮助
 */
#include <Arduino.h>

#define TFT_SCK 12
#define TFT_MOSI 11
#define TFT_CS   8
#define TFT_DC   7
#define TFT_RST  6   
#define TFT_BL   9

// v15: 背光最低亮度 (D9=PB8=TIM4_CH3, UNO Q 上支持 PWM, 500Hz)
#define BL_LEVEL 8

#define SCREEN_W 320   // 横屏布局 (MADCTL=0x28): 宽320 x 高172 (GC9307 172x320)
#define SCREEN_H 172

// v13: 字体区固定黑底, 不参与颜色循环; 只有外面"四圈"边框循环变色
#define PANEL_X0 18
#define PANEL_Y0 14
#define PANEL_W  284
#define PANEL_H  144
#define PANEL_BG 0x0000
static uint16_t tft_offset_y = 34;  // 有效区短边偏移: 0x2B = 图像Y + 34 (34..205), O 命令可调

static uint8_t madctl = 0x28;   // v10: 0x28=横屏 (0x20 Landscape + 0x08); 0x48=竖屏; M 命令仅诊断用

static bool flip_y = false;  // 软件上下翻转 (Y 命令切; 0x28 帧默认不翻, 颠倒时发 Y)
static bool flip_x = true;   // 软件左右镜像 (Q 命令切; v11 默认开 = 实机确认的正确朝向)
static bool swap_rb = true;  // v17: 实机 = 反显 + R/B 互换同时存在; 与 inv_color 一起补偿才对
static bool inv_color = true; // 反显补偿 (0x0000 显示白) -> 写像素取反, I 命令可切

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

// v14: 面板红/蓝通道与 RGB565 不符 (实机 0xF800 显示成蓝色) -> 写像素前交换 R/B
//      绿色/白色/黑色不受影响; V 命令可现场切换
static uint16_t swapRB(uint16_t c) {
  return (uint16_t)(((c & 0x001F) << 11) | (c & 0x07E0) | ((c >> 11) & 0x001F));
}

static void tftPixel(uint16_t c) {
  if (swap_rb) c = swapRB(c);
  if (inv_color) c = (uint16_t)~c;   // 反显补偿: 屏实际显示的是取反后的颜色
  tftData2(c);
}

// v7 核心修正 (驱动源码确认, 无转置):
//   0x2A = 图像 X (0..319)
//   0x2B = 图像 Y + 34 (有效区 34..205; 偏移 34 是 v6 之前"不清晰"主因)
// v9: 0x48 帧屏上下颠倒 -> 软件翻转: 图像 Y -> (171-Y)+34 (Y 命令可切)
//     图像 X -> 319-X 左右镜像 (Q 命令可切, 默认关)
//     所有绘制都是纯色 fillRect, 流内顺序无关, 翻转只改窗口坐标即可
static void setWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
  uint16_t ax0 = flip_x ? (uint16_t)(SCREEN_W - 1 - x1) : x0;
  uint16_t ax1 = flip_x ? (uint16_t)(SCREEN_W - 1 - x0) : x1;
  uint16_t ay0 = flip_y ? (uint16_t)(SCREEN_H - 1 - y1 + tft_offset_y) : (uint16_t)(y0 + tft_offset_y);
  uint16_t ay1 = flip_y ? (uint16_t)(SCREEN_H - 1 - y0 + tft_offset_y) : (uint16_t)(y1 + tft_offset_y);
  tftCmd(0x2A);
  tftData2(ax0); tftData2(ax1);                        // col 寄存器 = 图像 X 范围
  tftCmd(0x2B);
  tftData2(ay0); tftData2(ay1);                        // row 寄存器 = (Y或171-Y) + offset
  tftCmd(0x2C);
}

static void fillRect(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h, uint16_t color) {
  setWindow(x0, y0, x0 + w - 1, y0 + h - 1);
  for (uint32_t i = 0; i < (uint32_t)w * h; i++) tftPixel(color);   // 纯色块, 流内顺序无关
}

// v7: GC9307 无 0x21 反显, 颜色直接显示 (v5/v6 的 inv() 取反补偿已移除)

// 5x7 点阵 (每字5字节, 每字节一列, bit7=最上)
// v11: 原表数据是错的 (o 没有上下横, H/m 成了实心竖条, e 只剩横杠…), 换标准 GLCD 字模
static const uint8_t* glyph5x7(char c) {
  switch (c) {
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
    case '2': return (const uint8_t[]){0x42,0x86,0x8A,0x92,0x62};
    case '0': return (const uint8_t[]){0x7C,0x82,0x82,0x82,0x7C};
    case '6': return (const uint8_t[]){0x7C,0x92,0x92,0x92,0x0C};
    case ' ': return (const uint8_t[]){0x00,0x00,0x00,0x00,0x00};
    default:  return (const uint8_t[]){0x00,0x00,0x00,0x00,0x00};
  }
}

static const int GLYPH_W = 5;    // 字模宽
static const int GLYPH_GAP = 1;  // 字间距 1 像素 (5px 紧贴会粘成一团)

static int glyphWidth(int scale, bool bold) { return GLYPH_W * scale + (bold ? 1 : 0); }

// v12: bold = 每个点块横向多画 1 像素, 笔画变粗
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

// v13: 三行文字 — Digikey(红/加粗) / 2026 / Home AI Bot, 全部画在固定黑底上
static void drawText() {
  const char* lines[3] = { "Digikey", "2026", "Home AI Bot" };
  int len[3] = { 7, 4, 11 };
  int y0[3] = { 24, 72, 120 };   // 面板 y14..157, 行高28, 行距48
  int scale = 4;   // 横屏 320 宽, 大字
  for (int i = 0; i < 3; i++) {
    bool bold = (i == 0);                       // 只有 Digikey 加粗
    uint16_t fg = bold ? 0xF800 : 0xFFFF;        // 只有 Digikey 红色, 其余白字
    int w = len[i] * glyphWidth(scale, bold) + (len[i] - 1) * GLYPH_GAP * scale;
    int x = (SCREEN_W - w) / 2;
    putStr(x, y0[i], lines[i], fg, scale, bold);
  }
}

static const uint16_t colors[8] = {
  0x0000, 0xF800, 0x07E0, 0x001F, 0x07FF, 0xF81F, 0xFFE0, 0xFFFF
};

// v7: GC9307 vendor init (GC9307-1.47init.txt 原序)
//   0xFE/0xEF 页选择 + 0x85~0x8F 电源 + 0xE8/0xEC/0xED + gamma 0xF0~0xF3
//   MADCTL=madctl (0x28=横屏 / 0x48=竖屏, 驱动枚举 Portrait=0x40 Landscape=0x20), 无 0x21 反显
static void tftInit() {
  digitalWrite(TFT_RST, LOW);  delay(10);
  digitalWrite(TFT_RST, HIGH); delay(120);
  tftCmd(0xFE);                                // 页选择 (GC9307 扩展寄存器入口)
  tftCmd(0xEF);
  tftCmd(0x36); tftData1(madctl);             // MADCTL = 0x28 横屏 (0x48=竖屏, M 命令可调)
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
  tftCmd(0xBE); tftData1(0x11);               // source bias
  tftCmd(0xCB); tftData1(0x02);
  tftCmd(0xCD); tftData1(0x22);
  tftCmd(0x9B); tftData1(0xFF);
  tftCmd(0x35); tftData1(0x00);
  tftCmd(0x44); tftData1(0x00); tftData1(0x0A);
  tftCmd(0x11); delay(200);                   // SLPOUT
  tftCmd(0x29);                                // Display ON
}

static void drawBars() {
  const uint16_t bar[8] = { 0x0000, 0xF800, 0x07E0, 0x001F, 0x07FF, 0xF81F, 0xFFE0, 0xFFFF };
  for (int i = 0; i < 8; i++) {
    uint16_t y = (uint16_t)(i * SCREEN_H / 8);
    uint16_t h = (i == 7) ? (uint16_t)(SCREEN_H - y) : (uint16_t)(SCREEN_H / 8);
    fillRect(0, y, SCREEN_W, h, bar[i]);
  }
  Serial.println(F("OK 色条已画 (8色)"));
}

// v13: 只画四周"四圈"边框 (不碰中间字体区)
static void drawFrame(uint16_t color) {
  fillRect(0, 0, SCREEN_W, PANEL_Y0, color);                                              // 上边
  fillRect(0, PANEL_Y0 + PANEL_H, SCREEN_W, SCREEN_H - (PANEL_Y0 + PANEL_H), color);      // 下边
  fillRect(0, PANEL_Y0, PANEL_X0, PANEL_H, color);                                        // 左边
  fillRect(PANEL_X0 + PANEL_W, PANEL_Y0, SCREEN_W - (PANEL_X0 + PANEL_W), PANEL_H, color); // 右边
}

static void showScreen(uint16_t bg) {
  drawFrame(bg);
  fillRect(PANEL_X0, PANEL_Y0, PANEL_W, PANEL_H, PANEL_BG);   // 字体区固定黑底
  drawText();
}

static bool autoLoop = true;    // v16: 恢复"四圈"边框颜色循环 (字体区固定黑底不动)
static uint32_t nextColorMs = 0;
static int colorIdx = 0;

static void handleLine(const char* s) {
  char c = s[0];
  if (c == 'B') { analogWrite(TFT_BL, 255); Serial.println(F("OK 背光最亮 (PWM 255)")); }
  else if (c == 'L') { analogWrite(TFT_BL, 0); Serial.println(F("OK 背光灭")); }
  else if (c == 'K') {
    int v = atoi(s + 1);
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    analogWrite(TFT_BL, v);
    Serial.print(F("OK 背光亮度 PWM=")); Serial.println(v);
  }
  else if (c == 'X') { tftInit(); showScreen(0x07E0); Serial.println(F("OK 完整 init 重发 + 重画")); }
  else if (c == 'N') { autoLoop = !autoLoop; Serial.print(F("OK 颜色循环: ")); Serial.println(autoLoop ? F("开") : F("关")); }
  else if (c == 'F') {
    int v = atoi(s + 1);
    if (v < 0) v = 0;
    if (v > 7) v = 7;
    fillRect(0, 0, SCREEN_W, SCREEN_H, colors[v]);
    fillRect(PANEL_X0, PANEL_Y0, PANEL_W, PANEL_H, PANEL_BG);
    drawText();
    Serial.print(F("OK 填色 ")); Serial.print(v);
    Serial.println(F(" (0黑 1红 2绿 3蓝 4青 5品红 6黄 7白)"));
  }
  else if (c == 'T') { drawBars(); }
  else if (c == 'M') {
    int v = (int)strtol(s + 1, 0, 16);
    if (v < 0 || v > 255) { Serial.println(F("M 参数错 (hex 00-FF), 例: M 28")); return; }
    madctl = (uint8_t)v;
    tftInit();
    showScreen(0x07E0);
    Serial.print(F("OK MADCTL=0x"));
    if (madctl < 16) Serial.print('0');
    Serial.print(madctl, HEX);
    Serial.println(F("已重发init+重画 (注意: v11 按 0x28 标定, 换值仅诊断, 乱了发 M 28 恢复; 0x48=竖屏)"));
  }
  else if (c == 'O') {
    int v = atoi(s + 1);
    if (v < 0) v = 0;
    if (v > 239) v = 239;
    tft_offset_y = (uint16_t)v;
    showScreen(0x07E0);
    Serial.print(F("OK 短边偏移 dy=")); Serial.println(v);
  }
  else if (c == 'Y') {
    flip_y = !flip_y;
    showScreen(0x07E0);
    Serial.print(F("OK 软件上下翻转: ")); Serial.println(flip_y ? F("开") : F("关"));
  }
  else if (c == 'Q') {
    flip_x = !flip_x;
    showScreen(0x07E0);
    Serial.print(F("OK 软件左右镜像: ")); Serial.println(flip_x ? F("开") : F("关"));
  }
  else if (c == 'V') {
    swap_rb = !swap_rb;
    showScreen(0x07E0);
    Serial.print(F("OK R/B 交换: ")); Serial.println(swap_rb ? F("开") : F("关"));
  }
  else if (c == 'I') {
    inv_color = !inv_color;
    showScreen(0x07E0);
    Serial.print(F("OK 反显补偿: ")); Serial.println(inv_color ? F("开") : F("关"));
  }
  else if (c == 'H') {
    Serial.println(F("命令: B=最亮 L=灭 K<0-255>=亮度 X=重init N=循环开关 F<0-7>=填色 T=色条 M<hex>=MADCTL诊断 O<0-239>=偏移 Y=上下翻转 Q=左右镜像 V=红蓝交换 I=反显补偿 H=帮助"));
    Serial.println(F("排障: 全黑->B试背光; 残影/错位->X; 内容偏移->O; 竖屏->M 48 横屏->M 28; 颠倒->Y 镜像->Q(默认开); 单字符命令无需回车"));
  }
  else if (c != 0) {
    Serial.print(F("未知命令: ")); Serial.println(s);
  }
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println(F("=== UNO Q + 1.47寸 8针 TFT 调试版 v16 (GC9307 vendor init, 172x320 dy=34 无转置, MADCTL=0x28 横屏, 软件SPI, 反显补偿) ==="));
  Serial.println(F("引脚: SCK=D12 MOSI=D11 CS=D8 DC=D7 RST=D6 BL=D9 (D2-5 留给 MX1508)"));
  spiBegin();
  // 背光闪5次: 闪 = BL 接线 OK, 不闪 = BL/供电问题
  for (int i = 0; i < 5; i++) {
    digitalWrite(TFT_BL, HIGH); delay(250);
    digitalWrite(TFT_BL, LOW);  delay(250);
  }
  Serial.println(F("背光闪5次完毕 (屏应闪5下灰光; 不闪 = BL接线/供电问题)"));
  tftInit();
  Serial.println(F("OK GC9307 vendor init 完成 (0xFE/0xEF 页, 0x85~0x8F 电源, 0xF0~0xF3 gamma, MADCTL=0x28 横屏, 无0x21反显)"));
  digitalWrite(TFT_BL, HIGH);
  showScreen(0x07E0);
  analogWrite(TFT_BL, BL_LEVEL);   // v15: 背光降到最低 (改 BL_LEVEL 调)
  Serial.println(F("OK 背光最低亮度, 字体区黑底 + 三行字 (Digikey 红粗 / 2026 / Home AI Bot 白), 四圈边框循环变色"));
  Serial.println(F("命令: B=最亮 L=灭 K<0-255>=亮度 X=重init N=循环 F<0-7>=填色 T=色条 M<hex>=MADCTL O<0-239>=偏移 Y=上下翻转 Q=左右镜像 V=红蓝交换 I=反显补偿 H=帮助"));
}

// 单字符命令: 收到立即执行 (兼容串口监视器"无行尾"设置, 无需回车)
static bool isQuickCmd(char c) {
  return c == 'B' || c == 'L' || c == 'X' || c == 'N' || c == 'T' || c == 'Y' || c == 'Q' || c == 'V' || c == 'I' || c == 'H';
}

void loop() {
  static char line[16];
  static int lineLen = 0;
  static uint32_t lastRxMs = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        line[lineLen] = 0;
        handleLine(line);
        lineLen = 0;
      }
      lastRxMs = millis();
    } else if (lineLen < 15) {
      line[lineLen++] = c;
      lastRxMs = millis();
      if (lineLen == 1 && isQuickCmd(c)) {   // 单字符命令立即执行, 不等回车
        handleLine(line);
        lineLen = 0;
      }
    }
  }
  // 带参命令 (F/M/O) 没按回车: 300ms 无新字符自动执行
  if (lineLen > 0 && (millis() - lastRxMs) > 300) {
    line[lineLen] = 0;
    handleLine(line);
    lineLen = 0;
  }
  if (autoLoop && millis() >= nextColorMs) {
    drawFrame(colors[colorIdx]);   // v13: 只换边框颜色, 字体区原地不动
    colorIdx = (colorIdx + 1) & 7;
    nextColorMs = millis() + 2000;
  }
}
