/**
 * UNOQ_MX1508.ino — Arduino UNO Q + MX1508 4通道电机驱动板 (坦克模式)
 * UNO Q 为 3.3V 逻辑, IN 实测 3.3V 可驱动 (2026-12-05), 直连无需电平转换
 *
 * 接线 (2026-12-05 轴对接线, 每 IN 带 2 台电机):
 *   UNO Q D2 -> IN1 = 前轴正 (左前+右前 同时前进)
 *   UNO Q D3 -> IN2 = 前轴反 (左前+右前 同时后退)
 *   UNO Q D4 -> IN3 = 后轴正 (左后+右后 同时前进)
 *   UNO Q D5 -> IN4 = 后轴反 (左后+右后 同时后退)
 *   UNO Q +5V -> 5V,  GND -> GND (共地, 电机供电按板子标称)
 *   轴与 IN 对应关系若不对, 用 MAP 命令改 (不用重烧)
 *
 * 串口命令 (每行一条, 115200 8N1, 全部自动停止, 不会一直转):
 *   1 <ms>   前轴正 IN1 (默认500, 例: 1 1000)
 *   2 <ms>   前轴反 IN2
 *   3 <ms>   后轴正 IN3
 *   4 <ms>   后轴反 IN4
 *   F <ms>   前进: IN1+IN3 (前轴正+后轴正, 4轮同向)
 *   B <ms>   后退: IN2+IN4 (前轴反+后轴反, 4轮同向)
 *   L <ms>   左转: IN2+IN3 (前轴反+后轴正, 差速转向; 方向反了换 R)
 *   R <ms>   右转: IN1+IN4 (前轴正+后轴反, 差速转向)
 *   S        立即全部停止
 *   I        状态 (当前组合/剩余时间/引脚映射)
 *   MAP <1-4> <pin0-13>  改轴->引脚映射 (例: MAP 1 3)
 *   H        帮助
 */
#include <Arduino.h>

static uint8_t dirPin[4] = { 2, 3, 4, 5 };            // 轮1/2/3/4 -> D2/D3/D4/D5

static uint8_t  activeMask = 0;  // bit0=IN1 bit1=IN2 bit2=IN3 bit3=IN4, 0=停止
static uint32_t stopAtMs   = 0;

static void allOff() {
  for (int i = 0; i < 4; i++) digitalWrite(dirPin[i], LOW);
  activeMask = 0;
  stopAtMs   = 0;
}

// mask: bit0=IN1(左前正) bit1=IN2(右前正) bit2=IN3(右后反) bit3=IN4(左后反)
static void goMask(uint8_t mask, uint32_t ms) {
  if (ms < 50)    ms = 50;
  if (ms > 60000) ms = 60000;
  for (int i = 0; i < 4; i++) digitalWrite(dirPin[i], (mask >> i) & 1);
  activeMask = mask;
  stopAtMs   = millis() + ms;
}

static void printHelp() {
  Serial.println(F("命令 (每行一条, 全部自动停止, 默认500ms):"));
  Serial.println(F("  1 <ms>   前轴正: IN1 左前+右前 前进"));
  Serial.println(F("  2 <ms>   前轴反: IN2 左前+右前 后退"));
  Serial.println(F("  3 <ms>   后轴正: IN3 左后+右后 前进"));
  Serial.println(F("  4 <ms>   后轴反: IN4 左后+右后 后退"));
  Serial.println(F("  F <ms>   前进: IN1+IN3 (前轴正+后轴正, 4轮同向)"));
  Serial.println(F("  B <ms>   后退: IN2+IN4 (前轴反+后轴反, 4轮同向)"));
  Serial.println(F("  L <ms>   左转: IN2+IN3 (左侧反+右侧正, 侧对接线)"));
  Serial.println(F("  R <ms>   右转: IN1+IN4 (左侧正+右侧反, 侧对接线)"));
  Serial.println(F("  S        立即全部停止"));
  Serial.println(F("  I        状态 (当前组合/剩余时间/映射)"));
  Serial.println(F("  MAP <1-4> <pin0-13>  改轴->引脚映射, 例: MAP 1 3"));
  Serial.println(F("  H        本帮助"));
}

// 命令行校验: 单字母命令 (F/B/L/R/S/I/H) 或 "字母+空格/数字" 或 MAP 开头
// 防回显: 固件输出统一以 "OK/状态/未知" 开头, 不会命中命令格式
static bool isCommand(const char* s, int len) {
  if (len == 0) return false;
  if (len >= 3 && s[0] == 'M' && s[1] == 'A' && s[2] == 'P') return true;
  char c = s[0];
  bool known = (c=='F'||c=='B'||c=='L'||c=='R'||c=='S'||c=='I'||c=='H'||
                c=='1'||c=='2'||c=='3'||c=='4');
  if (!known) return false;
  if (len == 1) return true;
  char c1 = s[1];
  return (c1 == ' ' || c1 == '\t' || (c1 >= '0' && c1 <= '9'));
}

static void handleCommand(const char* line, int len) {
  char cmd = line[0];
  uint32_t v = 0;
  // 解析: 第一个空格后的整数 (可带第二个参数给 MAP)
  const char* p = strchr(line, ' ');
  const char* p2 = 0;
  if (p) {
    v = (uint32_t)atol(p + 1);
    const char* q = strchr(p + 1, ' ');
    if (q) p2 = q + 1;
  }
  uint32_t t = p ? v : 500;
  switch (cmd) {
    case '1': goMask(1, t);
      Serial.print(F("OK 右侧正 IN1 (右前+右后 前进) ")); Serial.print(stopAtMs - millis());
      Serial.println(F("ms 后自动停 (S 提前停)"));
      break;
    case '2': goMask(2, t);
      Serial.print(F("OK 右侧反 IN2 (右前+右后 后退) ")); Serial.print(stopAtMs - millis());
      Serial.println(F("ms 后自动停 (S 提前停)"));
      break;
    case '3': goMask(4, t);
      Serial.print(F("OK 左侧反 IN3 (左前+左后 后退) ")); Serial.print(stopAtMs - millis());
      Serial.println(F("ms 后自动停 (S 提前停)"));
      break;
    case '4': goMask(8, t);
      Serial.print(F("OK 左侧正 IN4 (左前+左后 前进) ")); Serial.print(stopAtMs - millis());
      Serial.println(F("ms 后自动停 (S 提前停)"));
      break;
    case 'F': goMask(9, t);   // IN1+IN4: 右侧正+左侧正 = 4轮前进
      Serial.print(F("OK 前进 (IN1+IN4 右正左正) ")); Serial.print(stopAtMs - millis());
      Serial.println(F("ms 后自动停 (S 提前停)"));
      break;
    case 'B': goMask(6, t);   // IN2+IN3: 右侧反+左侧反 = 4轮后退
      Serial.print(F("OK 后退 (IN2+IN3 右反左反) ")); Serial.print(stopAtMs - millis());
      Serial.println(F("ms 后自动停 (S 提前停)"));
      break;
    case 'L': goMask(5, t);   // IN1+IN3 = 左转 (左右反了, 对调后)
      Serial.print(F("OK 左转 (IN1+IN3) ")); Serial.print(stopAtMs - millis());
      Serial.println(F("ms 后自动停 (S 提前停)"));
      break;
    case 'R': goMask(10, t);  // IN2+IN4 = 右转 (左右反了, 对调后)
      Serial.print(F("OK 右转 (IN2+IN4) ")); Serial.print(stopAtMs - millis());
      Serial.println(F("ms 后自动停 (S 提前停)"));
      break;
    case 'S':
      allOff();
      Serial.println(F("OK 已停止"));
      break;
    case 'I':
      Serial.print(F("状态: "));
      if (activeMask != 0) {
        Serial.print(F("组合=IN"));
        Serial.print(activeMask & 1 ? "1" : "");
        Serial.print(activeMask & 2 ? "+2" : "");
        Serial.print(activeMask & 4 ? "+3" : "");
        Serial.print(activeMask & 8 ? "+4" : "");
        Serial.print(F(" 剩余"));
        Serial.print((int)(stopAtMs - millis() > 0 ? stopAtMs - millis() : 0));
        Serial.println(F("ms"));
      } else {
        Serial.println(F("停止"));
      }
      Serial.print(F("映射: 1=D")); Serial.print(dirPin[0]);
      Serial.print(F(" 2=D")); Serial.print(dirPin[1]);
      Serial.print(F(" 3=D")); Serial.print(dirPin[2]);
      Serial.print(F(" 4=D")); Serial.print(dirPin[3]);
      Serial.println(F(" (MAP 命令可改)"));
      break;
    case 'M': {
      if (!p || !p2) { Serial.println(F("格式: MAP <1-4> <pin0-13>, 例: MAP 1 3")); break; }
      char d = p[1];
      int pin = atoi(p2);
      if (d < '1' || d > '4') { Serial.println(F("轮号必须是 1-4")); break; }
      if (pin < 0 || pin > 13) { Serial.println(F("引脚范围 0-13")); break; }
      int idx = d - '1';
      dirPin[idx] = (uint8_t)pin;
      pinMode(pin, OUTPUT);
      digitalWrite(pin, LOW);
      Serial.print(F("OK MAP 轮")); Serial.print(d);
      Serial.print(F(" -> D")); Serial.println(pin);
      break;
    }
    case 'H':
      printHelp();
      break;
    default: {
      static uint32_t lastSpamMs = 0;
      if (millis() - lastSpamMs >= 2000) {
        lastSpamMs = millis();
        Serial.println(F("未知命令, 发 H 查看帮助"));
      }
      break;
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  for (int i = 0; i < 4; i++) {
    pinMode(dirPin[i], OUTPUT);
    digitalWrite(dirPin[i], LOW);
  }
  Serial.println(F("=== UNO Q + MX1508 (4IN 电机驱动板) 坦克模式 ==="));
  Serial.println(F("接线: D2/D3/D4/D5 -> IN1/IN2/IN3/IN4, 5V/GND 共地"));
  Serial.println(F("电机: IN1=前轴正 IN2=前轴反 IN3=后轴正 IN4=后轴反 (轴对接线)"));
  Serial.println(F("命令: F=前进 B=后退 L=左转 R=右转 (各2 IN同时, 全自动停)"));
  Serial.println(F("      1-4=单轴, S 停止, I 状态, MAP <1-4> <pin> 改映射, H 帮助"));
}

void loop() {
  if (activeMask != 0 && millis() >= stopAtMs) allOff();

  static char line[64];
  static int lineLen = 0;
  static uint32_t lastByteMs = 0;

  while (Serial.available()) {
    char c = (char)Serial.read();
    lastByteMs = millis();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        line[lineLen] = 0;
        if (isCommand(line, lineLen)) handleCommand(line, lineLen);
        lineLen = 0;
      }
    } else if (lineLen < 63) {
      line[lineLen++] = c;
    }
  }
  // 无 \n 兜底: 500ms 无新字节时, 若缓冲区是合法命令则执行 (防终端不发换行)
  if (lineLen > 0 && millis() - lastByteMs >= 500 && isCommand(line, lineLen)) {
    line[lineLen] = 0;
    handleCommand(line, lineLen);
    lineLen = 0;
  }
}
