/*
 * esp32_4g_car.ino  版本号见下面 FW_VER（当前 v12.76：4G + BLE 双链路）
 *
 * 4G 模块跑 MQTT 遥控，ESP32 用 AT 指令指挥模块。
 * 台架命令走 USB 串口，命令表见 setup() 末尾打印。
 *
 * ★ 这一版靠三件事站住脚：
 *   1) 速度闭环：上层只说"每秒走多少米"，底层用编码器实测做 PI，
 *      电池从 12.6V 掉到 10.8V、地毯比瓷砖费劲，车还是按同一个 m/s 走。
 *      算法在 speedLoop() 上方那张图里，先看图再看码。
 *      满速是实测值：左 0.337 / 右 0.305 m/s（h 命令测的），别再按"标称"想。
 *   2) 角度融合：陀螺（没装就用编码器差分）管动态，UWB 每帧只纠偏 25%，
 *      所以既不抖、也不滞后 —— 见 uwbFuse() 上方那段说明。
 *   3) 失效安全：5 秒没心跳、UWB 掉线、编码器接反，都会自己停车并打印原因。
 *
 * 电机与编码器底层（引脚、方向、四倍频解码、5764 tick/圈）
 * 与 project_豆包/firmware/test_motor_encoder_v2.ino 是同一套实现，改那套就两边一起改。
 *
 * ============================ 这个文件怎么读 ============================
 *   文件里的 PART 不是按数字顺序排的（历史原因），用编辑器搜 "PART 几" 最快：
 *   PART 1   参数区          引脚 / 机械 / 加速度 / 周期 / 全局限速 P_vCap
 *   PART 2   电机与速度闭环   输出层 → 斜坡 → PI → 占空比（见上方那张图）
 *   PART 2b  编码器          四倍频解码 + 20ms 测速 + 里程
 *   PART 3   4G / MQTT 连接   连接状态机 + 心跳 + 上报 + 收指令
 *   PART 3b  MQTT 指令解析   mode / cfg / vc / vel / dist 翻译成动作
 *   PART 4   UWB 收帧        按帧头对齐的收帧器
 *   PART 5   跟随控制        uwbFuse 融合 + 距离环 + 转向环
 *   PART 5b  避障安全层      超声波 → 减速 / 后退 / 换向
 *   PART 6   启动与台架      setup + 串口命令
 *   PART 7   主循环          每圈的调用顺序
 *
 * 三条铁律（改代码前先看这三条）：
 *   1. 先量后算：每 20ms 先读编码器，再算占空比。顺序反了闭环就是假的。
 *   2. 单位统一：内核只用 m/s、m、m/s²；归一化 -1~1 只在 MQTT 报文和 a/b/v 命令出现。
 *   3. 连接不管业务、业务不管连接：connFeed() 是唯一的岔路口。
 * =========================================================================
 *
 * 接线
 *   4G:    TXD→GPIO22  RXD→GPIO23  GND→GND  VIN→12V
 *   TB6612: 14→PWMA 27→AIN2 26→AIN1 25→BIN1 33→BIN2 32→PWMB（与 6P 排线棕→蓝一致）
 *           VIN/VM→12V  GND→ESP32 GND（必须共地）
 *   编码器: 右轮 B1A/B1B→GPIO18/19   左轮 B2A/B2B→GPIO35/4（经电平转换）
 *
 * MQTT: 订阅 fcf65430816b/cmd（"l,r"），发布 fcf65430816b/state
 */
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

/* ==================== 调试口 ====================
   v12.43：WiFi 热点（car-debug）+ Telnet:23 无线调试口整体删除。
   原因：AP 常开时 ESP32 发热明显（射频持续发射 + 不开省电），而演示/跟随都用不到它。
   现在日志只走 USB 串口 115200，命令也只从串口敲。
   保留 DBG 这个名字（写成宏而不是对象），下面几百处 DBG.xxx 一行都不用动。
   ========================================================================= */
/* Arduino 的自动函数原型会插到第一个函数之前；先给连接状态枚举一个
   前置声明，避免 csEnter(ConnStep) 的原型排在枚举定义前面。 */
enum ConnStep : uint8_t;

/* v12.62：USB 串口日志同时抄一份到循环队列，供测试台通过 MQTT 看。
   仍然保留 DBG 这个名字，下面的 DBG.xxx 一行都不用改。
   注意：这里只“抄行”，不阻塞、不分配大内存；队列满就丢最旧一行。 */
static const uint8_t LOG_Q_LINES = 64;
static const uint8_t LOG_Q_LEN   = 180;
static char    g_logQ[LOG_Q_LINES][LOG_Q_LEN];
static uint8_t g_logHead = 0;          /* 下一行写到哪 */
static uint8_t g_logTail = 0;          /* 下一行从哪发 */
static uint32_t g_logQuietUntil = 0;   /* 台架 M/C/K 时短暂静默周期日志 */
static uint32_t g_lastVelpLog = 0;     /* 遥控 velp 日志限速：2 行/秒，避免刷爆 test/log */
static uint32_t g_testLogUntil = 0;    /* v12.71：test/log 默认关；测试页每 2s 发 teston 续期 */
static inline bool testUplinkOn() {
  return (int32_t)(millis() - g_testLogUntil) < 0;
}

static inline bool logQuiet() {
  return (int32_t)(millis() - g_logQuietUntil) < 0;
}
static inline void logQueueClear() {
  g_logTail = g_logHead;               /* 丢掉旧刷屏，给 M 的输出腾地方 */
}

static void enqueueSerialLine(const char* s) {
  if (!s || !*s) return;
  uint8_t next = (uint8_t)((g_logHead + 1) % LOG_Q_LINES);
  if (next == g_logTail) g_logTail = (uint8_t)((g_logTail + 1) % LOG_Q_LINES);
  strncpy(g_logQ[g_logHead], s, LOG_Q_LEN - 1);
  g_logQ[g_logHead][LOG_Q_LEN - 1] = '\0';
  g_logHead = next;
}

class TeePrint : public Print {
  char     line[LOG_Q_LEN];
  uint16_t len = 0;
 public:
  size_t write(uint8_t c) override {
    Serial.write(c);
    if (c == '\r') return 1;
    if (c == '\n') {
      line[len] = '\0';
      if (len) enqueueSerialLine(line);
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = (char)c;
    }
    return 1;
  }
  size_t write(const uint8_t* buf, size_t n) override {
    size_t k = 0;
    while (k < n) k += write(buf[k]);
    return k;
  }
  void flush() override { Serial.flush(); }
};
static TeePrint g_dbg;
#define DBG g_dbg

/* ==================== 版本登记（只保留最新两个版本）====================
   规矩：动一次代码 = 版本号 +1 + 这里只保留最新两版 + 同步改 FW_VER
   ------------------------------------------------------------------------
   v12.76 2026-12-13  4G + BLE 双链路手动遥控：
                      ① 新增 BLE Nordic UART（设备名 FollowCart-01），手机可直连；
                      ② link=ble / link=4g 切换手动遥控链路；两条链路都可 stop、调参、切模式，
                        但只有当前链路的 velp/vel/dist 能驱动，避免两边互相抢；
                      ③ BLE 断开会自动切回 4G，并让遥控立即停车；4G 断网不影响 BLE 近程；
                      ④ BLE 每 0.5s 通知 mode/d/a/v/lk，手机端可看状态。
   v12.75 2026-12-13  模糊驾驶（Sugeno）：
                      ① 新增 9 条模糊规则：输入距离误差 ed、方位误差 ea、UWB 数据年龄，
                        连续输出线速度 v 与角速度 w；远且正就给油，近或大偏角就收油；
                      ② 默认开启，fz=0 可退回原 PID；fza 调积极性，fzt 调转向手感；
                      ③ 底层速度环、加减速斜坡、超声避障、急停、3.5m 停车圈全部保留，
                        模糊只改上层意图，安全层永远优先；
                      ④ UWB 越旧越保守：0.4s 内不扣，2s 时最多降 45%。
   ======================================================================== */

#define FW_VER "v12.76 双链路"   // ← 只改这一处；版本号 + 这一版的要点

// 要改的地方
static const char* MQTT_HOST  = "broker.emqx.io";   // 全局节点；本机到 broker-cn 的 1883/8084 当前不可达
static const int   MQTT_PORT  = 1883;
static const char* CLIENT_ID  = "fc-car-01";     // ← 必须唯一
static const char* TOPIC_CMD  = "fcf65430816b/cmd";
static const char* TOPIC_STATE= "fcf65430816b/state";
/* 全量测试 JSON 单独走这个主题；正式 state 不变，控制台不需要改。 */
static const char* TOPIC_TEST = "fcf65430816b/test/state";
/* 测试台台架串口：网页发命令到 test/cmd，固件把 USB 串口日志发到 test/log。 */
static const char* TOPIC_TEST_CMD = "fcf65430816b/test/cmd";
static const char* TOPIC_TEST_LOG = "fcf65430816b/test/log";

/* ==================== 运动参数 ====================
   内核统一用 m/s、m/s²，只有两个地方出现归一化 -1~1：
     · MQTT 报文 "l,r"
     · 台架命令 a / b / v
   换算：归一化 × MAX_SPEED_MPS = m/s（两轮共用一个"名义满速"，直走才不歪）；
         只有前馈那一小步才分左右用 MAX_SPEED_L / MAX_SPEED_R。
   满速别照标称写，用 h 命令实测；h 测完会直接告诉你改成多少。       */
static const float MAX_SPEED_MPS = 0.450f;   /* 速度标定上限：留出余量，不再把车锁在 0.321；实际满速仍看 h 实测 */
static const float MAX_SPEED_L   = 0.337f;   /* 左轮满速：前馈用，和右轮差 10%，分开算才不歪 */
static const float MAX_SPEED_R   = 0.305f;   /* 右轮满速 */

/* 全局限速（m/s）：跟随、遥控、台架、定距、后退 —— 所有模式都受它约束。
   网页"限速"滑块发 vc=<数值> 改它，存在 Flash 里，掉电不丢。 */
static float P_vCap = 0.450f;
/* v12.75 模糊驾驶（Sugeno）：默认开，fz=0 可退回原来的 PID 跟随。
   fza = 整体积极性（0.6~1.4），fzt = 转向手感（0.6~1.4）。
   放在这里是因为 state 遥测在 1900 行左右就要读它，不能等到 PART 5 才声明。 */
static bool  P_fuzzy   = true;
static float P_fzAggr  = 1.00f;
static float P_fzTurn  = 1.00f;
/* 轮距（严格说是"左右驱动轮接地点的中心距"，差速运动学里就是它）。
   ★ 2026-12-08 二次实测 480 mm（第一次估的 390 是错的，原来固件里写的 0.32 更离谱）：
     0.32 只有实际的 2/3，等于差速指令给少了三分之一 ——
       ① 跟随的差速换算 l,r = v ∓ w·L/2 → 同样的角度误差，实际转角只有指令的 67%，
          表现是"偏大了才开始追、追起来肉、大角度绕大圈"；
       ② 里程航向 th = Σ(右-左)/L → 虚高 50%（直走 1 米，th 能读出 1.5 米该有的角度）；
       ③ 没装陀螺时，编码器算的角速度也用它。
     量法：量左右轮【接地印迹中心】的距离（车放地上，看轮胎与地面接触带的中点），
     不要量轮子外缘——外缘会把胎宽算进去，多算一个胎宽。拿不准就看 m 米的距离、
     用下面的陀螺标定法反推真实值（i/u 里能读）。 */
static const float WHEELBASE_M   = 0.48f;    /* 轮距 m：实测 480mm（接地中心距）*/

/* 加速度限幅（m/s²）：速度每秒最多变多少 —— 这是"顺不顺"的第一道闸 */
static const float ACC_UP_MPS2        = 1.40f;   /* 遥控：起步 / 加速 */
static const float ACC_DN_MPS2        = 1.60f;   /* 遥控：减速 */
/* 跟随加速度：v12.56 再提一档，追人跟得上又不至于一冲一冲。 */
static float P_accUpF = 2.00f;                 /* 跟随：v12.71 加速 1.6→2.0 m/s²，起步更跟手 */
static float P_accDnF = 2.00f;                 /* 跟随：减速 m/s² */
#define AV_ACC_MPS2 1.20f                      /* 避障动作专用加速度：后退/转向/急停都要跟手 */

/* 状态上报：控制阶段建议 0，避免和接收抢模块队列；调试时可改 1 */
#define PUB_STATE 1
/* 遥控长按时最怕“上行把 4G 模块塞死”：紧凑 state 2 次/秒就够控制台；
   全量测试 JSON 默认关掉（测试页已经能从紧凑 state 拿到磁力计四项），
   串口日志 5 行/秒封顶。 */
#define PUB_STATE_MS 1000
#define PUB_TEST_STATE 0
#define PUB_TEST_LOG_MS 1000

/* 编码器 */
#define USE_ENCODER 1
/* ===== 机械参数：与 test_motor_encoder_v2.ino 完全一致，全项目唯一来源 =====
   减速比 131:1，编码器 11 线，四倍频 → 4 × 11 × 131 = 5764 tick/轮圈 */
#define GEAR_RATIO        131.0f
#define ENCODER_PPR        11.0f
static const float PULSES_PER_ROUND = 4.0f * ENCODER_PPR * GEAR_RATIO;   // 5764
static const float P_PULSE = PULSES_PER_ROUND;   // 旧名字，保持其余代码不动
static const float WHEEL_R_MM = 42.5f;           // 轮半径 mm
static const float WHEEL_R   = WHEEL_R_MM / 1000.0f;                 // m
static const float MM_PER_TICK = (2.0f * PI * WHEEL_R_MM) / PULSES_PER_ROUND;   // 0.0463 mm
static const uint32_t CTRL_MS = 20;              // 控制周期 ms：测速和速度环同一个节拍
static float g_dsL = 0, g_dsR = 0;               // 本周期位移 m

// 引脚
static const int GSM_RX = 22, GSM_TX = 23;       // 4G TXD→22, RXD→23（板上相邻）
static const long GSM_BAUD = 115200;             // 模块默认波特率（已实测确认）

/* 超声波引脚（前 / 左 / 右 三路，TRIG 全部并到一根线上）
   ECHO 必须用 34/36/39 这类"只输入"脚：没有输出能力，也不会和电机抢资源；
   它们也没有内部上拉，ECHO 直连即可（HC-SR04 输出 5V，严格说要分压）。
   后方不装：原预留在 GPIO0（BOOT 键），一接就影响启动，已连代码一起删掉。 */
static const int SONAR_TRIG = 21;                       // 三路共用
static const int SONAR_ECHO[3] = {34, 36, 39};          // 前=34 左=36 右=39
#define SONAR_N 3        // 实际装了几路：前+左+右 = 3；只装前就改回 1
static const float SONAR_MAX_M = 3.00f;          // 模块量程 3m 全用上（v12.32，原 1.2）

/* UWB 基站：UART2，与 4G 的 UART1 互不干扰 */
static const int  UWB_RX = 17, UWB_TX = 16;   // UWB 的 TX→17, RX→16
static const long UWB_BAUD = 115200;

/* ---- 电机方向（与 test_motor_encoder_v2.ino 同一套写法）----
   每个通道的"正转" = in1 给 HIGH、in2 给 LOW。
   某个轮子转反了，只改下面这个 0/1，别去拔电机线。
   通道对应：A 通道（PWMA/14）= 右轮，B 通道（PWMB/32）= 左轮。 */
#define RIGHT_DIR  0        // A 通道（右轮）
#define LEFT_DIR   0        // B 通道（左轮）

/* 编码器计数方向：只能 +1 / -1，只翻符号。
   判定：轮子朝车头方向滚时计数应增加。
   左轮（35/4）实测为负 → -1；右轮（18/19）为正 → +1。 */
#define ENC_L_SIGN  -1
#define ENC_R_SIGN   1

static const int PIN_PWMA = 14, PIN_AIN1 = 26, PIN_AIN2 = 27;   // A 通道 → 右轮
static const int PIN_PWMB = 32, PIN_BIN1 = 25, PIN_BIN2 = 33;   // B 通道 → 左轮
static const int PIN_LED  = 2;

// PWM：20 kHz 超出人耳，8 位 = 0~255
static const int PWM_FREQ = 20000, PWM_RES = 8, PWM_MAX = 255;
static const int CH_A = 0, CH_B = 1;

HardwareSerial gsm(1);

/* 4G 连接的状态枚举（必须在第一个函数之前声明，
   否则 Arduino 自动生成的函数原型认不出这个类型）*/
enum ConnStep : uint8_t {
  CS_BOOT, CS_ATE0, CS_CPIN, CS_CGATT, CS_PURGE,
  CS_MCONFIG, CS_MIPSTART, CS_MCONNECT, CS_MSGSET, CS_MSUB, CS_MSUB2,
  CS_ONLINE, CS_BACKOFF
};

/* 4G 的连接状态、心跳、上报全部集中在 PART 3（搜索 "PART 3" 跳过去），
   这里只留三个谁都可能用到的标志 */
static bool     g_ready = false;      /* MQTT 已订阅，可以收发 */
static bool     g_mon   = false;      /* 原始字节监听模式（台架 m 命令） */
static uint32_t g_monEnd = 0;
static uint32_t g_monTx = 0;

static float    g_left = 0, g_right = 0;

/* UWB 数据：没接时 uwbOk=0，跟随会回退到"原地等"。
   接到 GPIO16/17 后由 uwbPoll() 填 g_uwbD / g_uwbA。 */
static float    g_uwbD = 0, g_uwbA = 0;
static bool     g_uwbOk = false;
static uint32_t g_uwbLastMs = 0;
static uint32_t g_uwbFrames = 0;

/* ---------------- 角度融合状态（原理见 PART 5 的 uwbFuse）----------------
   车"以为"的角度/距离存在这里，控制只用这两个量，不直接用单帧原始值。 */
static bool     g_fInit    = false;  /* 是否已用第一帧 UWB 初始化 */
static bool     g_followInside = false; /* v12.71：进入停止半径后锁停，超出半径+回差才恢复 */
static float    g_aEst     = 0;      /* 融合后的方位角 °（正=左，负=右）*/
static float    g_dEst     = 0;      /* 融合后的斜距 m */
static float    g_yawF     = 0;      /* 编码器算的横摆角速度（低通后）rad/s */
static bool     g_unstable = false;  /* 野值太多 → 页面提示"信号差" */
static uint32_t g_uwbSeen  = 0;      /* 已经处理到第几帧 */
static uint16_t g_uwbGood  = 0, g_uwbBad = 0;   /* 好帧/野值帧计数 */
/* v12.35 角度融合的三个防护（"拐弯冲过 90°"就是这三个都缺）：
   ① 陀螺符号在线自检：和 UWB 帧间变化对比，连续反向就自动翻符号；
   ② 连续被拒 → 判定"是我们跑飞了"，硬回拉，不再永久锁死在 25° 门限外；
   ③ 残差大时提高纠偏权重。 */
static int8_t   g_gyroSign  = 1;              /* 运行时可变：初值在 setup 里取 MPU_GYRO_SIGN */
static uint8_t  g_signBad   = 0, g_signGood = 0, g_signNeed = 5;
static float    g_lastUwbA  = -999.0f;        /* 上一帧 UWB 角度（符号自检用） */
static float    g_dGyroAcc  = 0;              /* 两帧之间陀螺积分出来的角度变化 ° */
static uint8_t  g_rejRun    = 0;              /* 连续被判野值的帧数（≥4 → 硬回拉） */

/* ---------------- 短时轨迹预测（只多用现有 UWB/陀螺，不加硬件）----------------
   目的：人还在走时，先按最近 0.2~0.5s 的速度把下一步位置往前推，
   距离环/航向环提前动作，避免“等误差出来再追”造成一顿一顿。
   只做 0.3~0.6s 的短预测，不做地图/SLAM；UWB 丢帧或野值多时自动退回当前值。 */
static float    g_tagVd    = 0;      /* 标签自身径向速度 m/s（已扣掉车体运动，正=远离）*/
static float    g_tagVa    = 0;      /* 标签相对方位变化率 °/s（正=向左）*/
static float    g_predD    = 0;      /* 预测距离 m */
static float    g_predA    = 0;      /* 预测方位 ° */
static float    g_predVdRel = 0;     /* 预测用的相对径向速度 m/s（标签速度 - 车体视线速度）*/
static uint8_t  g_predConf = 0;      /* 0~100，预测可信度 */
static float    g_lastTagD = 0;      /* 上一有效帧的融合距离 */
static float    g_lastTagA = 0;      /* 上一有效帧的融合角度 */
static uint32_t g_lastTagMs = 0;     /* 上一有效帧时刻 */
static float    g_tagGyroAcc = 0;    /* 距上一有效帧累计的陀螺转角，算标签自身角速度时扣掉 */

static float    g_sonar[3] = {9, 9, 9};   /* 平滑后的距离 m；无效时=9，判断必须配合 g_sOk */
static bool     g_sOk[3]   = {false, false, false};  /* ★ 有效标志：9.0 不再直接参与避障判断 */
/* 每路自己的 3 格历史 + 自己的写指针（v12.24 修过共用写指针的致命 bug，勿回退）。
   实际实现是 3 格中值（median3），3 格只能容忍 1 个异常；
   若以后要 5 格，必须同时改数组尺寸、median3 和写入/取中值，不能只改注释。 */
static float    g_sHist[3][3] = {{9,9,9},{9,9,9},{9,9,9}};
static bool     g_sInit[3] = {false,false,false};  /* 首帧有效回波预填 3 格，中值不用等满窗 */
static uint8_t  g_hIdx[3]  = {0, 0, 0};
static uint8_t  g_sJump[3] = {0, 0, 0};   /* 大跳变（>0.50m）连续确认计数，2 次才接受 */
static uint32_t g_sLastMs[3] = {0, 0, 0}; /* 每路最近一次"有效"更新的时刻（监控显示数据年龄）*/
static uint32_t g_sUpdMs  = 0;            /* 最近一轮三路采集完成的时刻 */
static uint32_t g_sonarMs = 0;            /* 上一轮触发时刻（周期 70ms）*/

/* v12.37 每路"健康度"计数（开机累计），用来判断某一路到底是坏了还是只是前方开阔：
   echo=有效回波  short=有回波但 <200us（贴脸/串扰）  none=整窗没回波（没接/没供电/朝向不对）
   stuck=触发前 ECHO 就一直高（接反/模块坏） */
static uint32_t g_sEchoN[3]  = {0, 0, 0};
static uint32_t g_sShortN[3] = {0, 0, 0};
static uint32_t g_sNoneN[3]  = {0, 0, 0};
static uint32_t g_sStuckN[3] = {0, 0, 0};
static uint32_t g_sHealthMs  = 0;         /* 上一次健康检查时刻 */
static uint32_t g_sEchoLast[3] = {0, 0, 0};  /* 健康检查用的快照（判断 5s 内有没有涨）*/

/* 三路 ECHO 并行捕获：上升沿记时刻、下降沿算脉宽，中断里只做这两件事。
   34/36/39 是只输入脚，但支持电平变化中断。 */
static volatile uint32_t g_echoRise[3] = {0, 0, 0};
static volatile uint32_t g_echoUs[3]   = {0, 0, 0};
static volatile bool     g_echoDone[3] = {false, false, false};
static bool     g_sonarMon = false;   /* 台架大写 U：每 0.2s 打三路距离 */
static bool     g_avoidOn = true;
static uint32_t g_bootMs  = 0;        /* 上电时刻 */
static bool     g_estop   = false;    /* 急停锁存：必须显式切模式才能解除 */
static bool     g_benchRaw = false;   /* 台架命令：绕开避障与安全层（v12.42 起只剩 o/a/b 与标定用） */
static bool     g_cruise   = false;   /* v12.42 本地巡航：不接网、不接 4G、不要遥控，自己 0.10m/s 前进 + 避障 */
static uint32_t g_lastAvdLog = 0;
static long     g_calC1 = 0, g_calC2 = 0;
static bool     g_calRun = false;

/* 这些状态在 stopNow()/切模式里要最早清掉，所以提前声明；
   定义仍在后面的导航/台架段落。 */
static int      g_seq    = -1;
static bool     g_navOn  = false;
static float    g_navD   = 0;
static uint8_t  g_navEnd = 0;   /* 0=未结束 1=到位 2=避障报警 3=磁力计掉线 4=急停 5=超时 6=取消 */
static void     avReset();

/* ---------------- 磁力计状态（v12.44）----------------
   实现全在 PART 2b（搜索 "磁力计 QMC5883P"），这里提前声明是因为
   定距直行、避障转角这些更早的函数要先用到航向。 */
#define MAG_ADDR_P    0x2C      /* QMC5883P（GY-271 P 版） */
#define MAG_ADDR_L    0x0D      /* QMC5883L，老模块兼容 */
#define MAG_LSB_PER_G 3750.0f   /* ±8G：3750 LSB/G */
#define MAG_R2D       57.29578f

static bool     g_magOk   = false;   /* 在线且配置成功 */
static bool     g_magIsP  = true;
static uint8_t  g_magAddr = MAG_ADDR_P;
static int8_t   g_magSgn  = 0;       /* +1/-1：转成"顺时针增大"；0=待自检 */
static float    g_magHd   = 0;       /* 输出航向 °（已减零偏，顺时针） */
static float    g_magHdRaw = 0;
static float    g_magB    = 0;       /* |B| uT */

/* 避障状态机（g_avState / g_turnDir / g_backOdo / g_yawDeg）定义在 PART 5b 里 */

enum CtrlMode : uint8_t { MODE_STOP, MODE_FOLLOW, MODE_REMOTE, MODE_NAV };
static CtrlMode g_mode = MODE_STOP;

/* v12.76 双链路：默认 4G 远控；BLE 连接后由用户显式 link=ble 接管。
   两条链路都能发 stop / 调参 / 切模式；只有“驱动指令”按当前链路过滤，
   避免 4G 和蓝牙同时开遥控时互相顶。 */
enum CtrlLink : uint8_t { LINK_4G, LINK_BLE };
static CtrlLink g_ctrlLink = LINK_4G;
static volatile bool g_bleConnected = false;

#define BOOT_GUARD_MS 4000            /* 上电后 4 秒内不接受"跟随" */
static bool     g_avFast = false;   // 避障动作中：斜坡改用 AV_ACC_MPS2，不吃跟随的慢加速度
/* 避障的 5 个在线参数（P_avTrig/P_avRel/P_avRev/P_avSide/P_avSteer）与状态机本体
   一起放在 PART 5b 开头 —— 门限只有一套，就近定义，免得两处各写一个数。 */
static float    P_turnR  = 0.22f;   // 最小转弯半径 m（越小转得越急）
static float    P_band   = 0.08f;   // 跟随停车圈 m：|距离误差| 小于它才停
/* 短时轨迹预测：往前看多久、预测角度用多少比例。
   0.45s 对应 UWB 20Hz 的两三帧，既能提前又不会把噪声放大；
   调大更“提前”，调小更稳。可用 MQTT `pred=0.45,0.65` 在线改。 */
static float    P_predT     = 0.45f;
static float    P_predAGain = 0.65f;

/* 角度死区：目标几乎在正前方时不做任何修正。
   没有它，UWB 角度在 0° 附近抖 ±2° 就会让车左右来回拧。 */
#define ANG_DB_DEG   2.5f
#define DEG2RAD      0.0174533f

HardwareSerial uwb(2);
static uint32_t g_lastCmdMs = 0;
/* 遥控无指令看门狗。2.5s 仍会误停：现场日志出现 2501ms 超时，说明两条 velp
   的实际间隔超过 2.5s。放宽到 3.5s，同时控制台降到 5Hz，丢链仍会安全停车。 */
static const uint32_t REMOTE_CMD_TIMEOUT_MS = 5000;
static bool     g_everCmd = false;
static bool     g_debugHold = false;   // 调试后门：开着时不走超时停车
static bool     g_localFollow = false; // 串口大写 F 进的本地跟随：跟随模式常驻，不依赖网页心跳
static bool     g_stopPending = false; // 遥控 0,0 去抖挂起（定义提前，stopNow 要清它）

// ============================ PART 2  电机输出 ============================
static void pwmInit() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_PWMA, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_PWMB, PWM_FREQ, PWM_RES);
#else
  ledcSetup(CH_A, PWM_FREQ, PWM_RES); ledcAttachPin(PIN_PWMA, CH_A);
  ledcSetup(CH_B, PWM_FREQ, PWM_RES); ledcAttachPin(PIN_PWMB, CH_B);
#endif
}
static void pwmWrite(int ch, int pin, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch; ledcWrite(pin, duty);
#else
  (void)pin; ledcWrite(ch, duty);
#endif
}
static bool g_rawMode  = false;   /* 原始占空比直控（台架 'o' 命令用） */
static int  g_rawL = 0, g_rawR = 0;

/* 单通道输出（与 test_motor_encoder_v2.ino 的 setOne 同一套）：
     dirFwd : 该通道"前进"时 in1 的电平（0 或 1）
     duty   : -255 ~ 255，正=前进，负=后退，0=滑行停车
   注意：停车是两脚都低（滑行），不是短接制动。 */
static void outputDuty(int ch, int pin, int in1, int in2, int dirFwd, int duty) {
  duty = constrain(duty, -255, 255);
  if (duty > 0) {
    digitalWrite(in1, dirFwd);
    digitalWrite(in2, 1 - dirFwd);
    pwmWrite(ch, pin, duty);
  } else if (duty < 0) {
    digitalWrite(in1, 1 - dirFwd);
    digitalWrite(in2, dirFwd);
    pwmWrite(ch, pin, -duty);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    pwmWrite(ch, pin, 0);
  }
}

/* 物理通道：A（PWMA）= 右轮，B（PWMB）= 左轮 */
static void setLeft(int duty)  { outputDuty(CH_B, PIN_PWMB, PIN_BIN1, PIN_BIN2, LEFT_DIR,  duty); }
static void setRight(int duty) { outputDuty(CH_A, PIN_PWMA, PIN_AIN1, PIN_AIN2, RIGHT_DIR, duty); }

/* 归一化 -1~1 版本：只在台架标定（z 死区扫描 / h 满速）里用，绕过闭环 */
static void setLeftN(float v)  { setLeft ((int)(constrain(v, -1.0f, 1.0f) * PWM_MAX)); }
static void setRightN(float v) { setRight((int)(constrain(v, -1.0f, 1.0f) * PWM_MAX)); }

static void stopAll() { setLeft(0); setRight(0); }

/* 台架：原始占空比直控 */
static void applyRawLR(int l, int r) {
  setLeft(l);
  setRight(r);
}

static void applyMotors(float l, float r) {
  g_left = l; g_right = r;
  setLeftN(l); setRightN(r);
}

/* 归一化目标（MQTT 与台架命令的入口，兼容老协议）*/
static float g_tgtL = 0, g_tgtR = 0;
/* 斜坡后的归一化输出（只用于打印与上报，真正驱动硬件的是 g_duty[]）*/
static float g_outL = 0, g_outR = 0;

/* 每 20 ms 调一次 */
static void avoidanceApply(float&, float&);

/* ============================================================================
   速度闭环（先看这张图，再看代码）
   ----------------------------------------------------------------------------
    跟随 / 遥控 / 定距 ──► 目标速度 vTgt (m/s)  ──►（全局限速 P_vCap 夹一下）
                              │  ① 斜坡：速度每秒最多变 ACC_UP_MPS2
                              ▼
                   ┌──────────────────────────┐
     编码器实测 ───►│ 前馈  vTgt / 本轮满速      │──► 占空比 u ──► TB6612 ──► 电机
     vNow (m/s)    │        （左 0.337 右 0.305）│                           │
          ▲        │ + KP × 误差               │                           │
          │        │ + KI × ∫误差              │                           │
          │        └──────────────────────────┘                           │
          └──────── 5764 tick/圈，每 20 ms 读一次 ◄────────────────────────┘

   四句话说明白：
     1. 前馈：满速 0.321 m/s（左 0.337 / 右 0.305，h 命令实测）对应占空比 1.0，
        那么要 0.2 m/s 就先给 62% —— 一上来就是"差不多的值"，不用从零慢慢爬。
        左右轮各用各的满速：实测差 10%，共用一个数会让车起步先歪一下。
     2. 比例：还差多少就补多少，差得多补得多。
     3. 积分：总是差那么一点点（电池掉压、地毯、电机个体差异）靠它磨掉。
     4. 起转补偿：实测低于死区根本不转，那要转就至少给到 MIN_DUTY。

   所以"看起来真的是这个速度"不是因为算得准，是因为每一轮都在拿
   编码器的真实读数把偏差收回去 —— 车走得越久，越贴目标值。
   ============================================================================ */

/* ---- 闭环参数（台架 'n' 命令可在线改，不用重烧）---- */
static float KP_SPD   = 2.0f;     /* 比例：误差 0.1 m/s → 多给 0.20 占空比 */
static float KI_SPD   = 5.0f;     /* 积分：磨掉长期小误差 */
static float MIN_DUTY = 0.10f;    /* 起转补偿：z 实测的起转占空比，宁大勿小 */
static const float I_MAX     = 0.45f;   /* 积分限幅，防止憋着不放 */
static const float DUTY_SLEW = 8.0f;    /* 占空比每秒最多变化（8 → 每 20ms 变 0.16）*/
static const float V_STOP    = 0.02f;   /* 低于这个速度算"停稳" m/s */

/* v12.59：百分比基准。100% = 两轮都能达到的实际最高速度（取较慢的右轮）。
   实测后如果满速不是 0.305，只改这一处；页面会从遥测 v100 自动同步。 */
static float g_v100 = 0.305f;

/* ---- 两个轮子的实时状态：k=0 左轮，k=1 右轮 ---- */
static float    g_vTgt[2]     = {0, 0};   /* 目标速度 m/s（斜坡后）*/
static float    g_vNow[2]     = {0, 0};   /* 编码器测出来的速度 m/s */
static float    g_duty[2]     = {0, 0};   /* 输出占空比 -1~1 */
static float    g_iTerm[2]    = {0, 0};   /* 积分累加器 */
static float    g_odoMM[2]    = {0, 0};   /* 单轮累计位移 mm */
static long     g_lastTick[2] = {0, 0};   /* 上一周期的计数（测速用）*/
static uint32_t g_stallT[2]   = {0, 0};   /* 堵转计时起点 */

static void setTarget(float l, float r) {
  g_tgtL = constrain(l, -1.0f, 1.0f);
  g_tgtR = constrain(r, -1.0f, 1.0f);
}

/* 百分比 ↔ 实际 m/s：100% = g_v100（两轮共用的“真实满速”） */
static float pctToMps(float pct) { return constrain(pct, -100.0f, 100.0f) * 0.01f * g_v100; }
static float mpsToPct(float mps) { return (g_v100 > 0.01f) ? mps / g_v100 * 100.0f : 0.0f; }
static void  setTargetPct(float lp, float rp) {
  setTarget(pctToMps(lp) / MAX_SPEED_MPS, pctToMps(rp) / MAX_SPEED_MPS);
}

/* 斜坡：让速度朝目标靠，每秒最多变 acc（m/s²）*/
static float rampTo(float cur, float target, float acc, float dt) {
  float step = acc * dt;
  if (target > cur + step) return cur + step;
  if (target < cur - step) return cur - step;
  return target;
}

/* 差速混合 + 防饱和（v12.39）：
   输入 vN（前进量）wN（转向量），都按 MAX_SPEED_MPS 归一化；
   输出左右轮目标 l/r。
   旧写法直接 vN±wN 再 hard-clamp，只要 vN+wN 超过 1，外侧轮就被顶到 100%、
   内侧轮几乎停 —— 表现就是"避障转完弯，另一侧轮子突然满速"。
   这里改成同步按比例压小：转弯半径不变，只是整体慢一点，绝不出现单轮满速。 */
static void mixLR(float vN, float wN, float& l, float& r) {
  l = vN - wN;
  r = vN + wN;
  float m = fmaxf(fabsf(l), fabsf(r));
  if (m > 1.0f) { float s = 1.0f / m; l *= s; r *= s; }
  l = constrain(l, -1.0f, 1.0f);
  r = constrain(r, -1.0f, 1.0f);
}

/* 单轮速度环：目标 m/s + 实测 m/s → 占空比 -1~1 */static float speedLoop(int k, float vTgt, float dt) {
  float v   = g_vNow[k];
  float err = vTgt - v;

  /* 误差死区 8 mm/s：编码器本身就有 ±0.02 m/s 的量化抖动，
     这点差不当回事，免得占空比被噪声推着一直抖（抖动就是"沙沙"的顿挫感）*/
  if (fabsf(err) < 0.008f) err = 0;

  /* ① 前馈：要多少速度就先给多少占空比，不等误差积累。
        左轮快一点、右轮慢一点，各用各的满速，起步才对称、不走斜 */
  float u = vTgt / (k == 0 ? MAX_SPEED_L : MAX_SPEED_R);

  /* ② 积分：只在"还要走"时累加；停车就清掉，免得攒着以后乱顶 */
  if (fabsf(vTgt) > 0.005f && err != 0.0f) {
    g_iTerm[k] += KI_SPD * err * dt;
    g_iTerm[k]  = constrain(g_iTerm[k], -I_MAX, I_MAX);
  } else if (fabsf(vTgt) <= 0.005f) {
    g_iTerm[k] = 0;
  }

  /* ③ 比例 + 积分 */
  u += KP_SPD * err + g_iTerm[k];

  /* ④ 目标 0 且已经停稳 → 直接断电滑行。
        停稳后还硬给反向会前后点头，所以这里必须先判"停稳"。 */
  if (fabsf(vTgt) <= 0.005f && fabsf(v) < V_STOP) {
    g_iTerm[k] = 0;
    g_stallT[k] = 0;
    return 0;
  }

  /* ⑤ 起转补偿：算出来的值低于死区就补到死区，否则"要它走它不走，积分越憋越大" */
  if (vTgt >  0.005f && u <  MIN_DUTY) u =  MIN_DUTY;
  if (vTgt < -0.005f && u > -MIN_DUTY) u = -MIN_DUTY;

  /* ⑥ 堵转提示：给到 40% 还不动，每 2 秒提醒一次。
        注意这里【不】清积分 —— 如果真实死区比 MIN_DUTY 大，积分正是
        让它"攒够劲转起来"的东西，清掉就永远起不来了。 */
  if (fabsf(u) > 0.40f && fabsf(v) < 0.01f) {
    if (g_stallT[k] == 0) g_stallT[k] = millis();
    else if (millis() - g_stallT[k] > 2000) {
      g_stallT[k] = millis();
      DBG.printf("[!] %s轮 占空比 %.0f%% 仍不动：查 12V 供电 / 是否顶住 / MIN_DUTY 是否太小\n",
                    k == 0 ? "左" : "右", fabsf(u) * 100.0f);
    }
  } else {
    g_stallT[k] = 0;
  }

  /* ⑦ 变化率限幅：不猛给猛收 —— 轮子不顿挫就是因为这一句 */
  float du = DUTY_SLEW * dt;
  if (u > g_duty[k] + du) u = g_duty[k] + du;
  if (u < g_duty[k] - du) u = g_duty[k] - du;

  return constrain(u, -1.0f, 1.0f);
}

/* 闭环状态清零（停车、做完标定后调，防止旧占空比残留）*/
static void loopReset() {
  g_duty[0] = g_duty[1] = 0;
  g_iTerm[0] = g_iTerm[1] = 0;
  g_vTgt[0] = g_vTgt[1] = 0;
  g_outL = g_outR = 0;
  g_stallT[0] = g_stallT[1] = 0;
}

/* ==================== 定距模式：走正好 N 米 ====================
   把"还剩几米"当误差：剩得多就走得快，剩得少就慢下来，到点停。
   左右轮各算各的剩余量 —— 哪个轮子偷懒就自动多给一点，
   所以不用调直线，线是编码器自己修直的。                      */
static bool     g_distMode   = false;
static bool     g_distArrive = false;     /* 已经压到终点，开始滑停 */
static float    g_distRem[2] = {0, 0};    /* 两轮各自还剩多少 m */
static float    g_distVMax   = 0.25f;     /* 这段路的最高速度 m/s */
static float    g_distTotal  = 0;         /* 目标距离 m（打印用）*/
static float    g_odoStart[2]= {0, 0};    /* 出发时的里程 mm */
static float    g_distHd     = 0;         /* v12.44：出发时的磁航向，直行保持用 */
static uint32_t g_distT0     = 0, g_distLimit = 0;

static const float DIST_KP     = 2.0f;    /* 剩 0.1 m → 走 0.2 m/s */
static const float DIST_MIN_V  = 0.045f;  /* 最低速度：压过死区，不然最后几厘米蹭不动 */
static const float DIST_DONE_M = 0.003f;  /* 剩 3 mm 内算到点，松油门滑停 */

static void distStop() {
  float runL = g_odoMM[0] - g_odoStart[0];
  float runR = g_odoMM[1] - g_odoStart[1];
  float avg  = (runL + runR) * 0.5f;
  g_distMode = false;
  g_benchRaw = false;
  g_debugHold = false;
  setTarget(0, 0);
  stopNow();
  DBG.printf("[DIST] 左 %.1f mm   右 %.1f mm   平均 %.1f mm\n", runL, runR, avg);
  DBG.printf("[DIST] 目标 %+.0f mm   误差 %+.1f mm（%.2f%%）\n",
                g_distTotal * 1000.0f, avg - g_distTotal * 1000.0f,
                fabsf(avg - g_distTotal * 1000.0f) / fmaxf(1.0f, fabsf(g_distTotal * 1000.0f)) * 100.0f);
  DBG.println("--------------------------------");
}

static void distStart(float meters, float vmax) {
  if (g_estop) {
    DBG.println("[DIST] 急停锁着，先发 N 解除");
    setTarget(0, 0);
    return;
  }
  stopNow();                /* 先清掉上一段定距/台架/导航的残留目标 */
  g_odoStart[0] = g_odoMM[0];
  g_odoStart[1] = g_odoMM[1];
  g_distRem[0] = g_distRem[1] = meters;
  g_distTotal  = meters;
  g_distVMax   = constrain(fabsf(vmax), 0.05f, 0.50f);
  g_distT0     = millis();
  g_distLimit  = (uint32_t)(fabsf(meters) / g_distVMax * 2500.0f + 3000.0f);   /* 正常用时 ×2.5 + 3s */
  g_distHd     = g_magHd;   /* v12.44：把出发朝向记下来，直行时拿它当基准 */
  g_distMode   = true;
  g_distArrive = false;
  g_benchRaw   = false;     /* v12.42：定距行驶也过避障（以前这里是 true，等于定距全程无视超声波） */
  g_cruise     = false;
  g_debugHold  = true;      /* 不被"超时无指令"打断 */
  loopReset();
  DBG.println();
  DBG.println("===== 定距行驶 =====");
  DBG.printf("  目标 %+.3f m   最高 %.2f m/s   限时 %.1f s\n",
                meters, g_distVMax, g_distLimit / 1000.0f);
  DBG.printf("  起点 左 %.1f mm  右 %.1f mm  → 出发\n", g_odoMM[0], g_odoMM[1]);
  DBG.println("--------------------");
}

/* 每个控制周期算一次：还剩多少 → 该走多快 */
static void distStep() {
  if (g_estop) { g_distMode = false; setTarget(0, 0); return; }
  float sgn = (g_distTotal >= 0) ? 1.0f : -1.0f;

  /* ① 到点：两轮都剩不到 3 mm（或已经冲过头）→ 松油门，让它自己滑停。
        这一步必须在"继续给速度"之前判，否则最后几厘米会在死区边上抖动。 */
  if (!g_distArrive &&
      g_distRem[0] * sgn < DIST_DONE_M && g_distRem[1] * sgn < DIST_DONE_M) {
    g_distArrive = true;
    setTarget(0, 0);
    DBG.println("[DIST] 到点，松油门");
  }
  if (g_distArrive) {
    if ((fabsf(g_vNow[0]) < V_STOP && fabsf(g_vNow[1]) < V_STOP) ||
        millis() - g_distT0 > g_distLimit) distStop();
    return;
  }

  /* ② 还没到：剩得多走得快，剩得少走得慢 */
  float v[2];
  for (int k = 0; k < 2; k++) {
    float rem = g_distRem[k];
    float t = DIST_KP * rem;
    if (t >  g_distVMax) t =  g_distVMax;
    if (t < -g_distVMax) t = -g_distVMax;
    /* 最低速度：低于死区轮子根本不动，宁可慢也不能"盯着目标原地不动" */
    if (fabsf(rem) > 0.004f && fabsf(t) < DIST_MIN_V) t = (rem > 0) ? DIST_MIN_V : -DIST_MIN_V;
    v[k] = t;
  }

  /* v12.44 航向保持：磁力计把"直行"钉在出发朝向上。
     没有它，两轮各算各的只能修"两轮不同步"，修不了"整台车慢慢歪"。
     后退（g_distTotal<0）不套这个：倒车时方向修正要反号，别混进来。 */
  if (g_magOk && g_magSgn != 0 && g_distTotal > 0) {
    float e = magWrap180(g_distHd - g_magHd);
    float w = -1.10f * (e / MAG_R2D);
    w = constrain(w, -0.30f, 0.30f);
    float dw = w * WHEELBASE_M * 0.5f;
    v[0] -= dw;               /* 左轮：w>0 左转 → 左轮慢 */
    v[1] += dw;
  }

  g_tgtL = constrain(v[0] / MAX_SPEED_MPS, -1.0f, 1.0f);
  g_tgtR = constrain(v[1] / MAX_SPEED_MPS, -1.0f, 1.0f);

  if (millis() - g_distT0 > g_distLimit) {
    DBG.println("[DIST] 超时停车（顶住了？电池没电？轮子打滑？）");
    distStop();
  }
}

/* 每 20 ms 一次：上层目标 → 安全层 → 斜坡 → 速度环 → 占空比 */
static void tickMotors(float dt) {
  g_avFast = false;                              /* 每拍复位，避障层自己置位 */
  /* 最后一道硬件闸：只要急停锁着，不管哪个模式/台架残留写了目标，都不输出 PWM。 */
  if (g_estop) {
    setLeft(0); setRight(0);
    g_left = g_right = 0; g_outL = g_outR = 0;
    return;
  }
  if (g_rawMode) { applyRawLR(g_rawL, g_rawR); return; }   /* 台架原始直控 */

  /* ① 定距模式：把"还剩几米"翻译成左右轮的目标速度 */
  if (g_distMode) distStep();

  bool fol = (g_mode == MODE_FOLLOW);

  /* ② 本地巡航（v12.42，台架 N）：不接 4G、不进遥控，也要有"前进意图"，
        否则 vN 恒等于 0，避障每拍都在跑却什么也拦不住 —— 看起来就是"避障没启动"。
        这里只给意图书，遇障照样被下面那一层改成后退/转向。 */
  if (g_cruise) {
    float cn = 0.10f / MAX_SPEED_MPS;
    g_tgtL = cn; g_tgtR = cn;
  }

  /* ② 避障安全层：仍旧在归一化 v/w 上做，跟单位无关。
        v12.28 起只有这一个入口（旧的 avoidStep / keepDistance / applySafetyN
        三层已合并），门限只有一套，状态机只有一个。 */
  {
    float vN = (g_tgtL + g_tgtR) * 0.5f;
    float wN = (g_tgtR - g_tgtL) * 0.5f;
    if (g_benchRaw) {
      /* 台架直驱：原样输出，不做拦截 */
    } else {
      avoidanceApply(vN, wN);
    }
    mixLR(vN, wN, g_tgtL, g_tgtR);
  }

  /* ②.5 限速也要“成比例压”，不能只砍外侧轮：
     否则 100% 直行没事，一转弯外侧轮被 P_vCap 单独削掉，差速就变形了。
     这里把左右目标按同一比例缩到 P_vCap 以内，转弯半径不变。 */
  float maxTgt = fmaxf(fabsf(g_tgtL), fabsf(g_tgtR)) * MAX_SPEED_MPS;
  if (maxTgt > P_vCap && maxTgt > 0.001f) {
    float s = P_vCap / maxTgt;
    g_tgtL *= s;
    g_tgtR *= s;
  }

  /* ③ 归一化 → m/s，做加速度限幅；④ 交给速度环算占空比。
     避障动作（后退/转向/确认停）走专用快斜坡，否则 0.5m/s² 会让每个动作慢半拍 */
  float up = (g_avFast ? AV_ACC_MPS2 : (fol ? P_accUpF : ACC_UP_MPS2)) * dt;
  float dn = (g_avFast ? AV_ACC_MPS2 : (fol ? P_accDnF : ACC_DN_MPS2)) * dt;
  float tv[2] = { g_tgtL * MAX_SPEED_MPS, g_tgtR * MAX_SPEED_MPS };

  /* 全局限速：不管上面哪种模式算出来的目标，最后都在这里被同一把尺子卡住。
     调一个数，跟随/遥控/台架/定距/后退一起生效，不用一处一处改。 */
  tv[0] = constrain(tv[0], -P_vCap, P_vCap);
  tv[1] = constrain(tv[1], -P_vCap, P_vCap);

  for (int k = 0; k < 2; k++) {
    /* 减速（含反号）用 dn，加速用 up */
    bool decel = (fabsf(tv[k]) < fabsf(g_vTgt[k])) && (tv[k] * g_vTgt[k] >= 0.0f);
    g_vTgt[k] = rampTo(g_vTgt[k], tv[k], decel ? dn : up, dt);
    g_duty[k] = speedLoop(k, g_vTgt[k], dt);
  }

  /* ⑤ 反馈自检：两种情况都会让积分一路憋到满速，
     表现出来就是"轮子一直加速、怎么都不停"。发现就停车并说清原因。 */
  static uint16_t noFb[2] = {0, 0}, revFb[2] = {0, 0};
  for (int k = 0; k < 2; k++) {
    /* a) 顶着 95% 占空比，编码器却说没速度：没接 / 线断 / 轮子被顶住 */
    if (fabsf(g_duty[k]) > 0.95f && fabsf(g_vNow[k]) < 0.02f) {
      if (noFb[k] < 999) noFb[k]++;
    } else noFb[k] = 0;

    /* b) 要它往一个方向走，编码器却报反方向：符号接反 → 正反馈 → 越走越快 */
    if (fabsf(g_vTgt[k]) > 0.05f && g_vTgt[k] * g_vNow[k] < -0.01f && fabsf(g_duty[k]) > 0.50f) {
      if (revFb[k] < 999) revFb[k]++;
    } else revFb[k] = 0;

    if (noFb[k] >= 75) {                    /* 1.5 s */
      DBG.printf("[!] %s轮 占空比 %.0f%% 但编码器仍报 %+.3f m/s\n",
                    k == 0 ? "左" : "右", g_duty[k] * 100.0f, g_vNow[k]);
      DBG.println("    → 编码器没接 / 线断 / 轮子被顶住，已停车");
      noFb[k] = 0; stopNow(); return;
    }
    if (revFb[k] >= 90) {                   /* 1.8 s */
      DBG.printf("[!] %s轮 要往 %+.2f m/s 走，编码器却报 %+.3f m/s\n",
                    k == 0 ? "左" : "右", g_vTgt[k], g_vNow[k]);
      DBG.printf("    → 编码器方向反了，已停车。把 ENC_%c_SIGN 从 %+d 改成 %+d 后重烧\n",
                    k == 0 ? 'L' : 'R',
                    k == 0 ? ENC_L_SIGN : ENC_R_SIGN,
                    -(k == 0 ? ENC_L_SIGN : ENC_R_SIGN));
      revFb[k] = 0; stopNow(); return;
    }
  }

  /* ⑤ 落到硬件 */
  setLeft ((int)(g_duty[0] * PWM_MAX));
  setRight((int)(g_duty[1] * PWM_MAX));

  g_outL = g_vTgt[0] / MAX_SPEED_MPS;
  g_outR = g_vTgt[1] / MAX_SPEED_MPS;
  g_left = g_outL; g_right = g_outR;
}

/* 跟随时线速度指令的平滑器（放全局，停车/UWB 掉线时要能清零） */
static float g_vCmd = 0;

/* 紧急停车：不走斜坡，立刻归零。所有会覆盖目标速度的旁路/状态一起清，
   否则 stopNow() 只停一拍，下一拍被定距/序列/导航重新写目标，车会“停不住”。 */
static void stopNow() {
  g_distMode = false;
  g_vCmd = 0;              /* 不清的话，下次起步第一拍会拿上次的旧速度冲一下 */
  g_followInside = false;  /* 重新起步时先按当前距离重新判断是否在停止圈内 */
  g_tgtL = g_tgtR = 0;
  g_left = g_right = 0;
  g_debugHold = false;     /* 台架保持也会被 s/急停/切模式打断 */
  g_stopPending = false;
  g_navOn = false;
  g_navD = 0;
  g_seq = -1;              /* 台架自动序列不能跨过停车继续跑 */
  g_localFollow = false;
  /* v12.42：s 是"全停"，顺手把三个旁路开关全部收回 ——
     以前 g_rawMode 只在"再发一次 o"时才清，一旦忘了退出，tickMotors 第一句就 return，
     避障、限速、速度自检全部失效，表现就是"避障根本没启动"。 */
  g_rawMode  = false;
  g_benchRaw = false;
  g_cruise   = false;
  avReset();               /* 后退/转向/报警状态不能跨停车残留 */
  loopReset();
  stopAll();
}

// ======================= PART 2b  编码器（5764 tick/圈）=======================
#if USE_ENCODER
static const int ENC_R_A = 18, ENC_R_B = 19;   // 右轮 A/B 相
static const int ENC_L_A = 35, ENC_L_B = 4;    // 左轮 A/B 相（35 只能输入）

/* c1 = 右轮计数（18/19），c2 = 左轮计数（35/4） */
static volatile long    g_c1 = 0, g_c2 = 0;
static volatile uint8_t g_q1 = 0, g_q2 = 0;   // 上一次的 (A,B) 状态

/* 四倍频正交解码查表：索引 = prev<<2 | cur，值 ±1 或 0（非法跳变记 0） */
static const int8_t Q_TBL[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

static void IRAM_ATTR isrEnc1() {          /* 右轮，符号 +1 */
  uint8_t s = (uint8_t)((digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B));
  g_c1 += ENC_R_SIGN * Q_TBL[(g_q1 << 2) | s];
  g_q1 = s;
}
static void IRAM_ATTR isrEnc2() {          /* 左轮，符号 -1 */
  uint8_t s = (uint8_t)((digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B));
  g_c2 += ENC_L_SIGN * Q_TBL[(g_q2 << 2) | s];
  g_q2 = s;
}

/* 读计数：中断随时会改，关一下中断再拷出来 */
static void readTicks(long &c1, long &c2) {
  noInterrupts();
  c1 = g_c1; c2 = g_c2;
  interrupts();
}
static void clearTicks() {
  noInterrupts();
  g_c1 = 0; g_c2 = 0;
  interrupts();
}

static float    g_spdL = 0, g_spdR = 0;      /* 上报用：左右轮实测 m/s */
static float    g_odoS = 0, g_odoTh = 0;     /* 里程 m / 航向 rad */
/* 导航位姿（v12.44）：x 东、y 北，单位 m，原点 = 发导航命令那一刻。
   放在这里是因为 publishState 要先用到，导航模块在后面才定义。 */
static float    g_posX = 0, g_posY = 0;

static void encInit() {
  /* 电平转换板输出是推挽，直接 INPUT 即可（35 也只能输入、无上拉） */
  pinMode(ENC_R_A, INPUT); pinMode(ENC_R_B, INPUT);
  pinMode(ENC_L_A, INPUT); pinMode(ENC_L_B, INPUT);
  g_q1 = (uint8_t)((digitalRead(ENC_R_A) << 1) | digitalRead(ENC_R_B));
  g_q2 = (uint8_t)((digitalRead(ENC_L_A) << 1) | digitalRead(ENC_L_B));
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isrEnc1, CHANGE);   /* 四倍频 */
  attachInterrupt(digitalPinToInterrupt(ENC_R_B), isrEnc1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isrEnc2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_L_B), isrEnc2, CHANGE);
  g_lastTick[0] = g_lastTick[1] = 0;
}

/* 测速 + 里程 + 定距扣减，每个控制周期（20ms）调一次
     Δs = Δtick × 0.0463 mm        v = Δs / Δt                     */
static void encSample(float dt) {
  if (dt < 0.002f) return;

  long r, l;
  readTicks(r, l);                              /* c1=右轮，c2=左轮 */
  long d[2] = { l - g_lastTick[0], r - g_lastTick[1] };
  g_lastTick[0] = l;
  g_lastTick[1] = r;

  for (int k = 0; k < 2; k++) {
    float ds = d[k] * MM_PER_TICK / 1000.0f;    /* 本周期位移 m（带符号）*/
    g_odoMM[k] += d[k] * MM_PER_TICK;           /* 累计位移 mm */

    float v = ds / dt;
    g_vNow[k] += 0.5f * (v - g_vNow[k]);        /* 一阶低通，压住量化抖动 */
    if (fabsf(v) < 0.004f && fabsf(g_vNow[k]) < 0.006f) g_vNow[k] = 0;   /* 静止归零，免得积分追噪 */

    if (g_distMode) g_distRem[k] -= ds;         /* 定距：扣掉真走过的 */
  }

  g_dsL = d[0] * MM_PER_TICK / 1000.0f;
  g_dsR = d[1] * MM_PER_TICK / 1000.0f;
  g_spdL = g_vNow[0];
  g_spdR = g_vNow[1];
  g_odoS  += (g_dsL + g_dsR) * 0.5f;
  g_odoTh += (g_dsR - g_dsL) / WHEELBASE_M;
}
#endif

/* ==================== MPU6050 陀螺仪（选装，插上就自动启用）====================
   为什么值得装：编码器算横摆角速度，前提是"轮子不滑、轮径准、轮距准"。
   遇到地毯、打滑、被推、两轮抓地不一致，它就会骗人。
   陀螺仪直接量车体转速，和地面有没有摩擦无关，噪声只有 0.1~0.5 °/s，
   比编码器干净一个数量级 —— 融合里"预测"那一步换成它，角度会更稳。

   接线（4 根线）：
      VCC → 3V3     GND → GND     SDA → GPIO5      SCL → GPIO15
      AD0 → GND（地址 0x68；不接也行，开机自动试 0x68/0x69）
   ★ 安装位置：靠前一点、不在两轮正中间，完全没关系，不用改任何代码。
     理由：刚体上每一点的角速度是同一个值 —— 像转盘，盘心和边缘都是每秒转同样
     多少度，只是边缘的线速度大。我们只用陀螺 Z 轴读"车体每秒转多少度"，
     这个数在车上任何位置都一样。位置只影响加速度（a = ω²·r），而加速度只在
     D 自检里看一眼，不参与控制。
     唯一要注意的是"别装歪"：模块要尽量水平、Z 轴竖直。装歪 θ 度只会带来
     cosθ 的比例误差（歪 6° 才差 0.5%），但车身上下颠时 Y 轴角速度会漏一点到 Z
     （sinθ），所以能用扎带/双面胶贴平就贴平。
   为什么不用 13/12：12 是 strapping 脚（上电被上拉会把 flash 电压选错，直接不进系统），
   13 在你这块板上实测不通，所以 SDA 换到 GPIO5（空闲、上电默认高电平，正好不破坏启动）。
   三个注意：
      ① 上电后 1 秒内车必须静止（这段在做零偏标定），别用手碰；
      ② 硬质双面胶或螺丝贴死在车架上（位置偏前无所谓，见上），软泡棉会让模块跟着晃，等于自己加噪声；
      ③ 不接也不影响，自动回退到编码器。                                    */
#define USE_MPU        1
#define MPU_SDA        5
#define MPU_SCL        15
#define MPU_ADDR       0x68
#define MPU_GYRO_SIGN  1     /* 车左转时角度若变小，把这改成 -1 */

static bool     g_mpuOk    = false;
static float    g_gyroBias = 0;   /* 零偏 rad/s */
static float    g_gyroZ    = 0;   /* 低通后的横摆角速度 rad/s */
static uint32_t g_mpuMs    = 0;
static uint8_t  g_mpuFail  = 0;
static bool     g_gyroMon  = false; /* 台架大写 G：每 200ms 打印陀螺读数 */
static bool     g_encMon   = false; /* 台架大写 E：每 200ms 打印两轮目标/实测/占空比 */
static uint8_t  g_mpuAddr  = MPU_ADDR;  /* 实际地址：AD0 接地 0x68、接 3V3 是 0x69，开机自动试 */

static bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(g_mpuAddr);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
static bool mpuRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(g_mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)g_mpuAddr, (int)n) != (int)n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
/* Z 轴角速度原始值；±500°/s 量程下 65.5 LSB = 1°/s */
static bool mpuGyroZRaw(int16_t* out) {
  uint8_t b[2];
  if (!mpuRead(0x47, b, 2)) return false;
  *out = (int16_t)((b[0] << 8) | b[1]);
  return true;
}

/* 读一组 3 个 int16（加速度 / 陀螺），用于自检打印 */
static bool mpuRead3(uint8_t reg, int16_t* v) {
  uint8_t b[6];
  if (!mpuRead(reg, b, 6)) return false;
  for (int i = 0; i < 3; i++) v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
  return true;
}

/* 陀螺软件低通系数。★ 采样率要按"真的多少 Hz"算，不能按愿望算：
   mpuPoll() 是在 tickAll() 的 20ms 节拍里调的，所以真实采样率是 50Hz，
   不是注释里原来写的 100Hz（那个 10ms 门限永远等不到第二拍）。
   α=0.45 @ 50Hz → 截止 ≈ 4.8Hz，和原来"想给的"带宽一致；写成 0.30 会变成 2.8Hz，
   阻尼就会滞后 —— 和 UWB 那个"以为是 10Hz、实际 20Hz"是同一类错。
   注意这不是 IC 内部那个 44Hz DLPF：内部那级只压电机振动的高频。 */
#define GYRO_LP 0.45f
static void mpuInit() {
  Wire.begin(MPU_SDA, MPU_SCL);
  /* v12.44：从 400k 降到 100k。磁力计通过 MPU 的 XDA/XCL 旁路挂在同一条总线上，
     那两根线要拉到车头（30~50cm），400k 下偶发丢字节；100k 读 6 字节约 0.7ms，
     20ms 的控制节拍完全够，稳优先。 */
  Wire.setClock(100000);
  uint8_t id = 0;
  /* AD0 接 GND 是 0x68、悬空/接 3V3 常见是 0x69，两种都试一遍，少一根线也能用 */
  g_mpuAddr = 0x68;
  if (!mpuRead(0x75, &id, 1)) {
    g_mpuAddr = 0x69;
    if (!mpuRead(0x75, &id, 1)) {
      DBG.println("# MPU6050 未检测到（0x68/0x69 都没应答 → 改用编码器测转速）");
      return;
    }
  }
  if (id != 0x68 && id != 0x70 && id != 0x71 && id != 0x73) {
    DBG.printf("# MPU6050 ID=0x%02X 不认，跳过\n", id); return;
  }
  mpuWrite(0x6B, 0x80); delay(80);   /* 复位 */
  mpuWrite(0x6B, 0x01); delay(50);   /* 唤醒，用陀螺 PLL 做时钟 */
  /* ★ v12.44：打开 I2C 旁路。磁力计接在 XDA/XCL（芯片的辅助 I2C）上，
     不把 INT_PIN_CFG 的 BYPASS_EN 置 1，辅助总线与主总线是断开的，
     0x2C 永远扫不到 —— 这是"磁力计没反应"最常见的原因。 */
  mpuWrite(0x37, 0x02); delay(10);
  mpuWrite(0x1A, 0x03);              /* 内部低通 44Hz：滤电机振动 */
  mpuWrite(0x1B, 0x08);              /* 量程 ±500 °/s */

  /* 零偏标定：静止 1 秒取平均。不做这一步，角度会一直往一边慢慢漂 */
  float sum = 0; int n = 0; int16_t raw;
  for (int i = 0; i < 300; i++) {
    if (mpuGyroZRaw(&raw)) { sum += raw; n++; }
    delay(3);
  }
  if (n < 100) { DBG.println("# MPU6050 读数不稳，跳过"); return; }
  g_gyroBias = (sum / n) / 65.5f * DEG2RAD;
  g_mpuOk = true;
  DBG.printf("# MPU6050 就绪  零偏 %.2f °/s  SDA%d SCL%d  地址 0x%02X\n",
                g_gyroBias / DEG2RAD, MPU_SDA, MPU_SCL, g_mpuAddr);
}

/* ============================================================================
   MPU6050 自检（台架大写 D）：一次把能验证的都打出来
     WHO_AM_I / 配置寄存器 / 温度 / 三轴加速度 / 三轴陀螺 / 静止噪声
   不用接 UWB、不用推车，静止放着看数就行。
   ============================================================================ */
static void mpuDump() {
  DBG.println();
  DBG.println("========== MPU6050 自检 ==========");
  DBG.printf("  总线      SDA=GPIO%d  SCL=GPIO%d  地址 0x%02X\n", MPU_SDA, MPU_SCL, g_mpuAddr);

  uint8_t id = 0;
  if (!mpuRead(0x75, &id, 1)) {
    DBG.println("  WHO_AM_I  读不到 → 线松了 / 供电没了，先解决这个");
    DBG.println("==================================");
    return;
  }
  DBG.printf("  WHO_AM_I  0x%02X%s\n", id,
                (id == 0x68 || id == 0x70 || id == 0x71 || id == 0x73)
                  ? "（MPU6050 或兼容）" : "（不认识：假模块/别的芯片）");

  uint8_t pwr = 0, cfg = 0, gc = 0, ac = 0;
  mpuRead(0x6B, &pwr, 1); mpuRead(0x1A, &cfg, 1);
  mpuRead(0x1B, &gc, 1);  mpuRead(0x1C, &ac, 1);
  DBG.printf("  配置      电源0x%02X 低通0x%02X 陀螺0x%02X 加速0x%02X"
                "（正常：01 / 03 / 08 / 00）\n", pwr, cfg, gc, ac);

  uint8_t tb[2];
  if (mpuRead(0x41, tb, 2)) {
    int16_t tr = (int16_t)((tb[0] << 8) | tb[1]);
    DBG.printf("  温度      %.1f °C（手摸芯片会上升几度）\n", tr / 340.0f + 36.53f);
  }

  int16_t a[3], g[3];
  if (mpuRead3(0x3B, a)) {
    float ax = a[0] / 16384.0f, ay = a[1] / 16384.0f, az = a[2] / 16384.0f;
    DBG.printf("  加速度    X %+6.3f  Y %+6.3f  Z %+6.3f g   模长 %.3f（静止应 0.94~1.06）\n",
                  ax, ay, az, sqrtf(ax * ax + ay * ay + az * az));
  } else DBG.println("  加速度    读取失败");

  if (mpuRead3(0x43, g)) {
    DBG.printf("  角速度    X %+7.2f  Y %+7.2f  Z %+7.2f °/s（静止应 ±0.5 以内）\n",
                  g[0] / 65.5f, g[1] / 65.5f, g[2] / 65.5f);
  } else DBG.println("  角速度    读取失败");

  /* 静止噪声：连读 100 次 Z 轴，看均值和标准差 */
  float s1 = 0, s2 = 0; int n = 0; int16_t z;
  for (int i = 0; i < 100; i++) {
    if (mpuGyroZRaw(&z)) { float w = z / 65.5f; s1 += w; s2 += w * w; n++; }
    delay(2);
  }
  float sd = 0, mean = 0;
  if (n > 10) {
    mean = s1 / n;
    float var = s2 / n - mean * mean;
    sd = sqrtf(var > 0 ? var : 0);
    DBG.printf("  静止噪声  Z 轴连读 %d 次：均值 %+.2f °/s  标准差 %.2f °/s\n", n, mean, sd);
    DBG.printf("  零偏补偿  固件上电时标定值 %+.2f °/s（这次均值 %+.2f）\n",
                  g_gyroBias / DEG2RAD, mean);
  } else DBG.println("  静止噪声  读数失败，没采到样本");

  DBG.printf("  固件状态  %s\n", g_mpuOk ? "已启用（角度预测正在用陀螺）"
                                            : "未启用（看上面启动阶段的提示）");
  if (g_mpuOk) {
    if (sd > 0.60f)      DBG.println("  结论      噪声偏大：查模块是否被电机振动带着抖、供电是否稳");
    else if (fabsf(mean - g_gyroBias / DEG2RAD) > 1.0f)
                         DBG.println("  结论      零偏和上电时差超过 1°/s：上电那 1 秒车别动，重上电再看");
    else                 DBG.println("  结论      正常，可以进下一步（G 看动态读数）");
  }
  DBG.println("==================================");
}

static void mpuPoll() {
  if (!g_mpuOk) return;
  uint32_t now = millis();
  /* 调用点只有 tickAll 的 20ms 节拍 → 这里实际就是 50Hz。
     10ms 门限保留只为"万一以后有人把 mpuPoll 提到更快的循环里"不至于超频。 */
  if (now - g_mpuMs < 10) return;
  g_mpuMs = now;
  int16_t raw;
  if (!mpuGyroZRaw(&raw)) {
    if (++g_mpuFail > 30) { g_mpuOk = false; DBG.println("# MPU6050 掉线 → 回退编码器"); }
    return;
  }
  g_mpuFail = 0;
  float w = (raw / 65.5f) * DEG2RAD - g_gyroBias;
  g_gyroZ += GYRO_LP * (w - g_gyroZ);   /* 一阶低通：50Hz 采样、α=0.45 → 截止约 4.8Hz */
}

/* ============================================================================
   PART 2b  磁力计 QMC5883P（挂在 MPU6050 的 XDA/XCL 辅助 I2C 上）
   ----------------------------------------------------------------------------
   为什么装：UWB 角度会被遮挡、近距离跳变；陀螺积分会慢慢漂。磁力计给的是
   【绝对航向】，当长期基准用 —— 导航、避障转角、直行保持全都靠它。

   接线（4 根，和 MPU 共用一条总线）：
     磁力计 VCC → 3V3   GND → GND   SDA → MPU 的 XDA   SCL → MPU 的 XCL
   注意：磁力计"看不见"是常态故障，原因几乎总是这两条之一 ——
     ① mpuInit 里没开 BYPASS_EN（0x37 的 bit1），辅助总线没接到主总线；
     ② XDA/XCL 插反或虚接。
   ----------------------------------------------------------------------------
   坐标约定（全固件统一）：
     航向 hd：0° = 车头对零偏方向（用户按 K 对准正北时的方向），顺时针为正
     （和手机指南针、地图方位角一致）。内部先算 atan2(My,Mx)，
     再用 g_magSgn 把"左转增大/减小"翻成"顺时针增大"，
     符号不靠人试正负：拿陀螺的角速度方向在线比对，几次一致就锁存。
   ============================================================================ */

/* g_magOk / g_magIsP / g_magAddr / g_magSgn / g_magHd / g_magHdRaw / g_magB
   已在文件前部（避障状态机之前）声明，定距与避障要先用。这里只补磁力计内部用的。 */
static int8_t   g_magSgnVote = 0;
static uint8_t  g_magSgnCnt  = 0;
static float    g_magOff[3] = {0, 0, 0};
static float    g_magScl[3] = {1, 1, 1};
static float    g_magZero  = 0;
static float    g_magThLast = 0;
static uint32_t g_magMs    = 0;
static uint8_t  g_magFail  = 0;
static uint32_t g_magN     = 0;       /* 成功读数帧数 */
static bool     g_magCalOn = false;
static int16_t  g_magMin[3] = {32767, 32767, 32767};
static int16_t  g_magMax[3] = {-32768, -32768, -32768};

static inline float magWrap180(float a) {
  while (a >  180.0f) a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}
static inline float magWrap360(float a) {
  while (a <   0.0f) a += 360.0f;
  while (a >= 360.0f) a -= 360.0f;
  return a;
}

static bool magW(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(g_magAddr);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
static bool magR(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(g_magAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)g_magAddr, (int)n) != (int)n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static void magLoad() {
  Preferences pf; pf.begin("mag", true);
  g_magOff[0] = pf.getFloat("ox", 0);  g_magOff[1] = pf.getFloat("oy", 0);  g_magOff[2] = pf.getFloat("oz", 0);
  g_magScl[0] = pf.getFloat("sx", 1);  g_magScl[1] = pf.getFloat("sy", 1);  g_magScl[2] = pf.getFloat("sz", 1);
  g_magZero   = pf.getFloat("zero", 0);
  int8_t s    = (int8_t)pf.getInt("sgn", 0);
  g_magSgn    = (s == 1 || s == -1) ? s : 0;
  pf.end();
}
static void magSave() {
  Preferences pf; pf.begin("mag", false);
  pf.putFloat("ox", g_magOff[0]); pf.putFloat("oy", g_magOff[1]); pf.putFloat("oz", g_magOff[2]);
  pf.putFloat("sx", g_magScl[0]); pf.putFloat("sy", g_magScl[1]); pf.putFloat("sz", g_magScl[2]);
  pf.putFloat("zero", g_magZero);
  pf.putInt("sgn", (int)g_magSgn);
  pf.end();
}

/* 探测 + 配置。必须在 mpuInit() 之后调（旁路要先打开）。 */
static bool magInit() {
  g_magOk = false;                /* 重新初始化失败时不能沿用上一次的“就绪” */
  if (!g_mpuOk) {
    DBG.println("# 磁力计：MPU6050 没起来 → 旁路打不开，跳过（先修 MPU 那 4 根线）");
    return false;
  }
  uint8_t id = 0;
  g_magAddr = MAG_ADDR_P; g_magIsP = true;
  if (!magR(0x00, &id, 1)) {
    g_magAddr = MAG_ADDR_L; g_magIsP = false;
    if (!magR(0x00, &id, 1)) {
      DBG.println("# 磁力计未检测到（0x2C / 0x0D 都没应答）");
      DBG.println("    查：SDA 是否接 MPU 的 XDA、SCL 是否接 XCL（别接到 AD0/INT）、VCC 是否 3V3");
      DBG.println("    若 XDA/XCL 怎么都不通（少数克隆板没连到芯片），把磁力计并到 MPU 的 SDA/SCL 焊盘");
      return false;
    }
  }

  bool cfgOk = true;
  if (g_magIsP) {
    cfgOk = magW(0x29, 0x06);      /* 轴符号定义（手册规定必须写） */
    cfgOk = cfgOk && magW(0x0B, 0x08);  /* Set/Reset ON，量程 ±8G */
    cfgOk = cfgOk && magW(0x0A, 0xCD);  /* 正常模式，200Hz，OSR 各 8 */
  } else {
    cfgOk = magW(0x0B, 0x01);      /* QMC5883L：Set/Reset 周期 */
    cfgOk = cfgOk && magW(0x09, 0x1D);  /* OSR512 / ±8G / 200Hz / 正常模式 */
  }
  if (!cfgOk) {
    g_magOk = false;
    DBG.printf("# 磁力计 0x%02X 配置写失败（I2C 返回 NACK），不交给导航用\n", g_magAddr);
    return false;
  }
  delay(20);

  uint8_t a = 0;
  const uint8_t want = g_magIsP ? 0xCD : 0x1D;
  if (!magR(g_magIsP ? 0x0A : 0x09, &a, 1)) {
    g_magOk = false;
    DBG.printf("# 磁力计 0x%02X 配置回读失败，不交给导航用\n", g_magAddr);
    return false;
  }
  if (a != want) {
    /* 量程/模式没写进去时航向会错得“看起来正常”，宁可直接判离线 */
    g_magOk = false;
    DBG.printf("# 磁力计 0x%02X 配置回读异常：写 0x%02X，读 0x%02X（期望 0x%02X）\n",
               g_magAddr, want, a, want);
    return false;
  }
  magLoad();
  g_magOk = true;
  g_magFail = 0;
  DBG.printf("# 磁力计 %s 0x%02X 就绪  ID=0x%02X  CTRL=0x%02X  符号=%+d%s\n",
             g_magIsP ? "QMC5883P" : "QMC5883L", g_magAddr, id, a, g_magSgn,
             g_magSgn == 0 ? "（待自检，转一下车就定）" : "");
  return true;
}

/* 按当前姿态记零偏：车头对正北时发 K。
   注意 g_magHdRaw 已经在 magPoll() 里乘过 g_magSgn（见“航向 = 原始角 × 符号”），
   这里不能再乘一次；否则符号为 -1 时 hd 会变成 2×原始角，导航/直行全部偏。 */
static void magZeroNow() {
  if (!g_magOk || g_magSgn == 0) { DBG.println("[磁] 还不能记零偏：磁力计没就绪或符号没定（先转一下车）"); return; }
  g_magZero = magWrap360(g_magHdRaw);
  magSave();
  DBG.printf("[磁] 零偏已记录：原始 %.1f° → 0°（存 Flash，车头现在对的就是北）\n", g_magZero);
}

/* C：转圈标定硬铁/软铁，再发一次结束 */
static void magCalToggle() {
  if (!g_magOk) { DBG.println("[磁] 没检测到磁力计"); return; }
  if (!g_magCalOn) {
    g_magCalOn = true;
    for (int i = 0; i < 3; i++) { g_magMin[i] = 32767; g_magMax[i] = -32768; }
    DBG.println("[磁] 标定开始：把车原地慢慢转 2~3 整圈（人退开 1.5m），完了再发 C");
  } else {
    g_magCalOn = false;
    float rad[3];
    for (int i = 0; i < 3; i++) {
      g_magOff[i] = (g_magMin[i] + g_magMax[i]) / 2.0f;
      rad[i] = (g_magMax[i] - g_magMin[i]) / 2.0f;
    }
    float mean = (rad[0] + rad[1] + rad[2]) / 3.0f;
    if (mean < 50.0f) { DBG.println("[磁] 数据太少（转的圈数不够？）→ 标定作废，重来"); return; }
    for (int i = 0; i < 3; i++) g_magScl[i] = (rad[i] > 1.0f) ? mean / rad[i] : 1.0f;
    g_magZero = 0;                     /* 标定后航向基准变了，零偏要重记 */
    magSave();
    DBG.printf("[磁] 标定完成  偏移 %.1f/%.1f/%.1f LSB（%.1f uT）\n",
               g_magOff[0], g_magOff[1], g_magOff[2],
               sqrtf(g_magOff[0]*g_magOff[0] + g_magOff[1]*g_magOff[1] + g_magOff[2]*g_magOff[2]) / MAG_LSB_PER_G * 100.0f);
    DBG.printf("[磁] 三轴半径 %.0f/%.0f/%.0f，比例 %.3f/%.3f/%.3f\n",
               rad[0], rad[1], rad[2], g_magScl[0], g_magScl[1], g_magScl[2]);
    DBG.println("[磁] 接着把车头对正北，发 K 记零偏");
  }
}

/* 20Hz 读一次：标定累计 → 硬铁软铁 → 航向 → 符号自检 */
static void magPoll() {
  if (!g_magOk) return;
  uint32_t now = millis();
  if (now - g_magMs < 50) return;
  g_magMs = now;

  uint8_t b[6];
  if (!magR(g_magIsP ? 0x01 : 0x00, b, 6)) {
    if (++g_magFail > 20) { g_magOk = false; DBG.println("# 磁力计掉线（>1s 没应答）→ 航向回退陀螺"); }
    return;
  }
  g_magFail = 0;
  g_magN++;

  int16_t r[3];
  r[0] = (int16_t)((b[1] << 8) | b[0]);
  r[1] = (int16_t)((b[3] << 8) | b[2]);
  r[2] = (int16_t)((b[5] << 8) | b[4]);

  if (g_magCalOn) {
    for (int i = 0; i < 3; i++) {
      if (r[i] < g_magMin[i]) g_magMin[i] = r[i];
      if (r[i] > g_magMax[i]) g_magMax[i] = r[i];
    }
  }

  g_magB = sqrtf((float)r[0]*r[0] + (float)r[1]*r[1] + (float)r[2]*r[2]) / MAG_LSB_PER_G * 100.0f;

  float fx = (r[0] - g_magOff[0]) * g_magScl[0];
  float fy = (r[1] - g_magOff[1]) * g_magScl[1];
  float th = atan2f(fy, fx) * MAG_R2D;
  if (th < 0) th += 360.0f;

  /* ---- 符号自检：拿陀螺角速度方向判"顺/逆时针" ----
     约定：左转为正（陀螺正）；指南针式航向左转应该【变小】。
     若 dθ 与陀螺同号，说明这个 atan2 是"左转变大"，要乘 -1。 */
  if (g_magSgn == 0 && g_mpuOk && g_magN > 2) {
    float dth = magWrap180(th - g_magThLast);
    float gyr = g_gyroSign * g_gyroZ * MAG_R2D;      /* °/s，左正 */
    if (fabsf(gyr) > 12.0f && fabsf(dth) > 0.3f) {
      int8_t v = (dth * gyr > 0) ? -1 : +1;
      if (v == g_magSgnVote) {
        if (g_magSgnCnt < 200) g_magSgnCnt++;
      } else {
        g_magSgnVote = v; g_magSgnCnt = 1;
      }
      if (g_magSgnCnt >= 4) {
        g_magSgn = v;
        magSave();
        DBG.printf("[磁] 航向符号自检完成：%+d（左转航向变小 = 指南针式）\n", g_magSgn);
      }
    }
  }
  g_magThLast = th;

  int8_t s = (g_magSgn == 0) ? 1 : g_magSgn;
  g_magHdRaw = magWrap360(s * th);
  g_magHd    = magWrap360(g_magHdRaw - g_magZero);
}

static void magInfo() {
  DBG.println();
  DBG.println("========== 磁力计 ==========");
  if (!g_magOk) {
    DBG.printf("  状态      未就绪（MPU %s）\n", g_mpuOk ? "在线" : "掉线");
    DBG.println("  先查：XDA/XCL 接线、VCC 3V3、mpuInit 的旁路（0x37=0x02）");
    DBG.println("===========================");
    return;
  }
  DBG.printf("  芯片      %s  地址 0x%02X  帧数 %lu\n",
             g_magIsP ? "QMC5883P" : "QMC5883L", g_magAddr, (unsigned long)g_magN);
  DBG.printf("  |B|       %.1f uT（地磁 25~65；转圈时上下差 2 倍说明硬铁没标定）\n", g_magB);
  DBG.printf("  航向      %6.1f°（原始 %6.1f°，零偏 %.1f°）符号 %+d\n",
             g_magHd, g_magHdRaw, g_magZero, g_magSgn);
  DBG.printf("  偏移      %.1f / %.1f / %.1f LSB\n", g_magOff[0], g_magOff[1], g_magOff[2]);
  DBG.printf("  比例      %.3f / %.3f / %.3f\n", g_magScl[0], g_magScl[1], g_magScl[2]);
  DBG.println("  命令      C 转圈标定 | K 车头对正北记零偏 | M 再看一次");
  DBG.println("===========================");
}



/* ============================================================================
   PART 3  4G / MQTT 连接与收发
   ============================================================================

   ① 连上要经过哪几步（顺序不能换）

        上电 ──► 等模块启动 8s
             ──► ATE0              关回显（不回显，串口里才只有"结果"没有"回声"）
             ──► AT+CPIN?          查 SIM 卡，回 READY 才算过
             ──► AT+CGATT?         查 4G 附着，回 +CGATT: 1 才算过
             ──► 【清理旧连接】    ← 每次上电、每次重连都做，见 ②
             ──► AT+MCONFIG        给模块一个客户端名
             ──► AT+MIPSTART       连 broker（建 TCP）
             ──► AT+MCONNECT       发 MQTT CONNECT，等 CONNACK
             ──► AT+MQTTMSGSET=0   关掉"载荷带引号"的模式
             ──► AT+MSUB           订阅指令主题，等 SUBACK
             ──► 在线

   ② 为什么必须"清理旧连接"，以及为什么不该报错

      模块的 MQTT 会话记在它自己内存里，broker 那边也记着。上一次掉电、
      重启、或者客户端没退干净，会话还挂在 broker 上。这时直接 MCONNECT，
      broker 认为"同一客户端 ID 又来了"，模块回 CME ERROR 767 —— 这就是
      以前每次连接都冒错的原因。

      所以固定流程是：先 MDISCONNECT（关 MQTT 会话）、再 MIPCLOSE（关 TCP）、
      再 HTTPTERM（关 HTTP，有就关、没有拉倒），然后才重新连。

      ★ 关键：这三条在"本来就没连接"的时候，模块必然回 ERROR。
        这不是故障。所以清理阶段【盲发、不看回复】，这就是"每次连接不再
        有错误提示"的做法 —— 不是把错误藏起来，是这些回包本来就不算错误。

   ③ 在线之后怎么知道自己还活着

        每 10 秒发一个 "AT"：回 OK 说明模块还在（g_hbMiss 清零）
        连续 3 次没回应       → 认为掉线 → 回到 ②
        状态上报连续 3 次 ERROR → 同样处理（多半是会话已经没了）

   ④ 失败重连的节奏

        3s → 5s → 8s → 10s（封顶）；前两轮各报一行，之后静默，
        连上时再报一行"在线" —— 不刷屏，但也不假装没事。

   ⑤ 一句话总结这部分的写法

        连接只管"链路"，loop 只管"搬运"；每一步只认"成功长什么样"，
        失败只记次数。这样 200 行能覆盖所有异常，而且看得懂。
   ============================================================================ */

static ConnStep g_cs       = CS_BOOT;   /* 当前步骤 */
static uint32_t g_csT      = 0;         /* 本步开始时刻 */
static uint32_t g_csWait   = 0;         /* 本步等多久算超时 */
static uint8_t  g_csTry    = 0;         /* 本步已重发几次 */
static uint8_t  g_csMaxTry = 2;         /* 本步最多发几次 */
static bool     g_csBlind  = false;     /* 盲发：不等回复，到点就走 */
static String   g_csCmd;                /* 本步要发的指令 */
static uint8_t  g_purgeIdx = 0;         /* 清理阶段发到第几条 */
static uint8_t  g_purgeRetry = 0;       /* "清一次再连"用过几次，防止死循环 */

static bool     g_linkUp   = false;     /* 链路在线 */
static uint8_t  g_failRound= 0;         /* 连续失败轮数（决定退避与是否静默） */
static bool     g_quiet    = false;     /* 静默重试中 */
static uint32_t g_restartCount = 0;     /* 重连轮数，i 命令显示 */

static String   g_rxLine;               /* 4G 串口行缓冲 */

/* 心跳与上报 */
static uint32_t g_hbT     = 0;
static uint8_t  g_hbMiss  = 0;
static bool     g_hbAck   = true;   /* 上一条 AT 是否已经回了 OK（发出去时置 false）*/
static uint32_t g_lastPub = 0;
static uint32_t g_lastPubTest = 0;
static uint8_t  g_pubErr  = 0;
static uint8_t  g_pubDbg  = 1;          /* 头几次上报打印原文，之后不打了 */

static void sendAt(const String& cmd) {
  gsm.print(cmd);
  gsm.print("\r\n");
}

/* 当前在哪一步（给 i 命令和调试看）*/
static const char* csName() {
  switch (g_cs) {
    case CS_BOOT:     return "等模块启动";
    case CS_ATE0:     return "ATE0";
    case CS_CPIN:     return "查 SIM";
    case CS_CGATT:    return "查 4G 附着";
    case CS_PURGE:    return "清理旧连接";
    case CS_MCONFIG:  return "MCONFIG";
    case CS_MIPSTART: return "连 broker";
    case CS_MCONNECT: return "MQTT 握手";
    case CS_MSGSET:   return "设上报格式";
    case CS_MSUB:     return "订阅主题";
    case CS_MSUB2:    return "订阅台架命令";
    case CS_ONLINE:   return "在线";
    case CS_BACKOFF:  return "退避等待";
  }
  return "?";
}

/* 进入某一步：准备好"发什么、等多久、最多几次"*/
static void csEnter(ConnStep s) {
  g_cs       = s;
  g_csT      = millis();
  g_csTry    = 0;
  g_csCmd    = "";
  g_csBlind  = false;
  g_csMaxTry = 2;
  g_csWait   = 3000;

  switch (s) {
    case CS_BOOT:
      g_csWait = 8000; g_csBlind = true;
      DBG.println("[4G] 等待模块启动 8 秒（期间电机保持停止）");
      break;

    case CS_ATE0:  g_csCmd = "ATE0";       g_csWait = 2000; g_csMaxTry = 3; break;
    case CS_CPIN:  g_csCmd = "AT+CPIN?";   g_csWait = 2000; g_csMaxTry = 5; break;
    case CS_CGATT: g_csCmd = "AT+CGATT?";  g_csWait = 3000; g_csMaxTry = 8; break;

    case CS_PURGE:                                     /* 盲发，见 ② */
      g_csWait = 1500; g_csBlind = true; g_purgeIdx = 0;
      break;

    case CS_MCONFIG:
      g_csCmd = String("AT+MCONFIG=\"") + CLIENT_ID + "\"";
      g_csWait = 3000;
      break;

    case CS_MIPSTART:
      g_csCmd = String("AT+MIPSTART=\"") + MQTT_HOST + "\"," + String(MQTT_PORT);
      g_csWait = 15000;                                /* 建 TCP 有时候慢，给足 */
      break;

    case CS_MCONNECT: g_csCmd = "AT+MCONNECT=1,120"; g_csWait = 8000; break;
    case CS_MSGSET:   g_csCmd = "AT+MQTTMSGSET=0";   g_csWait = 2000; break;
    case CS_MSUB:
      g_csCmd = String("AT+MSUB=\"") + TOPIC_CMD + "\",0";
      g_csWait = 6000;
      break;

    case CS_MSUB2:
      /* 第二个业务主题：测试台串口命令。订阅失败不阻塞正式控制。 */
      g_csCmd = String("AT+MSUB=\"") + TOPIC_TEST_CMD + "\",0";
      g_csWait = 6000;
      break;

    case CS_ONLINE:
      g_linkUp = true; g_ready = true;
      g_failRound = 0; g_hbMiss = 0; g_pubErr = 0; g_purgeRetry = 0;
      g_hbAck = true;                     /* 刚连上，还没有"未应答"的 AT */
      g_hbT = millis(); g_lastPub = millis();
      if (g_quiet) { g_quiet = false; DBG.println(); }
      DBG.println();
      DBG.printf(">>> MQTT 就绪  %s:%d  订阅 %s + %s  <<<\n\n", MQTT_HOST, MQTT_PORT, TOPIC_CMD, TOPIC_TEST_CMD);
      return;

    case CS_BACKOFF: {
      static const uint16_t w[4] = {3000, 5000, 8000, 10000};
      uint8_t i = (g_failRound > 4) ? 3 : (g_failRound ? g_failRound - 1 : 0);
      g_csWait = w[i]; g_csBlind = true;
      break;
    }
  }

  if (!g_csBlind && g_csCmd.length()) sendAt(g_csCmd);
}

/* 本步再发一次；次数用尽 → 整轮失败，退避后重来 */
static void csRetry(const char* why) {
  if (g_csTry + 1 < g_csMaxTry) {
    g_csTry++;
    g_csT = millis();
    if (g_csCmd.length()) sendAt(g_csCmd);
    return;
  }
  g_linkUp = false; g_ready = false;
  g_restartCount++;
  g_failRound++;
  if (g_failRound <= 2) {
    DBG.printf("[4G] %s → 清理旧连接后重连（第 %u 轮）\n", why, g_failRound);
  } else if (!g_quiet) {
    g_quiet = true;
    DBG.println();
    DBG.println("[4G] 模块暂时连不上，转入静默重试（每 3~10 秒一次，不刷屏）");
    DBG.println("     台架命令照常可用：g / v / z / p / n");
    DBG.println();
  }
  csEnter(CS_BACKOFF);
}

/* 收到一行（非在线状态） */
static void connOnLine(const String& line) {
  bool ok  = (line == "OK");
  bool err = (line == "ERROR") || (line.indexOf("CME ERROR") >= 0);

  /* 清理阶段：模块回什么都不理（没连接时必然 ERROR，那是正常的）*/
  if (g_cs == CS_PURGE) return;

  switch (g_cs) {
    case CS_ATE0:
      if (ok) csEnter(CS_CPIN); else if (err) csRetry("ATE0 无响应");
      break;

    case CS_CPIN:
      if (line.indexOf("READY") >= 0) csEnter(CS_CGATT);
      else if (err) csRetry("SIM 卡未就绪");
      break;

    case CS_CGATT:
      if (line.indexOf("+CGATT: 1") >= 0) csEnter(CS_PURGE);
      else if (err) csRetry("4G 未附着");
      break;

    case CS_MCONFIG:
      if (ok) csEnter(CS_MIPSTART); else if (err) csRetry("MCONFIG 失败");
      break;

    case CS_MIPSTART:
      if (line.indexOf("CONNECT OK") >= 0) csEnter(CS_MCONNECT);
      else if (line.indexOf("ALREADY CONNECT") >= 0) {
        /* 上一次的 TCP 还挂着：先彻底清一次再连，别硬往上叠 */
        if (g_purgeRetry < 2) { g_purgeRetry++; csEnter(CS_PURGE); }
        else csEnter(CS_MCONNECT);                 /* 清不掉就复用 */
      } else if (err) csRetry("MIPSTART 失败");
      break;

    case CS_MCONNECT:
      if (line.indexOf("CONNACK") >= 0) csEnter(CS_MSGSET);
      else if (err) {
        /* 767 之类多半是会话脏了：清一次再连，不要盲目重发 MCONNECT */
        if (g_purgeRetry < 2) { g_purgeRetry++; csEnter(CS_PURGE); }
        else { g_purgeRetry = 0; g_ready = false; csRetry("MCONNECT 被拒"); }
      }
      break;

    case CS_MSGSET:
      if (ok) csEnter(CS_MSUB); else if (err) csRetry("MQTTMSGSET 失败");
      break;

    case CS_MSUB:
      if (line.indexOf("SUBACK") >= 0 || ok) csEnter(CS_MSUB2);
      else if (err) csRetry("MSUB 失败");
      break;

    case CS_MSUB2:
      if (line.indexOf("SUBACK") >= 0 || ok) csEnter(CS_ONLINE);
      else if (err) {
        DBG.println("[TEST] test/cmd 订阅失败：正式控制继续，台架串口不可用");
        csEnter(CS_ONLINE);
      }
      break;

    default:
      break;
  }
}

/* 在线状态下收到的一行 */
static void onlineOnLine(const String& line) {
  if (line == "OK") { g_hbAck = true; g_hbMiss = 0; g_pubErr = 0; return; }
  if (line.startsWith("+MSUB:")) { mqttOnLine(line); return; }
  if (line == "ERROR" || line.indexOf("CME ERROR") >= 0) {
    if (++g_pubErr >= 3) csRetry("状态上报连续失败");
  }
}


/* ============================================================================
   PART 3b  多模定位（GNSS）：经纬度从 4G 模块里取
   ============================================================================

   ① 为什么要"两路都收"
     4G 模块的定位出口有两种，不同厂家/固件不一样：
       · NMEA 直吐：模块 UART 上直接流 "$GNGGA,..." / "$GNRMC,..."
       · AT 查询：发 AT+CGNSINF / AT+CGNSSINFO / AT+CGPSINFO 问一次，回一行
     所以这里两路都解析：先认 NMEA（不占 AT 通道，最省事），
     没有 NMEA 再用 AT 去问；哪条先给出有效经纬度就锁哪条（g_gpsSrc）。

   ② 为什么不猜型号
     这模块的 MQTT 指令是 MCONFIG/MIPSTART/MCONNECT/MPUB（中移 OneMO 那一套），
     GNSS 却可能是 SIM 系的 CGNSSPWR/CGPS 也可能是别的。与其赌一个，
     不如按顺序把三条常见"开定位"命令各发一次（ERROR 就当没这条，不重连），
     再用三条查询命令轮着问 —— 谁回得出来就用谁。
     串口发 L 能看到当前锁的是哪条、原始回行长什么样。

   ③ 不能打断 MQTT
     模块只有一个 AT 通道。查询是有节奏的（1.2s 一条，且 NMEA 新鲜时完全不问），
     并且这几条命令的 OK/ERROR 会被 g_gpsQuiet 吃掉，不计入"上报失败"，
     否则查一次定位就可能凑够 3 次 ERROR 把 MQTT 判死。
   ============================================================================ */

static double   g_gpsLat = 0, g_gpsLon = 0;
static bool     g_gpsFix = false;
static uint8_t  g_gpsSat = 0;
static uint8_t  g_gpsMode = 0;         /* 0=未知 2=2D 3=3D（CGNSSINFO） */
static uint8_t  g_gpsGpsN = 0, g_gpsGloN = 0, g_gpsBdsN = 0;  /* 多模定位各星座星数 */
static uint8_t  g_gpsSrc = 0;          /* 1=NMEA 2=CGNSINF 3=CGPSINFO 4=CGNSSINFO */
static float    g_gpsHdop = 99.0f, g_gpsCog = 0, g_gpsSpd = 0;
static uint32_t g_gpsFixMs = 0;        /* 最近一次有效定位 */
static uint32_t g_gpsNmeaMs = 0;       /* 最近一次收到 NMEA（任何一条） */
static uint32_t g_gpsAtMs = 0;         /* 上一条 GNSS AT 指令时刻 */
static uint8_t  g_gpsPhase = 0;        /* 0..2 发开启命令；3 以后轮询 */
static uint8_t  g_gpsPoll = 0;         /* 轮询指针 */
static uint8_t  g_gpsQuiet = 0;        /* 还要吃掉几条 OK/ERROR */
static char     g_gpsLast[96] = "";    /* 最后一条 GNSS 原始行（L 命令看） */

static int splitCsv(const String& s, String* out, int max) {
  int n = 0, from = 0;
  while (n < max) {
    int c = s.indexOf(',', from);
    if (c < 0) { out[n++] = s.substring(from); break; }
    out[n++] = s.substring(from, c);
    from = c + 1;
  }
  return n;
}

/* "2232.1234" + "N" → 22.535390 */
static double nmeaDeg(const String& v, const String& hemi) {
  if (v.length() < 3) return 0;
  double x = v.toDouble();
  int deg = (int)(x / 100.0);
  double d = deg + (x - deg * 100.0) / 60.0;
  if (hemi == "S" || hemi == "W") d = -d;
  return d;
}

static void gnssSetFix(double la, double lo, int sat, float hdop, float cog, float spd, uint8_t src) {
  if (la > 90.0 || la < -90.0 || lo > 180.0 || lo < -180.0) return;
  if (la == 0.0 && lo == 0.0) return;
  /* 只有 +CGNSSINFO 带分星座星数/2D/3D 模式；别的来源定位时必须清掉旧值，
     否则网页会把上一轮 CGNSSINFO 的 GPS/GLO/BDS 星数当成当前值。 */
  if (src != 4) {
    g_gpsMode = 0;
    g_gpsGpsN = g_gpsGloN = g_gpsBdsN = 0;
  }
  g_gpsLat = la; g_gpsLon = lo;
  g_gpsSat = (uint8_t)constrain(sat, 0, 99);
  g_gpsHdop = hdop;
  /* 255° 是模块“航迹角无效”的常见占位；不夹掉会被网页当成车头方向去转向。 */
  g_gpsCog = (cog >= 0.0f && cog < 360.0f) ? cog : 0.0f;
  g_gpsSpd = (spd >= 0.0f && spd < 100.0f) ? spd : 0.0f;
  g_gpsSrc = src;
  g_gpsFix = true;
  g_gpsFixMs = millis();
}

/* 明确“这一帧没有定位”时一起清旧航迹角/地速；只清 fix 会留下旧方向，
   网页在磁力计掉线时会拿它当车头，转向就是错的。 */
static void gnssNoFix() {
  g_gpsFix = false;
  g_gpsCog = 0;
  g_gpsSpd = 0;
  g_gpsMode = 0;
  g_gpsGpsN = g_gpsGloN = g_gpsBdsN = 0;
}

/* 认一行。返回 true = 这行是定位数据，别再去当 MQTT 回包处理 */
static bool gnssFeedLine(const String& line) {
  if (line.length() < 6) return false;

  /* ---- NMEA（模块直吐） ---- */
  if (line[0] == '$' && (line.startsWith("$GNGGA") || line.startsWith("$GPGGA") ||
                         line.startsWith("$GNRMC") || line.startsWith("$GPRMC")  ||
                         line.startsWith("$GNGBS") || line.startsWith("$GBGGA"))) {
    g_gpsNmeaMs = millis();
    snprintf(g_gpsLast, sizeof(g_gpsLast), "%s", line.c_str());
    /* 这里不做 NMEA checksum 校验：模块直吐的 GGA/RMC 即使 checksum 缺失也照解，
       真正的定位有效性由 GGA 的 fix quality / RMC 的 A 状态判断。 */
    String t[20];
    int n = splitCsv(line, t, 20);
    if (line.indexOf("GGA") >= 0 && n >= 9) {
      int fix = t[6].toInt();
      if (fix >= 1) {
        gnssSetFix(nmeaDeg(t[2], t[3]), nmeaDeg(t[4], t[5]),
                   t[7].toInt(), t[8].toFloat(), g_gpsCog, g_gpsSpd, 1);
      } else {
        gnssNoFix();
      }
    } else if (line.indexOf("RMC") >= 0 && n >= 9) {
      if (t[2] == "A") {
        gnssSetFix(nmeaDeg(t[3], t[4]), nmeaDeg(t[5], t[6]),
                   g_gpsSat, g_gpsHdop, t[8].toFloat(), t[7].toFloat() * 0.514444f, 1);
      }
    }
    return true;
  }

  /* ---- AT 查询回来的行 ---- */
  if (line.startsWith("+CGNSINF:") || line.startsWith("+CGPSINFO:") || line.startsWith("+CGNSSINFO:")) {
    snprintf(g_gpsLast, sizeof(g_gpsLast), "%s", line.c_str());
    int c = line.indexOf(':');
    String body = line.substring(c + 1);
    String t[24];
    int n = splitCsv(body, t, 24);

    if (line.startsWith("+CGNSINF") && n >= 16) {
      /* 0 运行 1 定位 2 时间 3 纬度 4 经度 5 海拔 6 地速(km/h) 7 航迹角 8 模式 ...
         10 HDOP ... 15 已用卫星 */
      if (t[1].toInt() >= 1) {
        gnssSetFix(t[3].toFloat(), t[4].toFloat(), t[15].toInt(),
                   t[10].toFloat(), t[7].toFloat(), t[6].toFloat() / 3.6f, 2);
        /* +CGNSINF 的第 8 列也是 2D/3D 模式；放在 gnssSetFix 后面，
           避免被“非 CGNSSINFO 来源清零”的逻辑抹掉。 */
        g_gpsMode = (uint8_t)constrain(t[8].toInt(), 0, 3);
      } else {
        gnssNoFix();
      }
    } else if (line.startsWith("+CGNSSINFO") && n >= 16) {
      /* 0 模式(2=2D,3=3D) 1 GPS星 2 GLONASS星 3 北斗星（少数固件这里是占位）
         4 纬度 5 N/S 6 经度 7 E/W 8 日期 9 UTC 10 海拔 11 地速(knots) 12 航迹角
         13 PDOP 14 HDOP 15 VDOP */
      if (t[0].toInt() >= 2 && t[4].length() > 3 && t[6].length() > 3) {
        int sat = t[1].toInt() + t[2].toInt() + t[3].toInt();
        g_gpsMode = (uint8_t)t[0].toInt();
        g_gpsGpsN = (uint8_t)constrain(t[1].toInt(), 0, 99);
        g_gpsGloN = (uint8_t)constrain(t[2].toInt(), 0, 99);
        g_gpsBdsN = (uint8_t)constrain(t[3].toInt(), 0, 99);
        gnssSetFix(nmeaDeg(t[4], t[5]), nmeaDeg(t[6], t[7]),
                   sat, t[14].toFloat(), t[12].toFloat(),
                   t[11].toFloat() * 0.514444f, 4);
      } else {
        gnssNoFix();
      }
    } else if (line.startsWith("+CGPSINFO") && n >= 9) {
      /* 0 纬度 1 N/S 2 经度 3 E/W 4 日期 5 UTC 6 海拔 7 地速(knots) 8 航迹角 */
      if (t[0].length() > 3) {
        gnssSetFix(nmeaDeg(t[0], t[1]), nmeaDeg(t[2], t[3]),
                   g_gpsSat, g_gpsHdop, t[8].toFloat(),
                   t[7].toFloat() * 0.514444f, 3);
      } else {
        gnssNoFix();
      }
    }
    return true;
  }
  return false;
}

/* 定位老化：8 秒没有新解就算丢（车开进楼里/天线被挡） */
static void gnssAge() {
  if (g_gpsFix && millis() - g_gpsFixMs > 8000) gnssNoFix();
}

/* 节拍：联网后才发 AT（联网前 AT 通道要留给连接流程） */
static void gnssTick() {
  gnssAge();
  /* v12.70：遥控行驶中不轮询 GNSS。GNSS 查询和 MQTT 共用 4G 模块的 AT 通道，
     每 1.2s 一条会插在 MQTT 收发中间；停车/台架时照常查。 */
  if (g_mode == MODE_REMOTE &&
      (fabsf(g_tgtL) > 0.005f || fabsf(g_tgtR) > 0.005f)) return;
  if (g_cs != CS_ONLINE) return;
  uint32_t now = millis();
  if (now - g_gpsAtMs < 1200) return;
  g_gpsAtMs = now;

  if (g_gpsPhase < 3) {                    /* 开定位：三条常见命令各试一次 */
    const char* en = (g_gpsPhase == 0) ? "AT+CGNSSPWR=1"
                   : (g_gpsPhase == 1) ? "AT+CGNSPWR=1" : "AT+CGPS=1";
    g_gpsPhase++;
    g_gpsQuiet = 1;
    if (g_pubDbg > 0 || g_gpsPhase == 1) DBG.printf("[GPS] 试开定位 %s\n", en);
    sendAt(en);
    return;
  }
  /* NMEA 还在流就别问，省 AT 通道 */
  if (g_gpsNmeaMs && now - g_gpsNmeaMs < 3000) return;
  const char* q = (g_gpsPoll == 0) ? "AT+CGNSINF"
                : (g_gpsPoll == 1) ? "AT+CGNSSINFO" : "AT+CGPSINFO";
  g_gpsPoll = (uint8_t)((g_gpsPoll + 1) % 3);
  g_gpsQuiet = 2;                          /* 数据行 + OK 两条 */
  sendAt(q);
}

static const char* gnssSrcName() {
  switch (g_gpsSrc) {
    case 1: return "NMEA";
    case 2: return "+CGNSINF";
    case 3: return "+CGPSINFO";
    case 4: return "+CGNSSINFO";
    default: return "无";
  }
}

static void gnssInfo() {
  gnssAge();
  DBG.println("=========== GNSS（4G 模块多模定位） ===========");
  DBG.printf("  状态      %s   来源 %s   卫星 %u  HDOP %.1f\n",
             g_gpsFix ? "已定位" : "未定位", gnssSrcName(), g_gpsSat, g_gpsHdop);
  if (g_gpsFix || g_gpsLat != 0 || g_gpsLon != 0) {
    DBG.printf("  经纬度    %.6f, %.6f   （WGS-84，网页会自动转 GCJ-02）\n", g_gpsLat, g_gpsLon);
    DBG.printf("  地速/航迹 %.2f m/s  %.0f°   距今 %lus\n",
               g_gpsSpd, g_gpsCog, (unsigned long)((millis() - g_gpsFixMs) / 1000));
  }
  DBG.printf("  NMEA      %s（%lus 前）\n",
             g_gpsNmeaMs ? "有" : "没有",
             g_gpsNmeaMs ? (unsigned long)((millis() - g_gpsNmeaMs) / 1000) : 0UL);
  DBG.printf("  最后一行  %s\n", g_gpsLast[0] ? g_gpsLast : "（还没收到过）");
  DBG.println("  命令      L 再看一次 | 天线要朝上、放窗外，室内大概率定不上");
  DBG.println("==============================================");
}

/* 每 350ms 上报一次状态（不在线就不发） */
static const char* modeName() {
  switch (g_mode) {
    case MODE_FOLLOW: return "follow";
    case MODE_REMOTE: return "remote";
    case MODE_NAV:    return "nav";
    default:          return "stop";
  }
}
static const char* modeNameCN() {
  switch (g_mode) {
    case MODE_FOLLOW: return "跟随";
    case MODE_REMOTE: return "遥控";
    case MODE_NAV:    return "导航";
    default:          return "停";
  }
}

/* 避障状态枚举定义在 PART 2c，publishState 在它前面；用一个访问器避免提前引用。 */
static uint8_t avStateCode();

/* JSON 里的双引号必须先转成 AT 字符串的 \"，否则 AT+MPUB 会把 JSON 字段拆断。 */
static String atEscapeQuotes(const char* s) {
  String out;
  out.reserve(strlen(s) + 48);
  for (const char* p = s; *p; ++p) {
    if (*p == '"') out += "\\\"";
    else            out += *p;
  }
  return out;
}

static void publishState(uint32_t now) {
#if !PUB_STATE
  (void)now;
  return;
#endif
  if (!g_ready || now - g_lastPub < PUB_STATE_MS) return;
  g_lastPub = now;

  char msg[740];      /* v12.76 增加链路状态 */
  float cmdL = constrain(g_tgtL * MAX_SPEED_MPS, -P_vCap, P_vCap);
  float cmdR = constrain(g_tgtR * MAX_SPEED_MPS, -P_vCap, P_vCap);
  int  sk   = (g_sOk[0] ? 1 : 0) | (g_sOk[1] ? 2 : 0) | (g_sOk[2] ? 4 : 0);
  snprintf(msg, sizeof(msg),
           "mode=%s,l=%.2f,r=%.2f,uwb=%d,d=%.2f,a=%.1f,vl=%.2f,vr=%.2f,od=%.2f,th=%.1f,ul=%.2f,ur=%.2f,vm=%.3f,"
           "hd=%.1f,mg=%d,mb=%.1f,mr=%.1f,mz=%.1f,ms=%d,nx=%.2f,ny=%.2f,nd=%.2f,"
           "la=%.6f,lo=%.6f,fx=%d,sat=%d,fwn=1276,av=%d,ne=%d,cog=%.0f,spd=%.2f,"
           "mok=%d,gz=%.3f,gb=%.3f,vtl=%.3f,vtr=%.3f,s0=%.2f,s1=%.2f,s2=%.2f,sk=%d,v100=%.3f,"
           "pd=%.2f,pa=%.1f,pv=%u,fz=%d,fza=%.2f,fzt=%.2f,lk=%d,bc=%d",
           modeName(),
           g_left, g_right, g_uwbOk ? 1 : 0,
           g_fInit ? g_dEst : g_uwbD,        /* 上报融合值：车"以为"的距离 */
           g_fInit ? g_aEst : g_uwbA,        /* 上报融合值：车"以为"的角度 */
           g_spdL, g_spdR,
           g_odoS, g_odoTh * 57.2958f, g_duty[0], g_duty[1], P_vCap,
           g_magHd, (g_magOk && g_magSgn != 0) ? 1 : 0,
           g_magB, g_magHdRaw, g_magZero, (int)g_magSgn,
           g_posX, g_posY, g_navD,
           g_gpsLat, g_gpsLon, g_gpsFix ? 1 : 0, (int)g_gpsSat,
           (int)avStateCode(), (int)g_navEnd, g_gpsCog, g_gpsSpd,
           g_mpuOk ? 1 : 0, g_gyroZ, g_gyroBias,
           cmdL, cmdR, g_sonar[0], g_sonar[1], g_sonar[2], sk, g_v100,
           g_fInit ? g_predD : g_uwbD, g_fInit ? g_predA : g_uwbA, (unsigned)g_predConf,
           P_fuzzy ? 1 : 0, P_fzAggr, P_fzTurn,
           (int)g_ctrlLink, g_bleConnected ? 1 : 0);
  String c = String("AT+MPUB=\"") + TOPIC_STATE + "\",0,0,\"" + atEscapeQuotes(msg) + "\"";
  if (g_pubDbg > 0) { g_pubDbg--; DBG.printf("[PUB] %s\n", c.c_str()); }
  sendAt(c);
  digitalWrite(PIN_LED, !digitalRead(PIN_LED));
}

/* 全量测试遥测：和正式紧凑 state 同时发，测试页用。
   正式控制台继续读 /state，不受影响。 */
static void publishTestState(uint32_t now) {
#if !PUB_TEST_STATE
  (void)now;
  return;                 /* 默认关：全量 JSON 太长，长按遥控时会把 4G 上行塞爆 */
#endif
  if (!g_ready || now - g_lastPubTest < 500) return;
  g_lastPubTest = now;

  char msg[1200];
  snprintf(msg, sizeof(msg),
           "{\"t\":%lu,\"up\":%lu,\"fw\":\"%s\",\"mode\":\"%s\",\"cs\":%d,"
           "\"s\":[%.2f,%.2f,%.2f],\"ok\":[%d,%d,%d],\"sa\":%lu,"
           "\"mpu\":{\"ok\":%d,\"gz\":%.3f,\"bias\":%.3f},"
           "\"mag\":{\"ok\":%d,\"hd\":%.1f,\"raw\":%.1f,\"b\":%.1f,\"sgn\":%d,\"zero\":%.1f},"
           "\"enc\":{\"l\":%.3f,\"r\":%.3f,\"tl\":%.3f,\"tr\":%.3f,\"d\":[%.2f,%.2f],"
           "\"odo\":[%.1f,%.1f],\"s\":%.2f},"
           "\"uwb\":{\"ok\":%d,\"d\":%.2f,\"a\":%.1f,\"f\":%lu,\"g\":%u,\"b\":%u,"
           "\"age\":%lu,\"fd\":%.2f,\"fa\":%.1f,\"pd\":%.2f,\"pa\":%.1f,\"pv\":%u},"
           "\"gnss\":{\"fix\":%d,\"src\":%d,\"mode\":%d,\"sat\":%d,\"gps\":%d,\"glo\":%d,\"bds\":%d,"
           "\"hdop\":%.1f,\"la\":%.6f,\"lo\":%.6f,\"cog\":%.1f,\"spd\":%.2f,\"age\":%lu},"
           "\"nav\":{\"d\":%.2f,\"ne\":%d},\"fz\":{\"on\":%d,\"aggr\":%.2f,\"turn\":%.2f},"
           "\"link\":{\"lk\":%d,\"bc\":%d},\"v100\":%.3f,\"av\":%d}",
           (unsigned long)now, (unsigned long)(now / 1000), FW_VER, modeName(), (int)g_cs,
           g_sonar[0], g_sonar[1], g_sonar[2],
           g_sOk[0] ? 1 : 0, g_sOk[1] ? 1 : 0, g_sOk[2] ? 1 : 0,
           (unsigned long)(g_sonarMs ? now - g_sonarMs : 0),
           g_mpuOk ? 1 : 0, g_gyroZ, g_gyroBias,
           g_magOk ? 1 : 0, g_magHd, g_magHdRaw, g_magB, (int)g_magSgn, g_magZero,
           g_spdL, g_spdR, g_vTgt[0], g_vTgt[1], g_duty[0], g_duty[1],
           g_odoMM[0], g_odoMM[1], g_odoS,
           g_uwbOk ? 1 : 0, g_uwbD, g_uwbA, (unsigned long)g_uwbFrames,
           (unsigned)g_uwbGood, (unsigned)g_uwbBad,
           (unsigned long)(g_uwbLastMs ? now - g_uwbLastMs : 0),
           g_fInit ? g_dEst : g_uwbD, g_fInit ? g_aEst : g_uwbA,
           g_fInit ? g_predD : g_uwbD, g_fInit ? g_predA : g_uwbA, (unsigned)g_predConf,
           g_gpsFix ? 1 : 0, (int)g_gpsSrc, (int)g_gpsMode, (int)g_gpsSat,
           (int)g_gpsGpsN, (int)g_gpsGloN, (int)g_gpsBdsN,
           g_gpsHdop, g_gpsLat, g_gpsLon, g_gpsCog, g_gpsSpd,
           (unsigned long)(g_gpsFix ? now - g_gpsFixMs : 0),
           g_navD, (int)g_navEnd,
           P_fuzzy ? 1 : 0, P_fzAggr, P_fzTurn,
           (int)g_ctrlLink, g_bleConnected ? 1 : 0,
           g_v100, (int)avStateCode());
  String c = String("AT+MPUB=\"") + TOPIC_TEST + "\",0,0,\"" + atEscapeQuotes(msg) + "\"";
  if (g_pubDbg > 0) { g_pubDbg--; DBG.printf("[TESTPUB] %s\n", c.c_str()); }
  sendAt(c);
  digitalWrite(PIN_LED, !digitalRead(PIN_LED));
}

/* 把 USB 串口日志的一行发到 test/log。
   每 200ms 最多发一行，绝不把连发日志塞爆 4G；队列满时丢最旧行。
   注意：这个函数本身不能再用 DBG 打印，否则会自己抄自己。 */
static uint32_t g_lastLogPub = 0;
static void publishSerialLog(uint32_t now) {
  if (!g_ready || g_logHead == g_logTail) return;
  /* v12.71：测试串口默认静默。只有测试页在线、持续发 bench:teston 才上传；
     页面关掉后 4s 自动失效，不会在后台偷偷占用 4G 上行。 */
  if (!testUplinkOn()) return;
  /* 遥控行驶中 test/log 全部让路。日志和 velp 走同一个 4G 模块 AT 通道，
     长按时每行日志都会把下行指令往后压；要看串口就直接看 USB。 */
  if (g_mode == MODE_REMOTE && (fabsf(g_tgtL) > 0.005f || fabsf(g_tgtR) > 0.005f)) return;
  if (now - g_lastLogPub < PUB_TEST_LOG_MS) return;
  g_lastLogPub = now;

  char line[LOG_Q_LEN];
  strncpy(line, g_logQ[g_logTail], LOG_Q_LEN - 1);
  line[LOG_Q_LEN - 1] = '\0';
  g_logTail = (uint8_t)((g_logTail + 1) % LOG_Q_LINES);

  String c = String("AT+MPUB=\"") + TOPIC_TEST_LOG + "\",0,0,\"" + atEscapeQuotes(line) + "\"";
  sendAt(c);
}

/* 连接引擎：loop 每转一圈调一次，永不阻塞 */
static void connTick() {
  uint32_t now = millis();

  /* ---- 在线：心跳 + 上报 ----
     心跳计数必须"先看上一枪有没有回"，不能发出去就 +1：
     原来发 AT 的同一刻就 ++g_hbMiss，等于把"刚发的这一枪"当成"丢了一枪"，
     三次心跳算一次都不到就把链路判死了。 */
  if (g_cs == CS_ONLINE) {
    if (now - g_hbT > 10000) {
      if (!g_hbAck) {
        if (++g_hbMiss >= 3) { csRetry("3 次心跳无回应"); return; }
      }
      g_hbT = now;
      g_hbAck = false;
      sendAt("AT");
    }
    publishState(now);       /* 正式控制台：紧凑 state */
    publishTestState(now);   /* 测试页：全量 JSON */
    publishSerialLog(now);   /* 测试页：USB 串口日志，60ms 一行 */
    return;
  }

  /* ---- 清理旧连接：三条盲发，间隔 350ms ---- */
  if (g_cs == CS_PURGE) {
    uint32_t t = now - g_csT;
    if (g_purgeIdx == 0 && t >= 10)  { sendAt("AT+MDISCONNECT"); g_purgeIdx = 1; }
    if (g_purgeIdx == 1 && t >= 360) { sendAt("AT+MIPCLOSE");    g_purgeIdx = 2; }
    if (g_purgeIdx == 2 && t >= 710) { sendAt("AT+HTTPTERM");    g_purgeIdx = 3; }
    if (t >= 1500)                    { csEnter(CS_MCONFIG); }
    return;
  }

  /* ---- 其他步骤：等超时 ---- */
  if (now - g_csT < g_csWait) return;

  if (g_cs == CS_BOOT || g_cs == CS_BACKOFF) { csEnter(CS_ATE0); return; }
  if (g_cs == CS_MSUB2) {
    /* 台架命令订阅超时不能拖垮正式控制：跳过它，直接在线。 */
    DBG.println("[TEST] test/cmd 订阅超时：正式控制继续，台架串口不可用");
    csEnter(CS_ONLINE);
    return;
  }
  csRetry("等不到回复");
}

// 收到 +MSUB 时解析
/* ==================== PART 5  跟随控制（UWB 闭环，20ms） ==================== */

static float P_dSet = 3.50f;   // v12.72：跟随停止半径 m；圈内不移动、不修方向
static float P_kpD  = 2.40f;   // v12.71 距离增益：0.1m 误差 → 0.24m/s，跟得更紧不拖
/* 角度增益 1/s。★ 2026-12-08 随轮距一路下调：0.80（L=0.32）→ 0.65（L=0.39）→ 0.55（L=0.48）。
   原因：比例项要经过 L/2 换成差速，阻尼项（P_wD × 实测角速度）不过 L，
   所以 L 一变，比例支路的权限就跟着变，阻尼相对改变，表现是内侧轮来回反转。
   按 Kp×L 不变补偿：0.65 × 0.39/0.48 ≈ 0.53，sim_wb.py 在 0.53~0.55 同分，
   取 0.55（略多一点跟手）。仿真对比：L=0.48 时 kpTh 0.65 → 轮反转 0.7 次、
   0.55 → 0.3 次，且换向 7.7 → 6.3。 */
static float P_kpTh = 0.55f;   // 角度增益 1/s：偏 30° → 角速度 0.29 rad/s
static float P_vPct = 100.0f;   // 跟随速度百分比：100% = g_v100（两轮共用的真实满速）
static float P_vMax = 0.305f;   // 由 P_vPct 推出，保留 m/s 给距离环/日志用
static float P_wMax = 1.10f;    // 角速度硬上限 rad/s
/* cfg= 第 6 位（旧 dbD）已废弃，由下面的 P_band 取代；收下但不存，别再加回变量 */
static float P_hgt  = 0.50f;   // 基站与标签的高度差 m
static float P_wD   = 0.12f;   // 转向阻尼 s：对着编码器实测角速度收手（0.10~0.20 合适）
static float P_wSlew= 1.60f;   // 角加速度上限 rad/s²：限制猛打方向
static float P_vMin = 0.07f;   // 转动时最低线速度 m/s（保证有角速度可用）
static const uint32_t UWB_HOLD_MS = 2000;  // v12.71：UWB 短时丢帧保持 2s，别 1.5s 就停

static bool  g_moving = false;
static float g_wOut   = 0;        /* 上一拍输出的角速度，用来限"猛打方向" */

/* ---------------- 超声波采集（v12.29：一次触发、三路并行、非阻塞） ----------------
   为什么不再用 pulseIn 轮询：
     · 三路共用 TRIG，回波几乎同时开始；pulseIn 串行读会漏掉后两路；
     · pulseIn 死等最多 8ms，主循环被卡住，控制拍会漂。
   现在的做法：
     ① 触发前确认三路 ECHO 都为低（每路最多等 1ms，残高的那路本轮判无效）；
     ② 共用 TRIG 发一次脉冲（低3us→高10us→低），三路同时发射；
     ③ 三路 ECHO 各挂 CHANGE 中断：上升沿记 micros()，下降沿算脉宽；
     ④ 主循环只跑一个小状态机：触发 → 等 17.5ms 回波窗口（非阻塞，3m 量程）→ 统一结算；
     ⑤ 周期 70ms，三路每 70ms 全更新一次（旧版每路要 120ms 才轮到一次）。 */

/* 把距离格式化成 "0.32" 或 "--"（-- 表示没回波/无效）。
   三个轮流用的小缓冲，一条 printf 里连调三次也不会互相覆盖。 */
static const char* sonarTxt(float d) {
  static char buf[3][10];
  static uint8_t k = 0;
  k = (uint8_t)((k + 1) % 3);
  if (d > 8.0f) strcpy(buf[k], "--");
  else snprintf(buf[k], sizeof(buf[k]), "%.2f", d);
  return buf[k];
}

/* ECHO 中断：只记时间，不做换算、不打印。arg = 路号 0/1/2 */
static void IRAM_ATTR sonarEchoIsr(void* arg) {
  int i = (int)(intptr_t)arg;
  uint32_t now = micros();
  if (digitalRead(SONAR_ECHO[i]) == HIGH) {
    g_echoRise[i] = now;
    g_echoDone[i] = false;
  } else {
    if (g_echoRise[i] != 0) {
      g_echoUs[i]   = now - g_echoRise[i];
      g_echoDone[i] = true;
    }
    g_echoRise[i] = 0;
  }
}

/* 3 个数取中值（v12.38：由 5 格改 3 格，拷出来排序，不动历史本体） */
static float median3(const float* h) {
  float a = h[0], b = h[1], c = h[2];
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

static void sonarPoll() {
  static uint8_t  phase = 0;          /* 0=等周期 1=等回波窗口 */
  static uint32_t tTrig = 0;          /* 本轮触发的 micros() */
  static bool     stuck[3] = {false, false, false};  /* 触发前残高/超时的路 */

  /* ---- 阶段 1：非阻塞等 17.5ms 回波窗口（3m 量程） ---- */
  if (phase == 1) {
    if (micros() - tTrig < 17600) return;  /* 17.5ms ≈ 3.0m，窗口没到就返回，主循环照常跑 */
    phase = 0;
    g_sUpdMs = millis();

    for (int i = 0; i < SONAR_N; i++) {
      /* 取中断捕获结果（关中断拷贝，避免读到写一半的值） */
      uint32_t us; bool done;
      noInterrupts();
      us = g_echoUs[i]; done = g_echoDone[i];
      interrupts();

      float d = 9.0f;                      /* 默认无效 */
      bool got = false;
      if (!stuck[i] && done && us >= 200) {  /* <200us：盲区/余振/串扰，直接丢 */
        d = (us * 0.0343f / 2.0f) / 100.0f;
        if (d < 0.03f || d > SONAR_MAX_M) d = 9.0f;
        else got = true;
      }
      /* 健康计数：分清"没回波"和"回波被滤掉"，排查时直接看这一路到底有没有在动 */
      if (stuck[i])            g_sStuckN[i]++;
      else if (!done)          g_sNoneN[i]++;
      else if (us < 200)       g_sShortN[i]++;
      else if (!got)           g_sNoneN[i]++;
      else                     g_sEchoN[i]++;

      /* 每路独立 3 格历史 + 独立写指针（v12.38：5→3 格，响应延迟从 350ms 降到 140ms） */
      if (d < 8.0f && !g_sInit[i]) {          /* 首帧有效：预填 3 格，中值立即可用 */
        for (int k = 0; k < 3; k++) g_sHist[i][k] = d;
        g_sInit[i] = true;
      }
      g_sHist[i][g_hIdx[i]] = d;
      g_hIdx[i] = (uint8_t)((g_hIdx[i] + 1) % 3);
      float med = median3(g_sHist[i]);

      if (med > 8.0f) {                    /* 中值无效 → 立即判该路无效 */
        g_sOk[i] = false; g_sonar[i] = 9.0f; g_sJump[i] = 0;
      } else if (!g_sOk[i]) {              /* 中值有效而旧值无效 → 立即恢复 */
        g_sOk[i] = true; g_sonar[i] = med; g_sJump[i] = 0;
        g_sLastMs[i] = millis();
      } else if (fabsf(med - g_sonar[i]) > 0.50f) {
        /* 大跳变：变近立即接受（安全方向，慢一拍就撞上了）；变远要连续 2 次才认
           （串扰/丢帧通常只让读数突然变远，一次就信会把障碍"看丢"） */
        if (med < g_sonar[i] || ++g_sJump[i] >= 2) {
          g_sonar[i] = med; g_sJump[i] = 0;
          g_sLastMs[i] = millis();
        }
      } else {
        g_sJump[i] = 0;
        g_sonar[i] += 0.40f * (med - g_sonar[i]);
        g_sLastMs[i] = millis();
      }
    }
    return;
  }

  /* ---- 阶段 0：到 50ms 周期才发起新一轮（v12.38 70→50ms，三路 20Hz） ---- */
  if (millis() - g_sonarMs < 50) return;

  /* 触发前确认三路 ECHO 都为低：每路最多等 0.3ms（v12.58 由 1ms 收紧）。
     三路最坏 0.9ms，不再让一个坏探头把 20ms 控制拍拖出 3ms。残高的那路本轮判无效。 */
  for (int i = 0; i < SONAR_N; i++) {
    stuck[i] = false;
    uint32_t t0 = micros();
    while (digitalRead(SONAR_ECHO[i]) == HIGH) {
      if (micros() - t0 > 300) { stuck[i] = true; break; }
    }
  }

  /* 清捕获状态，再发触发（顺序不能反：先清后发，避免旧沿污染） */
  noInterrupts();
  for (int i = 0; i < SONAR_N; i++) { g_echoRise[i] = 0; g_echoUs[i] = 0; g_echoDone[i] = false; }
  interrupts();

  digitalWrite(SONAR_TRIG, LOW);
  delayMicroseconds(3);
  digitalWrite(SONAR_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(SONAR_TRIG, LOW);

  tTrig = micros();
  g_sonarMs = millis();
  phase = 1;
}

/* 监控打印独立做：每 200ms 一次，不在测量关键路径里。
   有效显示距离，无效显示 --，末尾带数据年龄（距上一轮结算多少 ms）。 */
static void sonarMon() {
  static uint32_t monMs = 0;
  if (!g_sonarMon || millis() - monMs < 200) return;
  monMs = millis();
  DBG.printf("[超声] 前 %s | 左 %s | 右 %s   (共 %d 路, 龄 %lums)\n",
             g_sOk[0] ? sonarTxt(g_sonar[0]) : "--",
             g_sOk[1] ? sonarTxt(g_sonar[1]) : "--",
             g_sOk[2] ? sonarTxt(g_sonar[2]) : "--",
             SONAR_N, (unsigned long)(millis() - g_sUpdMs));

  /* v12.37 每路健康体检：5s 内一次有效回波都没有，就不是"前方开阔"，
     而是这一路根本没在工作（没接/没供电/朝向不对/接反）。
     这样"左右不起作用"能立刻定位到是哪一路、哪种失败。 */
  if (millis() - g_sHealthMs > 5000) {
    g_sHealthMs = millis();
    for (int i = 0; i < SONAR_N; i++) {
      if (g_sEchoN[i] != g_sEchoLast[i]) { g_sEchoLast[i] = g_sEchoN[i]; continue; }
      const char* nm = (i == 0) ? "前" : (i == 1 ? "左" : "右");
      DBG.printf("[超声] ⚠ %s 5s 内 0 次有效回波  累计: 有效 %u / 无回波 %u / 短回波 %u / 常高 %u\n",
                 nm, (unsigned)g_sEchoN[i], (unsigned)g_sNoneN[i],
                 (unsigned)g_sShortN[i], (unsigned)g_sStuckN[i]);
      if (g_sStuckN[i] > 0)
        DBG.printf("[超声]    %s：触发前 ECHO 一直是高 → 十有八九 ECHO/TRIG 接反或模块坏\n", nm);
      else if (g_sNoneN[i] > g_sShortN[i])
        DBG.printf("[超声]    %s：整窗收不到任何回波 → 查 VCC(5V)/GND、ECHO 是否接到 GPIO%d、探头是否朝向对\n",
                   nm, SONAR_ECHO[i]);
      else
        DBG.printf("[超声]    %s：只有 <200us 的短回波 → 探头前 3cm 内有东西挡住 / 三路同时发互相串扰\n", nm);
    }
  }
}

/* 编码器实时监视（台架大写 E 开关）：每 200ms 一行，看两轮到底在怎么走。
   目标 = 斜坡后的指令 m/s；实测 = 编码器算出来的 m/s；占 = 实际输出占空比。
   "后退时左右轮速度不一样"就盯末尾的"差"。 */
static void encMon() {
  static uint32_t monMs = 0;
  if (!g_encMon || millis() - monMs < 200) return;
  monMs = millis();
  float dv   = g_vNow[1] - g_vNow[0];
  float base = fmaxf(fabsf(g_vTgt[0]), fabsf(g_vTgt[1]));
  float pct  = (base > 0.02f) ? fabsf(dv) / base * 100.0f : 0.0f;
  DBG.printf("[ENC] 左 目%+.3f 实%+.3f 占%+3.0f%% | 右 目%+.3f 实%+.3f 占%+3.0f%% | 差 %2.0f%%%s\n",
             g_vTgt[0], g_vNow[0], g_duty[0] * 100.0f,
             g_vTgt[1], g_vNow[1], g_duty[1] * 100.0f,
             pct, (pct > 8.0f) ? "  ← 差偏大" : "");
}

/* ==================== PART 5b  避障安全层（v12.41「后退-比较-转」单状态机）====================
   v12.28~v12.40 这一层是"几何 7 状态机 + 三层合并"的产物，实测还剩四个确定的问题，
   v12.41 按规格整体重写：旧函数（avoidStep / keepDistance / applySafetyN / AVP_* 那一套）
   全部删除，只留下面一个状态机。

   ★ 为什么必须这样改（每条都对应一个实际现象）
     ① wN += 叠加赋值：调用方每拍都从 g_tgtL/g_tgtR 反算 vN/wN 再传进来，
        叠加就等于"把上一拍的结果又算一遍"，几拍内一侧轮子直接冲到满速。
        → 这里所有 vN / wN 都是【绝对赋值】，出现 "+=" 就是 bug。
     ② 三层门限不一致（0.15 / 0.35 / 0.60）：同一个障碍在不同层里判定不同，
        车会"退一下、停一下、又退"，看起来就是反应迟钝。
        → 现在只有一套门限：0.30 进避障，退到 0.40 才允许转。
     ③ 原地转不改变前方距离：转完 df 还是那么小 → 又触发后退 → 倒-转-倒死循环。
        → 改成"先退够 0.15m（编码器闭环）→ 停 100ms 比较左右 → 只在宽的那侧转 10/15/30°"。
        后退是有位移的，转完前方真的会变远，这一条就断了死循环。
     ④ 侧向只有一路逻辑：另一侧永远不触发。
        → COMPARE 每次比较 dl/dr 取宽的一侧，两侧都窄就再退，退 3 次报警。

   ★ 车体几何（mm，原点在车头正中，前 +y、右 +x）
       车头 (0,0)  驱动轮轴中点 (0,-570)  车尾 (0,-600)  左右边缘 ±175
       前角 (±175, 0) → 前角扫过半径 R = √(175² + 570²) = 596mm = 0.596m
       侧探 (-175,-120) / (+175,-120)，比前角靠后 120mm：
         侧读数 < 0.15m 就按"前角可能已经撞上"处理，不再尝试。
     转角 ↔ 需要的侧向净距（前角横向位移，就是 0.596m 那圈的弦）：
       10° → 96mm（侧向 >0.15m）   15° → 141mm（>0.19m）
       20° → 184mm（>0.23m）        30° → 261mm（>0.31m）
       90° → 600mm（>0.62m，室内禁止，所以只留 10/15/30° 三档）

   ★ 状态机
       IDLE ──df<0.30────────────► BACK（记 g_backOdo=0）
       BACK ──退够0.15m / df>0.40 / 2s──► COMPARE
       COMPARE ──停 100ms，按宽侧选 10/15/30°──► TURN
       COMPARE ──两侧都<0.15──► g_backRetry++ ──<3──► BACK（再退 0.10m）
                                            └──≥3──► ALARM
       TURN ──转向侧突然 <0.15──► COMPARE（中断，别让车框扫上去）
       TURN ──转到目标±2° / 2s──► STRAIGHT
       STRAIGHT ──df>0.50 且两侧>0.15 且 0.3s──► IDLE；df<0.20──► BACK
       ALARM ──df>0.50 且两侧>0.20──► IDLE

   方向约定：wN > 0 = 左转（左轮慢、右轮快），与 mixLR / 跟随环一致。 */

/* ---- 状态机的常量：全部来自上面的几何与实测，不要在别处再写魔法数字 ---- */
#define AV_TRIG_M       0.42f   /* v12.71：前方 0.42m 就进 BACK。0.30 对 0.6m 车体太晚 */
#define AV_BACK_DIST    0.15f   /* 一次后退的标准距离（编码器闭环，不靠时间估） */
#define AV_BACK_RETRY_D 0.10f   /* 两侧都窄时，每次再多退这么点再试 */
#define AV_BACK_TMO_MS  2000    /* 后退兜底超时（编码器丢沿时靠它收场） */
#define AV_BACK_SET_MS  120     /* 起步先两轮同停：从转向直接切反向时两轮路程不同，会划弧 */
#define AV_CMP_MS       100     /* 比较前先停稳，等侧向读数稳定（车停了超声才不抖） */
#define AV_TURN_TOL     2.0f    /* 转角容差 °：差 2° 以内算转到（陀螺有零漂） */
#define AV_TURN_TMO_MS  2000    /* 转角兜底超时 */
#define AV_ST_OK_F      0.50f   /* 直行确认：前方要清到这个距离 */
#define AV_ST_OK_SIDE   0.15f   /* 直行确认：两侧都要清过这条线 */
#define AV_ST_MIN_MS    300     /* 直行确认最少走这么久（不然等于没确认） */
#define AV_ST_REBLOCK   0.20f   /* 直行确认途中又堵到这么近 → 直接回 BACK */
#define AV_ALARM_F      0.50f   /* 报警解除：前方 */
#define AV_ALARM_SIDE   0.20f   /* 报警解除：两侧 */
#define AV_SIDE_TIGHT   0.22f   /* v12.71：侧向 0.22m 就按“前角可能刮上”处理；0.15 太贴 */
#define AV_SIDE_15      0.20f   /* 允许 15° 的净距（几何算的是 0.19，留 1cm 余量） */
#define AV_SIDE_30      0.31f   /* 允许 30° 的净距 */
#define AV_RETRY_MAX    3       /* 两侧都窄，最多再退几次 */
#define AV_CREEP_MPS    0.05f   /* 三路全无回波时的爬行限速（探头坏了别全速冲） */

/* ---- 可在线调的 5 个（网页 avd= 命令与台架同源，语义见下方注释）----
       位 1 P_avTrig  触发距离 m
       位 2 P_avRel   退到这么远就允许转 m
       位 3 P_avRev   后退速度 m/s
       位 4 P_avSide  侧向最小净距 m
       位 5 P_avSteer 转向角速度 rad/s                                  */
static float    P_avTrig = AV_TRIG_M;
static float    P_avRel  = 0.55f;   /* v12.71：触发提前到 0.42 后，退到 0.55 再比较，留出车头余量 */
static float    P_avRev  = 0.10f;
static float    P_avSide = AV_SIDE_TIGHT;
static float    P_avSteer= 0.30f;
static float    P_avBackD= AV_BACK_DIST;   /* 台架 R 可改：一次退多远 */

enum AvState : uint8_t { AV_IDLE, AV_BACK, AV_COMPARE, AV_TURN, AV_STRAIGHT, AV_ALARM };

static AvState  g_avState  = AV_IDLE;
static uint8_t avStateCode() { return (uint8_t)g_avState; }
static uint32_t g_avT      = 0;      /* 进入当前状态的时刻 */
static uint32_t g_avLogMs  = 0;      /* 状态行限频 */
static int8_t   g_turnDir  = 0;      /* +1 左转 / -1 右转（本次机动锁存） */
static float    g_turnTarget = 0;    /* 本次要转多少度（10/15/30） */
static float    g_turnStartYaw = 0;  /* 进 TURN 时的 g_yawDeg，转角 = 当前 - 这个 */
static float    g_turnStartHd  = 0;  /* v12.44：进 TURN 时的磁航向（有磁力计就信它）*/
static float    g_straightHd   = 0;  /* v12.44：直行确认段的保持航向 */
static float    g_backOdo  = 0;      /* 本次后退实际走过的距离 m（单独维护，不用 g_odoS） */
static uint8_t  g_backRetry = 0;     /* 两侧都窄时的重试计数 */
static float    g_yawDeg   = 0;      /* 本次机动累计转角 °（左正，陀螺积分） */
static float    g_avCapN   = 1.0f;   /* v12.58：前方限速的平滑值，避免限速档位跳变 */
static uint32_t g_yawMs    = 0;
static uint8_t  g_turnInt  = 0;      /* 转向被"侧向贴脸"打断的次数（≥3 报警） */

static bool     g_selfTest = false;  /* 台架 V：每 200ms 打印传感器/编码器/陀螺 */
static bool     g_avTestMode = false;/* 台架 T：架空测状态机，用假距离喂进来 */
static float    g_testDf = 9.0f, g_testDl = 9.0f, g_testDr = 9.0f;

static const char* avName() {
  switch (g_avState) {
    case AV_IDLE:     return "正常";
    case AV_BACK:     return "后退";
    case AV_COMPARE:  return "比较";
    case AV_TURN:     return "转向";
    case AV_STRAIGHT: return "直行确认";
    case AV_ALARM:    return "报警";
  }
  return "?";
}

/* 回正常：g_yawDeg 必须清零 —— 每次机动独立，否则陀螺零漂会一直攒，
   第二、三次避障的转角就全偏了。 */
static void avToIdle() {
  g_avState = AV_IDLE;
  g_avT = millis();
  g_yawDeg = 0;
  g_yawMs = 0;
  g_backRetry = 0;
  g_turnDir = 0;
  g_turnTarget = 0;
  g_turnInt = 0;
  g_avFast = false;
}

/* 台架 x / 切模式 / 急停 都会调它：清干净，别带着旧状态回来 */
static void avReset() { avToIdle(); }

/* ---- MPU 转角积分（50Hz，由 tickAll 每拍调用） ----
   只做一件事：把陀螺的角速度积成角度。零偏已在 mpuPoll 里扣掉（g_gyroBias），
   符号走 g_gyroSign（车左转角度变大才是正），所以这里不再翻符号。 */
static void yawUpdate() {
  uint32_t now = millis();
  if (g_yawMs == 0) { g_yawMs = now; return; }   /* 第一次只记时刻，避免 dt 巨大 */
  float dt = (now - g_yawMs) / 1000.0f;
  g_yawMs = now;
  if (dt > 0.10f) dt = 0.10f;                    /* 主循环被标定命令卡过，别让积分炸 */
  if (!g_mpuOk) return;                           /* 没陀螺就别积分，虚的 */
  g_yawDeg += (g_gyroSign * g_gyroZ) * 57.2958f * dt;
}

/* 传感器/执行器自检（台架 V）：一行看完三样数据，架在桌上就能验接线与方向 */
static void avSelfTest() {
  if (!g_selfTest) return;
  static uint32_t ms = 0;
  if (millis() - ms < 200) return;
  ms = millis();
  DBG.printf("[SELF] enc L=%+.3f R=%+.3f odo=%+.3f | mpu gyroZ=%+.1f°/s yaw=%+.1f° ok=%d | "
             "sonar F=%.2f L=%.2f R=%.2f\n",
             g_vNow[0], g_vNow[1], g_odoS,
             g_gyroSign * g_gyroZ * 57.2958f, g_yawDeg, g_mpuOk ? 1 : 0,
             g_sOk[0] ? g_sonar[0] : 9.0f,
             g_sOk[1] ? g_sonar[1] : 9.0f,
             g_sOk[2] ? g_sonar[2] : 9.0f);
}

/* 状态切换：统一入口，顺手把 g_avFast 置对（非 IDLE 一律走快斜坡，
   否则避障动作会被跟随的 0.5m/s² 拖成"慢半拍"）。 */
#define AV_GO(st) do { g_avState = (st); g_avT = now; g_avFast = ((st) != AV_IDLE); } while (0)

/* ==================== 避障主函数（每 20ms 由 tickMotors 调用） ====================
   入参/出参都是归一化量：±1 = 满速 / 满差速。调用方每拍从 g_tgtL/g_tgtR 反算后传入，
   所以这里【只能绝对赋值】，绝不能 wN += ...（那会把上一拍的结果再叠一次）。 */
static void avoidanceApply(float& vN, float& wN) {
  uint32_t now = millis();

  /* 关掉避障（台架 x）：完全放行，但状态要清干净，免得再开时接着上一段跑 */
  if (!g_avoidOn) {
    if (g_avState != AV_IDLE) avToIdle();
    return;
  }

  /* 三路读数：无效就是 9.0m（"没有障碍"的含义，不是"贴着"） */
  float df = g_sOk[0] ? g_sonar[0] : 9.0f;
  float dl = g_sOk[1] ? g_sonar[1] : 9.0f;
  float dr = g_sOk[2] ? g_sonar[2] : 9.0f;

  /* 架空测试：串口 T df dl dr 灌假数据，让状态机不用真撞墙就能验 */
  if (g_avTestMode) {
    df = g_testDf; dl = g_testDl; dr = g_testDr;
    if (g_avState == AV_BACK) g_backOdo += 0.005f;                 /* 每拍假退 5mm */
    if (g_avState == AV_TURN) g_yawDeg += g_turnDir * 1.5f;        /* 每拍假转 1.5° */
  } else if (g_avState == AV_BACK) {
    /* 后退距离闭环：用本拍两轮位移的平均值（带符号，取绝对值避免编码器接反时算成负数）。
       不用 g_odoS —— 那个会被 l 命令清零，避障中途清零就永远退不完。 */
    g_backOdo += fabsf(g_dsL + g_dsR) * 0.5f;
  }

  /* ---- v12.42 诊断心跳：每 2s 一行，证明避障层确实在跑，并给出它看到的三个数 ----
     串口里连这一行都没有 → 不是在"避障没反应"，而是这一层被旁路了：
     台架 o（原始占空比，g_rawMode）或 a/b 单轮、标定命令（g_benchRaw），或 x 关了避障。 */
  if (!logQuiet() && now - g_lastAvdLog > 2000) {
    g_lastAvdLog = now;
    DBG.printf("[AVD] 在跑 状态=%s 前%.2f 左%.2f 右%.2f 触发%.2f 意图%+.2f%s\n",
               avName(), df, dl, dr, P_avTrig, vN, g_cruise ? " 【本地巡航】" : "");
  }

  /* 三路全无回波：这不是"前方开阔"，是探头没工作。只允许爬行，
     否则一路 0.3m/s 冲出去，等于完全没有避障。 */
  if (!g_avTestMode && !g_sOk[0] && !g_sOk[1] && !g_sOk[2]) {
    if (vN > AV_CREEP_MPS / MAX_SPEED_MPS) vN = AV_CREEP_MPS / MAX_SPEED_MPS;
    if (now - g_avLogMs > 2000) {
      g_avLogMs = now;
      DBG.println("[AVD] 三路都无回波 → 限速 0.05m/s 爬行（查接线/供电/盲区）");
    }
  }

  /* ================= IDLE：不干预，只按"前方多远"限速 ================= */
  if (g_avState == AV_IDLE) {
    g_avFast = false;

    /* 5.3 室内限速表（v12.58 收紧作用范围）：
       旧版只要前方 1.2m 内有回波就把前进压到 0.15m/s，室内跟人几乎永远快不起来。
       现在只在 0.9m 内才限速，且分档更宽：
         0.60~0.90m → 0.30m/s
         0.45~0.60m → 0.20m/s
         0.30~0.45m → 0.10m/s
       0.30m 以内交给下面的后退-比较-转状态机，不再靠限速硬蹭。
       限速值做一阶平滑，档位切换不会让 PWM 台阶跳变。 */
    float capM = MAX_SPEED_MPS;
    if (df < 0.90f) {
      capM = (df > 0.60f) ? 0.30f : (df > 0.45f) ? 0.20f : 0.10f;
    }
    float capN = capM / MAX_SPEED_MPS;
    /* 变近（限速变低）快速收，变远慢慢放：安全方向不犹豫，恢复方向不突跳 */
    float kCap = (capN < g_avCapN) ? 0.60f : 0.15f;
    g_avCapN += kCap * (capN - g_avCapN);
    if (vN > 0.0f && vN > g_avCapN) vN = g_avCapN;

    /* v12.42：只有"正在往前开"才触发避障。
       停车状态下（遥控松手/跟随圈内停住/vN≈0）前面有东西就不动 —— 否则车一上电
       见着墙就自己往后倒，比"没反应"更危险。要现场验证请发 N（本地巡航）。 */
    bool wantFwd = (vN > 0.02f);

    /* 触发：0.30m 以内先退。0.30 是"前角半径 0.212 + 余量"倒推的：
       再近就没法在原地转任何角度，只能先退。 */
    if (wantFwd && df < P_avTrig) {
      g_backOdo = 0;
      AV_GO(AV_BACK);
      DBG.printf("[AVD] 前 %.2fm < %.2fm → 后退（目标 %.2fm）\n",
                 df, P_avTrig, (g_backRetry == 0) ? P_avBackD : AV_BACK_RETRY_D);
        /* 先退再比：直退不会让侧净距变小（侧探头在 y=-120，比前角靠后），
           退完再比较，车才有空间转出去。 */
    } else if (wantFwd && (dl < P_avSide || dr < P_avSide)) {
      /* 前方还远、但有一侧已经贴到 0.15m：这是"斜着蹭墙"，再往前就是车头角刮上去。
         同样先进后退（退开那侧），不走旧版的"0.10m/s 直蹭"。 */
      g_backOdo = 0;
      AV_GO(AV_BACK);
      DBG.printf("[AVD] %s侧 %.2fm 贴脸（前 %.2fm）→ 后退再比较\n",
                 (dl < P_avSide) ? "左" : "右", (dl < P_avSide) ? dl : dr, df);
    }
    return;                       /* 放行跟随指令 */
  }

  /* ================= BACK：编码器闭环直退 ================= */
  if (g_avState == AV_BACK) {
    float need = (g_backRetry == 0) ? P_avBackD : AV_BACK_RETRY_D;
    uint32_t run = now - g_avT;

    /* 起步先两轮同停：从"转向"直接切反向，两轮要走的距离不同（一个 +v 一个 -v），
       这一两百毫秒速度必然差一倍多，车就边退边划弧。 */
    if (run < AV_BACK_SET_MS) { vN = 0; wN = 0; return; }

    vN = -P_avRev / MAX_SPEED_MPS;    /* 绝对赋值：直退 */
    wN = 0;

    bool done = (df > P_avRel) || (g_backOdo > need) || (run > AV_BACK_TMO_MS);
    if (done) {
      vN = 0; wN = 0;
      AV_GO(AV_COMPARE);
      DBG.printf("[AVD] 后退结束 %.2fm / %lums（前 %.2fm）→ 停 100ms 比较左右\n",
                 g_backOdo, (unsigned long)run, df);
    }
    return;
  }

  /* ================= COMPARE：停稳后比较左右，选方向和角度 ================= */
  if (g_avState == AV_COMPARE) {
    vN = 0; wN = 0;
    if (now - g_avT < AV_CMP_MS) return;          /* 先让车真的停下，超声读数才稳 */

    /* 车停了，陀螺读数接近 0 → 把积分清零，转角的基准从这里重新算 */
    if (g_mpuOk && fabsf(g_gyroZ) < 0.02f) g_yawDeg = 0;

    /* 两侧都贴：退也没用、转也没用，再退一次试试；三次就报警等人 */
    bool lTight = (dl < P_avSide);
    bool rTight = (dr < P_avSide);
    if (lTight && rTight) {
      if (++g_backRetry >= AV_RETRY_MAX) {
        AV_GO(AV_ALARM);
        DBG.printf("[AVD] 两侧都 <%.2fm，退了 %d 次 → 停止报警\n", P_avSide, g_backRetry);
      } else {
        g_backOdo = 0;
        AV_GO(AV_BACK);
        DBG.printf("[AVD] 两侧都窄（L%.2f R%.2f）→ 再退 %.2fm 试（第 %d 次）\n",
                   dl, dr, AV_BACK_RETRY_D, g_backRetry);
      }
      return;
    }

    /* 选方向：往宽的那侧转（哪边空就往哪边走）。
       单侧无回波（>=9）说明那侧完全空，直接去那侧。 */
    float wideD;
    if (dl >= 9.0f && dr >= 9.0f)      { g_turnDir = +1; wideD = 9.0f; }  /* 都不知道 → 小角度试探 */
    else if (dl >= 9.0f)               { g_turnDir = +1; wideD = 9.0f; }  /* 左侧全空 → 左转 */
    else if (dr >= 9.0f)               { g_turnDir = -1; wideD = 9.0f; }  /* 右侧全空 → 右转 */
    else                               { g_turnDir = (dl > dr) ? +1 : -1;
                                         wideD = fmaxf(dl, dr); }

    /* 角度三档：侧向净距决定前角能扫多远，超了车框就撞。
       只有一侧有明确读数且很窄时（比如 0.10/0.20），一律只给 10° 蹭过去：
       这类走廊左边贴墙，转大了前角会扫到墙。 */
    float ang;
    if (wideD > AV_SIDE_30)      ang = 30.0f;
    else if (wideD > AV_SIDE_15) ang = 15.0f;
    else                         ang = 10.0f;
    float turnSide = (g_turnDir > 0) ? dl : dr;
    if (turnSide < AV_SIDE_15)   ang = 10.0f;
    if (dl >= 9.0f && dr >= 9.0f) ang = 10.0f;    /* 状态不明不许大转 */

    g_turnTarget = ang;
    g_turnStartYaw = g_yawDeg;
    g_turnStartHd  = g_magHd;        /* v12.44：绝对航向基准 */
    AV_GO(AV_TURN);
    DBG.printf("[AVD] 比较：L%.2f R%.2f → 往%s转 %.0f°（宽侧 %.2fm）\n",
               dl, dr, g_turnDir > 0 ? "左" : "右", ang, wideD);
    return;
  }

  /* ================= TURN：边走边转，MPU 闭环 ================= */
  if (g_avState == AV_TURN) {
    /* 转向侧突然变窄：立即中断回比较。前角就在这一侧扫，撞上去就是车框先碰。 */
    float sideNow = (g_turnDir > 0) ? dl : dr;
    if (sideNow < P_avSide) {
      vN = 0; wN = 0;
      /* 连续被中断 3 次：这个方向转不出去（比如墙角），别再试，直接报警等人。
         不加这条会"转一点→被中断→再比较→再转一点"，车在原地来回拧。 */
      if (++g_turnInt >= 3) {
        AV_GO(AV_ALARM);
        DBG.printf("[AVD] 转向被中断 %d 次 → 停止报警\n", g_turnInt);
      } else {
        AV_GO(AV_COMPARE);
        DBG.printf("[AVD] 转向侧 %.2fm < %.2fm → 中断转向（第 %d 次）\n",
                   sideNow, P_avSide, g_turnInt);
      }
      return;
    }

    /* 转了多少：有磁力计就信绝对航向（误差不累积）；其次陀螺；都没有就按指令角速度×时间 */
    float turned;
    if (g_magOk && g_magSgn != 0)  turned = fabsf(magWrap180(g_magHd - g_turnStartHd));
    else if (g_mpuOk)              turned = fabsf(g_yawDeg - g_turnStartYaw);
    else                           turned = P_avSteer * (now - g_avT) / 1000.0f * 57.2958f;

    if (turned >= g_turnTarget - AV_TURN_TOL || (now - g_avT) > AV_TURN_TMO_MS) {
      vN = 0; wN = 0;
      g_straightHd = g_magHd;        /* 把转完后的朝向锁成直行基准 */
      AV_GO(AV_STRAIGHT);
      DBG.printf("[AVD] 转向完成 %.1f°/%.0f° → 直行确认\n", turned, g_turnTarget);
      return;
    }

    /* 边走边转（不是原地拧）：0.06m/s 前进 + 0.30rad/s 角速度，
       前角线速度 0.30 × 0.596 ≈ 0.18m/s，比原地转温和，也不磨胎。 */
    vN = 0.06f / MAX_SPEED_MPS;
    wN = g_turnDir * P_avSteer * WHEELBASE_M / (2.0f * MAX_SPEED_MPS);
    return;
  }

  /* ================= STRAIGHT：低速直行确认 ================= */
  if (g_avState == AV_STRAIGHT) {
    uint32_t run = now - g_avT;
    vN = 0.10f / MAX_SPEED_MPS;
    wN = 0;

    /* v12.44 航向保持：转弯之后车头常差 2~3°，没有这一句，直行确认那 0.3m 是斜着走的。
       指南针式航向里"左转 = 变小"，所以误差取 target-current，右边打方向要负号。 */
    if (g_magOk && g_magSgn != 0) {
      float e = magWrap180(g_straightHd - g_magHd);
      float w = -1.20f * (e / MAG_R2D);          /* rad/s */
      w = constrain(w, -0.35f, 0.35f);
      wN = w * WHEELBASE_M / (2.0f * MAX_SPEED_MPS);
    }

    if (df < AV_ST_REBLOCK) {                     /* 刚转出来又堵：前面是 L 形障碍 */
      g_backOdo = 0;
      AV_GO(AV_BACK);
      DBG.printf("[AVD] 直行确认中前方 %.2fm → 再后退\n", df);
      return;
    }
    if (df > AV_ST_OK_F && dl > AV_ST_OK_SIDE && dr > AV_ST_OK_SIDE && run > AV_ST_MIN_MS) {
      avToIdle();
      DBG.printf("[AVD] 避障完成（前 %.2fm L%.2fm R%.2fm）→ 恢复跟随\n", df, dl, dr);
    }
    return;
  }

  /* ================= ALARM：停住等人 ================= */
  vN = 0; wN = 0;
  if (df > AV_ALARM_F && dl > AV_ALARM_SIDE && dr > AV_ALARM_SIDE) {
    avToIdle();
    DBG.println("[AVD] 空间恢复 → 回正常");
    return;
  }
  if (now - g_avLogMs > 2000) {
    g_avLogMs = now;
    DBG.printf("[AVD] 报警中：前 %.2f L%.2f R%.2f（移开障碍或发 s 停）\n", df, dl, dr);
  }
}
#undef AV_GO


/* ==================== 角度融合：陀螺/编码器 + UWB 互补滤波 ====================
   抖动真正的根源不是"没滤波"，而是之前只用了 UWB 一路数据：
   UWB 每帧角度噪声有 2~5°，10Hz 下相当于 20~50 °/s 的假角速度。
   想靠低通把噪声压住，就必须把带宽压到 0.5Hz 以下，滞后随之上到 200ms；
   滞后 = 该收手时还没收手 = 转过头 = 反向再打一把 → 左右摇摆。
   压得越狠、摆得越厉害，就是这个原因。

   现在让两路数据分工（和 EKF 里"陀螺管动态、UWB 管纠偏"同一个思路）：
     · 车体横摆角速度（装了 MPU 就用陀螺，没装用编码器差分 (右-左)/轮距）
       陀螺：不依赖轮子打滑、噪声比编码器差分更干净；
       编码器：够用，但打滑/空转时会把角速度算错
     · UWB 角度 → 每来一帧，把角度估计往真值拉 25%
       绝对准确、但慢且抖；缺点是滞后
   合起来：短期动态由角速度那一路说，长期绝对方向由 UWB 定。
   结果是角度噪声被压掉一个数量级，滞后几乎没变。

   三道保险：
     ① 单帧角度跳变 >25° 判为多径，丢掉不用；
     ② 野值帧占比 >1/4 → g_unstable=1（页面显示信号差）；
     ③ 只在真的收到新帧时纠偏，帧数由 g_uwbFrames 计数判断。            */
#define YAW_LP     0.35f    /* 横摆角速度再低通（50Hz 下 ≈3Hz 截止）：小=更稳，大=更跟手 */
/* 每帧把角度往 UWB 拉多少。20Hz 下 0.25 相当于每秒拉 5 次，
   偏"追噪声"；抖就降到 0.15~0.18。台架 P 命令第 5 个数可在线改。 */
static float P_kc = 0.25f;
#define UWB_GATE_A 25.0f    /* 单帧角度跳变上限 ° */
#define UWB_GATE_D 0.80f    /* v12.71 单帧距离跳变上限 m：走不过 0.8m/帧，超了就是多径/串帧 */
#define UWB_REACQ_N 3       /* 连续 3 帧都判跳变 → 认为标签真的换了位置，重捕 */

/* 角度归一到 (-180,180] */
static inline float wrap180(float a) {
  while (a >  180.0f) a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}

static void uwbFuse(float dt, bool fresh) {
  /* ① 车体横摆角速度：优先用陀螺仪（干净），没装就用编码器差分。
        约定：左转为正（实测 MPU 左转 = 正，MPU_GYRO_SIGN 保持 1）。 */
  float yawMeas;
  if (g_mpuOk) {
    yawMeas = g_gyroSign * g_gyroZ;                     /* 直接量车体转多快 */
  } else {
    yawMeas = (g_vNow[1] - g_vNow[0]) / WHEELBASE_M;    /* 编码器差分（会受打滑影响）*/
  }
  g_yawF += YAW_LP * (yawMeas - g_yawF);

  if (!g_fInit) {                       /* 第一帧：直接用 UWB 定位 */
    if (fresh) {
      g_aEst = g_uwbA; g_dEst = g_uwbD; g_fInit = true;
      g_uwbGood = 1; g_uwbBad = 0;
      g_lastUwbA = g_uwbA; g_dGyroAcc = 0; g_rejRun = 0;
      g_tagVd = 0; g_tagVa = 0;
      g_lastTagD = g_dEst; g_lastTagA = g_aEst; g_lastTagMs = millis();
      g_tagGyroAcc = 0;
    }
    return;
  }

  /* ② 预测：把"标签相对车头的偏角"往前推一拍。
     【这里必须是减号，v12.36 的关键修正】
     g_uwbA 是"标签在车头左前方多少度"，不是车的绝对方位。
     车向左拧 ω，标签在车头里就相对往右跑 ω —— 两者天然反号。
     旧代码用 +ω 预测，车一左转估计值就跟着往左涨，和真值反向发散，
     控制器看到"偏得更多"就继续往左拧 → 每拐一次弯都冲过头约 90°。
     注意：g_yawF 本身仍是左转为正，转向环的阻尼项要用正号，不能一起翻。 */
  float dA = -g_yawF * dt / DEG2RAD;
  g_aEst = wrap180(g_aEst + dA);
  g_dGyroAcc += dA;                     /* 累积到下一帧，供一致性监视对比 */
  g_tagGyroAcc += dA;                   /* 跨帧累积：中途有野值帧也不丢陀螺量 */
  float dG = g_dGyroAcc;                /* 两帧之间陀螺造成的角度变化，后面预测标签自身角速度要用 */

  if (!fresh) return;                   /* 没新帧，不纠偏 */

  /* ③ 纠偏：UWB 来了，把估计值往测量值拉一点；距离同步平滑 */
  float ra = wrap180(g_uwbA - g_aEst);

  /* ---- ③a 一致性监视（只报不自动改，防误判）----
     按"偏角"模型，车体转多少，偏角就该反着变多少：dU 应与 dG 反号。
     若长期同号，说明这颗模块输出的其实是"车的绝对方位"而不是"标签偏角"，
     那就得把 ② 的减号改回加号。不自动翻，避免把方向越翻越乱。 */
  if (g_lastUwbA > -900.0f) {
    float dU = wrap180(g_uwbA - g_lastUwbA);
    if (fabsf(dU) > 2.0f && fabsf(dG) > 2.0f) {
      if (dU * dG > 0.0f) { if (g_signBad  < 99) g_signBad++;  g_signGood = 0; }
      else                { if (g_signGood < 99) g_signGood++; g_signBad  = 0; }
      if (g_signBad >= 30 && g_signNeed == 5) {   /* 只喊一次，不刷屏 */
        g_signNeed = 0;
        DBG.println("[ANG] 注意：偏角与陀螺同向变化（30 次）→ 这颗模块可能给的是绝对方位，"
                    "需把 uwbFuse 预测项的负号改回正号");
      }
    }
  }
  g_lastUwbA = g_uwbA;
  g_dGyroAcc = 0;

  bool goodFrame = false, reacquired = false;
  if (fabsf(ra) > UWB_GATE_A) {         /* 单帧跳 >25°：多径、擦身而过的人 */
    if (g_uwbBad < 60000) g_uwbBad++;
    if (++g_rejRun >= 4) {
      /* ---- ③b 连续 4 帧都被判野值：不是测量错，是我们的估计跑飞了 ----
         以前这里只记 bad，估计值永远回不来：一旦偏超过 25°，之后每帧都被拒，
         车就一直按跑飞的角度转下去，表现就是"拐弯冲过 90° 还回不了头"。 */
      g_aEst = g_uwbA;
      g_dEst += 0.50f * (g_uwbD - g_dEst);
      g_rejRun = 0;
      if (g_uwbGood < 60000) g_uwbGood++;
      reacquired = true;                /* 估计算被硬回拉，这一帧不能拿来学速度 */
      DBG.printf("[ANG] 连续 4 帧被判野值（偏 %.0f°）→ 判定估计跑飞，硬回拉到 UWB %.0f°\n",
                 ra, g_uwbA);
    }
  } else {
    if (g_uwbGood < 60000) g_uwbGood++;
    g_rejRun = 0;
    /* ③c 残差越大拉得越狠：小误差保持温和不追噪声，大误差 3~4 帧内收敛 */
    float ar = fabsf(ra);
    float kc = P_kc;
    if      (ar > 12.0f) kc = 0.55f;
    else if (ar >  6.0f) kc = 0.40f;
    g_aEst = wrap180(g_aEst + kc * ra);
    g_dEst += 0.45f * (g_uwbD - g_dEst);
    goodFrame = true;
  }

  /* ---- ③d 学“人往哪走”：用相邻有效帧的融合值差分 ----
     距离差分先扣掉“车体自己沿视线方向走的那部分”，剩下的才是标签真正的径向速度；
     角度差分先减掉 dG（车体自己转的那部分），剩下的才是标签相对车头的角速度。
     只做低通，不做大预测，防止噪声被放大。 */
  uint32_t nowU = millis();
  if (reacquired) {
    g_tagVd = 0; g_tagVa = 0;
    g_lastTagD = g_dEst; g_lastTagA = g_aEst; g_lastTagMs = nowU;
    g_tagGyroAcc = 0;
  } else if (goodFrame) {
    if (g_lastTagMs && nowU > g_lastTagMs) {
      float dtU = (nowU - g_lastTagMs) / 1000.0f;
      if (dtU > 0.02f && dtU < 0.60f) {
        float relVd = (g_dEst - g_lastTagD) / dtU;
        /* 车体实际平均速度沿视线的分量：车往标签方向走，会让距离变小，
           这不是标签在走；不扣掉的话，目标静止也会被误判成“还在动”。 */
        float cartV = 0.5f * (g_spdL + g_spdR);
        float cartRad = cartV * cosf(g_aEst * DEG2RAD);
        float vd = relVd + cartRad;
        float va = wrap180((g_aEst - g_lastTagA) - g_tagGyroAcc) / dtU;
        /* 人正常走 0~2m/s、转身 0~240°/s；超了就是野值/帧间隔异常，不要学 */
        if (fabsf(vd) < 2.0f && fabsf(va) < 240.0f) {
          g_tagVd += 0.35f * (vd - g_tagVd);
          g_tagVa += 0.35f * (va - g_tagVa);
        } else {
          g_tagVd *= 0.50f; g_tagVa *= 0.50f;
        }
      } else {
        g_tagVd = 0; g_tagVa = 0;       /* 帧间隔太长，旧速度不能再用 */
      }
    }
    g_lastTagD = g_dEst; g_lastTagA = g_aEst; g_lastTagMs = nowU;
    g_tagGyroAcc = 0;
  }

  g_unstable = ((uint32_t)g_uwbBad * 4u > (uint32_t)g_uwbGood + g_uwbBad);
  if ((uint32_t)g_uwbGood + g_uwbBad > 3000) { g_uwbGood >>= 1; g_uwbBad >>= 1; }

  /* ---- ③e 生成 0.45s 后的预测点 ----
     只在“刚收到帧、且信号不差”时给高可信度；帧一断就退回当前值并降可信度，
     绝不拿旧速度一直外推。预测距离/角度都限幅，防止一帧噪声把目标甩出去。 */
  uint32_t ageU = millis() - g_uwbLastMs;
  if (g_fInit && ageU < 500 && !g_unstable) {
    g_predConf = (ageU < 220) ? 100 : 60;
    /* 预测的是“车和目标之间的相对距离”，所以这里用相对速度：
       标签自己的速度减去车体沿视线的速度。两者同速跟走时相对速度≈0，
       不会因为“人和车都在走”就误以为距离会继续拉大。 */
    float cartRadNow = 0.5f * (g_spdL + g_spdR) * cosf(g_aEst * DEG2RAD);
    g_predVdRel = g_tagVd - cartRadNow;
    float leadD = constrain(g_predVdRel * P_predT, -0.60f, 0.60f);
    float leadA = constrain(g_tagVa * P_predT, -35.0f, 35.0f);
    g_predD = constrain(g_dEst + leadD, 0.15f, 8.0f);
    g_predA = wrap180(g_aEst + leadA);
  } else {
    g_predConf = 0;
    g_predVdRel = 0;
    g_predD = g_dEst;
    g_predA = g_aEst;
  }
}

/* ==================== v12.75 模糊驾驶（Sugeno，9 条规则）====================
   思路不是“让 AI 接管电机”，而是把老司机的两条直觉写成连续规则：
     1) 离得远、正对着 → 给油；快到了、偏得大 → 收油；
     2) 偏得越多 → 方向给得越多；但线速度越低，角速度上限也越低，避免画龙。
   输入：ed = 距停车圈还有多远（m），ea = 方位误差（°），age = UWB 数据年龄（ms）
   输出：v（m/s）、w（rad/s）；都是连续加权平均，不会像 IF-THEN 硬切那样一顿一顿。
   底层速度环、斜坡、超声避障、急停、3.5m 停车圈全部保留，模糊只改“上层意图”。 */
static float fzTri(float x, float a, float b, float c) {
  if (x <= a || x >= c) return 0.0f;
  if (x < b) return (x - a) / (b - a);
  return (c - x) / (c - b);
}
static float fzTrap(float x, float a, float b, float c, float d) {
  if (x <= a || x >= d) return 0.0f;
  if (x < b) return (x - a) / (b - a);
  if (x <= c) return 1.0f;
  return (d - x) / (d - c);
}
static float fzSpeed(float ed, float eaAbs, float age) {
  ed = constrain(ed, 0.0f, 3.0f);
  eaAbs = constrain(fabsf(eaAbs), 0.0f, 90.0f);

  /* 距离：近 / 中 / 远；角度：正 / 小偏 / 大偏。
     v12.75 调参：中远段更早给油，避免 1m 误差还只走 0.15m/s，跟人走会越落越远。 */
  float d[3] = {
    fzTrap(ed, -0.2f, 0.0f, 0.20f, 0.45f),
    fzTri (ed,  0.10f, 0.45f, 1.20f),
    fzTrap(ed,  0.80f, 1.20f, 2.60f, 3.20f)
  };
  float a[3] = {
    fzTrap(eaAbs, -1.0f, 0.0f, 6.0f, 14.0f),
    fzTri (eaAbs,  5.0f, 25.0f, 55.0f),
    fzTrap(eaAbs, 30.0f, 55.0f, 90.0f, 120.0f)
  };
  /* 每格输出是“占 P_vMax 的比例”，不是绝对值，页面改限速仍然有效 */
  const float tab[3][3] = {
    {0.18f, 0.13f, 0.06f},   /* 近：只爬行 */
    {0.95f, 0.80f, 0.40f},   /* 中：正常跟 */
    {1.00f, 0.90f, 0.50f}    /* 远：该快就快，但大偏角先收油 */
  };
  float num = 0.0f, den = 0.0f;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      float wgt = d[i] * a[j];
      num += wgt * tab[i][j];
      den += wgt;
    }
  }
  float frac = (den > 0.001f) ? (num / den) : 0.65f;
  float v = frac * P_vMax * P_fzAggr;

  /* UWB 越旧越保守：0.4s 内不扣，2s 时最多扣 45% */
  float ageK = 1.0f - 0.45f * constrain((age - 400.0f) / 1600.0f, 0.0f, 1.0f);
  v *= ageK;
  return constrain(v, 0.0f, P_vMax);
}
static float fzTurn(float ea, float ed) {
  float aa = constrain(fabsf(ea), 0.0f, 90.0f);
  ed = constrain(ed, 0.0f, 3.0f);
  float d[3] = {
    fzTrap(ed, -0.2f, 0.0f, 0.20f, 0.45f),
    fzTri (ed,  0.10f, 0.45f, 1.20f),
    fzTrap(ed,  0.80f, 1.20f, 2.60f, 3.20f)
  };
  float a[3] = {
    fzTrap(aa, -1.0f, 0.0f, 6.0f, 14.0f),
    fzTri (aa,  5.0f, 25.0f, 55.0f),
    fzTrap(aa, 30.0f, 55.0f, 90.0f, 120.0f)
  };
  const float tab[3][3] = {
    {0.00f, 0.28f, 0.60f},
    {0.00f, 0.48f, 0.90f},
    {0.00f, 0.52f, 1.00f}
  };
  float num = 0.0f, den = 0.0f;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      float wgt = d[i] * a[j];
      num += wgt * tab[i][j];
      den += wgt;
    }
  }
  if (den < 0.001f) return 0.0f;
  float mag = (num / den) * P_wMax * P_fzTurn;
  return (ea >= 0.0f) ? mag : -mag;
}

/* ==================== 跟随一步（20ms 调用一次）==================== */
static void followStep(float dt) {
  if (g_estop) {
    g_moving = false; g_wOut = 0; g_fInit = false;
    g_followInside = false;
    setTarget(0, 0);
    return;
  }
  /* v12.74：跟随模式常驻。网页退出、锁屏、切后台都不再发心跳，
     车继续跟随；只有显式 stop/换模式、急停或 UWB 丢帧才停。
     这样“网页只是显示/下发参数”，不会因为页面没了就把车带走。 */

  /* v12.58：UWB 短时丢帧不立刻停。
     700ms 没帧只是 g_uwbOk=false；这里再给 1.5s 保持窗口：
       · 用最近一次融合航向/距离 + 陀螺预测继续走；
       · 线速度降到 60%，方向仍按差速修；
       · 超过 1.5s 才安全停车。
     这样人转身遮挡、标签短暂丢帧不会造成“停—等—再起步”。 */
  bool uwbLost = !g_uwbOk;
  uint32_t uwbAge = millis() - g_uwbLastMs;
  if (uwbLost && (!g_fInit || uwbAge > UWB_HOLD_MS)) {
    if (g_moving || fabsf(g_vCmd) > 0.005f) {
      DBG.printf("[UWB] 丢帧 %lums 超过保持窗口 → 安全停车\n", (unsigned long)uwbAge);
    }
    g_moving = false; g_wOut = 0; g_unstable = false; g_fInit = false;
    g_followInside = false;
    g_vCmd = 0;
    /* v12.73：UWB 超时用“目标归零 + 速度环斜坡”停，不直接 stopAll() 硬切。
       这样 0.3m/s 时约 0.15s 停住，不会像撞墙一样一顿。 */
    setTarget(0, 0);
    return;
  }

  /* 有没有新帧：看帧计数器，不靠时间猜（帧率抖也不怕）*/
  bool fresh = (g_uwbFrames != g_uwbSeen);
  if (fresh) g_uwbSeen = g_uwbFrames;

  uwbFuse(dt, fresh);                   /* 每拍都要跑：编码器负责推进角度 */
  if (!g_fInit) { setTarget(0, 0); return; }

  /* ---- 距离环：连续速度，不再“进圈停、出圈才走” ----
     旧版 stopBand=0.08 / startBand=0.28，人稍微动一下就会停车再起步。
     现在只保留一个 3~8cm 的“真正到点死区”：
       · 人还在走（1.5cm 内有过距离变化）→ 至少给 P_vMin 爬行，边走边修方向；
       · 人真的静止且已在死区 → 允许 v=0，不在目的地附近为了对齐角度一直爬。
     方向修正始终靠左右轮差速，不靠停车。 */
  /* ---- 预测点：只用短时速度，不改变“到点/避障”的停车条件 ----
     人往远处走：预测距离先变大，速度提前加上去；
     人横向走/转身：预测角度先偏，差速提前修，不会等误差出来再追。
     可信度低（UWB 刚丢/野值多）就退回融合值，绝不拿旧速度硬外推。 */
  float dCtrl = g_dEst, aCtrl = g_aEst;
  if (g_predConf > 0) {
    float predK = ((g_predConf >= 80) ? 1.0f : 0.5f) * P_predAGain;
    dCtrl += predK * (g_predD - g_dEst);
    aCtrl = wrap180(g_aEst + predK * wrap180(g_predA - g_aEst));
  }

  float dh = sqrtf(fmaxf(0.01f, g_dEst * g_dEst - P_hgt * P_hgt));
  float dhCtrl = sqrtf(fmaxf(0.01f, dCtrl * dCtrl - P_hgt * P_hgt));
  float stopR = constrain(P_dSet, 0.80f, 4.50f);

  /* v12.71：3~4m 停止圈。用“实际融合距离”判断，不用预测点；
     圈内锁停：不前进、不后退、不做航向修正，目标横向走动也不理。
     只有距离超过 半径+0.20m 回差，才重新开始跟随，避免在圈边抖动。 */
  if (g_followInside) {
    if (dh > stopR + 0.20f) g_followInside = false;
  } else if (dh <= stopR) {
    g_followInside = true;
  }
  if (g_followInside) {
    g_moving = false;
    g_wOut = 0;
    g_vCmd = 0;
    setTarget(0, 0);
    static uint32_t insideLogMs = 0;
    if (millis() - insideLogMs > 2000) {
      insideLogMs = millis();
      DBG.printf("[FOLLOW] 圈内停车 d=%.2fm ≤ %.2fm；超过 %.2fm 才恢复\n",
                 dh, stopR, stopR + 0.20f);
    }
    return;
  }

  float e  = dhCtrl - stopR;
  if (e < 0) e = 0;   /* 跟随时绝不因距离为负而倒车；太近就停，不往回退 */

  float v;
  if (P_fuzzy) {
    /* v12.75：模糊上层直接给线速度意图；底层 tickMotors 速度环/加减速斜坡不变 */
    v = fzSpeed(e, fabsf(aCtrl), (float)uwbAge);
    /* 标签自己在远离（g_tagVd>0）就提前补一点油，在靠近就收一点；
       只取预测可信时的 45%，避免 UWB 抖动把车带得一冲一冲。 */
    if (g_predConf > 50) v += constrain(g_tagVd, -0.20f, 0.20f) * 0.45f;
    v = constrain(v, 0.0f, P_vMax);
    if (v < P_vMin) v = P_vMin;
  } else {
    v = constrain(P_kpD * e, -P_vMax, P_vMax);
    /* 只看“标签自己”的速度，不再看相对距离变化：
       车自己往人身上走也会让距离变小，如果拿相对距离判“人还在走”，
       车会永远认为目标在动，到了跟前也不肯停。
       UWB 短暂断帧（220ms~保持窗口）先按“还在动”处理，避免因为一两帧慢就停。 */
    bool targetMoving = (uwbAge > 220 && uwbAge <= UWB_HOLD_MS) || uwbLost ||
                        (g_predConf > 0 &&
                         (fabsf(g_tagVd) > 0.08f || fabsf(g_tagVa) > 6.0f));
    float holdBand    = fmaxf(P_band, 0.03f);

    /* 到点判定只看“距离死区 + 标签是否真的在动”，不再看航向误差：
       人已经停在目标距离附近时，即使标签偏在一侧，也先停住；
       等人再次走远（目标移动/距离出死区），再边走边把方向修正回来。
       这样不会在目的地附近为了对齐角度一直爬行。 */
    if (fabsf(e) < holdBand && !targetMoving) {
      v = 0;                             /* 人停在设定距离上：真正的保持，不是抖动停车 */
    } else if (fabsf(v) < P_vMin) {
      v = (e >= 0.0f) ? P_vMin : -P_vMin; /* 其余情况最低爬行，保证转向有差速可用 */
    }
  }
  g_moving = (fabsf(v) > 0.005f);

  /* 丢帧保持段：按最近航向继续，但把线速度压到 60%，避免盲走太快 */
  if (uwbLost) {
    float cap = P_vMax * 0.60f;
    v = constrain(v, -cap, cap);
    if (fabsf(v) < P_vMin * 0.60f) v = (g_vCmd >= 0.0f) ? P_vMin * 0.60f : -P_vMin * 0.60f;
    static uint32_t lostLogMs = 0;
    if (millis() - lostLogMs > 500) {
      lostLogMs = millis();
      DBG.printf("[UWB] 丢帧 %lums，保持航向继续走（降速 %.2f m/s），%lums 后超时\n",
                 (unsigned long)uwbAge, fabsf(v), (unsigned long)(UWB_HOLD_MS - uwbAge));
    }
  }


  /* 真正到点：人停住且没有航向要修，才允许完全静止；不在这个条件下绝不因距离抖动停车 */
  if (fabsf(v) < 0.005f) {
    g_wOut = 0;
    setTarget(0, 0);
    return;
  }

  /* ---- 转向环：比例 + 阻尼 ----
     比例项：偏多少修多少（先扣掉死区那一点，正前方不动）。
     阻尼项：车正在往左拧，就别再往里拧，所以是减号。
     这里的角速度来自编码器，噪声只有 3~4 °/s，
     所以敢拿它做阻尼；换成"角度差分"就会把 ±3° 噪声放大成几百 °/s。 */
  /* 死区：装了陀螺仪、角度估计干净，就把死区收窄到 1.2°。
     这是"走直线"的关键 —— 死区越大，车就越会沿一条歪 1~2° 的斜线走。 */
  float angDb = g_mpuOk ? 1.2f : ANG_DB_DEG;
  float ae = aCtrl;
  if (fabsf(ae) < angDb) ae = 0;
  else ae -= (ae > 0 ? angDb : -angDb);

  float w;
  if (P_fuzzy) {
    /* 模糊转向：偏角越大给得越多，但受下面“线速度 ÷ 转弯半径”硬上限约束 */
    w = fzTurn(ae, e) - P_wD * g_yawF;
  } else {
    w = P_kpTh * (ae * DEG2RAD) - P_wD * g_yawF;
  }

  /* 角速度上限 = 当前线速度 ÷ 最小转弯半径：
     车速慢就转得慢，内侧轮不倒转，不会"原地猛拧" */
  float vEff = fmaxf(fabsf(v), P_vMin);
  float wCap = vEff / fmaxf(P_turnR, WHEELBASE_M * 0.5f);
  if (wCap > P_wMax) wCap = P_wMax;
  w = constrain(w, -wCap, wCap);

  /* 角加速度限幅：输入再怎么跳，输出每拍最多变 P_wSlew×dt */
  float dwMax = P_wSlew * dt;
  w = constrain(w, g_wOut - dwMax, g_wOut + dwMax);
  g_wOut = w;

  /* 每秒一行模糊审计：直接看输入隶属度加权后的 v/w 意图，调 fza/fzt 有依据 */
  if (P_fuzzy) {
    static uint32_t fzLogMs = 0;
    if (millis() - fzLogMs >= 1000) {
      fzLogMs = millis();
      DBG.printf("[FZ] ed=%.2f ea=%+.1f age=%lums -> v=%.3f w=%+.3f | aggr=%.2f turn=%.2f\n",
                 e, aCtrl, (unsigned long)uwbAge, v, w, P_fzAggr, P_fzTurn);
    }
  }

  /* v12.57：不再按角度给线速度打折。
     旧代码在偏 8° 以上时把 v 最多乘到 0.45，跟车会明显变慢；
     现在线速度保持，方向只靠左右轮差速修，边走边纠。 */

  /* 要动就别给"比死区还小"的速度，否则轮子转不起来只会嗡嗡响 */
  if (g_moving && fabsf(v) < P_vMin) v = (v >= 0 ? P_vMin : -P_vMin);

  /* 线速度平滑：抹平死区开关造成的跳变 */
  g_vCmd += 0.70f * (v - g_vCmd);
  v = g_vCmd;

  /* ---- 差速 → 归一化（v12.39 走 mixLR：外侧轮不再被顶到满速） ---- */
  float l, r;
  mixLR(v / MAX_SPEED_MPS, (w * WHEELBASE_M * 0.5f) / MAX_SPEED_MPS, l, r);
  setTarget(l, r);

  /* v12.57 串口速度审计：每秒一行，直接看“算出来的 / 目标 / 编码器实测 / 占空比”。 */
  static uint32_t lastSpdLog = 0;
  if (millis() - lastSpdLog >= 1000) {
    lastSpdLog = millis();
    DBG.printf("[SPD] e=%.2f v=%.3f | 目标 %.3f/%.3f | 实测 %.3f/%.3f | 占空比 %.0f/%.0f%% | 设定 %.2f 限速 %.2f\n",
               e, v, g_vTgt[0], g_vTgt[1], g_vNow[0], g_vNow[1],
               g_duty[0] * 100.0f, g_duty[1] * 100.0f, P_vMax, P_vCap);
    DBG.printf("[PRED] d=%.2f a=%+.1f vd=%+.2f vr=%+.2f va=%+.0f -> pd=%.2f pa=%+.1f conf=%u | 用于 d=%.2f a=%+.1f\n",
               g_dEst, g_aEst, g_tagVd, g_predVdRel, g_tagVa, g_predD, g_predA,
               (unsigned)g_predConf, dCtrl, aCtrl);
  }
}

/* ==================== PART 5c  导航（航点闭环：磁航向 + 编码器里程）====================
   为什么要磁力计才做导航：航点闭环最怕航向"慢慢游走"。编码器推位姿每米会
   积累 1~3° 的航向误差，走 5 米就偏 10° 以上，转起来还会来回拧。
   磁力计给的是绝对航向，误差不随时间涨，所以位姿能一直贴着真实轨迹。

   坐标系（固定，跟导航起点对齐）：
     x 轴 = 东，y 轴 = 北，单位 m；原点 = 发导航命令那一刻的车位置
     航向 hd：0° 朝北，顺时针为正（指南针式）
   对外只暴露"相对指令"：nav = 前 dx 米、左 dy 米 —— 这样网页点一个点就能用，
   不需要知道车在世界坐标里的绝对位置。
   ============================================================================ */
static float P_navKp   = 1.60f;   /* 航向误差 → 角速度，1/s（偏 20° → 0.56 rad/s）*/
static float P_navVmax = 0.16f;   /* 巡航速度上限 m/s */
static float P_navTol  = 0.10f;   /* 到位判定半径 m */
static float P_navWmax = 0.60f;   /* 角速度上限 rad/s */

static float g_navTx = 0, g_navTy = 0;      /* 目标点（东/北，m，相对导航起点）*/
static float g_odoPrev = 0;
static uint32_t g_navT0 = 0, g_navTmo = 0;
static uint8_t  g_navStall = 0;

static void navResetPose() {
  g_posX = g_posY = 0;
  g_odoPrev = g_odoS;
}
static void navStop(const char* why) {
  /* 把“为什么结束”随状态下发：网页不能只看 nd=0，
     否则避障报警导致的停车会被误判成“到位”，把路线一段段空跳完。 */
  if      (strstr(why, "到位"))     g_navEnd = 1;
  else if (strstr(why, "避障"))     g_navEnd = 2;
  else if (strstr(why, "磁力计"))   g_navEnd = 3;
  else if (strstr(why, "急停"))     g_navEnd = 4;
  else if (strstr(why, "超时"))     g_navEnd = 5;
  else                              g_navEnd = 6;
  g_navOn = false;
  g_navD = 0;
  setTarget(0, 0);
  g_vCmd = 0;
  avReset();
  DBG.printf("[NAV] 结束：%s（位姿 %.2f, %.2f m）\n", why, g_posX, g_posY);
}

/* 位姿推进：每个控制拍用本拍里程增量 + 当前航向积分
   走过 ds，就往 (sin hd, cos hd) 方向挪 ds —— 圆弧也被切成 20ms 的小直线，误差可忽略 */
static void navPoseTick() {
  float ds = g_odoS - g_odoPrev;
  g_odoPrev = g_odoS;
  if (fabsf(ds) < 1e-5f) return;
  float hdRad;
  if (g_magOk && g_magSgn != 0) hdRad = g_magHd / MAG_R2D;
  else                          hdRad = g_odoTh;      /* 没磁力计：退回编码器航向（会漂） */
  g_posX += ds * sinf(hdRad);
  g_posY += ds * cosf(hdRad);
}

/* 发"前 dx 米、左 dy 米"过去 */
static bool navStart(float dx, float dy, float vmax) {
  if (!g_magOk) {
    DBG.println("[NAV] 没磁力计，不做航点导航（会画龙）。先发 M 看磁力计状态");
    return false;
  }
  if (g_magSgn == 0) {
    DBG.println("[NAV] 航向符号还没定：把车原地转 30° 再试（自检要动起来才判得出）");
    return false;
  }
  if (g_estop) {
    DBG.println("[NAV] 急停锁着，先发 N 解除");
    return false;
  }
  if (fabsf(dx) > 20.0f || fabsf(dy) > 20.0f || hypotf(dx, dy) > 20.0f) {
    DBG.println("[NAV] 目标太远（>20m），不发");
    return false;
  }

  /* 起新导航前先彻底停：不能把定距/台架/上一段导航的残留目标带进来。
     这一句也清 g_navOn，后面再重新置 true。 */
  stopNow();
  g_navEnd = 0;

  float hdRad = g_magHd / MAG_R2D;
  /* 车体系 → 世界系：前向 (sin hd, cos hd)，左向 (-cos hd, sin hd) */
  g_navTx = g_posX + dx * sinf(hdRad) - dy * cosf(hdRad);
  g_navTy = g_posY + dx * cosf(hdRad) + dy * sinf(hdRad);
  if (vmax > 0.02f) P_navVmax = constrain(vmax, 0.05f, 0.30f);

  g_navD = hypotf(g_navTx - g_posX, g_navTy - g_posY);
  g_navT0 = millis();
  g_navTmo = (uint32_t)(g_navD / fmaxf(P_navVmax, 0.05f) * 3500.0f + 6000.0f);
  g_navStall = 0;
  g_navOn = true;
  avReset();
  loopReset();          /* 清积分/占空比，别带上一段的残留 */
  DBG.printf("[NAV] 目标 前 %.2f 左 %.2f m（世界 %.2f, %.2f）限速 %.2fm/s 航向 %.1f°\n",
             dx, dy, g_navTx, g_navTy, P_navVmax, g_magHd);
  return true;
}

/* v12.47：软换点 —— 车还在走的时候直接换下一段目标。
   和 navStart 的区别：不 loopReset（速度环/积分接着用）、不 avReset（避障不打断）、
   不 setTarget(0,0)（不停车）。只重算目标点和超时。 */
static bool navNext(float dx, float dy, float vmax) {
  if (!g_magOk || g_magSgn == 0) return false;
  /* 软换点只允许在“正在导航”时用：MODE_REMOTE/STOP/FOLLOW 收到 navnext
     不能偷偷把 g_navOn 置 true，否则之后一切换到导航就沿用旧目标。 */
  if (g_mode != MODE_NAV || !g_navOn) {
    DBG.println("[NAV] 不在导航中，忽略软换点");
    return false;
  }
  if (g_avState == AV_ALARM || g_estop) return false;
  if (fabsf(dx) > 20.0f || fabsf(dy) > 20.0f || hypotf(dx, dy) > 20.0f) {
    DBG.println("[NAV] 软换点太远（>20m），忽略");
    return false;
  }
  g_navEnd = 0;
  float hdRad = g_magHd / MAG_R2D;
  g_navTx = g_posX + dx * sinf(hdRad) - dy * cosf(hdRad);
  g_navTy = g_posY + dx * cosf(hdRad) + dy * sinf(hdRad);
  if (vmax > 0.02f) P_navVmax = constrain(vmax, 0.05f, 0.30f);
  g_navD = hypotf(g_navTx - g_posX, g_navTy - g_posY);
  g_navT0 = millis();
  g_navTmo = (uint32_t)(g_navD / fmaxf(P_navVmax, 0.05f) * 3500.0f + 6000.0f);
  g_navStall = 0;
  g_navOn = true;
  DBG.printf("[NAV] 软换点 前 %.2f 左 %.2f m（世界 %.2f, %.2f）剩 %.2fm\n",
             dx, dy, g_navTx, g_navTy, g_navD);
  return true;
}

static void navStep(float dt) {
  if (!g_navOn) return;

  /* 安全：避障报警 / 磁力计掉线 / 急停 → 原地停 */
  if (g_avState == AV_ALARM) { navStop("避障报警"); g_mode = MODE_STOP; return; }
  if (!g_magOk)             { navStop("磁力计掉线"); g_mode = MODE_STOP; return; }
  if (g_estop)              { navStop("急停"); g_mode = MODE_STOP; return; }

  float ex = g_navTx - g_posX, ey = g_navTy - g_posY;
  float dist = hypotf(ex, ey);
  g_navD = dist;

  /* 到位：进 10cm 圈就停（迟滞靠"直接结束"，不做来回找点） */
  if (dist < P_navTol) { navStop("到位"); g_mode = MODE_STOP; return; }

  if (millis() - g_navT0 > g_navTmo) { navStop("超时（打滑/被挡/电池掉压）"); g_mode = MODE_STOP; return; }

  /* 方位角：atan2(东, 北) → 0°=北，顺时针 */
  float beta = atan2f(ex, ey) * MAG_R2D;
  float e    = magWrap180(beta - g_magHd);        /* 目标在车头顺时针多少度 */

  float v = 0, w = 0;
  if (fabsf(e) > 60.0f) {
    /* 目标在侧后方：先原地转，别画大圈（负号：w 正=左转，e 正=目标在右） */
    v = 0;
    w = (e > 0 ? -1.0f : 1.0f) * 0.45f;
    /* 原地转不动就报警：两轮都不转、时间也过了 1.5s */
    if (fabsf(g_vNow[0]) < 0.01f && fabsf(g_vNow[1]) < 0.01f && millis() - g_navT0 > 1500) {
      if (++g_navStall >= 1) DBG.println("[NAV] 想转但两轮都不动 → 查电池/顶住");
    }
  } else {
    /* 距离环：远了按限速走，近了按比例收，最后 30cm 线性减速 */
    v = P_navVmax;
    if (dist < 0.30f) v = fmaxf(0.05f, P_navVmax * dist / 0.30f);
    v = fminf(v, P_navVmax);
    /* 航向环：偏得多就少给油，斜着冲会把位置也冲过头 */
    v *= (1.0f - 0.55f * fminf(1.0f, fabsf(e) / 60.0f));
    w = -P_navKp * (e / MAG_R2D);
    float wCap = fmaxf(v, 0.05f) / fmaxf(P_turnR, WHEELBASE_M * 0.5f);
    w = constrain(w, -fminf(P_navWmax, wCap), fminf(P_navWmax, wCap));
  }

  float l, r;
  mixLR(v / MAX_SPEED_MPS, (w * WHEELBASE_M * 0.5f) / MAX_SPEED_MPS, l, r);
  setTarget(l, r);

  /* 每 2 秒一行：目标方位、当前航向、剩余距离，现场调参看这个 */
  static uint32_t logMs = 0;
  if (millis() - logMs > 2000) {
    logMs = millis();
    DBG.printf("[NAV] 剩 %.2fm 目标方位 %5.1f° 当前 %5.1f° 偏 %+5.1f° → v %.2f w %+.2f\n",
               dist, beta, g_magHd, e, v, w);
  }
}


/* ==================== PART 3b  MQTT 指令（业务层）====================
   从 PART 3 送来的一行载荷文本，在这里翻译成"要干什么"：
     mode=follow / remote / stop     切模式
     cfg=... / avd=...               调跟随参数
     vel=<左>,<右>                   直接给 m/s（闭环走）
     dist=<米>,<速度>                定距
     <l>,<r>                         老协议：-1~1，占满速的百分之几 */

// 停车去抖：单条 0,0 先挂起，250ms 内无后续才真停
static const uint32_t STOP_CONFIRM_MS = 250;   // 挂起窗口
static uint32_t g_stopPendingMs = 0;

/* 台架命令解析在 PART 6 后面定义；正式 cmd 里的 bench: 前缀也走同一套。 */
static void handleBenchCmd(String s);

/* 哪些是“会直接让车动”的遥控指令。双链路时只让当前链路驱动，
   另一条链路仍然可以 stop / 调参 / 切模式，避免两个手机互相抢方向。 */
static bool isDriveCmd(const String& s) {
  return s.startsWith("velp=") || s.startsWith("vel=") || s.startsWith("dist=") ||
         s.startsWith("nav=") || s.startsWith("navnext=") ||
         (s.indexOf('=') < 0 && s.indexOf(',') >= 0);
}

static void onMqttMessage(const String& payload, bool fromBle = false) {
  String s = payload;
  s.trim();

  /* --- v12.76 双链路切换：link=ble / link=4g；任何链路都能发，便于失联恢复 --- */
  if (s.startsWith("link=")) {
    String v = s.substring(5);
    v.trim();
    if (v == "ble" || v == "BLE") {
      if (!g_bleConnected) {
        DBG.println("[LINK] 忽略 link=ble：蓝牙还没有手机连接");
        return;
      }
      g_ctrlLink = LINK_BLE;
    } else if (v == "4g" || v == "4G") {
      g_ctrlLink = LINK_4G;
    } else {
      return;
    }
    if (g_mode == MODE_REMOTE) stopNow();   /* 切链路先停，避免旧链路最后一条速度残留 */
    g_lastCmdMs = millis();
    g_everCmd = true;
    DBG.printf("[LINK] 手动遥控链路 → %s（%s）\n",
               g_ctrlLink == LINK_BLE ? "BLE 近程" : "4G 远程",
               fromBle ? "来自蓝牙" : "来自 4G");
    return;
  }

  /* 蓝牙未接管时，4G 的驱动指令照旧；蓝牙接管后，4G 的 velp/vel 不再生效。
     反过来 link=4g 时，蓝牙也不能偷偷驱动。 */
  if (isDriveCmd(s)) {
    bool wrong = (fromBle && g_ctrlLink != LINK_BLE) ||
                 (!fromBle && g_ctrlLink != LINK_4G);
    if (wrong) {
      static uint32_t wrongLogMs = 0;
      if (millis() - wrongLogMs > 2000) {
        wrongLogMs = millis();
        DBG.printf("[LINK] 忽略%s驱动指令：当前链路是 %s\n",
                   fromBle ? "蓝牙" : "4G",
                   g_ctrlLink == LINK_BLE ? "BLE" : "4G");
      }
      return;
    }
  }
  /* 遥控模式也只能由当前链路切进去；stop/follow 等安全模式不限制 */
  if (s == "mode=remote" &&
      ((fromBle && g_ctrlLink != LINK_BLE) || (!fromBle && g_ctrlLink != LINK_4G))) {
    DBG.printf("[LINK] 忽略%s的 mode=remote：当前链路是 %s\n",
               fromBle ? "蓝牙" : "4G", g_ctrlLink == LINK_BLE ? "BLE" : "4G");
    return;
  }

  /* v12.65：测试台命令走正式 cmd（bench:M / bench:K / bench:C ...）。
     原因：4G 模块的第二个订阅 test/cmd 经常超时，M/K 看起来发了其实没到。 */
  if (s.startsWith("bench:")) {
    String b = s.substring(6);
    b.trim();
    if (b.length()) handleBenchCmd(b);
    return;
  }
  g_lastCmdMs = millis();
  g_everCmd = true;

  /* --- 模式切换：mode=follow / remote / stop --- */
  if (s.startsWith("mode=")) {
    String m = s.substring(5);
    if (m == "follow" && millis() - g_bootMs < BOOT_GUARD_MS) {
      DBG.println("[!] 上电保护中，忽略跟随指令");
      return;
    }
    /* v12.74：跟随模式不再需要网页心跳；重复 mode=follow 只清急停，不动控制状态。
       以前这里无条件 stopNow()，等于每秒清一次 PID/目标/积分，车必然一顿一顿。
       已经在网页跟随模式时，只续心跳，不动控制状态。 */
    if (m == "follow" && g_mode == MODE_FOLLOW && !g_localFollow) {
      g_estop = false;
      return;
    }
    /* 任何模式切换先把上一模式彻底停掉：定距/台架序列/导航/原始占空比
       都可能还在写 g_tgt，单纯改 g_mode 会让它们在 tickMotors 里继续生效。 */
    stopNow();
    g_navEnd = 0;            /* 切模式本身不是一次导航结束，别把上一段的 ne 带过去 */
    if (m == "follow") {
      g_mode = MODE_FOLLOW; g_fInit = false; g_moving = false;
      setTarget(0, 0);
      DBG.println("[MODE] 跟随（本地闭环）");
    } else if (m == "remote") {
      g_mode = MODE_REMOTE;
      DBG.println("[MODE] 遥控");
    } else if (m == "nav") {
      /* 只切模式、不移动：目标由随后的 nav= 给（网页"开始"时才发） */
      g_mode = MODE_NAV; g_navOn = false; g_navEnd = 0;
      setTarget(0, 0);
      DBG.println("[MODE] 导航（等 nav= 目标）");
    } else {
      g_mode = MODE_STOP; setTarget(0, 0);
      DBG.println("[MODE] 停");
    }
    g_estop = false;          /* 显式切模式解除急停 */
    g_localFollow = false;    /* 网页接管：由显式 mode/stop 控制，不再依赖心跳 */
    g_cruise = false;         /* v12.42：网页接管，本地巡航退出（否则巡航会一直覆盖目标速度） */
    if (m != "nav") { g_navOn = false; g_navD = 0; }   /* v12.44：离开导航就把航点撤掉 */
    /* 切模式必须把避障那几个"正在动作"的状态清掉，
       否则上一次的后退/换向/距离保持会跨模式残留，一进新模式先乱动一下 */
    avReset();   /* 清避障状态，别跨模式残留 */
    g_stopPending = false;
    return;
  }
  if (s == "stop") {
    bool wasNav = g_navOn;
    g_mode = MODE_STOP; g_estop = true; stopNow();
    g_navEnd = wasNav ? 4 : 0;   /* 急停打断导航时告诉网页原因，别让它拿旧 ne 继续换段 */
    DBG.println("[MODE] 急停锁存"); return;
  }

  /* --- 避障参数：avd=触发距离,退到多远,后退速度m/s[,侧向最小净距,转向角速度rad/s]
         v12.41 语义：5 个位全部还有用，对应新状态机的 P_avTrig/P_avRel/P_avRev/P_avSide/P_avSteer --- */
  if (s.startsWith("avd=")) {
    float v[5] = {0}; int n = 0, from = 4;
    while (n < 5) {
      int c = s.indexOf(',', from);
      String part = (c < 0) ? s.substring(from) : s.substring(from, c);
      v[n++] = part.toFloat();
      if (c < 0) break;
      from = c + 1;
    }
    if (n >= 3) {
      P_avTrig = constrain(v[0], 0.05f, 0.50f);
      P_avRel  = constrain(v[1], 0.30f, 0.90f);   /* 几何要求 ≥0.30，别调更低 */
      P_avRev  = constrain(v[2], 0.05f, 0.35f);   /* m/s */
      if (n >= 4) P_avSide  = constrain(v[3], 0.10f, 0.80f);
      if (n >= 5) P_avSteer = constrain(v[4], 0.05f, 0.80f);
      DBG.printf("[AVD] 触发=%.2f 退到=%.2f 后退=%.2fm/s | 侧最小=%.2f 转向=%.2frad/s\n",
                 P_avTrig, P_avRel, P_avRev, P_avSide, P_avSteer);
    }
    return;
  }

  /* --- v12.75 模糊驾驶：fz=1/0 开关，fza=积极性，fzt=转向手感 --- */
  if (s.startsWith("fz=")) {
    P_fuzzy = (s.substring(3).toInt() != 0);
    DBG.printf("[FZ] 模糊驾驶 %s\n", P_fuzzy ? "开" : "关（退回 PID）");
    return;
  }
  if (s.startsWith("fza=")) {
    P_fzAggr = constrain(s.substring(4).toFloat(), 0.60f, 1.40f);
    DBG.printf("[FZ] 积极性 %.2f\n", P_fzAggr);
    return;
  }
  if (s.startsWith("fzt=")) {
    P_fzTurn = constrain(s.substring(4).toFloat(), 0.60f, 1.40f);
    DBG.printf("[FZ] 转向手感 %.2f\n", P_fzTurn);
    return;
  }

  /* --- 短时预测参数：pred=预测秒[,角度融合比例]（100% 仍由 g_v100 管）--- */
  if (s.startsWith("pred=")) {
    int cm = s.indexOf(',', 5);
    float t = (cm < 0) ? s.substring(5).toFloat() : s.substring(5, cm).toFloat();
    float g = (cm < 0) ? P_predAGain : s.substring(cm + 1).toFloat();
    P_predT = constrain(t, 0.10f, 0.90f);
    P_predAGain = constrain(g, 0.0f, 1.0f);
    DBG.printf("[PRED] 预测 %.2fs 角度融合 %.2f（越小越稳，越大越提前）\n", P_predT, P_predAGain);
    return;
  }

  /* --- 跟随速度百分比：vp=60（100% = 两轮共用的真实满速 g_v100）--- */
  if (s.startsWith("vp=")) {
    P_vPct = constrain(s.substring(3).toFloat(), 1.0f, 100.0f);
    P_vMax = constrain(pctToMps(P_vPct), 0.0f, P_vCap);
    DBG.printf("[VP] 跟随速度 %.0f%% = %.3f m/s（100%%=%.3f，全车限速 %.3f）\n",
               P_vPct, P_vMax, g_v100, P_vCap);
    return;
  }

  if (s.startsWith("cfg=")) {
    float v[9] = {0}; int n = 0, from = 4;
    while (n < 9) {
      int c = s.indexOf(',', from);
      String part = (c < 0) ? s.substring(from) : s.substring(from, c);
      v[n++] = part.toFloat();
      if (c < 0) break;
      from = c + 1;
    }
    if (n >= 6) {
      P_dSet = constrain(v[0], 0.30f, 4.50f); P_kpD = v[1]; P_kpTh = v[2];
      P_vMax = constrain(v[3], 0.03f, MAX_SPEED_MPS); P_wMax = constrain(v[4], 0.20f, 2.00f);
      /* v12.59：cfg 第 4 位仍是 m/s（兼容旧页面）；换算成百分比，100% 封顶到 g_v100。
         新页面会再发一条 vp=，以百分比为准。 */
      P_vPct = constrain(mpsToPct(P_vMax), 1.0f, 100.0f);
      P_vMax = pctToMps(P_vPct);
      /* v[5] 是老版的"距离死区 dbD"：v12.6 起由 band（第 9 个参数）统一管，
         这里只收下占位、不参与计算，免得网页的 9 元组对不上号。 */
      if (n >= 7) P_hgt = v[6];
      if (n >= 8) P_turnR = constrain(v[7], 0.10f, 1.20f);
      if (n >= 9) P_band  = constrain(v[8], 0.05f, 0.80f);
      DBG.printf("[CFG] dSet=%.2f kpD=%.2f kpTh=%.2f vMax=%.2f wMax=%.2f band=%.2f h=%.2f R=%.2f（第6位 dbD=%.2f 已废弃，不起作用）\n",
                    P_dSet, P_kpD, P_kpTh, P_vMax, P_wMax, P_band, P_hgt, P_turnR, v[5]);
    }
    return;
  }

  /* --- 全局限速：vc=0.20（所有模式共用的速度上限，m/s）--- */
  if (s.startsWith("vc=")) {
    P_vCap = constrain(s.substring(3).toFloat(), 0.05f, MAX_SPEED_MPS);
    Preferences pf; pf.begin("car", false); pf.putFloat("vcap", P_vCap); pf.end();
    DBG.printf("[VC] 全局限速 = %.3f m/s（掉电保存）\n", P_vCap);
    return;
  }

  /* --- v12.47 软换点：navnext=前米,左米[,限速]（不打断避障、不停车）--- */
  if (s.startsWith("navnext=")) {
    if (g_mode != MODE_NAV) { DBG.println("[NAV] 软换点忽略：不在导航模式"); return; }
    float v[3] = {0}; int n = 0, from = 8;
    while (n < 3) {
      int c = s.indexOf(',', from);
      String part = (c < 0) ? s.substring(from) : s.substring(from, c);
      v[n++] = part.toFloat();
      if (c < 0) break;
      from = c + 1;
    }
    if (n < 2) return;
    navNext(v[0], v[1], (n >= 3) ? v[2] : P_navVmax);
    return;
  }

  /* --- 导航：nav=前米,左米[,限速m/s]（v12.44）
     nav= 里的"前/左"是相对车"当前位姿"的位移；世界坐标原点在上电（或台架 W）时定， */
  if (s.startsWith("nav=")) {
    float v[3] = {0}; int n = 0, from = 4;
    while (n < 3) {
      int c = s.indexOf(',', from);
      String part = (c < 0) ? s.substring(from) : s.substring(from, c);
      v[n++] = part.toFloat();
      if (c < 0) break;
      from = c + 1;
    }
    if (n < 2) return;
    bool wasEstop = g_estop;
    g_estop = false;                    /* nav= 是显式起导航，等价于先切 nav */
    if (!navStart(v[0], v[1], (n >= 3) ? v[2] : P_navVmax)) {
      if (wasEstop) g_estop = true;     /* 起导航失败就恢复原急停锁，不能借一条无效 nav= 解锁 */
      return;                           /* 磁力计没好就别切模式 */
    }
    g_cruise = false;
    g_benchRaw = false;
    g_mode = MODE_NAV;
    return;
  }
  if (s.startsWith("navstop")) { navStop("网页取消"); g_mode = MODE_STOP; stopNow(); return; }

  /* 跟随/导航模式下忽略直驱指令（由车自己算） */
  if (g_mode == MODE_FOLLOW || g_mode == MODE_NAV) return;

  /* 急停锁存期间不接受运动指令 */
  if (g_estop) return;

  /* --- 百分比直给：velp=50,50（100% = 两轮共用的真实满速 g_v100）
         遥控/接管用；跟随/导航仍由车端闭环，不接受这种直给。 --- */
  if (s.startsWith("velp=")) {
    int cm = s.indexOf(',', 5);
    if (cm < 0) return;
    float lp = s.substring(5, cm).toFloat();
    float rp = s.substring(cm + 1).toFloat();
    if (g_distMode || g_seq >= 0 || g_debugHold || g_benchRaw || g_cruise) stopNow();
    g_stopPending = false;
    if (g_mode == MODE_STOP) g_mode = MODE_REMOTE;
    setTargetPct(lp, rp);
    /* 遥控长按时网页 10 次/秒发 velp；日志只留 2 次/秒，
       否则 test/log 自己就把 4G 上行占满了。 */
    if (!logQuiet() && millis() - g_lastVelpLog >= 500) {
      g_lastVelpLog = millis();
      DBG.printf("[VELP] 左 %.0f%% 右 %.0f%%（%.3f / %.3f m/s）\n",
                 lp, rp, pctToMps(lp), pctToMps(rp));
    }
    return;
  }

  /* --- 单位是 m/s 的速度直给：vel=0.3,0.3（老协议 "l,r" 的升级版）--- */
  if (s.startsWith("vel=")) {
    int cm = s.indexOf(',', 4);
    if (cm < 0) return;
    float vl = s.substring(4, cm).toFloat();
    float vr = s.substring(cm + 1).toFloat();
    /* 手动接管/直驱前把还在跑定距、台架序列、原始占空比的状态收掉；
       否则 tickMotors 里的 distStep / bench 会在下一拍把 vel 覆盖掉。 */
    if (g_distMode || g_seq >= 0 || g_debugHold || g_benchRaw || g_cruise) stopNow();
    g_stopPending = false;           /* 新的速度指令取消挂起的 0,0 停车 */
    if (g_mode == MODE_STOP) g_mode = MODE_REMOTE;
    setTarget(constrain(vl / MAX_SPEED_MPS, -1.0f, 1.0f),
              constrain(vr / MAX_SPEED_MPS, -1.0f, 1.0f));
    DBG.printf("[VEL] 左 %.2f 右 %.2f m/s（闭环）\n", vl, vr);
    return;
  }

  /* --- 定距：dist=1.0,0.25（走 1 米，最高 0.25 m/s）--- */
  if (s.startsWith("dist=")) {
    int cm = s.indexOf(',', 5);
    float m  = (cm < 0) ? s.substring(5).toFloat() : s.substring(5, cm).toFloat();
    float vm = (cm < 0) ? 0.25f : s.substring(cm + 1).toFloat();
    if (fabsf(m) < 0.02f || fabsf(m) > 20.0f) return;
    g_mode = MODE_REMOTE;
    distStart(m, vm);
    return;
  }

  /* 停车状态下收到运动指令 → 自动进遥控 */
  if (g_mode == MODE_STOP) {
    g_mode = MODE_REMOTE;
    DBG.println("[MODE] 遥控（收到运动指令）");
  }

  int comma = s.indexOf(',');
  if (comma < 0) return;

  float l = constrain(s.substring(0, comma).toFloat(), -1.0f, 1.0f);
  float r = constrain(s.substring(comma + 1).toFloat(), -1.0f, 1.0f);

  bool isStop = (fabsf(l) < 0.01f && fabsf(r) < 0.01f);

  if (isStop) {
    /* 停车优先：定距/台架序列/原始占空比都会在下一拍把 0,0 盖回去，
       所以先收掉它们；去抖窗口只决定“再说一次确认”，不能让车继续跑。 */
    if (g_distMode || g_seq >= 0 || g_debugHold || g_benchRaw || g_cruise) stopNow();
    if (g_stopPending) {
      /* 窗口内又来一条停车 → 确认是真停车（松手时网页连发两条） */
      g_stopPending = false;
      setTarget(0, 0);
      DBG.println("[CMD] 停车（双条确认）");
    } else {
      /* 单条停车 → 挂起，等 250ms 看后续 */
      g_stopPending = true;
      g_stopPendingMs = millis();
      DBG.println("[CMD] 单条停车 → 挂起观察");
    }
  } else {
    /* 非零指令 → 取消挂起的停车，正常运行不受影响 */
    if (g_stopPending) {
      g_stopPending = false;
      DBG.println("[CMD] 挂起的停车被后续指令取消（抖动）");
    }
    /* 老 l,r 协议同样要先收掉定距/台架序列，别让它们下一拍把目标盖回去。 */
    if (g_distMode || g_seq >= 0 || g_debugHold || g_benchRaw || g_cruise) stopNow();
    setTarget(l, r);
    DBG.printf("[CMD] L=%.2f R=%.2f\n", l, r);
  }
}

/* ======================= 收：一行进来，分给谁 ======================= */

/* 台架命令解析在 PART 6 后面定义；测试台 MQTT 命令要复用同一套解析。 */
static void handleBenchCmd(String s);

/* ==================== PART 3c  BLE 近程链路（Nordic UART Service）====================
   只做“本地低延迟手动遥控”，不替代 4G：
     - 手机 BLE 写 RX：link=ble / mode=remote / velp=..,.. / cfg=.. / fz=..
     - ESP32 通知 TX：每 0.5s 一行 mode/d/a/v/lk，手机能看状态
     - 不占用 UWB/4G 的 UART 引脚，BLE 用 ESP32 内部射频
   Web Bluetooth 在安卓 Chrome/Edge 可用；iPhone Safari 不支持，见网页指南。 */
#define BLE_DEV_NAME   "FollowCart-01"
#define BLE_SVC_UUID   "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_RX_UUID    "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_TX_UUID    "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

static BLEServer*         g_bleServer = nullptr;
static BLECharacteristic* g_bleTx = nullptr;
static BLECharacteristic* g_bleRx = nullptr;
static String             g_bleLine;
static uint32_t           g_bleStateMs = 0;
static volatile bool      g_bleDiscPending = false;

/* BLE 回调跑在蓝牙协议栈任务里，不能直接改 g_mode/g_tgt。
   RX 只把命令行塞进队列，主循环 bleTick() 再调用 onMqttMessage()。 */
struct BleCmd { char s[160]; };
static QueueHandle_t g_bleQ = nullptr;

static void bleSend(const String& s) {
  if (!g_bleConnected || !g_bleTx) return;
  g_bleTx->setValue(s);
  g_bleTx->notify();
}

class BleServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    g_bleConnected = true;
    g_bleDiscPending = false;
    g_bleLine = "";
    DBG.println("[BLE] 手机已连接（Nordic UART）");
    bleSend("READY " BLE_DEV_NAME " v12.76\n");
  }
  void onDisconnect(BLEServer* s) override {
    g_bleConnected = false;
    g_bleDiscPending = true;     /* 主循环统一处理停车/切回 4G，避免跨任务改控制状态 */
    s->startAdvertising();
  }
};

class BleRxCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    String v = c->getValue();
    for (size_t i = 0; i < v.length(); i++) {
      char ch = v[i];
      if (ch == '\n' || ch == '\r') {
        String cmd = g_bleLine;
        g_bleLine = "";
        cmd.trim();
        if (cmd.length() && g_bleQ) {
          BleCmd q;
          strncpy(q.s, cmd.c_str(), sizeof(q.s) - 1);
          q.s[sizeof(q.s) - 1] = 0;
          xQueueSend(g_bleQ, &q, 0);
        }
      } else if (g_bleLine.length() < 150) {
        g_bleLine += ch;
      }
    }
  }
};

static void bleInit() {
  g_bleQ = xQueueCreate(8, sizeof(BleCmd));
  BLEDevice::init(BLE_DEV_NAME);
  BLEDevice::setMTU(247);
  g_bleServer = BLEDevice::createServer();
  g_bleServer->setCallbacks(new BleServerCB());

  BLEService* svc = g_bleServer->createService(BLE_SVC_UUID);
  g_bleRx = svc->createCharacteristic(
      BLE_RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  g_bleRx->setCallbacks(new BleRxCB());

  g_bleTx = svc->createCharacteristic(BLE_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  g_bleTx->addDescriptor(new BLE2902());

  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(BLEUUID(BLE_SVC_UUID));
  adv->setScanResponse(true);
  adv->start();
  DBG.printf("[BLE] 广播中：%s（服务 %s）\n", BLE_DEV_NAME, BLE_SVC_UUID);
}

static void bleTick() {
  /* 先处理断开：如果当时是 BLE 接管，停车并自动切回 4G */
  if (g_bleDiscPending) {
    g_bleDiscPending = false;
    DBG.println("[BLE] 手机断开");
    if (g_ctrlLink == LINK_BLE) {
      if (g_mode == MODE_REMOTE) stopNow();
      g_ctrlLink = LINK_4G;
      DBG.println("[LINK] BLE 断开 → 自动切回 4G 远程");
    }
  }

  /* BLE 回调只入队，这里在主循环里解析，和 MQTT 共用同一套业务逻辑 */
  if (g_bleQ) {
    BleCmd q;
    while (xQueueReceive(g_bleQ, &q, 0) == pdPASS) {
      DBG.printf("[BLE] > %s\n", q.s);
      onMqttMessage(String(q.s), true);
    }
  }

  if (!g_bleConnected) return;
  uint32_t now = millis();
  if (now - g_bleStateMs < 500) return;
  g_bleStateMs = now;
  char b[180];
  snprintf(b, sizeof(b), "mode=%s,d=%.2f,a=%.1f,v=%.2f,lk=%s\n",
           modeName(),
           g_fInit ? g_dEst : g_uwbD,
           g_fInit ? g_aEst : g_uwbA,
           0.5f * (g_spdL + g_spdR),
           g_ctrlLink == LINK_BLE ? "ble" : "4g");
  bleSend(String(b));
}

/* +MSUB 的两种格式都兼容：
     带引号：  +MSUB: "fcf65430816b/cmd",9 byte,"0.50,0.50"
     不带引号：+MSUB: "fcf65430816b/cmd",9 byte,0.50,0.50     ← 这个模块实测是这种
   共同点：真正的载荷都在最后一个 "byte," 后面。 */
static void mqttOnLine(const String& line) {
  String p;
  bool fromTestCmd = (line.indexOf(TOPIC_TEST_CMD) >= 0);

  int b = line.indexOf("byte,");
  if (b >= 0) {
    p = line.substring(b + 5);
  } else {
    int q1 = line.indexOf('"'), q2 = line.lastIndexOf('"');
    if (q1 >= 0 && q2 > q1) {
      int q3 = line.lastIndexOf('"', q2 - 1);
      p = (q3 > q1) ? line.substring(q3 + 1, q2) : line.substring(q1 + 1, q2);
    }
  }

  p.trim();
  if (p.startsWith("\"") && p.endsWith("\"")) p = p.substring(1, p.length() - 1);
  p.trim();
  if (p.length() == 0) return;

  /* 测试台台架串口：同一套 handleBenchCmd，效果和 USB 串口敲一样。
     注意：z/h/k/w/j 这类需要按键/标定的命令在 MQTT 下没有物理按键，
     会按串口超时逻辑等待；测试台优先用 i/y/u/G/s/g/v/P/pred= 这些。 */
  if (fromTestCmd) {
    handleBenchCmd(p);
    return;
  }

  onMqttMessage(p);
}

/* 4G 串口每读到一行，走这里。
   在线 → 交给业务层（心跳 / 指令 / 上报错误）
   连接中 → 交给连接状态机
   这样"链路"和"业务"永远不互相污染。 */
static void connFeed(const String& raw) {
  String line = raw;
  line.trim();
  if (line.length() == 0) return;

  /* 定位数据先认：NMEA（$GNGGA…）和 +CGNSINF/+CGPSINFO 都不是给 MQTT 的 */
  if (gnssFeedLine(line)) return;
  /* GNSS 自己发的 AT 命令的回包：吃掉，不算"上报失败" */
  if (g_gpsQuiet && (line == "OK" || line == "ERROR" || line.indexOf("CME ERROR") >= 0)) {
    if (line == "OK") { g_hbAck = true; g_hbMiss = 0; }
    g_gpsQuiet--;
    return;
  }

  if (g_cs == CS_ONLINE) onlineOnLine(line);
  else                   connOnLine(line);
}

// ============================ PART 6  启动与台架 ============================
void setup() {
  Serial.begin(115200);
  delay(200);

  /* v12.43：这里原来是开 WiFi 热点（car-debug）+ Telnet:23，已删除。
     只剩 USB 串口一条调试通道，少一个射频在持续发射 = 少一份发热。 */

  /* 读出上次网页设的全局限速（没存过就用实测满速） */
  {
    Preferences pf; pf.begin("car", true);
    P_vCap = constrain(pf.getFloat("vcap", MAX_SPEED_MPS), 0.05f, MAX_SPEED_MPS);
    pf.end();
  }

  /* 先把所有电机控制脚拉低，再启 PWM —— 上电绝不转 */
  pinMode(PIN_AIN1, OUTPUT); digitalWrite(PIN_AIN1, LOW);
  pinMode(PIN_AIN2, OUTPUT); digitalWrite(PIN_AIN2, LOW);
  pinMode(PIN_BIN1, OUTPUT); digitalWrite(PIN_BIN1, LOW);
  pinMode(PIN_BIN2, OUTPUT); digitalWrite(PIN_BIN2, LOW);
  pinMode(SONAR_TRIG, OUTPUT);
  digitalWrite(SONAR_TRIG, LOW);
  for (int i = 0; i < SONAR_N; i++) {
    pinMode(SONAR_ECHO[i], INPUT);
    /* 三路并行捕获：CHANGE 中断，上升沿记时、下降沿算宽（34/36/39 支持中断） */
    attachInterruptArg(SONAR_ECHO[i], sonarEchoIsr, (void*)(intptr_t)i, CHANGE);
  }

  pinMode(PIN_LED, OUTPUT);
  pwmInit();
  pwmWrite(CH_A, PIN_PWMA, 0);
  pwmWrite(CH_B, PIN_PWMB, 0);
  applyMotors(0, 0);
  stopNow();                       /* 再确认一次：刹车停 */
  g_bootMs = millis();             /* 上电保护计时起点 */
#if USE_ENCODER
  encInit();
#endif
#if USE_MPU
  mpuInit();                       /* 静止 1 秒做零偏标定，见 mpuInit */
  g_gyroSign = MPU_GYRO_SIGN;      /* 初值；运行中若自检发现反号会自动翻转，发 Y 可看当前值 */
  magInit();                       /* v12.44：磁力计（要在 mpuInit 之后，旁路已开） */
  navResetPose();                  /* 导航坐标系从当前位置起步 */
#endif

  /* v12.58：4G 一次全量 JSON 约 900B，默认 256B TX 缓冲会让 gsm.print() 阻塞，
     控制环每 500ms 被拖住几十毫秒，表现就是“一顿一顿”。
     先加大 TX 缓冲，让上报只入队、不阻塞控制。 */
  gsm.setTxBufferSize(4096);
  gsm.setRxBufferSize(2048);       /* v12.71：4G 一次吐多行时不丢 URC */
  gsm.begin(GSM_BAUD, SERIAL_8N1, GSM_RX, GSM_TX);
  uwb.setRxBufferSize(2048);       /* v12.71：UWB 20Hz 帧先落在 1KB 缓冲，控制环忙也不丢 */
  uwb.begin(UWB_BAUD, SERIAL_8N1, UWB_RX, UWB_TX);

  DBG.println();
  DBG.println("# esp32-4g-car + bench");
  DBG.printf("# %s  4G=%d/%d@%ld  电机=%d,%d,%d,%d,%d,%d\n", FW_VER,
                GSM_RX, GSM_TX, GSM_BAUD, PIN_PWMA, PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2, PIN_PWMB);
  DBG.printf("# 避障 %s  已接 %d 路  触发 %.2fm\n",
                g_avoidOn ? "开" : "关", SONAR_N, P_avTrig);
#if USE_ENCODER
  DBG.printf("# 编码器 启用  c1→右轮(18/19) c2→左轮(35/4)  符号 L%+d R%+d\n",
                ENC_L_SIGN, ENC_R_SIGN);
  DBG.printf("# %d tick/圈  轮径 %.1f mm  %.4f mm/tick\n",
                (int)PULSES_PER_ROUND, (float)WHEEL_R_MM, MM_PER_TICK);
  DBG.printf("# 速度闭环 周期 %lums  KP %.2f  KI %.2f  起转补偿 %.2f\n",
                (unsigned long)CTRL_MS, KP_SPD, KI_SPD, MIN_DUTY);
#else
  DBG.println("# 编码器 未启用");
#endif
#if USE_MPU
  DBG.printf("# 陀螺 %s\n", g_mpuOk ? "MPU6050 启用（角度预测用陀螺）"
                                       : "未接（角度预测用编码器）");
#endif
  DBG.printf("# broker %s:%d  client %s\n", MQTT_HOST, MQTT_PORT, CLIENT_ID);
  DBG.printf("# 满速 %.3f m/s（左 %.3f 右 %.3f，h 实测）  轮距 %.2f m  全局限速 %.3f m/s\n",
                MAX_SPEED_MPS, MAX_SPEED_L, MAX_SPEED_R, WHEELBASE_M, P_vCap);
  DBG.println("# 台架命令:");
  DBG.println("#   行走  g <米> [速度]  定距直走（例 g 1.0 或 g 0.5 0.15）");
  DBG.println("#         v 0.15 0.5      线速度+角速度（闭环，真按 m/s 走）");
  DBG.println("#         a 0.3 / b 0.3   单轮：a=右轮 b=左轮（0.3 = 30% 满速）");
  DBG.println("#         f 前进0.3 | q 后退0.3（保持，发 s 停）");
  DBG.println("#   跟随  F 跟随开关（本地，无心跳不停）| P <距离> <速度> [kpD] [kpTh] 原地调参");
  DBG.println("#         N 本地巡航开关（0.10m/s 前进 + 避障，不用网不用标签，再发 N 停）");
  DBG.println("#         t 自动序列 | s 停 | o 120 120 原始占空比");
  DBG.println("#   闭环  p 状态表 | n 改参数 | A 跟随加速度 | Q 设真实满速 | l 里程清零");
  DBG.println("#   标定  z 死区扫描 | h [秒] 满速（默认5，小场地发 h 2）| H 0→满速加速（取一半）| k 单圈 | d 里程 | y 参数 | c 标定起点");
  DBG.println("#   其他  i 系统信息 | r 强制重连 | u UWB | e 编码器 | w 引脚活动 | j 引脚自检 | x 避障 | m 4G监听");
  DBG.println("#         G 陀螺监视（三轴 °/s）| U 超声监视（前/左/右，-- = 无回波）| S I2C 扫描 | D MPU 自检");
  DBG.println("#         E 编码器监视（两轮 目标/实测/占空比 + 两轮差，查打滑丢沿）| p 闭环状态快照");
  DBG.println("#         Y 角度融合体检（UWB 距离/偏角/估计）");
  DBG.println("#         V 自检（编码器/陀螺/三路超声，每 0.2s 一行）");
  DBG.println("#         T df dl dr 假数据注入测状态机（架空，T 单独发关闭）");
  DBG.println("#   磁/导航 M 磁力计状态 | C 转圈标定 | K 车头对正北记零偏");
  DBG.println("#         W 前米 左米 [限速] 发一个航点（例 W 1.0 0.5）| X 取消导航");
  DBG.println("#   定位  L GNSS 状态（经纬度/卫星/来源/最后一行原始数据）");

  /* 4G 启动交给连接引擎（不阻塞，避免电机在 delay 里"冻住"）*/
  bleInit();          /* v12.76：BLE 近程链路，和 4G 并行 */
  csEnter(CS_BOOT);
}

// 台架命令（USB 串口，与 4G 的 UART1 不冲突）
static String   g_cmdBuf;
static uint32_t g_seqMs = 0;

/* (v m/s, w rad/s) → 归一化左右轮目标 */
static void setVW(float v, float w) {
  float vn   = v / MAX_SPEED_MPS;
  float wEff = w * WHEELBASE_M / 2.0f / MAX_SPEED_MPS;
  g_debugHold = true;                 // 台架模式下不走超时停车
  g_stopPending = false;
  setTarget(vn - wEff, vn + wEff);
  DBG.printf("[VW] v=%.2f m/s  w=%.2f rad/s  →  L=%.2f  R=%.2f\n",
                v, w, g_tgtL, g_tgtR);
}

struct BenchStep { const char* name; float v; float w; uint16_t ms; };
static const BenchStep BSEQ[] = {
  { "前进 0.15 m/s",         0.15f,  0.0f, 2000 },
  { "停 1 秒",               0.00f,  0.0f, 1000 },
  { "原地左转 1.0 rad/s",    0.00f,  1.0f, 2000 },
  { "停 1 秒",               0.00f,  0.0f, 1000 },
  { "原地右转 1.0 rad/s",    0.00f, -1.0f, 2000 },
  { "停 1 秒",               0.00f,  0.0f, 1000 },
  { "前进+左转（弧线）",     0.12f,  0.5f, 3000 },
  { "停",                    0.00f,  0.0f, 0    },
};
static const int BSEQ_N = sizeof(BSEQ) / sizeof(BSEQ[0]);

static void seqStart() {
  stopNow();                       /* 清掉定距/导航/台架直驱，序列从停车态开始 */
  g_benchRaw = false;
  g_mode = MODE_STOP;
  g_seq = 0; g_seqMs = millis();
  DBG.println("\n===== 自动序列开始（对照仿真） =====");
  setVW(BSEQ[0].v, BSEQ[0].w);
  DBG.printf(">>> [1/%d] %s\n", BSEQ_N - 1, BSEQ[0].name);
}

static void seqUpdate() {
  if (g_seq < 0 || g_seq >= BSEQ_N - 1) return;
  if (millis() - g_seqMs < BSEQ[g_seq].ms) return;

  g_seq++; g_seqMs = millis();
  if (g_seq >= BSEQ_N - 1) {
    DBG.println(">>> 序列结束");
    stopNow();
    g_debugHold = false;
    g_seq = -1;
    return;
  }
  setVW(BSEQ[g_seq].v, BSEQ[g_seq].w);
  DBG.printf(">>> [%d/%d] %s\n", g_seq + 1, BSEQ_N - 1, BSEQ[g_seq].name);
}

/* 等一个按键，超时返回 false。
   v12.43：WiFi/Telnet 通道已删，现在只认 USB 串口。
   为什么还要这个函数：原来的 k 命令死等 Serial.available()，
   一旦没字符就整个 loop 卡死在里面，tickMotors 不再刷新，电机却还保持上一拍的占空比转着，
   车会自己跑掉。现在最多等 30 秒，等不到就取消，并且进来之前先停车。 */
static bool waitAnyKey(uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) {
    if (Serial.available()) { Serial.read(); return true; }
    delay(10);
  }
  return false;
}

static void handleBenchCmd(String s) {
  s.trim();
  if (!s.length()) return;
  /* v12.71：测试页在线心跳。测试页每 2s 发一次 teston，固件续 4s；
     页面关闭/断网后自动静默。必须在按首字母分发之前处理，
     否则 "teston" 会被当成台架 t（自动序列）命令。 */
  if (s == "teston") {
    if (!testUplinkOn()) logQueueClear();   /* 刚打开页面：丢掉积压旧日志，从新的一行开始 */
    g_testLogUntil = millis() + 4000;
    return;
  }
  if (s == "testoff") {
    g_testLogUntil = 0;
    logQueueClear();
    return;
  }
  char c = s.charAt(0);
  String rest = s.substring(1); rest.trim();

  /* 停车：唯一一个"立刻停、什么都清"的键 */
  if (c == 's') {
    g_benchRaw = false; g_rawMode = false; g_rawL = g_rawR = 0;
    g_seq = -1; g_debugHold = false; g_stopPending = false;
    g_localFollow = false;
    g_mode = MODE_STOP;
    g_navD = 0;
    stopNow();
    DBG.println("[DBG] 停车");
    return;
  }
  /* 急停锁着时，所有会直接给轮子速度的台架键都拒绝；
     要恢复运动，先发 N 解除（F/W 是显式切模式/起导航，自己会解除）。 */
  if (g_estop && (c == 'f' || c == 'q' || c == 't' || c == 'h' ||
                  c == 'z' || c == 'a' || c == 'b' || c == 'v' ||
                  c == 'o' || c == 'g')) {
    DBG.println("[DBG] 急停锁着，先发 N 解除");
    return;
  }
  /* 台架单条动作：一直保持，直到发 s（旧版这里还夹着一段永远走不到的代码） */
  if (c == 'f') {
    /* v12.42：不再置 g_benchRaw —— 台架往前开也必须过避障，否则现场一挡就顶上去，
       人会以为"避障没启动"，其实是这条台架命令把避障整段跳过了。 */
    stopNow();                       /* 先清掉定距/导航/原始占空比的残留 */
    g_seq = -1; g_mode = MODE_STOP; g_benchRaw = false;
    g_cruise = false;
    g_debugHold = true; g_stopPending = false;
    setTarget(0.3f, 0.3f);
    DBG.println("[DBG] 前进 0.3（发 s 停）");
    DBG.println("      避障照常生效：前方 0.30m 内会自己后退-比较-转");
    return;
  }
  if (c == 'q') {
    stopNow();
    g_seq = -1; g_mode = MODE_STOP; g_benchRaw = false;
    g_cruise = false;
    g_debugHold = true; g_stopPending = false;
    setTarget(-0.3f, -0.3f);
    DBG.println("[DBG] 后退 0.3（发 s 停）");
    DBG.println("      注意：后退没有后方传感器，随时准备 s；侧向贴脸时避障会接管");
    return;
  }
  /* 大写 F：不接 4G 也能本地进跟随（台架调 UWB 用）。
     旧版这里是小写 f，但被上面的"前进 0.3"抢走了，永远走不到 —— 改成大写区分开。 */
  if (c == 'F') {
    if (g_mode != MODE_FOLLOW) g_estop = false;   /* 显式切模式：解除急停 */
    stopNow();                                   /* 清掉定距/导航/序列，别让它们继续写目标 */
    g_mode = (g_mode == MODE_FOLLOW) ? MODE_STOP : MODE_FOLLOW;
    g_localFollow = (g_mode == MODE_FOLLOW);
    g_benchRaw = false; g_debugHold = false;
    g_cruise = false;
    g_fInit = false; g_moving = false; setTarget(0, 0);
    avReset();
    g_stopPending = false;
    DBG.printf("[MODE] %s\n", g_mode == MODE_FOLLOW ? "跟随（本地，不发心跳也不会停）" : "停");
    return;
  }
  /* 大写 N：本地巡航（v12.42）。不要 4G、不要网页、不要 UWB 标签，
     自己 0.10m/s 慢慢往前挪，遇障走"后退-比较-转"，纯粹用来验证避障在本地能跑。
     再发一次 N 退出。 */
  if (c == 'N') {
    g_cruise = !g_cruise;
    if (g_cruise) {
      stopNow();                  /* 先清掉定距/导航/序列，再进入本地巡航 */
      g_cruise = true;            /* stopNow 会清 g_cruise，这里重新置位 */
      g_mode = MODE_STOP; g_benchRaw = false; g_debugHold = true;
      g_stopPending = false; g_estop = false;
      avReset();
      DBG.println("[MODE] 本地巡航 开：0.10m/s 前进 + 避障，完全离线（再发 N 停）");
    } else {
      stopNow();
      DBG.println("[MODE] 本地巡航 关，已停车");
    }
    return;
  }
  if (c == 't') { seqStart(); return; }
  /* ---- v12.44 磁力计与导航 ---- */
  if (c == 'M') { g_logQuietUntil = millis() + 3000; logQueueClear(); magInfo(); return; }
  if (c == 'L') { gnssInfo(); return; }     /* v12.46：多模定位状态 */
  if (c == 'C') { g_logQuietUntil = millis() + 3000; logQueueClear(); magCalToggle(); return; }
  if (c == 'K') { g_logQuietUntil = millis() + 2000; logQueueClear(); magZeroNow(); return; }
  if (c == 'W') {                     /* W 前米 左米 [限速] —— 台架直接发一个航点 */
    float a = 0, b = 0, v = 0;
    int n = sscanf(rest.c_str(), "%f %f %f", &a, &b, &v);
    if (n >= 2) {
      bool wasEstop = g_estop;
      g_estop = false;                /* W 是显式起导航，等价于网页切 nav */
      navResetPose();                 /* 台架以"现在这里"为原点，方便量一段距离 */
      if (navStart(a, b, (n >= 3) ? v : P_navVmax)) {
        g_mode = MODE_NAV; g_debugHold = true; g_cruise = false;
        g_benchRaw = false; g_stopPending = false;
        DBG.println("      发 X 取消");
      } else if (wasEstop) {
        g_estop = true;               /* 起导航失败，恢复原急停锁 */
      }
    } else {
      DBG.println("[NAV] 用法：W 前米 左米 [限速]   例：W 1.0 0.5 0.15");
    }
    return;
  }
  if (c == 'X') {
    if (g_navOn) navStop("台架取消");
    g_mode = MODE_STOP; g_debugHold = false;
    stopNow();
    DBG.println("[NAV] 已取消并停车");
    return;
  }
  if (c == 'G') {                     /* 陀螺监视：装 MPU 后验证接线和方向用 */
    g_gyroMon = !g_gyroMon;
    DBG.printf("[陀螺] 监视 %s%s\n", g_gyroMon ? "开" : "关",
                  g_gyroMon ? "：每 0.2s 打一行 陀螺Z + UWB 距离/偏角，手向左转 Z 应为正；再发 G 关闭" : "");
    return;
  }
  if (c == 'Y') {                     /* 角度融合体检：查"拐弯冲过头"先看这一行 */
    /* 偏差 = UWB 偏角本身（相对车头 0°，左正右负），就是控制器要消掉的那个量 */
    DBG.printf("[ANG] 距离 %.2f m | UWB 偏角 %+.1f°（相对车头 0°，左正右负）\n",
               g_uwbD, g_uwbA);
    DBG.printf("[ANG] 融合估计 %+.1f° | 估计-UWB %+.1f° | 车体角速度 %+.1f°/s\n",
               g_aEst, wrap180(g_aEst - g_uwbA),
               g_mpuOk ? g_gyroZ / DEG2RAD : 0.0f);
    DBG.printf("[ANG] 好帧 %u 野值 %u 连拒 %u | 一致性 反号 %u 同号 %u\n",
               (unsigned)g_uwbGood, (unsigned)g_uwbBad, (unsigned)g_rejRun,
               (unsigned)g_signGood, (unsigned)g_signBad);
    DBG.println("[ANG] 判读：原地左转时陀螺为正、UWB 偏角往负方向变小（标签往车头右边跑）；"
                "正常时 估计-UWB 应在 ±5° 内");
    return;
  }
  if (c == 'E') {                     /* 编码器实时监视：查两轮打滑/不同步/丢沿 */
    g_encMon = !g_encMon;
    DBG.printf("[ENC] 监视 %s%s\n", g_encMon ? "开" : "关",
               g_encMon ? "：每 0.2s 一行 目标/实测/占空比 + 两轮差；车动着最有意义，再发 E 关闭" : "");
    return;
  }
  if (c == 'U') {                     /* 超声监视：接线时盯三路距离用 */
    g_sonarMon = !g_sonarMon;
    DBG.printf("[超声] 监视 %s%s\n", g_sonarMon ? "开" : "关",
               g_sonarMon ? "：每 0.2s 打一行 前/左/右，-- 表示没回波；每 5s 自动体检一次，"
                            "哪一路 0 回波会直接告警；再发 U 关闭" : "");
    return;
  }
#if USE_MPU
  if (c == 'D') { mpuDump(); return; }   /* 自检：ID/配置/温度/三轴/噪声 一次打完 */
  if (c == 'S') {                     /* I2C 扫描：查线/地址，接 MPU 第一步先发这个 */
    DBG.printf("[I2C] 扫描 SDA=%d SCL=%d ...\n", MPU_SDA, MPU_SCL);
    int n = 0;
    for (uint8_t a = 0x08; a < 0x78; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0) { DBG.printf("        发现设备 0x%02X\n", a); n++; }
    }
    if (!n) DBG.println("[I2C] 一个设备都没有 → 查 SDA/SCL 是否接反、VCC 是否 3V3、GND 是否共地");
    else    DBG.printf("[I2C] 共 %d 个设备（MPU6050 应为 0x68 或 0x69）\n", n);
    return;
  }
#endif
  if (c == 'x') {
    g_avoidOn = !g_avoidOn;
    avReset();                          /* 开关切换清状态，别带着旧阶段回来 */
    DBG.printf("[避障] %s\n", g_avoidOn ? "开" : "关");
    return;
  }
  if (c == 'V') {                       /* 传感器/执行器自检：一行看全 */
    g_selfTest = !g_selfTest;
    DBG.printf("[自检] %s\n", g_selfTest ? "开（每 0.2s 一行）" : "关");
    return;
  }
  if (c == 'T') {                       /* 假数据注入：架空车就能验证状态机 */
    float a, b, d;
    if (sscanf(rest.c_str(), "%f %f %f", &a, &b, &d) == 3) {
      g_testDf = a; g_testDl = b; g_testDr = d;
      g_avTestMode = true;
      avReset();
      DBG.printf("[测试] 假数据 前=%.2f 左=%.2f 右=%.2f（避障按这个跑，T 单独发关闭）\n", a, b, d);
    } else {
      g_avTestMode = false;
      avReset();
      DBG.println("[测试] 关闭假数据，回到真实超声");
    }
    return;
  }
  if (c == 'i') {
    DBG.println();
    DBG.println("========== 系统信息 ==========");
    DBG.printf("  固件        %s\n", FW_VER);
    DBG.printf("  4G          GPIO%d/%d @ %ld  重连 %lu 轮  当前 %s\n",
                  GSM_RX, GSM_TX, GSM_BAUD, (unsigned long)g_restartCount, csName());
    DBG.printf("  MQTT        %s  订阅 %s  上报 %s\n",
                  g_ready ? "在线" : "未连上", TOPIC_CMD, PUB_STATE ? "开" : "关");
    DBG.printf("  UWB         GPIO%d/%d  帧数 %lu\n", UWB_RX, UWB_TX, (unsigned long)g_uwbFrames);
    DBG.printf("  超声波      %d 路  前 %s | 左 %s | 右 %s （-- = 无回波）\n",
                  SONAR_N, sonarTxt(g_sonar[0]), sonarTxt(g_sonar[1]), sonarTxt(g_sonar[2]));
    DBG.printf("  避障        %s   状态 %s   触发<%.2fm  退到>%.2fm  后退 %.2fm/s\n",
                  g_avoidOn ? "开" : "关", avName(), P_avTrig, P_avRel, P_avRev);
    DBG.printf("  侧向        最小可转 %.2fm（<0.20 只给 10°，>0.31 给 30°）  转向 %.2frad/s\n",
                  P_avSide, P_avSteer);
    DBG.printf("  本轮转角    %.1f°  后退里程 %.2fm  重试 %d  测试模式 %s\n",
                  g_yawDeg, g_backOdo, g_backRetry, g_avTestMode ? "开" : "关");
    DBG.printf("  转向        PD  Kp %.2f  Kd %.2f  最小半径 %.2fm  角加速度 %.1f\n",
                  P_kpTh, P_wD, P_turnR, P_wSlew);
    DBG.printf("  模式        %s\n", modeNameCN());
    DBG.printf("  磁力计      %s  航向 %6.1f°  符号 %+d  |B| %.1f uT\n",
                  g_magOk ? "在线" : "未接", g_magHd, g_magSgn, g_magB);
    DBG.printf("  导航        %s  目标(%.2f,%.2f) 位姿(%.2f,%.2f) 剩 %.2fm\n",
                  g_navOn ? "进行中" : "待机", g_navTx, g_navTy, g_posX, g_posY, g_navD);
    DBG.printf("  急停锁存    %s\n", g_estop ? "是（切模式才解除）" : "否");
    DBG.printf("  速度闭环    KP %.2f / KI %.2f / 起转补偿 %.2f / 周期 %lums\n",
                  KP_SPD, KI_SPD, MIN_DUTY, (unsigned long)CTRL_MS);
    DBG.printf("  实测速度    左 %+.3f  右 %+.3f m/s   占空比 %.2f / %.2f\n",
                  g_vNow[0], g_vNow[1], g_duty[0], g_duty[1]);
    DBG.printf("  定距        %s\n", g_distMode ? "进行中" : "待机");
    DBG.printf("  电机方向    A=右轮(dir=%d)  B=左轮(dir=%d)\n",
                  RIGHT_DIR, LEFT_DIR);
    DBG.println("==============================");
    return;
  }
  if (c == 'o') {
    stopNow();                     /* 原始占空比也先清掉定距/导航/序列 */
    if (rest.length() == 0) {
      g_rawMode = false; g_rawL = g_rawR = 0;
      g_benchRaw = false;          /* 别忘了这一句：否则后面的命令仍然在"绕过避障"状态 */
      applyRawLR(0, 0);
      DBG.println("[RAW] 退出原始模式，已停车（避障重新生效）");
      return;
    }
    int sp = rest.indexOf(' ');
    if (sp < 0) { DBG.println("用法: o <左> <右>   例: o 120 120  范围 -255~255"); return; }
    g_rawL = rest.substring(0, sp).toInt();
    g_rawR = rest.substring(sp + 1).toInt();
    g_rawL = constrain(g_rawL, -255, 255);
    g_rawR = constrain(g_rawR, -255, 255);
    g_rawMode = true;
    g_benchRaw = true;
    DBG.printf("[RAW] 左 %d (%.0f%%)  右 %d (%.0f%%)\n",
                  g_rawL, g_rawL * 100.0f / 255.0f, g_rawR, g_rawR * 100.0f / 255.0f);
    return;
  }
  if (c == 'z') {
    /* 与 test_motor_encoder_v2.ino 的 d 命令同一套：0→60%，每档 400 ms，
       用编码器 tick 自动判定转没转，左右轮各自给结果 */
    DBG.println();
    DBG.println("=== 死区扫描：占空比 0→60%，每档 400 ms（两轮悬空）===");
    stopNow();                       /* 标定前把定距/导航/序列全部停掉 */
    g_mode = MODE_STOP; setTarget(0, 0);

    int startL = -1, startR = -1;
    for (int k = 0; k <= 60; k += 2) {
      setLeftN(k / 100.0f);
      setRightN(k / 100.0f);
      delay(20);

      long l0, r0;
      readTicks(r0, l0);              /* c1=右，c2=左 */
      delay(400);
      long l1, r1;
      readTicks(r1, l1);

      long dR = labs(r1 - r0), dL = labs(l1 - l0);
      if (startL < 0 && dL >= 3) startL = k;
      if (startR < 0 && dR >= 3) startR = k;

      DBG.printf("  %2d%%  左 tick=%3ld %s   右 tick=%3ld %s\n",
                    k, dL, dL >= 3 ? "转" : (dL > 0 ? "动" : "  "),
                    dR, dR >= 3 ? "转" : (dR > 0 ? "动" : "  "));
    }
    loopReset();
    stopAll();

    DBG.println("[结果]");
    DBG.printf("  左轮起转占空比 %d %%\n", startL);
    DBG.printf("  右轮起转占空比 %d %%\n", startR);
    if (startL >= 0 && startR >= 0)
      DBG.printf("  左右差 %d %%  %s\n", abs(startL - startR),
                    abs(startL - startR) > 15 ? "(>15% 两电机不一致，走直线要补偿)" : "(OK)");
    else
      DBG.println("  有轮子 60% 都没转：查 VM 12V / STBY 是否拉高 / 电机线");
    DBG.println("  判定：15~35% 正常 / <10% 太灵敏 / >45% 偏重或供电弱");
    DBG.println("----------------------------------------");
    return;
  }
  if (c == 'H') { accelTest(); return; }
  if (c == 'h') {
    /* h [秒]：小实验室发 h 2 或 h 3，不用 5 秒跑太远 */
    float sec = (rest.length() > 0) ? rest.toFloat() : 5.0f;
    sec = constrain(sec, 1.0f, 5.0f);
    DBG.println();
    DBG.printf("=== 满速测试：全速 %.1f 秒（前方留 %.1f m 空地）===\n", sec, sec * 0.35f + 0.3f);
    stopNow();                       /* 标定前把定距/导航/序列全部停掉 */
    g_mode = MODE_STOP; setTarget(0, 0);
    setLeftN(1.0f);
    setRightN(1.0f);
    delay(500);                      /* 先让它起转，测后面的平台段，不把加速段算进满速 */
    long c1a = g_c1, c2a = g_c2;
    uint32_t t0 = millis();
    delay((uint32_t)(sec * 1000.0f > 500 ? sec * 1000.0f - 500 : 500));
    loopReset();
    stopAll();
    float dt = (millis() - t0) / 1000.0f;
    float dR = (g_c1 - c1a) * MM_PER_TICK / 1000.0f;
    float dL = (g_c2 - c2a) * MM_PER_TICK / 1000.0f;
    DBG.printf("  右轮 %.3f m   左轮 %.3f m   用时 %.2f s\n", dR, dL, dt);
    DBG.printf("  右轮 %.3f m/s  左轮 %.3f m/s\n", dR / dt, dL / dt);
    DBG.printf("[结果] 满速 ≈ %.3f m/s（固件现用 %.3f / 左 %.3f / 右 %.3f）\n",
                  (dR + dL) * 0.5f / dt, MAX_SPEED_MPS, MAX_SPEED_L, MAX_SPEED_R);
    DBG.printf("[改法] 相差 >5%% 就把 MAX_SPEED_MPS 改 %.3f、MAX_SPEED_L 改 %.3f、MAX_SPEED_R 改 %.3f，\n"
                  "       再把 P.vCap 默认值改成 %.3f（或网页设置里拖一次也行）\n",
                  (dR + dL) * 0.5f / dt, dL / dt, dR / dt, (dR + dL) * 0.5f / dt);
    DBG.println("----------------------------------------");
    return;
  }
  if (c == 'c') {
    g_calC1 = g_c1; g_calC2 = g_c2; g_calRun = true;
    DBG.println();
    DBG.println("===== 里程标定开始 =====");
    DBG.println("1) 先别动：等 5 秒后发 d，看静止时计数涨不涨");
    DBG.println("2) 再用手把车沿直线推一段（如 0.80 m），然后发 d 0.8");
    DBG.println("------------------------");
    return;
  }
  if (c == 'd') {
    if (!g_calRun) { DBG.println("先发 c 开始标定"); return; }
    /* 距离可选：d 0.8 表示推了 0.8 米；不带参数按 1.0 米算 */
    float dist = (rest.length() > 0) ? rest.toFloat() : 1.0f;
    if (dist <= 0.05f || dist > 10.0f) dist = 1.0f;

    long n1 = g_c1 - g_calC1, n2 = g_c2 - g_calC2;
    float revs = dist / (2.0f * PI * WHEEL_R);
    DBG.println();
    DBG.printf("位移 %.2f m   计数1 %+ld   计数2 %+ld\n", dist, n1, n2);
    if (revs > 0.1f) {
      DBG.printf("实测 P1=%.0f   P2=%.0f 脉冲/圈\n", n1 / revs, n2 / revs);
      DBG.printf("当前 P=%.0f 脉冲/圈\n", P_PULSE);
      if (labs(n1) < 20 && labs(n2) < 20)
        DBG.println("=> 计数几乎为 0：这段是静止测试，说明没有明显噪声");
    }
    DBG.println("------------------------");
    return;
  }
  if (c == 'k') {
    /* 与 test_motor_encoder_v2.ino 的 k 命令同一套：手转 5 圈，反推每圈 tick 与线数 */
    stopNow();                     /* 等按键期间电机必须停着，不能带着旧占空比转 */
    clearTicks();
    DBG.println();
    DBG.println("===== 单圈标定 =====");
    DBG.println("手动把一个轮子转【5 整圈】（贴胶带做记号，最后回到记号）");
    DBG.print("转完按任意键（USB 或 Telnet 都行，30 秒没按就取消）...");

    if (!waitAnyKey(30000)) {
      DBG.println("\n[!] 30 秒没收到按键，已取消（重新发 k 再来一次）");
      return;
    }
    DBG.println();

    long c1, c2;
    readTicks(c1, c2);

    long tick = (labs(c1) >= labs(c2)) ? c1 : c2;
    const char *who = (labs(c1) >= labs(c2)) ? "右轮(18/19)" : "左轮(35/4)";

    if (tick == 0) {
      DBG.println("[!] 一个计数都没有：编码器没供电 / 线没插好 / 电平转换该通道坏");
      DBG.println("----------------------------------");
      return;
    }

    float perRev = fabsf((float)tick) / 5.0f;
    float ppr    = perRev / 4.0f / GEAR_RATIO;
    float err    = (perRev - PULSES_PER_ROUND) / PULSES_PER_ROUND * 100.0f;

    DBG.printf("  %s，5 圈共 %ld tick（%s）\n", who, tick, tick < 0 ? "反转为负，正常" : "正转");
    DBG.printf("  每圈 tick = %.0f\n", perRev);
    DBG.printf("  反推编码器线数 = %.2f（应为整数 11 / 13 / 15）\n", ppr);
    DBG.printf("  当前固件用 %.0f tick/圈，误差 %+.1f %%  %s\n",
                  PULSES_PER_ROUND, err, fabsf(err) < 3.0f ? "→ 不用改" : "→ 要改");
    DBG.println("  要改就改固件里的 ENCODER_PPR，别直接填 tick 数");
    DBG.println("----------------------------------");
    return;
  }
  if (c == 'y') {
    DBG.println();
    DBG.println("===== 机械 / 测速参数（编译期常量，不能用命令改）=====");
    DBG.printf("  减速比      %.0f : 1\n", GEAR_RATIO);
    DBG.printf("  编码器线数  %.0f 线\n", ENCODER_PPR);
    DBG.printf("  每圈 tick   4 × %.0f × %.0f = %.0f\n",
                  ENCODER_PPR, GEAR_RATIO, PULSES_PER_ROUND);
    DBG.printf("  轮半径      %.1f mm，周长 %.2f mm\n",
                  WHEEL_R_MM, 2.0f * PI * WHEEL_R_MM);
    DBG.printf("  每 tick     %.4f mm\n", MM_PER_TICK);
    DBG.printf("  控制周期    %lu ms（测速与速度环同节拍）\n", (unsigned long)CTRL_MS);
    DBG.printf("  闭环        KP %.2f  KI %.2f  起转补偿 %.2f\n", KP_SPD, KI_SPD, MIN_DUTY);
    DBG.printf("  符号        L%+d  R%+d\n", ENC_L_SIGN, ENC_R_SIGN);
    DBG.println("  要改这些就改源码里的 GEAR_RATIO / ENCODER_PPR 再重烧");
    DBG.println("========================");
    return;
  }
  if (c == 'w') {
    DBG.println();
    DBG.println("===== 引脚活动检测 10 秒 =====");
    DBG.println("现在【只转一个轮子】，另一个别碰");
    int lastv[4] = {-1,-1,-1,-1};
    long cntv[4] = {0,0,0,0};
    const int pinv[4] = {18, 19, 35, 4};
    uint32_t t0 = millis();
    while (millis() - t0 < 10000) {
      for (int k = 0; k < 4; k++) {
        int s = digitalRead(pinv[k]);
        if (lastv[k] >= 0 && s != lastv[k]) cntv[k]++;
        lastv[k] = s;
      }
      delay(2);
    }
    DBG.println("--------------------------------");
    DBG.printf("  18 号脚 变化 %ld 次\n", cntv[0]);
    DBG.printf("  19 号脚 变化 %ld 次\n", cntv[1]);
    DBG.printf("  35 号脚 变化 %ld 次\n", cntv[2]);
    DBG.printf("  4 号脚变化 %ld 次\n", cntv[3]);
    DBG.println("--------------------------------");
    int act = 0;
    for (int k = 0; k < 4; k++) if (cntv[k] > 20) act++;
    if (act == 0)      DBG.println("[!] 没有任何引脚在跳 → 这个轮子没接或没转");
    else if (act == 1) DBG.println("[!] 只有一个引脚跳 → 该轮少接了一相（A 或 B）");
    else if (act == 2) DBG.printf("[OK] 18/19 = %ld, %ld；35/4 = %ld, %ld\n",
                                    cntv[0], cntv[1], cntv[2], cntv[3]);
    else               DBG.println("[!] 超过两个引脚在跳 → 两个轮子都动了，重测");
    DBG.println();
    return;
  }
  if (c == 'e') {
#if USE_ENCODER
    DBG.println();
    DBG.println("----- 编码器原始数据 -----");
    DBG.printf("  引脚  18=%d  19=%d  35=%d  4=%d\n",
                  digitalRead(18), digitalRead(19), digitalRead(35), digitalRead(4));
    DBG.printf("  计数  c1=%ld  c2=%ld\n", (long)g_c1, (long)g_c2);
    DBG.println("  18/19 = 轮A 的 A/B 相；35/4 = 轮B 的 A/B 相");
    DBG.println("--------------------------");
#else
    DBG.println("编码器未启用（USE_ENCODER 0）");
#endif
    return;
  }
  if (c == 'j') {
    DBG.println();
    DBG.println("===== 引脚自检 15 秒 =====");
    DBG.println("现在用手慢慢转一个轮子（转够 5 圈）");
    DBG.println("时间     18  19  35   4");
    int p18=-1,p19=-1,p12=-1,p13=-1;
    long e18=0,e19=0,e12=0,e13=0;
    uint32_t t0 = millis(), tPrint = 0;
    while (millis() - t0 < 15000) {
      int a = digitalRead(18), b = digitalRead(19), c2 = digitalRead(35), d = digitalRead(4);
      if (p18 >= 0 && a  != p18) e18++;
      if (p19 >= 0 && b  != p19) e19++;
      if (p12 >= 0 && c2 != p12) e12++;
      if (p13 >= 0 && d  != p13) e13++;
      if (a != p18 || b != p19 || c2 != p12 || d != p13) {
        DBG.printf("%6lu   %d   %d   %d   %d\n",
                      (unsigned long)(millis() - t0), a, b, c2, d);
        p18 = a; p19 = b; p12 = c2; p13 = d;
      }
      if (millis() - tPrint > 3000) {
        tPrint = millis();
        DBG.printf("  ...%lus  当前 %d %d %d %d   变化次数 %ld/%ld/%ld/%ld\n",
                      (unsigned long)((millis()-t0)/1000), a, b, c2, d, e18, e19, e12, e13);
      }
      delay(2);
    }
    DBG.println("===== 结束 =====");
    DBG.printf("总变化次数   18:%ld  19:%ld  35:%ld  4:%ld\n", e18, e19, e12, e13);
    if (e18+e19+e12+e13 == 0)
      DBG.println("[!] 四路全无变化 → 查 HV 5V / OE 使能 / 线是否插到底");
    DBG.println();
    return;
  }
  if (c == 'u') {
    static uint32_t lastF = 0;
    static uint32_t lastT = 0;
    uint32_t now = millis();
    float rate = (lastT > 0 && now > lastT) ? (g_uwbFrames - lastF) * 1000.0f / (now - lastT) : 0;
    lastF = g_uwbFrames; lastT = now;
    DBG.println();
    DBG.println("----- UWB 状态 -----");
    DBG.printf("  累计帧数   %lu\n", (unsigned long)g_uwbFrames);
    DBG.printf("  帧率       %.1f Hz\n", rate);
    DBG.printf("  距离       %.2f m\n", g_uwbD);
    DBG.printf("  角度       %.1f °\n", g_uwbA);
    DBG.printf("  在线       %s\n", g_uwbOk ? "是" : "否（超 700ms 无帧）");
    DBG.printf("  信号稳定   %s\n", g_unstable ? "否（被遮挡/多径）" : "是");
    DBG.printf("  超声       前 %s | 左 %s | 右 %s  （共 %d 路，-- = 无回波）\n",
               sonarTxt(g_sonar[0]), sonarTxt(g_sonar[1]), sonarTxt(g_sonar[2]), SONAR_N);
    DBG.println("-------------------");
    return;
  }
  if (c == 'm') {
    g_mon = true;
    g_monEnd = millis() + 15000;
    g_monTx = 0;
    DBG.println();
    DBG.printf("===== 监听 GPIO%d 十五秒 =====\n", GSM_RX);
    DBG.println("现在给 4G 断电 3 秒再上电，观察开机字节");
    DBG.println("每 2 秒还会发一次 AT");
    DBG.print("  [RX] ");
    return;
  }
  if (c == 'p') {
    DBG.println();
    DBG.println("========== 速度闭环状态 ==========");
    DBG.printf("  满速 %.3f m/s（左 %.3f / 右 %.3f）  轮距 %.2f m  周期 %lu ms  加速 %.2f m/s²\n",
                  MAX_SPEED_MPS, MAX_SPEED_L, MAX_SPEED_R,
                  WHEELBASE_M, (unsigned long)CTRL_MS, ACC_UP_MPS2);
    DBG.printf("  KP %.2f  KI %.2f  起转补偿 %.2f  积分限幅 %.2f\n",
                  KP_SPD, KI_SPD, MIN_DUTY, I_MAX);
    DBG.println("        目标m/s  实测m/s    误差   占空比   积分");
    DBG.printf("  左   %+7.3f  %+7.3f  %+7.3f   %+6.2f   %+5.2f\n",
                  g_vTgt[0], g_vNow[0], g_vTgt[0] - g_vNow[0], g_duty[0], g_iTerm[0]);
    DBG.printf("  右   %+7.3f  %+7.3f  %+7.3f   %+6.2f   %+5.2f\n",
                  g_vTgt[1], g_vNow[1], g_vTgt[1] - g_vNow[1], g_duty[1], g_iTerm[1]);
    DBG.printf("  归一化目标 L=%.2f R=%.2f   里程 %.3f m  航向 %.1f°\n",
                  g_tgtL, g_tgtR, g_odoS, g_odoTh * 57.2958f);
    DBG.printf("  定距 %s", g_distMode ? "进行中" : "待机");
    if (g_distMode) DBG.printf("  剩 左 %.3f m 右 %.3f m", g_distRem[0], g_distRem[1]);
    DBG.println();
    DBG.printf("  跟随  dSet=%.2f kpD=%.2f kpTh=%.2f vMax=%.2f wMax=%.2f band=%.2f wD=%.2f\n",
                  P_dSet, P_kpD, P_kpTh, P_vMax, P_wMax, P_band, P_wD);
    DBG.printf("  模糊  %s  积极性 %.2f  转向手感 %.2f  (%s)\n",
                  P_fuzzy ? "开" : "关", P_fzAggr, P_fzTurn,
                  P_fuzzy ? "Sugeno 9 条规则" : "退回比例 PID");
    DBG.printf("  手控  %s | BLE %s\n",
                  g_ctrlLink == LINK_BLE ? "蓝牙近程" : "4G 远程",
                  g_bleConnected ? "已连接" : "未连接");
    DBG.printf("  预测  %.2f s  角度比例 %.2f  可信 %u%%\n", P_predT, P_predAGain, (unsigned)g_predConf);
    DBG.println("==================================");
    return;
  }
  if (c == 'r') {
    /* 强制重连：等价于拔电重来，但不用断电。先清理再连。 */
    g_ready = false; g_linkUp = false; g_failRound = 0; g_purgeRetry = 0;
    g_quiet = false;
    DBG.println("[4G] 手动重连 → 清理旧连接");
    csEnter(CS_PURGE);
    return;
  }
  if (c == 'g') {
    /* 定距：g 1.0        → 直走 1 米，最高 0.25 m/s
             g -0.5 0.15 → 后退半米，最高 0.15 m/s        */
    float m = 1.0f, vmax = 0.25f;
    int sp = rest.indexOf(' ');
    if (rest.length() > 0) {
      m = (sp < 0) ? rest.toFloat() : rest.substring(0, sp).toFloat();
      if (sp >= 0) vmax = rest.substring(sp + 1).toFloat();
    }
    if (fabsf(m) < 0.02f || fabsf(m) > 20.0f) {
      DBG.println("用法: g <米> [最高速度]   例: g 1.0   或   g 0.5 0.15");
      return;
    }
    g_mode = MODE_REMOTE;
    distStart(m, vmax);
    return;
  }
  if (c == 'Q') {
    /* 实测真实满速：Q 0.31；只改百分比基准 g_v100，不动归一化 MAX_SPEED_MPS */
    float v = 0;
    if (sscanf(rest.c_str(), "%f", &v) == 1) {
      g_v100 = constrain(v, 0.10f, 0.60f);
      if (P_vPct >= 99.5f) P_vCap = g_v100;   /* 100% 基准变了，全车限速也跟上 */
      P_vMax = constrain(pctToMps(P_vPct), 0.0f, P_vCap);
    }
    DBG.printf("[V100] 100%% = %.3f m/s（跟随 %.0f%% = %.3f m/s）\n",
               g_v100, P_vPct, P_vMax);
    DBG.println("改法: Q 0.31（先发 h 满速，或看测试页实测峰值）");
    return;
  }
  if (c == 'A') {
    /* 跟随加速度：A 看；A 0.8 1.2 改 加速/减速 m/s²（立刻生效，不存 Flash） */
    float u = 0, d = 0;
    if (sscanf(rest.c_str(), "%f %f", &u, &d) == 2) {
      P_accUpF = constrain(u, 0.10f, 2.00f);
      P_accDnF = constrain(d, 0.10f, 3.00f);
    }
    DBG.printf("[ACC] 跟随 加速 %.2f / 减速 %.2f m/s²（遥控固定 %.2f/%.2f）\n",
               P_accUpF, P_accDnF, ACC_UP_MPS2, ACC_DN_MPS2);
    DBG.println("改法: A <加速> <减速>   例: A 0.8 1.2（更跟手） / A 0.3 0.6（更柔和）");
    return;
  }
  if (c == 'R') {
    /* 避障后退距离：R 看；R 0.20 改成 0.20m（v12.41 起后退是编码器闭环，按距离不按时长） */
    float t = 0;
    if (sscanf(rest.c_str(), "%f", &t) == 1) P_avBackD = constrain(t, 0.05f, 0.40f);
    DBG.printf("[AVD] 后退目标 %.2fm @ %.2fm/s（约 %.1fs）\n",
               P_avBackD, P_avRev, P_avBackD / fmaxf(P_avRev, 0.01f));
    DBG.println("改法: R <米>   例: R 0.25（退更远再转） / R 0.10（少退）");
    return;
  }
  if (c == 'n') {
    /* 闭环参数：n 看；n 2.0 5.0 0.12 改 KP / KI / 起转补偿（立刻生效）*/
    if (rest.length() == 0) {
      DBG.printf("KP=%.2f  KI=%.2f  起转补偿=%.2f\n", KP_SPD, KI_SPD, MIN_DUTY);
      DBG.println("改法: n <KP> <KI> <起转补偿>   例: n 2.5 6.0 0.12");
      DBG.println("KP 大 → 跟得紧但容易抖；KI 大 → 消误差快但易过冲；补偿按 z 实测值");
      return;
    }
    float v[3] = {0}; int m = 0, from = 0;
    while (m < 3) {
      int p2 = rest.indexOf(' ', from);
      String part = (p2 < 0) ? rest.substring(from) : rest.substring(from, p2);
      v[m++] = part.toFloat();
      if (p2 < 0) break;
      from = p2 + 1;
    }
    if (m >= 1) KP_SPD   = constrain(v[0], 0.2f, 8.0f);
    if (m >= 2) KI_SPD   = constrain(v[1], 0.0f, 30.0f);
    if (m >= 3) MIN_DUTY = constrain(v[2], 0.0f, 0.40f);
    DBG.printf("[闭环] KP=%.2f  KI=%.2f  起转补偿=%.2f\n", KP_SPD, KI_SPD, MIN_DUTY);
    return;
  }
  if (c == 'l') {
    /* 里程清零：定距前先清一下，读数从 0 开始 */
    g_odoMM[0] = g_odoMM[1] = 0;
    g_odoS = 0; g_odoTh = 0;
    g_odoPrev = 0;      /* 不清这里，navPoseTick 下一拍会拿 0-旧里程 当位移，位姿猛跳 */
    g_odoStart[0] = g_odoStart[1] = 0;
    DBG.println("[ODO] 里程已清零（左右轮各自归零）");
    return;
  }
  if (c == 'a' || c == 'b') {
    float v = rest.toFloat(); if (v == 0) v = 0.3f;
    stopNow();                       /* 先清单轮直驱/定距/导航的旧状态 */
    g_seq = -1; g_debugHold = true; g_stopPending = false;
    g_mode = MODE_STOP;              /* 台架命令优先：别让跟随逻辑每 20ms 抢回方向盘 */
    g_benchRaw = true;
    g_cruise = false;
    /* a = A 通道 = 右轮；b = B 通道 = 左轮。之前这里把左右拧反了，已改正 */
    if (c == 'a') setTarget(0, v); else setTarget(v, 0);
    DBG.printf("[单轮] %c 通道 = %s轮  目标 %.3f m/s（满速的 %.0f%%）\n",
                  c, c == 'a' ? "右" : "左",
                  v * (c == 'a' ? MAX_SPEED_R : MAX_SPEED_L), v * 100.0f);
    DBG.println("        发 p 看实测速度 / 占空比；发 s 停（台架直驱，避障不介入）");
    return;
  }
  if (c == 'v') {
    int sp = rest.indexOf(' ');
    if (sp < 0) { DBG.println("用法: v 0.15 0.5"); return; }
    stopNow();                          /* 清掉定距/导航，避免它们继续覆盖 v/w */
    g_mode = MODE_STOP;
    g_benchRaw = false;                /* v12.42：台架给 v/w 也过避障 */
    g_cruise = false;
    g_seq = -1;
    setVW(rest.substring(0, sp).toFloat(), rest.substring(sp + 1).toFloat());
    return;
  }
  if (c == 'P') {                     /* 原地调参：P <目标距离m> <最大速度m/s> [kpD] [kpTh] [融合系数] [预测秒] [预测角度比例] */
    float p1 = 0, p2 = 0, p3 = 0, p4 = 0, p5 = 0, p6 = 0, p7 = 0;
    int n = sscanf(s.c_str(), "P %f %f %f %f %f %f %f", &p1, &p2, &p3, &p4, &p5, &p6, &p7);
    if (n < 2) { DBG.println("用法: P 0.8 0.10      或  P 0.8 0.10 1.2 0.8 0.18 0.45 0.65"); return; }
    P_dSet = constrain(p1, 0.30f, 4.50f);
    P_vMax = constrain(p2, 0.03f, MAX_SPEED_MPS);
    P_vPct = constrain(mpsToPct(P_vMax), 1.0f, 100.0f);
    P_vMax = pctToMps(P_vPct);
    if (n >= 3) P_kpD  = constrain(p3, 0.20f, 3.00f);
    if (n >= 4) P_kpTh = constrain(p4, 0.20f, 2.00f);
    if (n >= 5) P_kc   = constrain(p5, 0.08f, 0.50f);
    if (n >= 6) P_predT     = constrain(p6, 0.10f, 0.90f);
    if (n >= 7) P_predAGain = constrain(p7, 0.0f, 1.0f);
    g_fInit = false; g_moving = false; setTarget(0, 0);   /* 改完重新起算，别拿旧误差冲 */
    DBG.printf("[跟随] dSet=%.2f m  vMax=%.2f m/s  kpD=%.2f  kpTh=%.2f  kc=%.2f  预测=%.2fs/%.2f\n",
                  P_dSet, P_vMax, P_kpD, P_kpTh, P_kc, P_predT, P_predAGain);
    return;
  }
  DBG.println("不认识的命令 —— 发 i 看命令表（常用：g v a b F s p u G S D P）");
}

/* v12.59：0→满占空比阶跃，测“无斜坡时”的加速度，再取一半。
   必须在车轮悬空 / 前方至少 2m 无人无障碍时做；默认只临时生效，重启恢复。
   目的：得到 a0（无加速度限制）后，把跟随/遥控斜坡设成 a0/2。 */
static void accelTest() {
  if (g_estop) {
    DBG.println("[ACC] 急停锁着，先发 N 解除");
    return;
  }
  DBG.println();
  DBG.println("=== 0→100% 加速测试（车轮悬空最安全；落地请留 2m）===");
  DBG.println("    2.5s 内直接给 100% 占空比，记录到 90% 满速的时间；");
  DBG.println("    结果会临时把跟随加速/减速设成实测 a0 的一半。");
  stopNow();
  g_mode = MODE_STOP;
  g_benchRaw = true;
  setTarget(0, 0);
  delay(300);

  long r0 = 0, l0 = 0;
  readTicks(r0, l0);
  uint32_t t0 = millis();
  setLeftN(1.0f);
  setRightN(1.0f);

  float tL = -1, tR = -1, vLmax = 0, vRmax = 0;
  const float v90 = 0.90f * g_v100;   /* 用两轮共用的真实满速做 90% 门槛，不依赖旧标定 */
  while (millis() - t0 < 2500) {
    delay(10);
    long r1 = 0, l1 = 0;
    readTicks(r1, l1);
    float dt = (millis() - t0) / 1000.0f;
    if (dt < 0.02f) continue;
    float vL = fabsf((float)(l1 - l0)) * MM_PER_TICK / 1000.0f / dt;
    float vR = fabsf((float)(r1 - r0)) * MM_PER_TICK / 1000.0f / dt;
    if (vL > vLmax) vLmax = vL;
    if (vR > vRmax) vRmax = vR;
    if (tL < 0 && vL >= v90) tL = dt;
    if (tR < 0 && vR >= v90) tR = dt;
    if (tL > 0 && tR > 0) break;
  }

  setLeftN(0.0f);
  setRightN(0.0f);
  stopAll();
  loopReset();
  g_benchRaw = false;
  g_mode = MODE_STOP;

  DBG.printf("[ACC] 实测峰值 左 %.3f / 右 %.3f m/s（标定 左 %.3f / 右 %.3f）\n",
             vLmax, vRmax, MAX_SPEED_L, MAX_SPEED_R);
  if (tL <= 0 || tR <= 0) {
    DBG.println("[ACC] 2.5s 内没到 90% 满速：查电池电压、轮子是否卡住、编码器是否丢数");
    DBG.println("----------------------------------------");
    return;
  }
  float a0L = v90 / tL;
  float a0R = v90 / tR;
  float a0  = fminf(a0L, a0R);          /* 取较慢那只，别让一只轮先冲 */
  float half = constrain(0.50f * a0, 0.10f, 2.00f);
  P_accUpF = half;
  P_accDnF = constrain(half, 0.10f, 3.00f);
  DBG.printf("[ACC] 到90%%: 左 %.0fms 右 %.0fms → a0 左 %.2f 右 %.2f m/s²\n",
             tL * 1000.0f, tR * 1000.0f, a0L, a0R);
  DBG.printf("[ACC] 取一半 = %.2f m/s²；已临时写入跟随加速/减速（重启恢复默认）\n", half);
  DBG.printf("[ACC] 要固定：A %.2f %.2f   （查看：A）\n", half, half);
  DBG.println("----------------------------------------");
}

/* 非阻塞读 USB 串口，绝不能用 readStringUntil（会阻塞 MQTT） */
static void pollSerialCmd() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (g_cmdBuf.length()) { handleBenchCmd(g_cmdBuf); g_cmdBuf = ""; }
    } else if (g_cmdBuf.length() < 64) {
      g_cmdBuf += c;
    }
  }
}

static void tickAll();
static void uwbPoll();

/* ============================ PART 7  主循环 ============================
   每圈的固定顺序，不要随意调换：
     1. 串口命令（台架）+ UWB 收帧（v12.71 提到最前，先保 UWB）
     2. 4G：收行 → 分发；连接引擎推进 / 心跳 / 上报（每圈最多 12 行）
     3. 停车去抖、超时停车
     4. 超声采样 → 控制节拍（测速 → 跟随 → 斜坡+速度环）
   前四步都是非阻塞的；只有台架标定命令（z/h/k/w/j）会 delay，
   那几秒里 4G 会掉心跳，测完会自动重连，这是设计好的。 */
void loop() {
  /* v12.58 控制周期体检：只记录、不做控制。
     5 秒内最大 loop 周期 >25ms 才打印一行，用来抓“谁把控制环卡住了”。 */
  static uint32_t loopPrev = 0, loopMax = 0, loopLog = 0;
  uint32_t loopNow = millis();
  if (loopPrev) {
    uint32_t d = loopNow - loopPrev;
    if (d > loopMax) loopMax = d;
  }
  loopPrev = loopNow;
  if (loopNow - loopLog > 5000) {
    if (loopMax > 25) {
      DBG.printf("[LOOP] 5s 内最大周期 %lums（正常应 <25ms；>50ms 会明显顿挫）\n",
                 (unsigned long)loopMax);
    }
    loopMax = 0;
    loopLog = loopNow;
  }

  pollSerialCmd();      // 非阻塞读取 USB 串口命令（台架标定用）
  uwbPoll();            // v12.71：每圈最先收 UWB，别让 4G 突发把它压在串口缓冲里
  seqUpdate();          // 自动序列推进

  /* ===== 监听模式：把 GPIO18 收到的每个字节打出来，并每 2 秒发一次 AT ===== */
  if (g_mon) {
    while (gsm.available()) {
      uint8_t b = (uint8_t)gsm.read();
      DBG.printf("%02X ", b);
    }
    if (millis() - g_monTx > 2000) {
      g_monTx = millis();
      gsm.print("AT\r\n");
      DBG.print("\n[TX->4G] 41 54 0D 0A\n  [RX] ");
    }
    if (millis() > g_monEnd) {
      g_mon = false;
      DBG.printf("\n[监听结束] 以上是 GPIO%d 收到的全部字节\n", GSM_RX);
      DBG.println("[0 字节 = 线没通 / 针插错 / 模块没上电]");
    }
    // 监听期间跳过 MQTT 状态机，但斜坡和 UWB 照跑
    uwbPoll();
    sonarPoll();
    sonarMon();
    tickAll();
    return;
  }

  // 读 4G 模块：逐行取，整行交给 connFeed（连接中走状态机，在线走业务）
  /* v12.71：每圈最多处理 12 行。4G 一次吐一大串 [+MQTTSUBRECV / OK / 回显] 时，
     旧的无上限 while 会把 loop 占住几十毫秒，UWB 20Hz 的帧全堵在 UART 缓冲里。
     剩下的下一圈再收，UART 有 2KB 缓冲，不会丢。 */
  uint8_t gsmLines = 0;
  while (gsm.available() && gsmLines < 12) {
    char c = (char)gsm.read();
    if (c == '\n') {
      connFeed(g_rxLine);
      g_rxLine = "";
      gsmLines++;
    } else if (c != '\r') {
      /* 行缓冲上限 220 → 300：+MSUB 那条带主题+载荷，网页发长指令时 220 会悄悄截断，
         截断后解析出来的是半条命令，比直接丢掉更难查。 */
      if (g_rxLine.length() < 300) g_rxLine += c;
    }
  }

  /* 连接引擎：推进步骤、心跳、状态上报。永不阻塞。 */
  connTick();
  gnssTick();          /* v12.46：GNSS 查询（联网后才发，1.2s 一条） */

  // 挂起到期 → 确认停车
  if (g_stopPending && millis() - g_stopPendingMs > STOP_CONFIRM_MS) {
    g_stopPending = false;
    setTarget(0, 0);
    DBG.println("[CMD] 停车（单条，窗口到期确认）");
  }

  /* 安全：无指令 → 停车。
     v12.70：遥控行驶中已经关掉 test/log 和 GNSS 轮询，链路空出来了；
     5s 只兜真正的断链，2.5~3.5s 的 4G 抖动不会再造成长按急停。 */
  if (g_mode == MODE_REMOTE && !g_debugHold && g_everCmd &&
      millis() - g_lastCmdMs > REMOTE_CMD_TIMEOUT_MS) {
    if (g_tgtL != 0 || g_tgtR != 0 || g_outL != 0 || g_outR != 0) {
      uint32_t age = millis() - g_lastCmdMs;
      stopNow();
      DBG.printf("[!] 超时无指令 %lums → 停车（遥控看门狗 %lums）\n",
                 (unsigned long)age, (unsigned long)REMOTE_CMD_TIMEOUT_MS);
    }
  }

  uwbPoll();
  bleTick();           /* v12.76：BLE 状态通知，已连接才发 */
  sonarPoll();
  sonarMon();
  encMon();
  tickAll();
}

/* ============================================================================
   PART 4  UWB 收帧（UART2，GPIO16/17）
   ----------------------------------------------------------------------------
   一帧 10 字节，低位在前：

      F0 06 | ID(2) | 距离 cm(2) | 角度 °(2，有符号) | RSSI(1) | AA
      帧头             0~3000        -180~180                   帧尾

   旧写法的问题：收满 10 字节就按固定位置取。只要中途丢了或多了一个字节，
   后面就永远对不上，表现成"数据全是 0 或者乱跳"。

   新写法：把串口当字节流，按帧头对齐 ——
     · 在缓冲里找 F0 06；找不到就丢掉没用的字节（只留最后 1 个，可能是半个帧头）
     · 找到后看第 10 字节是不是 AA；不是就跳过这个"假帧头"，从下 1 字节重新找
     · 校验通过才交给控制层
   这样丢一个字节只影响一帧，不会永久错位。
   ============================================================================ */
static uint8_t g_ub[512];   /* v12.72：64B 只装 6 帧，4G 一阻塞就挤掉半帧；扩到 50 帧 */
static uint16_t g_un = 0;
/* v12.71 UWB 链路诊断：区分“模块没发字节”和“发了但帧头/波特率不对”。
   这两类问题以前都表现成页面一句“无数据”，现场没法判断。 */
static uint32_t g_uwbBytes = 0;          /* 上电累计收到的原始字节 */
static uint32_t g_uwbBadFrames = 0;      /* 帧头对、帧尾不是 AA 的坏帧 */
static uint8_t  g_uwbRejectRun = 0;      /* 连续被判“跳太大”的帧数；3 帧后强制重捕 */
static uint32_t g_uwbLastByteMs = 0;     /* 最近一个原始字节的时刻 */
static uint32_t g_uwbLastDiagMs = 0;
static uint32_t g_uwbLastDiagFrames = 0;
static uint8_t  g_uwbDumpN = 0;          /* 重开后打印前 16 字节，判断是不是 ASCII/别的协议 */
static uint8_t  g_uwbBaudIdx = 0;
static uint8_t  g_uwbActiveIdx = 0;      /* 当前真正在用的波特率档位；有帧后锁在这里 */
static uint32_t g_uwbReopenMs = 0;
static uint32_t g_uwbFramesAtReopen = 0;
static const long UWB_BAUDS[] = {115200, 9600, 57600, 230400, 460800, 921600};
#define UWB_BAUD_N (sizeof(UWB_BAUDS) / sizeof(UWB_BAUDS[0]))

static void uwbPoll() {
  while (uwb.available()) {
    if (g_un >= sizeof(g_ub)) {                 /* 缓冲满：挤掉最老的一个字节 */
      memmove(g_ub, g_ub + 1, sizeof(g_ub) - 1);
      g_un--;
    }
    uint8_t byte = (uint8_t)uwb.read();
    g_ub[g_un++] = byte;
    g_uwbBytes++;
    g_uwbLastByteMs = millis();
    /* 重开后打印前 16 字节：F0 06 开头是二进制协议；全是 30~7A 就是 ASCII/波特率不对 */
    if (g_uwbDumpN < 16) {
      DBG.printf("%02X ", byte);
      if (++g_uwbDumpN == 16) DBG.println();
    }

    /* 够一帧就试着解；一次可能进来好几帧，所以这里是 while */
    while (g_un >= 10) {
      uint16_t i = 0;
      while (i + 10 <= g_un && !(g_ub[i] == 0xF0 && g_ub[i + 1] == 0x06)) i++;

      if (i + 10 > g_un) {                      /* 没有完整帧：只保留"可能是半帧"的尾巴 */
        /* 原来这里只留尾字节 0xF0，于是"F0 06 + 半个载荷"这种正好被切断的帧
           会被整段扔掉，白白丢一帧。现在从最后一个 F0 开始保留（最多 9 字节），
           等后续字节补齐就能正常解出。 */
        uint16_t keep = 0;
        uint16_t from = (g_un > 9) ? (uint16_t)(g_un - 9) : 0;
        for (uint16_t k = from; k < g_un; k++) {
          if (g_ub[k] == 0xF0) { keep = (uint16_t)(g_un - k); break; }
        }
        if (keep) memmove(g_ub, g_ub + g_un - keep, keep);
        g_un = keep;
        break;
      }

      const uint8_t* f = g_ub + i;
      if (f[9] != 0xAA) {                       /* 假帧头：跳过 1 字节继续找 */
        g_uwbBadFrames++;
        memmove(g_ub, g_ub + i + 1, g_un - i - 1);
        g_un -= (uint16_t)(i + 1);
        continue;
      }

      /* ---- 有效帧：取出距离和角度 ---- */
      uint16_t dist = (uint16_t)(f[4] | (f[5] << 8));   /* cm */
      int16_t  ang  = (int16_t)(f[6] | (f[7] << 8));    /* 度，有符号 */

      memmove(g_ub, g_ub + i + 10, g_un - i - 10);      /* 把这帧从缓冲里去掉 */
      g_un -= (uint16_t)(i + 10);

      if (dist > 3000) continue;                        /* 超量程当无效 */
      if (ang < -180 || ang > 180) continue;

      float nd = dist / 100.0f;
      float na = (float)ang;

      /* v12.71 原始帧过滤：距离/角度相对上一帧跳太大，先不要写进 g_uwbD/A。
         单帧多径、擦身而过的人、串进半帧都会造成几米的假跳；
         连续 3 帧都跳同一个方向才认为标签真的移动/重捕。 */
      if (g_uwbFrames > 0) {
        float dd = fabsf(nd - g_uwbD);
        float da = fabsf(wrap180(na - g_uwbA));
        if (dd > UWB_GATE_D || da > UWB_GATE_A) {
          if (g_uwbBadFrames < 0xFFFFFFF0UL) g_uwbBadFrames++;
          /* 注意：这里不刷新 g_uwbLastMs（它只记“被接受的好帧”）。
             模块如果一直吐 0/3000/乱跳，链路字节还活着但数据不能用，
             2s 后跟随必须按“丢帧”停车，不能拿旧目标一直走。 */
          if (++g_uwbRejectRun < UWB_REACQ_N) continue;
          /* 连续 3 帧都被拒：不是单帧噪声，按重捕处理，接受新位置 */
        }
      }
      g_uwbRejectRun = 0;
      g_uwbD = nd;
      g_uwbA = na;
      g_uwbOk = true;
      g_uwbLastMs = millis();
      g_uwbFrames++;
      g_uwbFramesAtReopen = g_uwbFrames;   /* 有帧就刷新“最后一次健康”基线 */
      g_uwbReopenMs = millis();
      g_uwbBaudIdx = g_uwbActiveIdx;        /* 当前波特率有效，锁住，别在丢帧后乱跳 */
    }
  }

  /* 700ms 没帧 = 目标丢失 */
  if (g_uwbOk && millis() - g_uwbLastMs > 700) g_uwbOk = false;

  /* ---- v12.71 UWB 链路自愈与诊断 ----
     · 无新有效帧：有字节但解不出（波特率/协议不对）每 1.2s 轮换一档；
       完全没字节则 4s 重开一次，避免把 UWB 模块弄呆后只能拆车。
     ② 每 5s 打一行计数：有字节没帧 = 帧头/波特率不对；完全 0 字节 = TX/GND/供电。
     ③ 不阻塞：end/begin 只重配 UART，不 delay。 */
  uint32_t nowU = millis();
  if (nowU - g_uwbLastDiagMs > 5000) {
    if (g_uwbFrames == g_uwbLastDiagFrames) {
      DBG.printf("[UWB] 5s 无有效帧：原始字节 %lu，坏帧 %lu，最后字节 %lums 前，当前 %ld\n",
                 (unsigned long)g_uwbBytes, (unsigned long)g_uwbBadFrames,
                 (unsigned long)(g_uwbLastByteMs ? nowU - g_uwbLastByteMs : 0),
                 UWB_BAUDS[g_uwbBaudIdx]);
    }
    g_uwbLastDiagFrames = g_uwbFrames;
    g_uwbLastDiagMs = nowU;
  }
  if (nowU - g_uwbReopenMs > ((g_uwbLastByteMs && nowU - g_uwbLastByteMs < 500) ? 1200UL : 4000UL) &&
      g_uwbFrames == g_uwbFramesAtReopen) {
    g_uwbReopenMs = nowU;
    g_uwbFramesAtReopen = g_uwbFrames;
    long baud = UWB_BAUDS[g_uwbBaudIdx];
    g_uwbActiveIdx = g_uwbBaudIdx;
    g_uwbBaudIdx = (uint8_t)((g_uwbBaudIdx + 1) % UWB_BAUD_N);
    uwb.end();
    uwb.setRxBufferSize(2048);
    uwb.begin(baud, SERIAL_8N1, UWB_RX, UWB_TX);
    g_un = 0;
    g_uwbDumpN = 0;
    g_uwbRejectRun = 0;
    DBG.printf("[UWB] 无新有效帧 → 重开串口 @%ld（下一档 %ld）\n",
               baud, UWB_BAUDS[g_uwbBaudIdx]);
  }
}

/* 控制节拍：每 20 ms 一次，顺序不能反 —— 先量，再算，最后给 */

static void tickAll() {
  static uint32_t lastTick = 0;
  uint32_t now = millis();
  if (now - lastTick < CTRL_MS) return;

  float dt = (now - lastTick) / 1000.0f;
  lastTick = now;
  if (dt > 0.10f) dt = 0.10f;          /* 主循环被标定命令卡过 → 按 100ms 算，别让积分炸 */

#if USE_ENCODER
  encSample(dt);                        /* ① 先看轮子这一拍真走了多少 */
#endif
#if USE_MPU
  mpuPoll();                            /* ①b 陀螺仪：这一拍车体转多快 */
  /* 陀螺监视（台架大写 G 开关）：没接 UWB 时靠它验证接线和方向 */
  static uint32_t gyroMonMs = 0;
  if (g_gyroMon && millis() - gyroMonMs > 200) {
    gyroMonMs = millis();
    int16_t g3[3];
    if (!mpuRead3(0x43, g3)) {
      DBG.printf("[陀螺] 读不到（查 SDA%d/SCL%d 与共地）\n", MPU_SDA, MPU_SCL);
    } else {
      /* 一行看完"车在怎么转 + 标签在哪"：G 开着就能边跑边看 */
      DBG.printf("[陀螺] Z %+6.1f °/s（左正） | UWB 距离 %.2f m 偏角 %+.1f°（对车头 0°）\n",
                    g_gyroZ / DEG2RAD, g_uwbD, g_uwbA);
    }
  }
  yawUpdate();                          /* ①c 陀螺积分成角度（避障转角闭环用） */
#endif
  avSelfTest();                         /* 台架 V：传感器/编码器/陀螺一行自检 */
#if USE_MPU
  magPoll();                            /* ①d 磁力计：20Hz 读一次，算绝对航向 */
#endif
  navPoseTick();                        /* ①e 位姿推进（里程 + 磁航向） */
  if (g_mode == MODE_FOLLOW) followStep(dt);   /* ② 跟随：算目标速度 */
  if (g_mode == MODE_NAV)    navStep(dt);      /* ②b 导航：航点闭环 */
  tickMotors(dt);                       /* ③ 斜坡 + 速度环 + 输出 */
}

/*
 * 上车前检查：
 *   1. CLIENT_ID 必须独一无二（两台车用同一个 ID，broker 会互相顶掉）
 *   2. 4G 模块 TXD→GPIO22，RXD→GPIO23，GND 必须和 ESP32 共地
 *   3. 4G 模块 12V 供电，ESP32 用 USB 或 12V→5V
 *   4. 串口出现 ">>> MQTT 就绪 <<<" 才算成功，并且之后不该再有任何 [4G] 报错
 *
 * 新版卡住时看这一行就够：[4G] xxx → 清理旧连接后重连（第 N 轮）
 *   ATE0 无响应       → 模块没上电 / TX RX 插反 / 波特率不是 115200
 *   SIM 卡未就绪      → 卡没插好、欠费、卡座接触不良
 *   4G 未附着         → 没信号 / 没流量 / 天线没接
 *   MIPSTART 失败     → 公共 broker 拥挤，换 broker.hivemq.com
 *   MCONNECT 被拒     → CLIENT_ID 撞了（换一个），或 broker 要鉴权
 * 连续 3 轮失败后会静默，只保留台架命令；连上时会打印 ">>> MQTT 就绪 <<<"。
 */




