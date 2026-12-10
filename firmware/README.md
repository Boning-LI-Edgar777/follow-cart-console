# 跟随小车 ESP32 固件

这是跟随小车的完整 Arduino 固件源码，主文件为 `esp32_4g_car/esp32_4g_car.ino`。

## 单一构建（正式 + 测试遥测合并）

| 版本号 | MQTT broker | 主题 | 用途 |
|---|---|---|---|
| `v12.58 跟随连续` | `broker-cn.emqx.io:1883` | `fcf65430816b/state` + `fcf65430816b/test/state` | 正常跟随/导航/遥控，同时给测试页发全量参数 |

只烧一个固件，不再分正式版和测试版。它做三件事：

1. 订阅正式 `fcf65430816b/cmd`，正常跟随/导航/遥控；
2. 每 350 ms 发原紧凑 state 到 `fcf65430816b/state`，正式控制台照常使用；
3. 每 500 ms 发全量 JSON 到 `fcf65430816b/test/state`，测试页同时看超声波、MPU、磁力计、编码器、UWB、GNSS。

网页不需要合并：控制台继续用 `console.html`，测试参数继续用 `test.html`。测试页收到两种报文时优先显示全量 JSON。v12.57 起紧凑 state 末尾还带 `mok/gz/gb`（MPU）、`vtl/vtr`（最终目标速度 m/s）和 `s0/s1/s2/sk`（三路超声波），即使全量 JSON 没到，测试页六张主卡也有数据。

## 跟随改动（已包含在 v12.58）

- `P_vMax` 提到 `0.32 m/s`，全车限速上限 `0.45 m/s`；跟随加速/减速 `1.6/2.0 m/s²`。
- **v12.58 关键修复**：网页跟随中每秒发的 `mode=follow` 是心跳，已在跟随模式时不再 `stopNow()`，不会每秒清 PID/目标/积分。
- **v12.58 连续距离环**：删除“进 `0.08 m` 停、出 `0.28 m` 才走”的离散逻辑，改成连续速度；只有人真的静止且已在死区内才允许 `v=0`，需要修向时保留最低爬行。
- **v12.58 UWB 短丢保持**：700 ms 没帧不再立刻停，1.5 s 内按最近航向/距离 + 陀螺预测继续走并降到 60% 速度，超时才安全停车。
- **v12.58 非阻塞上报**：4G UART TX 缓冲加到 4 KB，避免 900 B 全量 JSON 让 `gsm.print()` 阻塞控制环。
- **v12.58 避障限速**：前方限速范围从 1.2 m 收紧到 0.9 m，档位改为 0.30/0.20/0.10 m/s 并做平滑；0.3 m 内仍由后退-比较-转状态机接管。
- **v12.58 控制周期体检**：串口每 5 秒检查一次最大 loop 周期，>25 ms 才打印 `[LOOP]`。
- 线速度平滑系数保持 `0.70`，起步和跟人都更跟手。
- 保留 v12.57 的“删除航向偏差 >8° 时线速度乘 0.45~1.0 的降速项”，转向只靠左右轮差速。
- 网页控制台的 `vMax=0.32`、`band=0.08`、`p4` 上限 `0.45`、`p17` 上限 `0.45` 已同步；否则控制台连接时发的 `cfg=` 会把固件默认值覆盖回去。

## 编译

需要 Arduino CLI 和 ESP32 Arduino Core。FQBN 为 `esp32:esp32:esp32`。源码只用 ESP32 core 自带的 `Arduino.h`、`Preferences.h`、`Wire.h`，不需要额外库。

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 \
  --output-dir ./build \
  ./esp32_4g_car
```

> 编译注意：`#endif` 同一行后面不能再写语句。`#endif  if (...)` 会让 `if` 被预处理器当成多余 token 丢掉。v12.49 审查修正3 已把这个 `publishState()` 的 350ms 限速判断移回下一行。

当前唯一需要烧的 bin：

- `ESP32固件_v12.58_跟随连续.bin`，410912 B

`build/` 里旧的 `v12.51`、`v12.52` 仅作历史备份，不要再烧。

## 烧录

Arduino IDE 选择 **ESP32 Dev Module**，或者用 esptool：

```bash
esptool.py --chip esp32 --port COMx --baud 921600 \
  write_flash 0x10000 "ESP32固件_v12.58_跟随连续.bin"
```

只烧应用分区时地址是 `0x10000`；如果整片擦除后第一次烧录，bootloader、分区表和应用要按 Arduino 默认地址一起烧。

## 测试遥测内容

测试页：`https://boning-li-edgar777.github.io/follow-cart-console/test.html`

JSON 字段：

- 顶层：`t` 设备毫秒、`up` 上电秒数、`fw` 固件版本、`mode` 模式、`cs` 4G 链路状态、`s[3]` 三路超声波距离、`ok[3]` 有效位、`sa` 超声波数据年龄
- `mpu`：`ok` 在线、`gz` 陀螺 Z 角速度、`bias` 零偏
- `mag`：`ok` 在线、`hd` 航向、`raw` 原始角、`b` 磁场强度、`sgn` 符号、`zero` 零偏
- `enc`：`l/r` 左右轮速、`tl/tr` 目标速度、`d[2]` PWM 占空比、`odo[2]` 左右里程、`s` 总里程
- `uwb`：`ok` 有效、`d/a` 距离/角度、`f` 帧计数、`g/b` 好帧/坏帧、`age` 数据年龄、`fd/fa` 融合距离/角度
- `gnss`：`fix` 定位、`src` 数据源、`mode` 定位模式、`sat` 卫星数、`gps/glo/bds` 分星座卫星数、`hdop`、`la/lo` 经纬度、`cog` 航迹角、`spd` 地速、`age` 定位年龄
- `nav`：`d` 导航距离、`ne` 结束码
- `av`：避障状态

测试页也兼容正式紧凑 state：`mode`、`l/r`、`uwb`、`d/a`、`vl/vr`、`od`、`th`、`ul/ur`、`vm`、`hd`、`mg`、`nx/ny/nd`、`la/lo/fx/sat/fwn/av/ne/cog/spd`。紧凑 state 不含三路超声波和 MPU，页面会显示“未上报”，不会误报离线。

## 接线

| 模块 | ESP32 引脚 |
|---|---|
| 三路超声波 | TRIG 共用 GPIO21；ECHO 前 34、左 36、右 39 |
| MPU6050 | SDA GPIO5、SCL GPIO15、地址 0x68/0x69 自动探测 |
| GY-271 磁力计 | 挂在 MPU6050 的 XDA/XCL 辅助 I2C，地址 0x2C/0x0D |
| 左编码器 | A 相 GPIO35、B 相 GPIO4 |
| 右编码器 | A 相 GPIO18、B 相 GPIO19 |
| UWB | ESP32 RX 17、TX 16 |
| 4G 模块 | ESP32 RX 22、TX 23 |
| 电机驱动 | PWMA 14、AIN1 26、AIN2 27；PWMB 32、BIN1 25、BIN2 33 |

## 已知限制

- 合并固件使用 `broker-cn.emqx.io`，没有在固件里放 broker 账号密码；公共测试节点 `broker.emqx.io` 只保留给旧测试固件，通过网页 `?broker=test` 访问。
- JSON 以 `AT+MPUB` 发出，代码会把 JSON 的双引号转义成 `\"`；这一层只在编译和网页假数据上验证过，真实 A76XX 模块同时发紧凑 state 和 900 字节 JSON 还需要上车确认。
- 测试页只读，不发控制指令；正式控制仍用 `console.html`。合并固件订阅正式 `fcf65430816b/cmd`，所以正常遥控和测试页可以同时使用。
- 左轮单轮不转时，先用串口 `o 120 0` 看原始占空比、`b 0.3` 看闭环、`E` 看编码器；如果 `ul` 有占空比但 `vl` 一直 0，优先查左轮 B 通道/电机线/供电/机械卡死，不是跟随参数问题。





## 速度链路（v12.57）

- 网页只发 `vel=<左 m/s>,<右 m/s>`，不再乘真车速度系数。
- 固件 `g_tgtL/g_tgtR` 只是 -1~1 归一化；`tickMotors` 用 `× MAX_SPEED_MPS` 还原成 m/s，这是单位换算，不是油门系数。
- 最终目标 `g_vTgt[]` 是 m/s，编码器实测 `g_vNow[]` 也是 m/s；`speedLoop` 只做前馈 + PI。
- v12.57 删除了“偏角 >8° 就把线速度打折”的项，转向只靠左右轮差速。
- 跟随每秒打印 `[SPD] e / v / 目标 / 实测 / 占空比 / 设定 / 限速`，可直接核对。

