# 跟随小车 ESP32 固件

这是跟随小车的完整 Arduino 固件源码，主文件为 `esp32_4g_car/esp32_4g_car.ino`。

## 两个构建

| 构建 | 版本号 | MQTT broker | 主题 | 用途 |
|---|---|---|---|---|
| 正式 | `v12.49 审查修正3` | `broker-cn.emqx.io:1883` | `fcf65430816b/state` | 正常跟随/导航/遥控 |
| 测试遥测 | `v12.50 测试遥测` | `broker.emqx.io:1883` | `fcf65430816b/test/state` | 只做远程模块测试，不接正式控制 |

测试构建通过宏 `FC_TEST_BROKER=1` 打开，正式构建保持默认 `0`。测试构建每 500 ms 发一帧 JSON，正式构建仍发原来的紧凑 state 串。

## 编译

需要 Arduino CLI 和 ESP32 Arduino Core。FQBN 为 `esp32:esp32:esp32`。源码只用 ESP32 core 自带的 `Arduino.h`、`Preferences.h`、`Wire.h`，不需要额外库。

正式构建：

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 \
  --output-dir ./build/prod \
  ./esp32_4g_car
```

测试构建：

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 \
  --build-property "compiler.cpp.extra_flags=-DFC_TEST_BROKER=1" \
  --output-dir ./build/test \
  ./esp32_4g_car
```

> 编译注意：`#endif` 同一行后面不能再写语句。`#endif  if (...)` 会让 `if` 被预处理器当成多余 token 丢掉，v12.49 审查修正3 已把这个 `publishState()` 的 350ms 限速判断移回下一行。

本仓库的 `build/` 已放入两份编译好的 bin：

- `ESP32固件_v12.49_审查修正3.bin`：正式固件
- `ESP32固件_v12.50_测试遥测.bin`：测试固件

## 烧录

Arduino IDE 选择 **ESP32 Dev Module**，或者用 esptool：

```bash
esptool.py --chip esp32 --port COMx --baud 921600 \
  write_flash 0x10000 "ESP32固件_v12.50_测试遥测.bin"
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

- 测试 broker 是公共 EMQX 节点，无鉴权，主题 `fcf65430816b/test/*` 只适合测试，不要传密码、Wi-Fi、个人信息。
- JSON 以 `AT+MPUB` 发出，代码会把 JSON 的双引号转义成 `\"`；这一层只在编译和网页假数据上验证过，真实 A76XX 模块的 MQTT 发布还需要上车确认。
- 测试页只读，不发控制指令；正式控制仍用 `console.html` 和正式 broker。
