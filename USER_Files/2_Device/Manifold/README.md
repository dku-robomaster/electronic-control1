# Manifold —— Jetson ↔ C 板 视觉链路桥接

这一套文件负责**视觉（Jetson Orin Nano）和电控（C 板）之间说话**。

| 文件 | 作用 | 能改吗 |
|---|---|---|
| `dvc_manifold.h` / `.cpp` | 桥接逻辑：收帧、拆帧、校验、暴露数据、发帧 | 能改，是手写的 |
| `dvc_manifold_proto.h` | **协议字段表 + 帧编解码原语** | **不能改**，自动生成 |

---

## 一、这条链路长什么样

```
  海康相机 ──USB3──▶ Jetson Orin Nano ──UART──▶ C 板 ──▶ 云台 / 发射
                            │                  ▲
                            │                  │
                     protocol.yaml          这里就是本目录
                     （协议唯一定义）      （dvc_manifold）
```

三个方向的数据：

| 命令字 | 帧名 | 方向 | 频率 | 固定区 | 内容 |
|---|---|---|---|---|---|
| 1 | `vision_to_ec` | Jetson → C 板 | 50 Hz | 34 B | 云台角/角速度指令、目标距离、目标角速度、目标板号、帧序号 |
| 2 | `ec_to_vision` | C 板 → Jetson | 50 Hz | 26 B | 实测弹速、枪口热量、拨弹状态、敌方血量、真实云台角 |
| 3 | `assist_to_ec` | Jetson → C 板 | 25 Hz | 53 B | 给操作手的标记坐标（绿环/十字/预测点）+ 数字 |

帧格式（与 Jetson 端逐字节一致）：

```
+------+--------+------+--------+---------------+---------+
| SOF  |  CMD   | VER  |  LEN   |    PAYLOAD    |  CRC16  |
| 0xA5 | 1 byte | 1 B  | 2 (LE) |    LEN 字节    | 2 (LE)  |
+------+--------+------+--------+---------------+---------+
```

CRC16 = CCITT-FALSE（poly 0x1021 / init 0xFFFF / 不反射 / xorout 0x0000），
覆盖 SOF → PAYLOAD 末尾（不含 CRC 自身），小端。
标准校验值：`CRC16("123456789") == 0x29B1`。

---

## 二、接线（还没做完的一步）

### 1. 接线：J29（USART6，3 线口）

C 板上只有两个串口座，2026-11-13 定下的分配：

| 座子 | 外设 | 用途 |
|---|---|---|
| **J29**（5 脚，GND/TX/RX/GND/GND，**没有 5V**） | **USART6** | **Jetson 视觉链路（就是这里）** |
| J30（6 脚，RX/TX/GND/**5V**/GND/GND） | USART1 | XBOX 手柄（DBUS 协议）+ 画图回传 |

原来 J29 是 serialplot 的，现在 serialplot 并到 USART1 的发送方向了，
这个口空出来给视觉链路。（UART3 在 MCU 上有，但只把 TX 引到了测试点 TP2，
RX 没引出，用不了现成的口。）

接线：Jetson 的 USB-TTL ↔ J29。GND 必须共地，两边都是 3.3V TTL。

USART6 在 CubeMX 里已经配好了：**115200 8N1，收发都走 DMA**
（DMA2_Stream1 = RX，DMA2_Stream6 = TX）。**不用再动 CubeMX。**

### 2. 打开总开关

`dvc_manifold.h` 里：

```c
#define MANIFOLD_LINK_ENABLE 1     ← 已经是 1 了
```

固件里已经编译进去并链接过了（`Class_Manifold::*` 符号齐全）。
如果哪天要临时关掉，改回 0 就行 —— 关掉后视觉链路的代码会被 `--gc-sections` 摘掉，不进 Flash。

### 3. Jetson 端

`jetson/config/rm_config.yaml`：

```yaml
transport:
  ec:
    enabled: true
    device: /dev/ttyUSB0     # USB-TTL 插上去是这个
    baud: 115200             # 两边必须一致，差一位都收不到
    output_mode: position    # ★ 必须和 C 板 Set_Output_Mode() 一致
```

`output_mode` 是**位置环 / 速度环**的唯一开关：

| `output_mode` | Jetson 发的角 | C 板该用 |
|---|---|---|
| `position` | `yaw_deg` / `pitch_deg`（度） | `Get_Vision_Yaw_Command()` |
| `velocity` | `yaw_rate_deg_s` / `pitch_rate_deg_s`（度/秒） | `Get_Vision_Yaw_Rate_Command()` |

两边不一致 = C 板拿角速度当角度使，云台会疯狂空转。

### 4. 电气

Jetson 和 C 板之间是 **3.3V TTL**，不是 RS-232、不是 5V。
建议用带隔离的 USB-TTL 模块；线别太长，串口线超过 2 m 容易有干扰。

---

## 三、字段要增删怎么办

**不要手改 `dvc_manifold_proto.h`。** 它是生成的。

协议的唯一真相是 `E:\robomaster\视觉框架\jetson\config\protocol.yaml`。
加一个字段的完整流程：

```bash
cd E:\robomaster\视觉框架

# ① 改 protocol.yaml —— 在那一帧的 fields 末尾加一段（不能插中间！）
#      - name: new_field
#        type: f32          # u8 i8 u16 i16 u32 i32 f32 f64
#        unit: deg
#        desc: 这个字段是什么意思
# ② 把这一帧的 ver 加 1（1 → 2）
# ③ 重新生成 C 板的头文件
python tools\gen_c_header.py

# ④ 校验两边同步了（CI 可以挂这个）
python tools\gen_c_header.py --check

# ⑤ 重新编译 C 板工程
# ⑥ 通知 Jetson 那边同步 protocol.yaml
```

生成器做了什么：

- 从 yaml 读出每帧的字段表、类型、顺序
- 生成 X 宏 → 结构体 → **逐字段偏移静态断言**
  （任何打包/对齐上的意外改动都会在编译期炸掉，不会带到板子上去）
- 生成帧头常量、CRC16、组帧/拆帧函数

`dvc_manifold.cpp` 里取字段就是直接取结构体成员：

```cpp
manifold.Get_Vision_Yaw_Command();      // 内部就是 Vision_Data.yaw_deg
```

所以**加字段之后 C 板的业务代码一行都不用改**，只要重新生成 + 重新编译。

### 版本兼容

- C 板收到比它新的版本（字段更多，加在末尾）→ 只取自己认识的那一段，多出来的忽略。
  `Get_Length_Mismatch_Count()` 会 +1，方便你发现"对面升级了"。
- C 板收到比它旧的版本（字段更少）→ **整帧丢掉**并计数。
  （不补 0 硬解：缺字段的载荷后面全是错位的，宁可这一帧没有，
  也不能让上层拿到一堆错位的数。）
- 字段宽度改了（比如 `seq` u16→u32）→ **长度变了**，同样被长度检查挡下来。
  ⚠ 注意这里不是靠 CRC：CRC 是按**实际收到的字节**算的，宽度改了两边的字节数
  一起变，CRC 照样能对上 —— 早期文档说"CRC 会挡住"是错的，靠的是长度检查。
  所以**发版前一定要让两边一起换，别只改一边**。

> 判断依据是 `Get_Length_Mismatch_Count()`。它一直是 0 才说明两边同步；
> 不为 0 时数值可能看起来"挺正常"，但其实全是错位的 —— 比 CRC 错更难查。

---

## 四、上层怎么用

### 读视觉来的数据（cmd 1）

```cpp
if (Manifold.Get_Status() == Manifold_Status_ENABLE && Manifold.Get_Vision_Target_Valid())
{
    float yaw   = Manifold.Get_Vision_Yaw_Command();      // 度，右为正
    float pitch = Manifold.Get_Vision_Pitch_Command();    // 度，上为正
    float dist  = Manifold.Get_Vision_Target_Distance();  // 米
    float omega = Manifold.Get_Vision_Target_Omega();      // 度/秒，反陀螺用
    uint8_t id  = Manifold.Get_Vision_Target_ID();        // 1~7，255=无
}
```

⚠ **单位是度不是弧度**。视觉内部算弧度，发帧前乘 57.29578 转过来的。
按弧度理解的话云台会疯狂空转 —— 这条踩过坑。

⚠ **`target_id` 是装甲板编号，不是裁判系统的机器人 ID**：
视觉端的 1~5 是数字板，6 是大装甲 BO，7 是小装甲 BS。
裁判系统那边才是机器人 ID（1=英雄 2=工程 3/4/5=步兵 7=哨兵）。
两套编号不是一回事，别混。要机器人的 ID 就用 `Referee.Get_Robot_ID()`。

### 读操作手提示（cmd 3）

```cpp
if (Manifold.Get_Assist_Valid())
{
    float ax = Manifold.Get_Assist_Aim_Px_X();       // 绿环（建议命中点）
    float dy = Manifold.Get_Assist_Drop_Px_Y();      // 十字（当前炮口落点）
    uint16_t w = Manifold.Get_Assist_Image_Width();  // 坐标对应哪张画面
    uint8_t px_frame = Manifold.Get_Assist_Px_Frame(); // 0=视觉相机 1=图传相机
}
```

这一路**目前只解析、不转发**。转发到官方图传 0x0310 是下一步的事。

### 填电控发给视觉的数据（cmd 2）

```cpp
Manifold.Set_Friction_Omega(Booster.Motor_Friction_Left.Get_Now_Filter_Omega()); // 实测角速度
Manifold.Set_Chassis_Yaw_Rate(Chassis.Get_Now_AHRS_Omega() * 180.0f / PI);       // 底盘自转
Manifold.Set_Chassis_Velocity_X/Y/Z(...);                                        // 相机平动速度
```

上面这些 `robot.Manifold_Data_Update()` 里都接好了（ita_robot.cpp），不用重复写。

**弹速 v0 由视觉端算**：电控只发摩擦轮的**实测**角速度，视觉那边用
`v0 = ω × 摩擦轮半径 × 滑动系数` 换算（两个常数在 `rm_config.yaml` 的 `ballistics` 段）。
所以换弹道、换弹药只改视觉那一份配置，不用两个工程各维护一套常数。

⚠ 必须用**实测**值 `Get_Now_Filter_Omega()`，不是设定值 `Get_Friction_Omega()`。

### 看链路质量

```cpp
Manifold.Get_Rx_Frame_Count();          // 收到多少帧
Manifold.Get_Crc_Error_Count();         // CRC 错了几帧 ← 链路质量第一指标
Manifold.Get_Resync_Count();            // 重同步了几次
Manifold.Get_Lost_Frame_Count();        // 按 seq 统计丢了多少帧
Manifold.Get_Length_Mismatch_Count();   // 载荷长度和预期不符的次数 ← 两边协议没同步
Manifold.Get_Tx_Skipped_Count();        // 因为 UART 忙没发出去的帧数
```

**联调时先看 CRC 错误数**。它是 0 才说明物理链路是好的；
如果非 0，先查接线、波特率、供电共地，别急着调算法。

`Get_Length_Mismatch_Count()` 不为 0 就说明**两边的 protocol.yaml 没同步** ——
这时候数值看起来可能"挺正常"，但其实全是错位的，比 CRC 错还难查。

### 要一组自洽的数据，用快照

视觉帧是在 UART 中断里写的。主循环里挨个调 `Get_Vision_*()` 有可能读到
"新的 yaw + 旧的 pitch"这种**撕裂**的一帧（结构体整体赋值不是原子的）。

```cpp
Struct_RM_VisionToEc v;
Manifold.Get_Vision_Snapshot(&v);   // 34 字节，短临界区里整体拷贝
// 之后用 v.yaw_deg / v.pitch_deg / v.valid ...（这组数一定来自同一帧）
```

云台控制这种"一组数必须互相自洽"的地方用它；只是看看值的话直接调 getter 也够。

---

## 五、协议缺口（新版协议里没有、但旧协议有的东西）

中科大原协议有、新协议没有的字段，现在**没地方放**。列在这里，别到时候
在代码里翻半天找不到：

| 缺的东西 | 旧协议 | 现在的影响 | 建议 |
|---|---|---|---|
| ~~相机平动速度~~ | ~~`Velocity_X` / `Velocity_Y`~~ | ✅ **已补**：`ec_to_vision` 的 `chassis_vx/vy/vz`（VER 3），视觉端做瞄准自运动补偿 | 用 `Set_Chassis_Velocity_X/Y/Z()` 填 |
| ~~底盘自转角速度~~ | 旧协议里**没有** | ✅ **已补**：`ec_to_vision` 的 `chassis_yaw_rate_deg_s`（VER 3） | 用 `Set_Chassis_Yaw_Rate()` 填 |
| ~~弹速~~ | ~~`v0`（电控直接给）~~ | ✅ **改了**：现在电控发摩擦轮**实测角速度** `friction_omega_rad_s`，v0 由视觉端换算 | 用 `Set_Friction_Omega()` 填 |
| **我方阵营（敌方颜色）** | `Enemy_Color` | 视觉端从 `rm_config.yaml` 的 `aimer.ours` 读死，比赛中途切换阵营要改配置重启 | 在 `ec_to_vision` 加 `enemy_color`，或者接受"配置里定死" |
| **自瞄优先级（装甲/机关）** | `Aiming_Priority` | 能量机关那条线没法从 C 板切 | 可以借用 `ec_to_vision.mode`（0/1/2），但语义不完全一致 |
| **云台角速度前馈** | `Omega_FeedForward` | 新协议的 `omega_deg_s` 是**目标**角速度，不是云台自己的角速度 | 前馈可以由 C 板自己算（云台编码器差分），不需要传 |
| **算法置信度** | `Confidence_Level` | 视觉侧没发 | 不重要，可以不加 |

### 五.1 那三个相机速度字段该怎么填

| 字段 | 单位 | 从哪来 | 坐标系 |
|---|---|---|---|
| `chassis_vx` | 米/秒 | 底盘轮速 | **相机系**，x = 向右 |
| `chassis_vy` | 米/秒 | 底盘轮速 | **相机系**，y = 竖直**向下**（OpenCV 约定，不是左右） |
| `chassis_vz` | 米/秒 | 底盘轮速 | **相机系**，z = 向前 |
| `chassis_yaw_rate_deg_s` | 度/秒 | 底盘陀螺仪（BMI088）直接给 | 绕竖直轴，正方向与云台 yaw 一致 |
| `friction_omega_rad_s` | 弧度/秒 | 摩擦轮**实测**角速度（C620 编码器） | 绕摩擦轮轴 |

相机系的平动速度**必须已经旋到相机系**：电控那边按云台 yaw 旋转过，
视觉直接拿去算补偿，**不要再转一次**。

`ita_robot.cpp` 的 `Manifold_Data_Update()` 里已经接好了，
其中横移方向的符号（`lat` 左正还是右正）取决于底盘轮子的安装方向，
**上台架对一下**：机器人往左平移时 `lat` 应该是正的。
符号搞反了补偿会变成加倍打偏，比不补偿还糟。

### 五.2 为什么"相机速度"是视觉需要的东西

不是视觉关心车往哪走。视觉需要的是**相机自己在世界系里怎么动**。

关键在于：**子弹是从发射时刻的枪口飞出去的**，而 EKF 外推给出的是目标相对
**命中时刻的相机**的位置。两者差一个"相机在弹丸飞行时间内的位移"：

```
瞄准方向 ∝ q(t_hit) + v_cam · t_flight
```

3 m/s × 0.33 s ≈ 1 m，在 5 m 处就是 11° —— 不补这一项，横移时必打偏。

**为什么只能电控给**：视觉只有相机，没有轮速、没有里程计。相机装在云台上，
云台编码器测的是**相对底盘**的角，底盘自己转了它读 0。

**和视觉端配置的关系**：Jetson 那边 `rm_config.yaml` 的 `chassis:` 段现在
只是"用不用它"的开关 + 兜底值（默认 0 = 当作"相机不动"）。真值走这条协议。
自运动补偿本身还有一个总开关 `chassis.self_motion_compensation`，
**默认关** —— 等台架上验过符号和量级再开。


> 这些缺口**不影响第一步跑通链路**。等视觉那侧的反陀螺真的要上时再补。
> 补的时候就是"改 yaml → 生成 → 编译"三步，不用动 C 板代码。

---

## 六、已知的坑

1. **`drv_uart.cpp` 的 `HAL_UART_ErrorCallback` 已经补全所有串口了**（2026-11-13）。
   之前只处理 USART1 和 USART6，USART3（视觉链路）出一次 ORE/FE 之后
   DMA 就再也没人拉起，链路直接死掉 —— 现在六个口都覆盖了。

2. **`UART_Reinit()` 必须先 `HAL_UART_AbortReceive()` 再 `ReceiveToIdle`**（已修）。
   `HAL_UARTEx_ReceiveToIdle_DMA` 开头判 `RxState == READY`，
   而 ReceiveToIdle DMA 正常跑着的时候 `RxState` 一直是 `BUSY_RX` ——
   不先中止的话，这个"重新初始化"其实是个空操作。已修。

3. **`UART_Init` 的第三个参数是「DMA 接收缓冲的长度」**，
   `main.cpp` 里传的是 `UART_BUFFER_SIZE`（256，即 `drv_uart.h` 里那个缓冲的大小）。
   ⚠ **不能传 512** —— `UART_Init` 是拿它当 `HAL_UARTEx_ReceiveToIdle_DMA` 的接收长度用的，
   写大了会让 DMA 往 256 字节的数组里写 512 字节，直接写爆全局缓冲。
   桥接内部另有一个 512 字节缓冲，用来跨空闲中断拼半帧，那个跟这个参数无关。
   （一帧 `assist_to_ec` 是 60 字节，50 Hz + 25 Hz 一共约 2.9 KB/s，
   460800 波特率 46 KB/s，绰绰有余。）

4. **帧头 0xA5 可能出现在载荷里**（float 的一个字节就是 0xA5）。
   所以拆帧时**不能**用"后面还有别的 0xA5 就是垃圾"这种土办法 ——
   那样会误杀正在收的半帧。正确的判据是"后面有没有一个**完整且 CRC 正确**的帧"，
   本目录的实现就是这么做的。
   ⚠ **Jetson 端和 PC 端原来都是土办法**（`jetson/src/transport.cpp` 的
   `decode_frame`、`tools/proto.py` 的 `decode_frame`），2026-11-13 已经一起改成同样的判据。
   `rm_transport_test` 要在板子上重跑一次确认（本机没有 Linux 环境，编译不了那部分）。

5. **C 板发送的判断用 `gState`，不能用 `HAL_UART_GetState()`。**
   `HAL_UART_GetState()` 会把接收状态也算进去，而 ReceiveToIdle DMA 下
   `RxState` 一直是 `BUSY_RX` —— 拿它判断会导致**一帧都发不出去**。
   另外判断忙闲**必须在写发送缓冲之前**做，反过来的话上一帧的 DMA 还在发、
   缓冲已经被这一帧覆盖了，发出去的是半新半旧的一团乱码。

6. **`RxState` 的重新武装发生在用户回调之后**（HAL 的行为，不是我们能改的）。
   也就是说用户回调执行的那几微秒里，新到的字节没人接。
   本目录的回调只做 memcpy + 拆帧（几微秒），而对面一帧 41~60 字节、
   间隔 20~40 ms，撞上的概率可以忽略，所以**不要**把这个顺序反过来
   （先武装再回调的话，DMA 会在你解析缓冲的时候往里写，那才是真错）。
   以后要是回调里开始干重活，就得改成循环 DMA 了。

7. **不要在 `dvc_manifold.cpp` 之外改协议字段。** 字段表只在 `protocol.yaml` 里。

---

## 七、验证方法

跨端一致性是这么验的（两套**独立实现**对撞，不是同一份代码自证）：

- **PC 侧**：`视觉框架/tools/proto.py`（直接读 protocol.yaml）
- **C 板侧**：本目录生成的 `dvc_manifold_proto.h` + 手写的 `dvc_manifold.cpp`

一条命令跑完（需要 g++）：

```powershell
cd E:\robomaster\视觉框架
python tools\bridge_selftest\run.py
```

它会：造一条"脏"字节流（前置垃圾 → 完整帧 → 拆两半的帧 → 打坏 CRC 的帧 →
**噪声里的假帧头** → 尾部垃圾，外加一次缓冲溢出和一次载荷长度不符），
用 PC 侧编一遍、用 C 板代码解一遍，**逐字段比对 41 项**。

> 那条"噪声里的假帧头"不是凑数的：字节 `A5 64 00` 会被读成"LEN=421 的大帧"，
> 而它永远等不齐。没有前瞻判据的解析器会卡在这里，链路看着还活着、数据却冻住了
> （实测：只解出 3 帧、seq 停在 101）。
