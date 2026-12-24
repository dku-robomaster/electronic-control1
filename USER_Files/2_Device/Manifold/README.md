# Manifold —— Jetson ↔ C 板 视觉链路桥接（CAN1 分片传输）

这一套文件负责**视觉（Jetson Orin Nano）和电控（C 板）之间说话**。
2026-12-24 起传输层从 UART 换到了 **CAN1**：A5 帧格式一个字节没变，只是按 7 字节分片装进 CAN 标准帧。

| 文件 | 作用 | 能改吗 |
|---|---|---|
| `dvc_manifold.h` / `.cpp` | 桥接逻辑：CAN 分片收/发、拼帧、CRC 校验、暴露数据、发帧 | 能改，是手写的 |
| `dvc_manifold_proto.h` | **协议字段表 + A5 帧编解码原语** | **不能改**，自动生成 |
| `..\..\..\..\agent_tools\manifold_can.py` | CAN 分片层的 Python 参考实现 + 自检（给视觉端对照/自测用） | 参考实现 |

---

## 一、这条链路长什么样

```
  海康相机 ──USB3──▶ Jetson Orin Nano ──CAN1──▶ C 板 ──▶ 云台 / 发射
                            │                  ▲
                            │                  │
                     protocol.yaml          这里就是本目录
                     （协议唯一定义）      （dvc_manifold）
```

三个方向的数据：

| 命令字 | 帧名 | 方向 | 频率 | 固定区 | 整帧（A5） | CAN 分片数 |
|---|---|---|---|---|---|---|
| 1 | `vision_to_ec` | Jetson → C 板 | 50 Hz | 35 B | 42 B | 6 片 |
| 2 | `ec_to_vision` | C 板 → Jetson | 50 Hz | 40 B | 47 B | 7 片 |
| 3 | `assist_to_ec` | Jetson → C 板 | 25 Hz | 53 B | 60 B | 9 片 |

### 1. A5 帧格式（不变）

```
+------+--------+------+--------+---------------+---------+
| SOF  |  CMD   | VER  |  LEN   |    PAYLOAD    |  CRC16  |
| 0xA5 | 1 byte | 1 B  | 2 (LE) |    LEN 字节    | 2 (LE)  |
+------+--------+------+--------+---------------+---------+
```

CRC16 = CCITT-FALSE（poly 0x1021 / init 0xFFFF / 不反射 / xorout 0x0000），
覆盖 SOF → PAYLOAD 末尾（不含 CRC 自身），小端。
标准校验值：`CRC16("123456789") == 0x29B1`。

### 2. CAN1 分片格式（2026-12-24 新增）

CAN 经典数据帧一帧只有 8 字节，装不下 42~60 字节的 A5 帧，所以按 7 字节分片：

| CAN 标准 ID | 方向 | 内容 |
|---|---|---|
| **0x310** | Jetson → C 板 | A5 帧分片：cmd1 `vision_to_ec` / cmd3 `assist_to_ec` |
| **0x311** | C 板 → Jetson | A5 帧分片：cmd2 `ec_to_vision` |

数据帧：**11 位标准 ID、数据帧、DLC = 8**（1 Mbps，与 CAN1 上电机一致）。

```
Data[0]    = 分片序号 idx（每个 A5 帧都从 0 开始，逐片 +1）
Data[1..7] = A5 帧字节流的第 7*idx .. 7*idx+6 字节
最后一帧 Data[1..7] 里不足 7 字节的部分补 0（接收端按 A5 帧长度只取有效字节）
```

示例（cmd1 `vision_to_ec`，整帧 42 B = 6 片，正好 6×7 无补零）：

| CAN 帧 | Data[0] | Data[1..7] |
|---|---|---|
| 第 1 片 | 0x00 | A5 01 02 23 00 <payload[0]> <payload[1]> |
| 第 2 片 | 0x01 | payload[2..8] |
| ... | ... | ... |
| 第 6 片 | 0x05 | payload[30..34] + CRC 2 字节 = 7 字节 |

- cmd2（47 B = 6×7 + 5）：第 7 片 Data[0]=0x06，Data[1..5] 有效，Data[6..7] 补 0。
- cmd3（60 B = 8×7 + 4）：第 9 片 Data[0]=0x08，Data[1..4] 有效，Data[5..7] 补 0。
- 两个方向的 ID 不同，同一方向上 cmd1 与 cmd3 共用 0x310：**发送端必须一帧发完再发下一帧**，
  接收端按 `idx==0` 识别新帧起点。

**接收端判据**（`Class_Manifold::CAN_RxCpltCallback`）：

1. 只认 `StdId == 0x310`、标准数据帧、DLC 恰好 8；否则计入 `Can_Frag_Error_Count` 并复位拼帧。
2. `idx == 0`：丢弃任何未拼完的残帧（计数），重新开始；首片 7 字节已覆盖帧头，先验
   `SOF==0xA5` 与 `LEN<=256`，不合法直接丢。
3. `idx != 0`：必须严格等于期望序号（前一片 +1）；不连续/没有在拼的帧 → 丢弃当前拼帧，
   等下一个 `idx == 0`。
4. 拼满 `5 + LEN + 2` 字节后校验 CRC16：通过 → `Handle_Frame()`（更新数据与统计），
   不通过 → `Crc_Error_Count++` / `Resync_Count++`，等下一个 `idx == 0`。

含义：**丢任意一片 = 整帧丢弃**，不会产出半帧脏数据；下一个 `idx==0` 自动恢复。
`Lost_Frame_Count`（按 A5 帧 `seq` 跳变统计）会反映丢掉了几帧。

**发送端行为**（C 板 → Jetson，`0x311`）：

- 每 `Tx_Interval_Ms`（默认 20 ms = 50 Hz）编一帧 cmd2（47 B），分 7 片发。
- 每次主循环迭代推一片，**只在 CAN1 三个发送邮箱全空时才入队** —— 邮箱要留给
  `0x1FF`（发射机构）和 `0x2FE`（云台 Pitch）两个电机命令帧，视觉分片不能占着邮箱把它们挡掉。
- 到下一个发送时刻还没发完（总线太挤）→ 丢掉剩余分片、`Tx_Skipped_Count++`，这一拍发新的帧
  （旧数据对视觉没意义，不攒着补发）。
- 用 `CAN_Send_Data()` 发送，不经过 0x1FF/0x2FE 的"邮箱所有权"逻辑。

**优先级与总线负载**：

- CAN 按 ID 数值仲裁，数值越小优先级越高。CAN1 上已有 `0x1FF`（发射机构命令）、
  `0x2FE`（云台命令）和 `0x205~0x20A` 反馈；视觉分片取 **0x310/0x311 > 0x2FE**，
  仲裁优先级最低，总线上忙时视觉流量让路给电机 —— 反过来会挤掉云台命令帧（历史问题 Fix40）。
- 视觉分片流量：Jetson→C 板 6×50 + 9×25 = 525 帧/s；C 板→Jetson 7×50 = 350 帧/s；
  合计约 875 帧/s（8 字节帧按 ~110~120 us/帧估算）≈ 增加 **8%~10%** 的 CAN1 负载。
  CAN1 上电机本身的负载按历史记录约 60%（估算值，未实测），合起来约 70%。
  上板后若实测 `Tx_Skipped_Count` 一直涨，先降 cmd3 频率或 cmd1 频率（或缩短帧），
  不要动分片 ID 优先级。

---

## 二、接线与配置

### 1. 硬件：CAN1（PD0 RX / PD1 TX）

| 线 | 说明 |
|---|---|
| CAN1（C 板 PD0 RX / PD1 TX，经收发器） | 与发射机构（0x205~0x207）和云台 Pitch（0x20A）**同一条总线** |
| 波特率 | **1 Mbps**（`can.c`: Prescaler=3 / BS1=11 / BS2=2 / SJW=1），Jetson 侧 CAN 适配器必须一致 |
| 终端电阻 | 总线两端各 120 Ω（C 板和 Jetson 适配器在两端时，两头都要有） |
| 共地 | C 板与 Jetson CAN 适配器必须共地 |

- Jetson 需要一个 CAN 接口 / USB-CAN 适配器（经典 CAN 2.0，1 Mbps，标准帧，能发 8 字节帧）。
- 总线上**至少要有另一个节点 ACK**（Jetson 适配器会 ACK）：CAN1 上只有 C 板一个节点、
  没人 ACK 时 bxCAN 会一直重发并在 32 次错误后进 bus-off（`AutoBusOff=ENABLE` 会自己恢复，
  但链路是不通的）。接线前先确认适配器在位、终端电阻正常。
- CAN1 的滤波器是全收（Mask=0），**不用改 CubeMX / 滤波器**。
- Manifold 不再占用任何 UART：`main.cpp` 去掉了 `UART_Manifold_Call_Back` 与
  `UART_Init(&huart6, UART_Manifold_Call_Back, ...)`，USART6 空出。
- DR16 手柄/遥测仍在 **USART1（`huart1`，程序里的 1 / 硬件 UART2，PB7 RX / PA9 TX）**，
  `dr16_bridge.py` 照旧连 COM5。

### 2. 打开总开关

`Class_Manifold` 没有单独的宏开关：正常版固件里 `robot.Init()` 会调 `Manifold.Init(&hcan1)`，
`main.cpp` 的 `CAN_Booster_Pitch_Call_Back()` 把 `0x310` 转发给
`robot.Manifold.CAN_RxCpltCallback()`。台架版（`LAUNCHER_BENCH`）不初始化 Manifold。

### 3. Jetson 端

视觉框架的 `rm_config.yaml` 里原来 `transport.ec.device: /dev/ttyUSB0` + `baud` 那套 UART 配置
要换成 CAN 适配器（如 `can0` / 串口转 CAN 设备，1 Mbps），**帧格式改成分片**：

- 直接用 `agent_tools\manifold_can.py` 里的 `fragment()` / `Reassembler` 逻辑（和固件逐条对应）；
- `output_mode` 仍然是**位置环 / 速度环**的唯一开关：

| `output_mode` | Jetson 发的角 | C 板该用 |
|---|---|---|
| `position` | `yaw_deg` / `pitch_deg`（度） | `Get_Vision_Yaw_Command()` |
| `velocity` | `yaw_rate_deg_s` / `pitch_rate_deg_s`（度/秒） | `Get_Vision_Yaw_Rate_Command()` |

两边不一致 = C 板拿角速度当角度使，云台会疯狂空转。

### 4. 电气

原 UART 的 3.3V TTL 要求作废；现在是 CAN 差分（CAN_H / CAN_L），按上面 1 Mbps + 终端电阻 + 共地接。

---

## 三、字段要增删怎么办

**不要手改 `dvc_manifold_proto.h`。** 它是生成的。

协议的唯一真相是 `E:\robomaster\视觉框架\jetson\config\protocol.yaml`。
**加字段只影响 A5 帧长度，CAN 分片层不用改**：帧变长了就是片数变多（`ceil(新长度/7)`），
接收端按 `LEN` 自动拼、末尾补零自动忽略。只需要两边同步更新 `protocol.yaml` 并重新生成头文件。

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

上面这些 `robot.Manifold_Data_Update()` 里都接好了（ita_vision_control.cpp），不用重复写。

**弹速 v0 由视觉端算**：电控只发摩擦轮的**实测**角速度，视觉那边用
`v0 = ω × 摩擦轮半径 × 滑动系数` 换算（两个常数在 `rm_config.yaml` 的 `ballistics` 段）。
所以换弹道、换弹药只改视觉那一份配置，不用两个工程各维护一套常数。

⚠ 必须用**实测**值 `Get_Now_Filter_Omega()`，不是设定值 `Get_Friction_Omega()`。

### 看链路质量

```cpp
Manifold.Get_Rx_Frame_Count();          // 收到多少完整 A5 帧
Manifold.Get_Crc_Error_Count();         // CRC 错了几帧
Manifold.Get_Resync_Count();            // 重同步次数（CAN 分片下等于 CRC 错次数）
Manifold.Get_Lost_Frame_Count();        // 按 seq 统计丢了多少帧
Manifold.Get_Length_Mismatch_Count();   // 载荷长度和预期不符的次数 ← 两边协议没同步
Manifold.Get_Can_Frag_Error_Count();    // CAN 分片/拼帧错误（丢片、序号不连续、残帧、DLC 不对）
Manifold.Get_Tx_Skipped_Count();        // 上一帧分片没发完、整帧被丢掉的次数
```

**联调时先看这几个**：

- `Get_Rx_Frame_Count()` 应随 50 Hz（cmd1）+ 25 Hz（cmd3）增长；
- `Get_Can_Frag_Error_Count()` 非 0 → 分片丢/乱序（先查总线负载、Jetson 侧发送端是否严格一帧发完再发下一帧、
  是否 DLC 总是 8、ID 是否 0x310）；
- `Get_Crc_Error_Count()` 非 0 → 拼齐了但内容不对（极少见，CAN 自身有 CRC；多半是拼帧错位或发送端把两帧交叉分片了）；
- `Get_Length_Mismatch_Count()` 非 0 → 两边 protocol.yaml 没同步；
- `Get_Tx_Skipped_Count()` 一直涨 → CAN1 太挤，20 ms 内连 7 片都推不完（降视觉发送频率或查总线负载）。

### 要一组自洽的数据，用快照

视觉帧是在 **CAN 接收中断**里写的。主循环里挨个调 `Get_Vision_*()` 有可能读到
"新的 yaw + 旧的 pitch"这种**撕裂**的一帧（结构体整体赋值不是原子的）。

```cpp
Struct_RM_VisionToEc v;
Manifold.Get_Vision_Snapshot(&v);   // 35 字节，短临界区里整体拷贝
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

`ita_vision_control.cpp` 的 `Manifold_Data_Update()` 里已经接好了，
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

1. **分片 ID 必须是 0x310/0x311，不能是 0x210/0x211。**
   CAN 按 ID 数值仲裁，0x210/0x211 比 0x2FE（云台 Pitch 命令）小 → 优先级比云台命令高，
   会把 0x2FE 挤掉（历史问题 Fix40：0x2FE 仲裁失败导致"转一会卡一下"）。
   0x310/0x311 比 CAN1 上所有电机帧都大，永远排在最后。

2. **发视觉分片前必须等 CAN1 三个发送邮箱全空。**
   `drv_can.cpp` 的 `TIM_CAN` 每 2 ms 往 CAN1 发 0x1FF（发射机构）和 0x2FE（云台），
   如果视觉分片占着邮箱，电机命令的 `HAL_CAN_AddTxMessage` 会直接失败、电流指令断拍。
   `Can_Tx_Pump()` 因此要求 `TSR` 的 TME0/1/2 全为 1 才入队一片，并且入队放在关中断的
   短临界区里（与 TIM2 ISR 里的 `CAN_Send_Data` 互斥，避免两边选中同一个邮箱）。

3. **DLC 必须是 8，IDE/RTR 必须是标准数据帧。**
   短帧里 `Data[DLC..7]` 是上一个帧的残留字节，拼进去就是脏数据。接收端直接判 DLC!=8 丢帧并计
   `Can_Frag_Error_Count`。

4. **分片必须严格按序、同一帧连续发完再发下一帧。**
   0x310 上 cmd1 和 cmd3 共用 ID；如果发送端把两帧的分片交叉着发，接收端拼到 `idx==0`
   会把前一帧当残帧丢掉，报文全乱。丢一片 = 整帧丢掉，等下一个 `idx==0` 恢复，不会出半帧。

5. **最后一帧的补零不参与 CRC/解析。**
   接收端按 A5 帧头里的 `LEN` 只取 `5+LEN+2` 字节，补零自动忽略；发送端把不足 7 字节的
   `Data[1..7]` 补 0 即可（不要为了凑整在 A5 帧后面加字节）。

6. **CAN1 上只有 C 板一个节点时链路不通。**
   没有其他节点 ACK 时 bxCAN 会一直重发、进 bus-off（`AutoBusOff=ENABLE` 会恢复但永远发不出去）。
   必须接 Jetson 的 CAN 适配器（1 Mbps + 终端电阻 + 共地）。

7. **不要在 `dvc_manifold.cpp` 之外改协议字段。** 字段表只在 `protocol.yaml` 里。

---

## 七、验证方法

**A5 协议层跨端一致性**（原 UART 时代的对撞自检，仍然适用；需要装了视觉框架的机器）：

- **PC 侧**：`视觉框架/tools/proto.py`（直接读 protocol.yaml）
- **C 板侧**：本目录生成的 `dvc_manifold_proto.h` + 手写的 `dvc_manifold.cpp`

```powershell
cd E:\robomaster\视觉框架
python tools\bridge_selftest\run.py
```

**CAN 分片层**（本机可跑，验证分片/补零/丢片/CRC 恢复）：

```powershell
$env:PATH = "C:\Users\ReJoiCe\AppData\Local\Python\bin;" + $env:PATH
cd D:\DKU\Robomaster\RM_Electronic_Debugging\agent_tools
python manifold_can.py --selftest
```

它会检查：CRC16 标准值 0x29B1、三帧长度/片数（42→6、47→7、60→9）、最后一帧补零、
cmd1/cmd3 交替、丢中间片、完整帧后的多余分片、假帧头、CRC 错、短帧 DLC≠8 —— 全部按固件
`Class_Manifold::CAN_RxCpltCallback` 的同一套状态机跑一遍。

> 以上都只是主机侧/编译期验证。**CAN1 实机链路还没上板跑过**（等机械装好后用
> `Get_Rx_Frame_Count()` / `Get_Can_Frag_Error_Count()` / `Get_Tx_Skipped_Count()` 实测）。
