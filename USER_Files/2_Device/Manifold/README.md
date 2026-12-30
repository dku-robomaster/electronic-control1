# Manifold —— Jetson ↔ C 板 视觉链路桥接（CAN1 分片传输）

这一套文件负责**视觉（Jetson Orin Nano）和电控（C 板）之间说话**。
2026-12-24 起传输层从 UART 换到了 **CAN1**：A5 帧格式一个字节没变，只是按 7 字节分片装进 CAN 标准帧。

| 文件 | 作用 | 能改吗 |
|---|---|---|
| `dvc_manifold.h` / `.cpp` | 桥接逻辑：CAN 分片收/发、拼帧、CRC 校验、暴露数据、发帧 | 能改，是手写的 |
| `dvc_manifold_proto.h` | **协议字段表 + A5 帧编解码原语** | **不能改**，自动生成 |
| 视觉端 `jetson/src/comm/transport.cpp`（`CanTransport` / `CanReassembler`） | CAN 分片层收发实现（和固件逐条对应） | 可改 |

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
| 2 | `ec_to_vision` | C 板 → Jetson | 50 Hz | 33 B | 40 B | 6 片 |
| 3 | `assist_to_ec` | Jetson → C 板 | 25 Hz | 54 B | 61 B | 9 片 |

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

CAN 经典数据帧一帧只有 8 字节，装不下 42~61 字节的 A5 帧，所以按 7 字节分片：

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

- cmd2（40 B = 5×7 + 5）：第 6 片 Data[0]=0x05，Data[1..5] 有效，Data[6..7] 补 0。
- cmd3（61 B = 8×7 + 5）：第 9 片 Data[0]=0x08，Data[1..5] 有效，Data[6..7] 补 0。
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

- 每 `Tx_Interval_Ms`（默认 20 ms = 50 Hz）编一帧 cmd2（40 B，VER 8），分 6 片发。
- 每次主循环迭代推一片，**只在 CAN1 三个发送邮箱全空时才入队** —— 邮箱要留给
  `0x1FF`（发射机构）和 `0x2FE`（云台 Pitch）两个电机命令帧，视觉分片不能占着邮箱把它们挡掉。
- 到下一个发送时刻还没发完（总线太挤）→ 丢掉剩余分片、`Tx_Skipped_Count++`，这一拍发新的帧
  （旧数据对视觉没意义，不攒着补发）。
- 用 `CAN_Send_Data()` 发送，不经过 0x1FF/0x2FE 的"邮箱所有权"逻辑。

**优先级与总线负载**：

- CAN 按 ID 数值仲裁，数值越小优先级越高。CAN1 上已有 `0x1FF`（发射机构命令）、
  `0x2FE`（云台命令）和 `0x205~0x20A` 反馈；视觉分片取 **0x310/0x311 > 0x2FE**，
  仲裁优先级最低，总线上忙时视觉流量让路给电机 —— 反过来会挤掉云台命令帧（历史问题 Fix40）。
- 视觉分片流量：Jetson→C 板 6×50 + 9×25 = 525 帧/s；C 板→Jetson 6×50 = 300 帧/s；
  合计约 825 帧/s（8 字节帧按 ~110~120 us/帧估算）≈ 增加约 **8%** 的 CAN1 负载。
  CAN1 上电机本身的负载按历史记录约 60%（估算值，未实测），合起来约 68%。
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

视觉框架的 `rm_config.yaml` 里已是 `transport.ec.mode: can`、`device: can0`（SocketCAN 接口名），
接口先 `ip link set can0 up type can bitrate 1000000`。视觉端 `jetson/src/comm/transport.cpp` 的
`CanTransport` / `CanReassembler` 按本目录规则做 7 字节分片（0x310 发、0x311 收）；旧 `serial` 后端保留兼容。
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
python pc\protocol\gen_c_header.py

# ④ 校验两边同步了（CI 可以挂这个）
python pc\protocol\gen_c_header.py --check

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

`Get_Status()` 只按 cmd1（`vision_to_ec`）判活：1 秒内收到过有效 cmd1 = ENABLE。
链路在线只是判活；电控云台是否由视觉指令接管还要看电控自己的自瞄档位
`Gimbal_Vision_Work_Mode`：`vision_takeover = 链路在线 && mode == 2(AUTO)`。
只有 AUTO 档在线时才用 `yaw_deg/pitch_deg` 做目标角（不要求 `valid=1`；无目标时
视觉指令本身就是归零/回中的角度）；`valid` 只表示这一帧有没有有效目标。
ASSIST(1)/OFF(0) 下链路仍在线，但云台走手动；视觉链路离线时无论档位如何都不接管。

```cpp
if (Manifold.Get_Status() == Manifold_Status_ENABLE)
{
    Struct_RM_VisionToEc v;
    Manifold.Get_Vision_Snapshot(&v);   // 一组数来自同一帧，不撕裂
    float yaw   = v.yaw_deg;            // 度，右为正
    float pitch = v.pitch_deg;          // 度，上为正
    float dist  = v.distance;           // 米
    float omega = v.omega_deg_s;        // 度/秒，反陀螺用
    uint8_t id  = v.target_id;          // 1~7，255=无
    uint8_t valid = v.valid;            // 1 = 这一帧有有效目标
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
    uint8_t will_hit = Manifold.Get_Assist_Will_Hit();  // VER 3：1 = 按当前云台角开火会命中
}
```

`assist_to_ec` 已升到 VER 3（固定区 54 B、整帧 61 B）：末尾追加 `will_hit`（u8，偏移 +53）。
1 = Jetson 判定“按当前实际云台姿态（它用我们回传的 `gun_yaw_deg/gun_pitch_deg`），此刻开火会命中”；0 = 不会 / 无目标 / 数据过期。判据是当前炮口方向的弹道落点在目标深度平面与预测命中位置的偏差是否在装甲板半宽/半高内（详见视觉框架 `assist.cpp::will_hit_now`）。
读取时配合 `Get_Assist_Last_Tick()` 判新鲜度。**它只是提示，不是开火许可**，不替代扳机、热量、卡弹等电控裁决。

这一路**目前只解析、不转发**。转发到官方图传 0x0310 是下一步的事。

### 填电控发给视觉的数据（cmd 2，VER 8）

```cpp
Manifold.Set_Bullet_Speed(v0);                   // 裁判系统 0x0207 弹丸初速；未接/未就绪填 0
Manifold.Set_Dial_Ready(1);                      // 发射机构使能状态（非 DISABLE = 1）
Manifold.Set_Mode(Gimbal_Vision_Work_Mode);      // 自瞄三模式：0=OFF/MANUAL，1=ASSIST，2=AUTO（上电默认 2）
Manifold.Set_Shoot_Count(count & 0xFFFFu);       // 累计发数（协议 u16，回绕）
Manifold.Set_Gun_Yaw(Gimbal.Get_Now_Yaw_Angle() * 180.0f / PI);      // 度，编码器相对底盘
Manifold.Set_Gun_Pitch(Gimbal.Get_Now_Pitch_Angle() * 180.0f / PI);  // 度，同上
Manifold.Set_Cam_Velocity_X(vx);                 // 相机系，向右为正，米/秒
Manifold.Set_Cam_Velocity_Y(vy);                 // 相机系，竖直向下为正
Manifold.Set_Cam_Velocity_Z(vz);                 // 相机系，向前为正
Manifold.Set_Self_Color(static_cast<uint8_t>(Manifold_Self_Color));  // VER 8：我方阵营 0=红 1=蓝
```

上面这些 `robot.Manifold_Data_Update()` 里都接好了（ita_vision_control.cpp），不用重复写。
`v0` 只取 `Referee.Get_Shot_Speed()`（由 `Referee.Get_Shot_Speed_Ready()` 确认 300 ms 内收到过
有效 0x0207）；裁判系统没接或数据过期时填 0，视觉端回退默认弹速 22 m/s。

`Set_Chassis_Velocity_X/Y/Z` 是旧名转调别名（VER 7 起字段改名 `cam_vx/vy/vz`）；
`Set_Friction_Omega` / `Set_Chassis_Yaw_Rate` 对应的字段已在 VER 6 / VER 5 删除，
现在只存值、不发送。

### 自瞄三模式（X 键）与 `ec_to_vision.mode`

电控侧的档位状态是 `ita_gimbal_control.cpp` 顶部的 `Gimbal_Vision_Work_Mode`
（`volatile uint8_t`，上电默认 **2**），`Manifold_Data_Update()` 通过
`Manifold.Set_Mode(Gimbal_Vision_Work_Mode)` 把它放进 `ec_to_vision.mode` 上报给视觉。
`vision_to_ec.mode`（`Manifold.Get_Vision_Mode()`）是视觉帧里的回显/建议字段，
电控不拿它做云台决策。

| `ec_to_vision.mode` | 名称 | 视觉检测 + 瞄准辅助 | 视觉云台接管（`vision_to_ec` 目标角） | 云台 |
|---|---|---|---|---|
| 2 | AUTO（上电默认） | 有 | 有（仅链路在线时） | 视觉离线时手动 |
| 1 | ASSIST | 有 | 无（忽略视觉目标角） | 始终手动 |
| 0 | OFF / MANUAL | 无 | 无 | 始终手动 |

- 切换键：手柄 **X**（`DR16.Get_Keyboard_Key_X()`，键盘位 bit12；采集端 `dr16_bridge.py`
  把手柄 X 映射到这里）。**短按**循环 `2 → 1 → 0 → 2`（默认 → 仅检测辅助 → 什么都没有 → 默认）。
  与其他按键一样是按下沿检测 + 先见松开保护：上电时按住或长按都不会连跳，必须松开再按才切下一档。
- **仅当视觉链路在线时 X 有效**：`Manifold.Get_Status() == Manifold_Status_ENABLE`
  （1 秒内收到过有效 cmd1 `vision_to_ec`）。掉线（超过 1 秒没收到 cmd1）时：
  - 云台等效为 mode 0：不接管、云台手动（与视觉离线时的现有手动路径完全一致）；
  - X 按键不改变模式状态；`Gimbal_Vision_Work_Mode` 原值保留，视觉重新上线后恢复原档位（上电默认 2）。
- 视觉端按收到的 `ec_to_vision.mode` 门控：mode 0 时不检测、不发 assist，
  但仍保持 `vision_to_ec` 心跳（`valid=0`）以维持电控的在线判定；mode 1 只做检测 + 辅助；
  mode 2 才同时把视觉目标角交给云台使用。
- 电控云台判定：`vision_link_online = (Get_Status() == ENABLE)` 只管判活；
  `vision_takeover = vision_link_online && (Gimbal_Vision_Work_Mode == 2U)` 才接管云台角
  （坐标系切到相对域、视觉目标角分支、位置环反馈域等）。从 AUTO 切到 ASSIST/OFF 或链路
  掉线时，世界系目标角从当前实际角重新起步并清位置环积分（`s_prev_frame_vision` 过渡），
  回到手动路径不跳变。

### 我方阵营（Y 键）与 `ec_to_vision.self_color`

`ec_to_vision` VER 8 在末尾新增 `self_color`（u8，固定区偏移 +32，固定区 33 B / 整帧 40 B / 6 片）：
**0 = 红方（上电默认），1 = 蓝方**，含义是 C 板当前我方阵营。视觉只处理敌方 = 与
`self_color` 相反颜色的目标（0=红我只打蓝，1=蓝我只打红）。

- 状态：`Class_Robot::Manifold_Self_Color`（`ita_robot.h`，类型 `Enum_Manifold_Enemy_Color`，
  上电默认 `Manifold_Enemy_Color_RED = 0`；枚举值正好与协议 0/1 一致）。
- 切换键：手柄 **Y**（`DR16.Get_Pad_Button_Y()` = `Get_Keyboard_Key_Shift()`，键盘位 bit4 /
  `DR16_KEY_SHIFT`；上位机 `dr16_bridge.py` 把 Y 按住写进 bit4，按住=1）。
  在 `ita_robot.cpp::Status_Control()`（1 ms 周期）里做**按下沿 + 先见松开保护**：
  上电时按住或长按只算一次，必须先见到松开、再见到按下才切下一次；每短按一次红↔蓝。
- **只要求 DR16 在线**（`DR16.Get_Status() == DR16_Status_ENABLE`；离线分支直接 return，
  状态不变、沿检测停滞），**不要求视觉链路在线**。Y 与 X 键的视觉三模式互不影响，
  X 仍只在视觉链路在线时有效。
- 上报：`ita_vision_control.cpp::Manifold_Data_Update()` 每拍调用
  `Manifold.Set_Self_Color(static_cast<uint8_t>(Manifold_Self_Color))` 写入 `Ec_Data.self_color`，
  `TIM_10ms_Send_PeriodElapsedCallback()` 用 `sizeof(Ec_Data)=33` 和 `RM_VER_EC_TO_VISION=8`
  编 40 B 整帧，自动带上新字段（无需改分片层）。
- 旧接口 `Set_Enemy_Color()` / `Get_Enemy_Color()` 只是本地 `Enemy_Color` 存值，不影响
  `self_color`；新代码请用 `Set_Self_Color()` / `Get_Self_Color()`。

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
- `Get_Tx_Skipped_Count()` 一直涨 → CAN1 太挤，20 ms 内连 6 片都推不完（降视觉发送频率或查总线负载）。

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

| 缺的东西 | 旧协议 | 现在的情况 |
|---|---|---|
| **我方阵营** | `Enemy_Color` | ✅ VER 8 已补：`ec_to_vision.self_color`（u8，偏移 +32，0=红方 1=蓝方）。上电默认红方，手柄 Y 键短按红↔蓝切换（DR16 在线即可），`Manifold.Set_Self_Color()` 每拍上报；视觉只处理敌方=相反颜色。旧 `Set_Enemy_Color()` 仍只存本地值、不影响上报 |
| **自瞄优先级（装甲/机关）** | `Aiming_Priority` | 能量机关那条线没法从 C 板切；`Set_Aiming_Priority()` 保留但值不发送 |
| 云台角速度前馈 | `Omega_FeedForward` | `omega_deg_s` 是**目标**角速度，不是云台自己的角速度；前馈由 C 板自己算（编码器差分） |
| 算法置信度 | `Confidence_Level` | 视觉侧没发，可以不加 |
| 相机平动速度 | — | 已在协议里：`cam_vx/vy/vz`（VER 7，原 `chassis_vx/vy/vz` 改名，含义不变） |
| 底盘角速度 / 摩擦轮角速度 | — | VER 5 删 `chassis_yaw_rate_deg_s`、VER 6 删 `friction_omega_rad_s`：视觉不用，电控也不再发 |
| 弹速 | `v0` | 电控用 `Set_Bullet_Speed()` 填裁判系统 0x0207 弹丸初速；未接/未就绪填 0，视觉回默认 22 m/s |

### 五.1 `cam_vx/vy/vz` 等字段怎么填

| 字段 | 单位 | 从哪来 | 坐标系 / 说明 |
|---|---|---|---|
| `v0` | 米/秒 | 裁判系统 0x0207 `Referee.Get_Shot_Speed()` | 0 或 ≤1.0 = 无有效弹速 |
| `dial_ready` | — | `Booster.Get_Booster_Control_Type() != DISABLE` | 1 = 发射机构使能 |
| `mode` | — | `Gimbal_Vision_Work_Mode`（`ita_gimbal_control.cpp`），`Manifold.Set_Mode()` 上报 | 自瞄三模式：0=OFF/MANUAL，1=ASSIST，2=AUTO；上电默认 2；X 键短按 2→1→0→2，仅视觉链路在线时有效；掉线期间状态保留、云台等效 0（手动） |
| `self_color` | — | `Manifold_Self_Color`（`ita_robot.h`，默认 `RED=0`），Y 键短按红↔蓝切换，`Manifold.Set_Self_Color()` 上报 | VER 8（偏移 +32）：0=红方，1=蓝方；只要求 DR16 在线，不依赖视觉链路；视觉只处理敌方=相反颜色 |
| `shoot_count` | — | `Booster.Get_Feeder_Total_Shots()` 低 16 位 | 65535 回绕 |
| `gun_yaw_deg` / `gun_pitch_deg` | 度 | `Gimbal.Get_Now_Yaw_Angle()` / `Get_Now_Pitch_Angle()` | 编码器相对底盘角，弧度×180/π |
| `cam_vx` | 米/秒 | 底盘平动/自转 + 云台 yaw/pitch 关节角速度在刚体杆臂上产生的切向速度，旋到相机系 | **相机系**，x = 向右 |
| `cam_vy` | 米/秒 | 同上（pitch 转动、杆臂和车体速度都会有分量） | **相机系**，y = 竖直**向下**（OpenCV 约定，不是左右） |
| `cam_vz` | 米/秒 | 同上 | **相机系**，z = 向前 |

`cam_vx/vy/vz` 是**相机光心**的绝对平动速度在相机系的投影，不是“只有底盘速度”。
`ita_vision_control.cpp` 的 `Manifold_Data_Update()` 按刚体运动学算（车体系 +X 右 / +Y 前 / +Z 上）：

```
r0      = (yaw_axis_x, yaw_axis_y, 0)                 底盘中心 → yaw 轴参考点
p_local = (0, 0, pitch_axis_z) + Rx(pitch)·(camera_x, camera_y, camera_z)
v_cam(车体系) = v_car + (0,0,−ψ̇_c)×r0
                + Rz(−ψ_rel)·[ (θ̇, 0, −(ψ̇_c+ψ̇_rel)) × p_local ]
再乘相机姿态旋转（与视觉 assist.cpp 的 world_to_cam 同一套）得到 cam_vx/vy/vz
```

`ψ̇_c` 是底盘自转（`Chassis.Get_Now_AHRS_Omega()`，右/顺时针为正），`ψ̇_rel` 和 `θ̇` 是云台相对底盘的 yaw / 抬头为正的 pitch 角速度（`Gimbal.Get_Now_Yaw_Omega()` / `Get_Now_Pitch_Omega()`）。
杆臂参数在 `USER_Files/params.yaml` 的 `camera_lever:` 段（单位米，默认全 0 = 相机与旋转中心重合，此时 pitch=0 下退化为旧公式）：
`yaw_axis_x/y`（底盘中心 → yaw 轴水平偏移）、`pitch_axis_z`（yaw 轴参考点 → pitch 轴高度）、`camera_x/y/z`（pitch 轴中心 → 相机光心，pitch 水平零位、yaw 局部系 x右 y前 z上）。
**上台架前先用卷尺量这 6 个值填进 params.yaml 再重新编译**；默认 0 只能保证“相机在旋转中心”的理想情况。
模型忽略了底盘俯仰/侧倾角速度（只取世界竖直轴自转）和底盘竖直速度。
相机系的平动速度**必须已经旋到相机系**：电控已经旋过，视觉直接拿去算补偿，**不要再转一次**。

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

**和视觉端配置的关系**：Jetson 那边 `rm_config.yaml` 的 `camera_motion:` 段是
"用不用它"的开关 + 兜底值（默认 0 = 当作"相机不动"）。真值走这条协议。
自运动补偿总开关 `camera_motion.self_motion_compensation` **默认关** —— 等台架验过符号和量级再开。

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

**A5 协议层 + CAN 分片跨端一致性**（推荐，需要装了视觉框架的机器）：

- **PC 侧**：`视觉框架/pc/protocol/proto.py` + `pc/protocol/bridge_selftest/run.py`（直接读 protocol.yaml）
- **C 板侧**：本目录生成的 `dvc_manifold_proto.h` + 手写的 `dvc_manifold.cpp`（真实代码在宿主端编译运行）

```powershell
cd E:\robomaster\视觉框架
python pc\protocol\bridge_selftest\run.py --cboard E:\robomaster\C\Infantry_v2
```

它生成 CAN 分片测试流喂给 `Class_Manifold::CAN_RxCpltCallback()`，检查：CRC16 标准值 0x29B1；
三帧长度/片数（cmd1 42→6、cmd2 40→6、cmd3 61→9）；最后一帧补 0；丢中间片/乱序/假帧头/非法 LEN/
DLC≠8/非 0x310 ID；坏 CRC；短载荷长度不符；cmd1 判活（cmd3 不保活）；发送节流 50 Hz；
0x311 分片序号连续；邮箱忙时跳过与恢复；`self_color` 默认 0 / 写入 1 读回；并把电控发出的 VER 8 整帧与 PC 侧按 protocol.yaml
编出来的字节逐字节比对；`assist_to_ec` VER 3 的 `will_hit` 也通过 `Get_Assist_Will_Hit()` 核对。
2026-12-30 本机实测 55 项全部一致。

视觉端接收/分片单元测试（Jetson 上或 WSL 里用 g++ 编译 `rm_transport_test`），
覆盖 58 项：CRC、schema、组帧拆帧、重同步、CAN 分片/重组/丢片恢复、`self_color`（VER 8）编解码与分片位置、旧 32 B 载荷缺字段降级 0 等。

> 以上是主机侧/编译期验证。电控 STM32 工程已用 arm-none-eabi-gcc 编译链接通过（build/Debug），
> **CAN1 实机链路还没上板跑过**（等机械装好后用 `Get_Rx_Frame_Count()` /
> `Get_Can_Frag_Error_Count()` / `Get_Tx_Frame_Count()` / `Get_Tx_Skipped_Count()` 实测，
> 并在 Jetson 上用 `candump can0` 看 0x310/0x311）。
