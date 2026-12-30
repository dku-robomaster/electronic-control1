/* ============================================================================
 *  dvc_manifold_proto.h —— C 板 ↔ Jetson 视觉链路协议（字段表 + 帧编解码）
 *
 *  ##  ⚠⚠ 本文件是【自动生成】的，请不要手改  ⚠⚠
 *
 *  生成器： 视觉框架/pc/protocol/gen_c_header.py
 *  数据源： 视觉框架/jetson/config/protocol.yaml
 *  重新生成：python pc\protocol\gen_c_header.py
 *  校验同步：python pc\protocol\gen_c_header.py --check
 *
 *  ── 为什么是生成的而不是手写的 ──────────────────────────────────────────
 *  协议字段会增删。C 板这边如果手写字段表，两边就得人工同步，迟早对不上，
 *  而且是"编译能过、跑起来数值莫名其妙"的那种错 —— 最难查。
 *
 *      protocol.yaml = 唯一真相
 *      本文件        = 由它生成的 C 侧字段表
 *
 *  加一个字段的完整流程：
 *      ① 改 jetson/config/protocol.yaml（字段只能加在 fields 末尾！）
 *      ② 把该帧的 ver 加 1
 *      ③ python pc\protocol\gen_c_header.py
 *      ④ 重新编译 C 板工程
 *      ⑤ 通知 Jetson 那边同步 protocol.yaml
 *
 *  ── 帧格式（与 Jetson 端逐字节一致）─────────────────────────────────────
 *    +------+--------+------+--------+---------------+---------+
 *    | SOF  |  CMD   | VER  |  LEN   |    PAYLOAD    |  CRC16  |
 *    | 0xA5 | 1 byte | 1 B  | 2 (LE) |    LEN 字节    | 2 (LE)  |
 *    +------+--------+------+--------+---------------+---------+
 *
 *    CRC16 = CCITT-FALSE：poly 0x1021 / init 0xFFFF / 不反射 / xorout 0x0000
 *    覆盖范围 = SOF → PAYLOAD 末尾（不含 CRC 自身），小端存放
 *    标准校验值：CRC16("123456789") == 0x29B1   ← 写代码前先验这个
 *    载荷字段紧密排列、无 padding；全小端
 *
 *  ── 用法 ────────────────────────────────────────────────────────────────
 *  字段直接从结构体成员上取：
 *      Struct_RM_VisionToEc v;
 *      v.yaw_deg = 12.5f;
 *  帧的编解码用下面这几个函数：
 *      rm_proto_encode() / rm_proto_decode() / rm_proto_crc16()
 * ==========================================================================*/

#ifndef DVC_MANIFOLD_PROTO_H
#define DVC_MANIFOLD_PROTO_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* 字节序必须是小端（STM32F4 默认就是小端，这里只是把它钉死） */
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__)
#  if (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
#    error "本协议规定小端字节序，当前编译器不是小端"
#  endif
#endif

/* 静态断言（C 和 C++ 都能用） */
#ifdef __cplusplus
#  define RM_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#  define RM_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

#ifdef __cplusplus
static_assert(sizeof(float) == 4, "float 必须是 32 位 IEEE754（协议里 f32 就是 4 字节）");
#else
_Static_assert(sizeof(float) == 4, "float 必须是 32 位 IEEE754（协议里 f32 就是 4 字节）");
#endif

/* ═══════════════════════ 类型映射（yaml 的 type → C 类型）═════════════════ */
#define RM_T_U8   uint8_t
#define RM_T_I8   int8_t
#define RM_T_U16  uint16_t
#define RM_T_I16  int16_t
#define RM_T_U32  uint32_t
#define RM_T_I32  int32_t
#define RM_T_F32  float
#define RM_T_F64  double

/* ═══════════════════════ 帧头常量 ════════════════════════════════════════ */
#define RM_PROTO_SOF              0xA5u   /* 帧头 */
#define RM_PROTO_HEADER_SIZE      5u      /* SOF + CMD + VER + LEN(u16 LE) */
#define RM_PROTO_CRC_SIZE         2u      /* CRC16(u16 LE) */

/* LEN 超过这个值一律当垃圾处理。
 * 取值有两条约束：
 *   ① 要比实际会用到的帧都大（现在最大是 assist_to_ec 的 54 字节，留足余量）
 *   ② **必须 ≤ 接收缓冲长度 − 7**（帧头 5 + CRC 2），
 *      否则那种长度的"帧"永远拼不齐，会一直占着接收缓冲的头，
 *      把后面真正的帧挡在外面。dvc_manifold.h 里有静态断言盯着这一条。
 */
#define RM_PROTO_MAX_PAYLOAD      256u


/* ═════════════════════════════════════════════════════════════════
 *  帧 vision_to_ec：视觉 → C 板：云台指令 + 目标信息
 *  方向：Jetson → C 板    命令字：1    版本：2    固定区：35 字节    整帧：42 字节
 * ═════════════════════════════════════════════════════════════════ */
#define RM_CMD_VISION_TO_EC       1u
#define RM_VER_VISION_TO_EC       2u
#define RM_LEN_VISION_TO_EC       35u

/* 字段表：X(字段名, 类型) —— 结构体、长度、校验全从这里长出来 */
#define RM_FIELDS_VISION_TO_EC(X) \
    X(yaw_deg,             RM_T_F32) \
    X(pitch_deg,           RM_T_F32) \
    X(yaw_rate_deg_s,      RM_T_F32) \
    X(pitch_rate_deg_s,    RM_T_F32) \
    X(distance,            RM_T_F32) \
    X(omega_deg_s,         RM_T_F32) \
    X(valid,               RM_T_U8 ) \
    X(mode,                RM_T_U8 ) \
    X(target_id,           RM_T_U8 ) \
    X(flags,               RM_T_U8 ) \
    X(seq,                 RM_T_U16) \
    X(ts_ms,               RM_T_U32) \
    X(fire_ready,          RM_T_U8 )

/* 结构体：packed 是必须的 —— 协议载荷没有对齐填充 */
#define RM_V2E_MEMBER(name, type)   type name;
typedef struct __attribute__((packed))
{
    RM_FIELDS_VISION_TO_EC(RM_V2E_MEMBER)
} Struct_RM_VisionToEc;

RM_STATIC_ASSERT(sizeof(Struct_RM_VisionToEc) == RM_LEN_VISION_TO_EC,
              "vision_to_ec 的固定区长度与 protocol.yaml 不一致（跑一下 gen_c_header.py）");

/* 逐字段偏移断言：保证结构体布局 == 协议载荷布局（没有对齐填充） */
RM_STATIC_ASSERT(offsetof(Struct_RM_VisionToEc, yaw_deg) == 0,
              "vision_to_ec.yaw_deg 必须在偏移 0" );
RM_STATIC_ASSERT(offsetof(Struct_RM_VisionToEc, pitch_deg) == 4,
              "vision_to_ec.pitch_deg 必须在偏移 4" );
RM_STATIC_ASSERT(offsetof(Struct_RM_VisionToEc, yaw_rate_deg_s) == 8,
              "vision_to_ec.yaw_rate_deg_s 必须在偏移 8" );
RM_STATIC_ASSERT(offsetof(Struct_RM_VisionToEc, pitch_rate_deg_s) == 12,
              "vision_to_ec.pitch_rate_deg_s 必须在偏移 12" );
RM_STATIC_ASSERT(offsetof(Struct_RM_VisionToEc, distance) == 16,
              "vision_to_ec.distance 必须在偏移 16" );
RM_STATIC_ASSERT(offsetof(Struct_RM_VisionToEc, omega_deg_s) == 20,
              "vision_to_ec.omega_deg_s 必须在偏移 20" );
RM_STATIC_ASSERT(offsetof(Struct_RM_VisionToEc, valid) == 24,
              "vision_to_ec.valid 必须在偏移 24" );
RM_STATIC_ASSERT(offsetof(Struct_RM_VisionToEc, mode) == 25,
              "vision_to_ec.mode 必须在偏移 25" );
RM_STATIC_ASSERT(offsetof(Struct_RM_VisionToEc, target_id) == 26,
              "vision_to_ec.target_id 必须在偏移 26" );
RM_STATIC_ASSERT(offsetof(Struct_RM_VisionToEc, flags) == 27,
              "vision_to_ec.flags 必须在偏移 27" );
RM_STATIC_ASSERT(offsetof(Struct_RM_VisionToEc, seq) == 28,
              "vision_to_ec.seq 必须在偏移 28" );
RM_STATIC_ASSERT(offsetof(Struct_RM_VisionToEc, ts_ms) == 30,
              "vision_to_ec.ts_ms 必须在偏移 30" );
RM_STATIC_ASSERT(offsetof(Struct_RM_VisionToEc, fire_ready) == 34,
              "vision_to_ec.fire_ready 必须在偏移 34" );

/* 字段偏移（对照协议文档用） */
/*   +0   yaw_deg            f32  deg     云台偏航指令（右为正）。output_mode=velocity 时这一项恒为 0 */
/*   +4   pitch_deg          f32  deg     云台俯仰指令（上为正）。output_mode=velocity 时这一项恒为 0 */
/*   +8   yaw_rate_deg_s     f32  deg/s   偏航角速度指令。output_mode=position 时这一项恒为 0 */
/*   +12  pitch_rate_deg_s   f32  deg/s   俯仰角速度指令。output_mode=position 时这一项恒为 0 */
/*   +16  distance           f32  m       到目标板心的水平距离。无目标时为 0（电控据此判断"有没有东西可打"） */
/*   +20  omega_deg_s        f32  deg/s   目标绕竖直轴的角速度估计（EKF 出的）。电控可以用它判"是不是小陀螺"， 决定要不要进反陀螺射击 */
/*   +24  valid              u8   -       1 = 有有效目标（上面几个数都能用）；0 = 无目标（角度全为 0）。 ⚠ 电控侧也要自己校验，不要无条件相信这个标志 */
/*   +25  mode               u8   -       回显 C 板当前实际档位（取自 ec_to_vision.mode）：2=AUTO 1=ASSIST 0=OFF。 档位由 C 板决定（X 键循环 2→1→0→2，上电默认 2），视觉不裁决； 当前模式 0（OFF）时视觉只发 valid=0 的安全心跳（distance=0、omega=0、target_id=255、fire_ready=0、flags=0、角速度 0，yaw/pitch 填最近回传的真实云台角或 0），不发 assist_to_ec */
/*   +26  target_id          u8   -       目标板编号 1~7，255 = 无目标。 ⚠ 是敌方那一组的序号，不是模型原始 class_id */
/*   +27  flags              u8   -       状态位（bit0 最低位）： bit0 = 目标为灰板（阵亡机器人，打了不掉血） bit1 = 疑似小陀螺（转速超阈） bit2 = 相机自运动未补偿（没 IMU，底盘动时数据可能不准） 目前只有 bit0 可能置位，其余恒 0（功能未接） */
/*   +28  seq                u16  -       帧序号，每帧 +1，65535 回绕。电控可以用它算丢包率 */
/*   +30  ts_ms              u32  ms      视觉侧单调时钟戳（开机以来毫秒数，不是绝对时间）。 用来算"这条指令有多旧"，以及和电控时间戳对延迟 */
/*   +34  fire_ready         u8   -       1 = 视觉这边的几何条件现在满足（有目标、距离在 1.2~7 m、目标转速已收敛到可预测、不是纯外推帧）。 0 = 视觉觉得这一枪没把握。 ⚠ **这是给操作手看的提示，不是许可、更不是命令**：2026-11-20 起 C 板不再用它裁决开火（实际上从来没接过），扳机/拨弹/热量/瞄准误差全在 C 板自己手里。 它的用途是让 C 板经图传链路（0x0310）转给操作手端，让操作手知道"视觉认为现在能打" */

/* ═════════════════════════════════════════════════════════════════
 *  帧 ec_to_vision：C 板 → 视觉：弹速/热量/拨弹/档位/真实云台角
 *  方向：C 板 → Jetson    命令字：2    版本：8    固定区：33 字节    整帧：40 字节
 * ═════════════════════════════════════════════════════════════════ */
#define RM_CMD_EC_TO_VISION       2u
#define RM_VER_EC_TO_VISION       8u
#define RM_LEN_EC_TO_VISION       33u

/* 字段表：X(字段名, 类型) —— 结构体、长度、校验全从这里长出来 */
#define RM_FIELDS_EC_TO_VISION(X) \
    X(v0,                  RM_T_F32) \
    X(dial_ready,          RM_T_U8 ) \
    X(mode,                RM_T_U8 ) \
    X(shoot_count,         RM_T_U16) \
    X(gun_yaw_deg,         RM_T_F32) \
    X(gun_pitch_deg,       RM_T_F32) \
    X(ts_ms,               RM_T_U32) \
    X(cam_vx,              RM_T_F32) \
    X(cam_vy,              RM_T_F32) \
    X(cam_vz,              RM_T_F32) \
    X(self_color,          RM_T_U8 )

/* 结构体：packed 是必须的 —— 协议载荷没有对齐填充 */
#define RM_E2V_MEMBER(name, type)   type name;
typedef struct __attribute__((packed))
{
    RM_FIELDS_EC_TO_VISION(RM_E2V_MEMBER)
} Struct_RM_EcToVision;

RM_STATIC_ASSERT(sizeof(Struct_RM_EcToVision) == RM_LEN_EC_TO_VISION,
              "ec_to_vision 的固定区长度与 protocol.yaml 不一致（跑一下 gen_c_header.py）");

/* 逐字段偏移断言：保证结构体布局 == 协议载荷布局（没有对齐填充） */
RM_STATIC_ASSERT(offsetof(Struct_RM_EcToVision, v0) == 0,
              "ec_to_vision.v0 必须在偏移 0" );
RM_STATIC_ASSERT(offsetof(Struct_RM_EcToVision, dial_ready) == 4,
              "ec_to_vision.dial_ready 必须在偏移 4" );
RM_STATIC_ASSERT(offsetof(Struct_RM_EcToVision, mode) == 5,
              "ec_to_vision.mode 必须在偏移 5" );
RM_STATIC_ASSERT(offsetof(Struct_RM_EcToVision, shoot_count) == 6,
              "ec_to_vision.shoot_count 必须在偏移 6" );
RM_STATIC_ASSERT(offsetof(Struct_RM_EcToVision, gun_yaw_deg) == 8,
              "ec_to_vision.gun_yaw_deg 必须在偏移 8" );
RM_STATIC_ASSERT(offsetof(Struct_RM_EcToVision, gun_pitch_deg) == 12,
              "ec_to_vision.gun_pitch_deg 必须在偏移 12" );
RM_STATIC_ASSERT(offsetof(Struct_RM_EcToVision, ts_ms) == 16,
              "ec_to_vision.ts_ms 必须在偏移 16" );
RM_STATIC_ASSERT(offsetof(Struct_RM_EcToVision, cam_vx) == 20,
              "ec_to_vision.cam_vx 必须在偏移 20" );
RM_STATIC_ASSERT(offsetof(Struct_RM_EcToVision, cam_vy) == 24,
              "ec_to_vision.cam_vy 必须在偏移 24" );
RM_STATIC_ASSERT(offsetof(Struct_RM_EcToVision, cam_vz) == 28,
              "ec_to_vision.cam_vz 必须在偏移 28" );
RM_STATIC_ASSERT(offsetof(Struct_RM_EcToVision, self_color) == 32,
              "ec_to_vision.self_color 必须在偏移 32" );

/* 字段偏移（对照协议文档用） */
/*   +0   v0                 f32  m/s     裁判系统 0x0207 实时射击数据里的弹丸初速度（m/s），由 C 板转发。视觉收到后自动覆盖配置里的 ballistics.v0；填 0 或 ≤1.0 表示没有有效弹速（裁判系统掉线/还没收到），视觉回到默认 22 m/s */
/*   +4   dial_ready         u8   -       1 = 拨弹机构就绪（有弹、没卡弹）；0 = 不能开火。目前只收不用 */
/*   +5   mode               u8   -       C 板当前实际档位 2=AUTO（默认，视觉云台接管+检测+瞄准辅助） 1=ASSIST（只检测+辅助，云台角由 C 板忽略，电控手动云台） 0=OFF（不输出目标、不发 assist_to_ec，只按 tx_hz 发 valid=0 心跳，电控手动云台）。 X 键在 C 板循环 2→1→0→2，视觉掉线等效 0 且 X 无效；视觉按它门控 io 输出，并回显到 vision_to_ec.mode / debug_frame.mode */
/*   +6   shoot_count        u16  -       累计发射数。用来对账"视觉建议开了几枪" vs "实际打了几发" */
/*   +8   gun_yaw_deg        f32  deg     云台真实偏航角（编码器读数）。 标定相机→枪口外参最关键的数据：让云台转到几个已知角度， 对比视觉算出的角度，差值就是外参误差 */
/*   +12  gun_pitch_deg      f32  deg     云台真实俯仰角。同上 */
/*   +16  ts_ms              u32  ms      C 板侧时间戳（C 板开机的毫秒数）。 ⚠ 它和 vision_to_ec.ts_ms 分属两台设备各自的单调时钟，**不能直接相减算延迟** —— 两边上电时刻不同、晶振也不同；要测延迟得先做一次时钟对齐（比如发一个回合把它记下来估偏移） */
/*   +20  cam_vx             f32  m/s     相机/枪口安装点的实际平动速度在**相机系**的 x 分量（米/秒，向右为正）。电控按底盘和云台运动合成并旋到相机系，不是单独的底盘速度；视觉直接用，不要再转一次 */
/*   +24  cam_vy             f32  m/s     相机/枪口安装点的实际平动速度在**相机系**的 y 分量（米/秒，向下为正）。相机系的 y 是**竖直向下**，不是左右 */
/*   +28  cam_vz             f32  m/s     相机/枪口安装点的实际平动速度在**相机系**的 z 分量（米/秒，向前为正）。⚠ 前进方向的这一项最容易漏 —— 斜着打的时候它才是主要误差来源 */
/*   +32  self_color         u8   -       C 板当前我方阵营：0=红方（上电默认） 1=蓝方。手柄 Y 键短按红↔蓝切换（DR16 在线即可，不依赖视觉链路）；视觉只处理敌方=与 self_color 相反颜色的目标 */

/* ═════════════════════════════════════════════════════════════════
 *  帧 assist_to_ec：视觉 → C 板：给操作手的提示数据（标记坐标 + 数字）
 *  方向：Jetson → C 板    命令字：3    版本：3    固定区：54 字节    整帧：61 字节
 * ═════════════════════════════════════════════════════════════════ */
#define RM_CMD_ASSIST_TO_EC       3u
#define RM_VER_ASSIST_TO_EC       3u
#define RM_LEN_ASSIST_TO_EC       54u

/* 字段表：X(字段名, 类型) —— 结构体、长度、校验全从这里长出来 */
#define RM_FIELDS_ASSIST_TO_EC(X) \
    X(seq,                 RM_T_U16) \
    X(ts_ms,               RM_T_U32) \
    X(valid,               RM_T_U8 ) \
    X(target_id,           RM_T_U8 ) \
    X(dist_m,              RM_T_F32) \
    X(aim_px_x,            RM_T_F32) \
    X(aim_px_y,            RM_T_F32) \
    X(drop_px_x,           RM_T_F32) \
    X(drop_px_y,           RM_T_F32) \
    X(target_px_x,         RM_T_F32) \
    X(target_px_y,         RM_T_F32) \
    X(img_w,               RM_T_U16) \
    X(img_h,               RM_T_U16) \
    X(flight_ms,           RM_T_F32) \
    X(yaw_deg,             RM_T_F32) \
    X(pitch_deg,           RM_T_F32) \
    X(px_frame,            RM_T_U8 ) \
    X(will_hit,            RM_T_U8 )

/* 结构体：packed 是必须的 —— 协议载荷没有对齐填充 */
#define RM_AST_MEMBER(name, type)   type name;
typedef struct __attribute__((packed))
{
    RM_FIELDS_ASSIST_TO_EC(RM_AST_MEMBER)
} Struct_RM_AssistToEc;

RM_STATIC_ASSERT(sizeof(Struct_RM_AssistToEc) == RM_LEN_ASSIST_TO_EC,
              "assist_to_ec 的固定区长度与 protocol.yaml 不一致（跑一下 gen_c_header.py）");

/* 逐字段偏移断言：保证结构体布局 == 协议载荷布局（没有对齐填充） */
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, seq) == 0,
              "assist_to_ec.seq 必须在偏移 0" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, ts_ms) == 2,
              "assist_to_ec.ts_ms 必须在偏移 2" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, valid) == 6,
              "assist_to_ec.valid 必须在偏移 6" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, target_id) == 7,
              "assist_to_ec.target_id 必须在偏移 7" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, dist_m) == 8,
              "assist_to_ec.dist_m 必须在偏移 8" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, aim_px_x) == 12,
              "assist_to_ec.aim_px_x 必须在偏移 12" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, aim_px_y) == 16,
              "assist_to_ec.aim_px_y 必须在偏移 16" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, drop_px_x) == 20,
              "assist_to_ec.drop_px_x 必须在偏移 20" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, drop_px_y) == 24,
              "assist_to_ec.drop_px_y 必须在偏移 24" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, target_px_x) == 28,
              "assist_to_ec.target_px_x 必须在偏移 28" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, target_px_y) == 32,
              "assist_to_ec.target_px_y 必须在偏移 32" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, img_w) == 36,
              "assist_to_ec.img_w 必须在偏移 36" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, img_h) == 38,
              "assist_to_ec.img_h 必须在偏移 38" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, flight_ms) == 40,
              "assist_to_ec.flight_ms 必须在偏移 40" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, yaw_deg) == 44,
              "assist_to_ec.yaw_deg 必须在偏移 44" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, pitch_deg) == 48,
              "assist_to_ec.pitch_deg 必须在偏移 48" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, px_frame) == 52,
              "assist_to_ec.px_frame 必须在偏移 52" );
RM_STATIC_ASSERT(offsetof(Struct_RM_AssistToEc, will_hit) == 53,
              "assist_to_ec.will_hit 必须在偏移 53" );

/* 字段偏移（对照协议文档用） */
/*   +0   seq                u16  -       帧序号 */
/*   +2   ts_ms              u32  ms      时间戳（视觉侧单调时钟） */
/*   +6   valid              u8   -       1 = 有目标，坐标有效 */
/*   +7   target_id          u8   -       目标板编号 1-7，255=无 */
/*   +8   dist_m             f32  m       目标距离（数字播报用） */
/*   +12  aim_px_x           f32  px      绿环（建议命中点）像素 x */
/*   +16  aim_px_y           f32  px      绿环像素 y */
/*   +20  drop_px_x          f32  px      十字（当前炮口落点）像素 x */
/*   +24  drop_px_y          f32  px      十字像素 y */
/*   +28  target_px_x        f32  px      预测命中点像素 x */
/*   +32  target_px_y        f32  px      预测命中点像素 y */
/*   +36  img_w              u16  px      这些坐标对应的图像宽度（操作手端要知道按什么比例缩放） */
/*   +38  img_h              u16  px      图像高度 */
/*   +40  flight_ms          f32  ms      弹丸飞行时间（数字播报用） */
/*   +44  yaw_deg            f32  deg     当前云台偏航 */
/*   +48  pitch_deg          f32  deg     当前云台俯仰 */
/*   +52  px_frame           u8   -       上面那三个像素坐标在哪台相机的画面坐标系里。0=视觉相机（工业相机 1440×1080，现在发的就是这个）；1=图传相机（官方 720P，做完双目外参标定才用）。两台相机位置不同，要把标记画在图传画面上得先用「视觉相机→图传相机」的相对位姿 + 图传相机内参把点投影过去。标定没做前只能发 0，标好改发 1，操作手端按这一位换算法；尺寸看 img_w/img_h */
/*   +53  will_hit           u8   -       1 = Jetson 判定“按当前实际云台姿态（电控回传的 gun_yaw_deg/gun_pitch_deg），此刻开火会命中”；0 = 不会命中 / 无目标 / 数据过期无法判断。判据（assist.cpp::will_hit_now）：用当前云台角算出弹道在目标深度平面的落点，落点与目标预测命中位置 tgt_cam 的横向、纵向偏差都在装甲板半宽/半高（armor.half_w / armor.half_h）以内，并且目标有效、非外推帧、距离/转速满足开火条件。它是给电控/操作手判断“现在扣扳机能不能中”的提示，不代替电控的开火许可与扳机逻辑。 */

/* ═══════════════════════ 帧编解码原语 ═══════════════════════════════════ */

/**
 * @brief CRC16-CCITT-FALSE：poly 0x1021, init 0xFFFF, 不反射, xorout 0x0000
 * @param data 数据指针
 * @param len  长度（字节）
 * @return CRC 值
 *
 * 标准校验值：rm_proto_crc16((const uint8_t*)"123456789", 9) == 0x29B1
 */
static inline uint16_t rm_proto_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    for (uint16_t i = 0; i < len; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint8_t bit = 0; bit < 8; bit++)
        {
            if (crc & 0x8000u)
            {
                crc = (uint16_t)((uint16_t)(crc << 1) ^ 0x1021u);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/**
 * @brief 组一帧：SOF | CMD | VER | LEN(u16 LE) | PAYLOAD | CRC16(u16 LE)
 * @param cmd          命令字
 * @param ver          协议版本
 * @param payload      载荷（按字段表紧密排列）
 * @param payload_len  载荷长度
 * @param out          输出缓冲
 * @param out_capacity 输出缓冲容量
 * @return 整帧字节数；0 = 缓冲不够
 */
static inline uint16_t rm_proto_encode(uint8_t cmd, uint8_t ver,
                                       const uint8_t *payload, uint16_t payload_len,
                                       uint8_t *out, uint16_t out_capacity)
{
    uint16_t total = (uint16_t)(RM_PROTO_HEADER_SIZE + payload_len + RM_PROTO_CRC_SIZE);
    if (out_capacity < total)
    {
        return 0;
    }
    out[0] = RM_PROTO_SOF;
    out[1] = cmd;
    out[2] = ver;
    out[3] = (uint8_t)(payload_len & 0xFFu);
    out[4] = (uint8_t)(payload_len >> 8);
    if (payload_len > 0)
    {
        memcpy(&out[RM_PROTO_HEADER_SIZE], payload, payload_len);
    }
    uint16_t crc = rm_proto_crc16(out, (uint16_t)(RM_PROTO_HEADER_SIZE + payload_len));
    out[RM_PROTO_HEADER_SIZE + payload_len] = (uint8_t)(crc & 0xFFu);
    out[RM_PROTO_HEADER_SIZE + payload_len + 1] = (uint8_t)(crc >> 8);
    return total;
}

/**
 * @brief 一整帧的解析结果
 */
typedef struct
{
    uint8_t cmd;            /* 命令字 */
    uint8_t ver;            /* 协议版本 */
    uint16_t payload_len;   /* 载荷长度 */
    const uint8_t *payload; /* 载荷首地址（指向调用者的缓冲，不拷贝） */
} Struct_RM_Frame;

/**
 * @brief 拆一帧（要求 buf 里已经有一整帧，且从帧头开始）
 * @param buf      字节流
 * @param buf_len  可用长度
 * @param frame    输出
 * @return true = 解出来了（CRC 已通过）；false = 不是完整帧或 CRC 不对
 */
static inline bool rm_proto_decode(const uint8_t *buf, uint16_t buf_len, Struct_RM_Frame *frame)
{
    if (buf_len < RM_PROTO_HEADER_SIZE)
    {
        return false;
    }
    if (buf[0] != RM_PROTO_SOF)
    {
        return false;
    }
    uint16_t len = (uint16_t)((uint16_t)buf[3] | ((uint16_t)buf[4] << 8));
    if (len > RM_PROTO_MAX_PAYLOAD)
    {
        return false;
    }
    uint16_t total = (uint16_t)(RM_PROTO_HEADER_SIZE + len + RM_PROTO_CRC_SIZE);
    if (buf_len < total)
    {
        return false;
    }
    uint16_t want = (uint16_t)((uint16_t)buf[RM_PROTO_HEADER_SIZE + len] |
                                ((uint16_t)buf[RM_PROTO_HEADER_SIZE + len + 1] << 8));
    uint16_t got = rm_proto_crc16(buf, (uint16_t)(RM_PROTO_HEADER_SIZE + len));
    if (want != got)
    {
        return false;
    }
    frame->cmd = buf[1];
    frame->ver = buf[2];
    frame->payload_len = len;
    frame->payload = &buf[RM_PROTO_HEADER_SIZE];
    return true;
}

#endif /* DVC_MANIFOLD_PROTO_H */
