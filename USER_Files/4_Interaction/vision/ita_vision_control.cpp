/**
 * @file ita_vision_control.cpp
 * @brief 视觉 Manifold 交互逻辑：目标消费约定与状态回填
 */
#include "../robot/ita_robot.h"
#include <math.h>

/**
 * @brief 视觉 Manifold 控制入口
 *
 * @note 消费端统一在 Gimbal_Control() 里：链路在线（Manifold.Get_Status() ==
 *       ENABLE，只看 cmd1 vision_to_ec）且电控档位为 AUTO(2) 时才拿视觉发来的
 *       yaw_deg/pitch_deg 做目标角，不再要求 valid=1；valid 只表示“这一帧有没有
 *       有效目标”，无目标时视觉指令本来就是归零/回中的角度。
 *       电控档位见 Gimbal_Vision_Work_Mode（X 键短按 2=AUTO → 1=ASSIST → 0=OFF/MANUAL
 *       → 2，上电默认 2）。ASSIST 下视觉仍做检测 + 瞄准辅助，但云台走手动；
 *       OFF 下检测/辅助/云台接管全无。视觉链路离线（超过 1 秒没收到 cmd1）等效
 *       mode 0，云台退回手动位控。
 *
 * @note 1) 视觉发的是【绝对目标角，单位是度】。协议文件里明确写了
 *          "传输单位是度不是弧度，按弧度理解云台会疯狂空转"。
 *       2) Set_Now_Gimbal_Yaw/Pitch 在新协议里已经是空实现（deprecated），
 *          视觉直接给绝对角，所以这里不再上报当前角。
 *       3) 这里不设云台目标角 —— 两个函数都在 1 kHz 上跑，谁后调谁生效，
 *          会变成每拍互相覆盖。
 */
void Class_Robot::Manifold_Control()
{
    (void)Manifold;
}


/**
 * @brief 向视觉回填电控状态（ec_to_vision VER 8，33 字节载荷 / 40 字节整帧）
 *
 * 字段表（dvc_manifold_proto.h，protocol.yaml 的 VER 8）：
 *   v0 / dial_ready / mode / shoot_count / gun_yaw_deg / gun_pitch_deg / ts_ms /
 *   cam_vx / cam_vy / cam_vz / self_color（末尾 u8，偏移 +32，0=红方 1=蓝方）
 * ts_ms 由 Class_Manifold 发帧时填，这里不写。
 *
 * 裁判系统接上之后：v0 直接取 Referee 的 0x0207 实时弹丸初速；
 * dial_ready / mode / shoot_count 已经填好电控本地状态，后续有裁判数据时
 * 只需要替换对应来源，接口不变。
 */
void Class_Robot::Manifold_Data_Update()
{
    // ① 弹速 v0：裁判系统 0x0207 实时弹丸初速。Referee 未 Init / 0x0207 未就绪 /
    //    超过 300 ms 没更新 / 数值不合理 → 填 0，视觉端回到默认弹速（22 m/s）。
    float bullet_speed = 0.0f;
    if (Referee.Get_Shot_Speed_Ready() == Referee_Data_Status_ENABLE)
    {
        const float referee_v0 = Referee.Get_Shot_Speed();
        if (referee_v0 > 1.0f && referee_v0 < 1000.0f)
        {
            bullet_speed = referee_v0;
        }
    }
    Manifold.Set_Bullet_Speed(bullet_speed);

    // ② 拨弹就绪：发射机构处于使能（非 DISABLE）即视为可拨弹。
    //    这里只上报机构状态，不代替热量/卡弹/扳机判断（开火权始终在电控）。
    Manifold.Set_Dial_Ready(
        (Booster.Get_Booster_Control_Type() != Booster_Control_Type_DISABLE) ? 1U : 0U);

    // ③ 电控档位（ec_to_vision.mode）：X 键短按 2 → 1 → 0 → 2，上电默认 2=AUTO。
    //    0 = OFF/MANUAL：无检测、无瞄准辅助、无视觉云台接管（云台手动）；
    //    1 = ASSIST   ：仅检测 + 瞄准辅助，云台手动（忽略 vision_to_ec 的目标角）；
    //    2 = AUTO     ：视觉链路在线时视觉接管云台目标角 + 检测 + 瞄准辅助。
    //    视觉端按这个字段门控检测/辅助。仅链路在线时 X 键有效；掉线期间电控保留
    //    原档位（云台等效 mode 0 手动），重新上线后恢复原状态。
    //    这里发的是电控自己的状态 Gimbal_Vision_Work_Mode，不是视觉回显的
    //    Manifold.Get_Vision_Mode()。
    Manifold.Set_Mode(Gimbal_Vision_Work_Mode);

    // ④ 累计发射数（协议是 u16，超过 65535 按协议回绕）
    Manifold.Set_Shoot_Count(static_cast<uint16_t>(Booster.Get_Feeder_Total_Shots() & 0xFFFFU));

    // ⑤ 云台真实角（度）：编码器相对底盘角，与视觉 yaw_deg/pitch_deg 同一相对域，
    //    供视觉端标定“相机→枪口”外参和算自运动补偿。
    Manifold.Set_Gun_Yaw(Gimbal.Get_Now_Yaw_Angle() * 180.0f / PI);
    Manifold.Set_Gun_Pitch(Gimbal.Get_Now_Pitch_Angle() * 180.0f / PI);

    // ⑥ 相机光心的平动速度，旋到相机系（x右 y下 z前，米/秒）→ cam_vx / cam_vy / cam_vz
    //
    // 相机通过刚体杆装在云台旋转中心上。车体系（+X 右 / +Y 前 / +Z 上）下：
    //   r0      = (yaw_axis_x, yaw_axis_y, 0)            底盘中心 → yaw 轴参考点
    //   p_local = (0, 0, pitch_axis_z) + Rx(pitch) · (camera_x, camera_y, camera_z)
    //                                                        yaw 轴参考点 → 相机光心
    // 相机速度 = 底盘中心平动 + 底盘自转给 r0 的速度 + 云台关节（yaw+pitch）转动速度：
    //   v_cam(车体系) = v_car + (0,0,−ψ̇_c)×r0
    //                   + Rz(−ψ_rel) · [ (θ̇, 0, −(ψ̇_c+ψ̇_rel)) × p_local ]
    // 其中 ψ̇_c 是底盘自转（右/顺时针为正，Chassis.Get_Now_AHRS_Omega()），
    // ψ̇_rel 是云台相对底盘的 yaw 角速度，θ̇ 是抬头为正的 pitch 角速度；
    // Rz(−ψ_rel) 把 yaw 局部系转回车体系；最后乘相机系旋转矩阵（与 assist.cpp 的
    // world_to_cam 同一套）：
    //   cam_x =  cosψ·vx − sinψ·vy
    //   cam_y =  sinψ·sinθ·vx + cosψ·sinθ·vy − cosθ·vz
    //   cam_z =  sinψ·cosθ·vx + cosψ·cosθ·vy + sinθ·vz
    // 杆臂全 0 且 pitch=0 时退化成旧公式（只按 yaw 旋底盘平动）。
    const float yaw = Gimbal.Get_Now_Yaw_Angle();              // rad，右为正
    const float pitch = Gimbal.Get_Now_Pitch_Angle();          // rad，抬头为正
    const float yaw_rate_car = Chassis.Get_Now_AHRS_Omega();   // rad/s，右/顺时针为正
    const float yaw_rate_rel = Gimbal.Get_Now_Yaw_Omega();     // rad/s，相对底盘，右为正
    const float pitch_rate = Gimbal.Get_Now_Pitch_Omega();     // rad/s，抬头为正

    const float c_yaw = arm_cos_f32(yaw);
    const float s_yaw = arm_sin_f32(yaw);
    const float c_pitch = arm_cos_f32(pitch);
    const float s_pitch = arm_sin_f32(pitch);

    // 杆臂（params.yaml 的 camera_lever 段，单位 m）
    const float yaw_axis_x = Params::camera_lever_yaw_axis_x;
    const float yaw_axis_y = Params::camera_lever_yaw_axis_y;
    // pitch 抬头后，相机相对 yaw 轴参考点在 yaw 局部系（x右 y前 z上）里的位置
    const float px = Params::camera_lever_camera_x;
    const float py = Params::camera_lever_camera_y * c_pitch -
                     Params::camera_lever_camera_z * s_pitch;
    const float pz = Params::camera_lever_pitch_axis_z +
                     Params::camera_lever_camera_y * s_pitch +
                     Params::camera_lever_camera_z * c_pitch;

    // yaw 局部系的绝对角速度 = (θ̇, 0, −(ψ̇_c + ψ̇_rel))，对杆臂 p_local 取叉积
    const float wx = pitch_rate;
    const float wz = -(yaw_rate_car + yaw_rate_rel);
    const float v_local_x = -wz * py;
    const float v_local_y =  wz * px - wx * pz;
    const float v_local_z =  wx * py;

    // yaw 局部系 → 车体系：Rz(−ψ_rel)
    float v_right =  v_local_x * c_yaw + v_local_y * s_yaw;
    float v_front = -v_local_x * s_yaw + v_local_y * c_yaw;
    const float v_up = v_local_z;

    // 底盘中心平动 + 底盘自转给 yaw 轴参考点（r0）的速度：
    // (0,0,−ψ̇_c)×(x,y,0) = (ψ̇_c·y, −ψ̇_c·x, 0)
    v_right += Chassis.Get_Now_Velocity_X() + yaw_rate_car * yaw_axis_y;
    v_front += Chassis.Get_Now_Velocity_Y() - yaw_rate_car * yaw_axis_x;

    // 车体系 (+X右 +Y前 +Z上) → 相机系 (x右 y下 z前)
    const float cam_vx = c_yaw * v_right - s_yaw * v_front;
    const float cam_vy = s_yaw * s_pitch * v_right + c_yaw * s_pitch * v_front - c_pitch * v_up;
    const float cam_vz = s_yaw * c_pitch * v_right + c_yaw * c_pitch * v_front + s_pitch * v_up;

    Manifold.Set_Cam_Velocity_X(cam_vx);
    Manifold.Set_Cam_Velocity_Y(cam_vy);
    Manifold.Set_Cam_Velocity_Z(cam_vz);

    // ⑦ 我方阵营（ec_to_vision.self_color，VER 8 新增，偏移 +32）：0=红方 1=蓝方。
    //    上电默认红方，手柄 Y 键短按红↔蓝切换 Manifold_Self_Color（DR16 在线即可）。
    //    视觉只处理敌方 = 与 self_color 相反颜色的目标。
    Manifold.Set_Self_Color(static_cast<uint8_t>(Manifold_Self_Color));
}
