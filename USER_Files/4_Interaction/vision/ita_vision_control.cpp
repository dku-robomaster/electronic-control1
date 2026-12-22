/**
 * @file ita_vision_control.cpp
 * @brief 视觉 Manifold 交互逻辑：目标消费约定与状态回填
 */
#include "../robot/ita_robot.h"
#include <math.h>

/**
 * @brief 视觉 Manifold 控制入口
 *
 */
 /**
 * @brief 视觉链路最小接入：判存活 + 判目标有效 + 把绝对角指令转成云台目标角
 *
 * @note 1) 视觉发的是【绝对目标角，单位是度】。协议文件里明确写了
 *          "传输单位是度不是弧度，按弧度理解云台会疯狂空转"。
 *       2) Set_Now_Gimbal_Yaw/Pitch 在新协议里已经是空实现（deprecated），
 *          视觉直接给绝对角，所以这里不再上报当前角。
 *       3) 视觉给的是绝对角，交互层统一消费；这里不设云台目标角。
 */
void Class_Robot::Manifold_Control()
{
    // 视觉的"消费端"统一在 Gimbal_Control() 里：
    //   那里用 A 键的 Gimbal_Yaw_Speed_Mode 决定走位控还是速控，
    //   再结合这里的 Get_Status() / Get_Vision_Target_Valid() 判断目标有效性。
    //
    // 所以这里**不能再设云台目标角** —— 两个函数都在 1 kHz 上跑，
    // 谁后调谁生效，会变成每拍互相覆盖。这里只保留一个统一入口，
    // 将来把开火许可、弹速档位接进来时放这儿。
    (void)Manifold;
}


/**
 * @brief 向视觉回填摩擦轮转速、底盘偏航角速度和底盘平动速度
 */
void Class_Robot::Manifold_Data_Update()
{
    // ① 摩擦轮实测角速度（视觉端拿它换算弹速v0 = ω × 半径 × 滑动系数）
    Manifold.Set_Friction_Omega(Booster.Motor_Friction_Left.Get_Now_Filter_Omega());

    // ② 底盘自转角速度：Chassis.Get_Now_AHRS_Omega() 按顺时针为正返回，和云台 yaw 同号。
    Manifold.Set_Chassis_Yaw_Rate(Chassis.Get_Now_AHRS_Omega() * 180.0f / PI);

    // ③ 相机平动速度（相机系）
    //    底盘速度是"前进/横移"两个分量，先按云台 yaw 旋到云台朝向：
    //        fwd = vx·cosψ − vy·sinψ   （前进分量）
    //        lat = vx·sinψ + vy·cosψ   （横移分量）
    //    再映射到相机系：z=前、x=右、y=下。
    //    ⚠ lat 的左右正负取决于底盘轮子的安装方向，**上台架对一下**：
    //      机器人往左平移时 lat 应该是正的（这时 v_cam.x 才是负的）。
    //      符号搞反了补偿会变成加倍打偏，比不补偿还糟。
    const float yaw = Gimbal.Get_Now_Yaw_Angle();
    const float cos_y = arm_cos_f32(yaw);
    const float sin_y = arm_sin_f32(yaw);
    // Chassis 现在是 +X=车右 / +Y=车头；先换回本段公式用的 前进 vx / 左移 vy。
    const float vx_forward = Chassis.Get_Now_Velocity_Y();
    const float vy_left = -Chassis.Get_Now_Velocity_X();
    const float fwd = vx_forward * cos_y - vy_left * sin_y;
    const float lat = vx_forward * sin_y + vy_left * cos_y;
    Manifold.Set_Chassis_Velocity_Z(fwd);   // 相机系 z = 向前
    Manifold.Set_Chassis_Velocity_X(-lat);  // 相机系 x = 向右（lat 是左正）
    Manifold.Set_Chassis_Velocity_Y(0.0f);  // 相机系 y = 竖直向下，无升降速度
}
