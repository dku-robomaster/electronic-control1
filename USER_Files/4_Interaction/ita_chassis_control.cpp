/**
 * @file    ita_chassis_control.cpp
 * @brief   底盘交互控制：功率管理、小陀螺/底盘对准云台、完整速度规划链
 * @author  yssickjgd (1345578933@qq.com)
 * @version 1.0
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 * 和 ita_gimbal_control.cpp / ita_booster_control.cpp 平级：
 * 三者都是 Class_Robot 的成员函数实现，只是按部件拆到不同文件。
 * 底盘特有的逻辑（功率上限、超容补偿、小陀螺、B 键底盘对准云台、
 * 云台系<->底盘系速度换算）都收在这里。
 */
#include "ita_robot.h"
#include <math.h>

void Class_Robot::Chassis_Control()
{
    // 根据裁判系统是否在线与可信决定功率
    float tmp_chassis_power_limit_max = 0.0f;
    if (Referee.Get_Status() == Referee_Status_DISABLE || Referee.Get_Referee_Trust_Status() == Referee_Data_Status_DISABLE)
    {
        // 裁判系统掉线或远端信息不可信
        if (Robot_Chassis_Type == Robot_Chassis_Type_POWER)
        {
            tmp_chassis_power_limit_max = chassis_power_first_power[0];//[Robot_Level - 1];
        }
        else if (Robot_Chassis_Type == Robot_Chassis_Type_HP)
        {
            tmp_chassis_power_limit_max = chassis_hp_first_power[Robot_Level - 1];
        }
    }
    else
    {
        // 裁判系统可信
        tmp_chassis_power_limit_max = Referee.Get_Self_Chassis_Power_Max();
    }

    // 调试模式兜底：上述两个分支理论上都不会让 power_limit = 0,
    // 但若 Referee/Supercap 均未 Init 时 (Referee 零初始化 -> Status=DISABLE,
    // 且 Robot_Level/Type 取了未初始化的非 1/HP 值), 数组越界会让结果为 0,
    // 进而压垮底盘电流. 显式做一个最小值保底.
    if (tmp_chassis_power_limit_max < 1.0f)
    {
        tmp_chassis_power_limit_max = 25.0f;
    }

    // 根据超级电容决定功率
    // ⚠ 这一段现在【永远进不去】：超级电容还没装，Supercap.Init() 是注释状态，
    //   Get_Status() 恒为 DISABLE。所以下面 +250W / +75W 的加速补偿都不会生效，
    //   底盘功率上限就是上面那张表算出来的值。
    //   保住这段代码是为了装上超容后直接可用，不要因为它不生效就删掉。
    if (Supercap.Get_Status() == Supercap_24_Status_ENABLE && Supercap_Enable == true)
    {
        // 超级电容在线且启用
        // 有电
        if(Supercap.Get_Energy_Status() == Supercap_24_Energy_Status_NORMAL)
        {
            if (Supercap_Accelerate_Status == true)
            {
                // 主动加速
                if (Supercap_Burst_Mode_Status == true)
                {
                    // 爆发加速
                    tmp_chassis_power_limit_max += 250.0f;
                }
                else
                {
                    // 一般加速
                    tmp_chassis_power_limit_max += 75.0f;
                }
            }
        }
    }
    /*if (Supercap.Get_Status() == Supercap_24_Status_ENABLE)
    {
        tmp_chassis_power_limit_max += PID_Referee_Chassis_Power.Get_Out();
    }
    else
    {
        tmp_chassis_power_limit_max += PID_Referee_Chassis_Power.Get_Out();
    }*/
    Chassis.Set_Power_Limit_Max(tmp_chassis_power_limit_max);

    // 速度上限与加减速规划控制
    float tmp_chassis_velocity_max, tmp_chassis_omega_max;
    if (Supercap_Accelerate_Status == true)
    {
        tmp_chassis_velocity_max = Params::interaction_chassis_velocity_max_boost;
        tmp_chassis_omega_max = Params::interaction_chassis_omega_max_boost;
    }
    else
    {
        tmp_chassis_velocity_max = Params::interaction_chassis_velocity_max_normal;
        tmp_chassis_omega_max = Params::interaction_chassis_omega_max_normal;
    }

    // 判断遥控器状态是否正常，不在线或急停直接断控
    // 注意：DR16.Init() 仅挂句柄, Status 需要 Alive 收到一帧后才置 ENABLE;
    // 在收到第一帧之前 Get_Left_Switch() 默认返回 DOWN (= 0),
    // 会立刻把底盘断控，跟"4 电机能转"项目里的 60W 兜底冲突.
    // 调试模式：把 init_finished 加进来，启动 1s 内允许底盘跑 （摇杆值此时为 0, 实际速度 = 0）.
    if (init_finished == false)
    {
        // 上电前 1ms: 啥都不干
        Chassis_Align_Mode_Status = false;
        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
        return;
    }
    if (DR16.Get_Status() == DR16_Status_DISABLE) //|| DR16.Get_Left_Switch() == DR16_Switch_Status_DOWN)
    {
        Chassis_Align_Mode_Status = false;
        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_DISABLE);
        return;
    }
    else
    {
        // 竞赛模式
        Chassis.Set_Chassis_Control_Type(Chassis_Control_Type_NORMAL);

        // 底盘速度期望值
        volatile float tmp_expect_direction_omega;
        // 底盘速度经过斜坡函数的值
        //float tmp_planning_chassis_velocity_x, tmp_planning_chassis_velocity_y, tmp_planning_chassis_omega;
        // 底盘速度传参值
        //float tmp_chassis_velocity_x, tmp_chassis_velocity_y, tmp_chassis_omega;

        // 遥控器摇杆值
        float dr16_left_x = DR16.Get_Left_X();
        float dr16_left_y = DR16.Get_Left_Y();
        // 排除死区
        dr16_left_x = Math_Abs(dr16_left_x) > DR16_Rocker_Dead_Zone ? dr16_left_x : 0.0f;
        dr16_left_y = Math_Abs(dr16_left_y) > DR16_Rocker_Dead_Zone ? dr16_left_y : 0.0f;

        // 摇杆控制
        // 车体坐标系按前进/左右平移定义，使用左摇杆 Y 作为前后、X 作为左右。
        tmp_expect_direction_omega = 0;//dr16_yaw * tmp_chassis_omega_max;

        // 键鼠控制

        if (DR16.Get_Keyboard_Key_Ctrl() == DR16_Key_Status_FREE)
        {
            // 没有按下Ctrl

        /*    if (DR16.Get_Keyboard_Key_W() == DR16_Key_Status_PRESSED)
            {
                tmp_expect_direction_velocity_x += tmp_chassis_velocity_max;
            }
            if (DR16.Get_Keyboard_Key_S() == DR16_Key_Status_PRESSED)
            {
                tmp_expect_direction_velocity_x -= tmp_chassis_velocity_max;
            }
            if (DR16.Get_Keyboard_Key_A() == DR16_Key_Status_PRESSED)
            {
                tmp_expect_direction_velocity_y += tmp_chassis_velocity_max;
            }
            if (DR16.Get_Keyboard_Key_D() == DR16_Key_Status_PRESSED)
            {
                tmp_expect_direction_velocity_y -= tmp_chassis_velocity_max;
            }*/
        }

        // 小陀螺状态控制

        if (Chassis_Gyroscope_Mode_Status == Robot_Gyroscope_Type_CLOCKWISE)
        {
            tmp_expect_direction_omega -= tmp_chassis_omega_max;
        }
        else if (Chassis_Gyroscope_Mode_Status == Robot_Gyroscope_Type_COUNTERCLOCKWISE)
        {
            tmp_expect_direction_omega += tmp_chassis_omega_max;
        }

        // B 键底盘对准云台：云台保持世界系朝向，底盘按最近的转向把车头
        // 转到枪口方向（相对车头角 → 0）。只动角速度通道，平移不受影响。
        // 到位、摇杆一动、切小陀螺、云台基准没建立、超时都退出。
        {
            static uint16_t s_align_ticks = 0U;
            static bool s_align_prev = false;
            if (Chassis_Align_Mode_Status && !s_align_prev)
            {
                s_align_ticks = 0U;
            }
            s_align_prev = Chassis_Align_Mode_Status;
            if (Chassis_Align_Mode_Status)
            {
                const float heading = Math_Modulus_Normalization(
                    Gimbal.Get_Yaw_Heading_Angle(), 2.0f * PI);
                const bool align_cancel =
                    (Chassis_Gyroscope_Mode_Status != Robot_Gyroscope_Type_DISABLE) ||
                    (Gimbal.Get_Yaw_Heading_Ready() == 0U) ||
                    (dr16_left_x != 0.0f) || (dr16_left_y != 0.0f) ||
                    (Math_Abs(heading) <= GIMBAL_TEST_CHASSIS_ALIGN_BAND) ||
                    (++s_align_ticks > 5000U);
                if (align_cancel)
                {
                    Chassis_Align_Mode_Status = false;
                    s_align_ticks = 0U;
                }
                else
                {
                    // 比例项定方向，减速包络保证按斜坡能力停住不过冲。
                    const float abs_h = Math_Abs(heading);
                    float align_omega = GIMBAL_TEST_CHASSIS_ALIGN_KP * abs_h;
                    const float brake_env =
                        sqrtf(2.0f * GIMBAL_TEST_CHASSIS_ALIGN_DECEL * abs_h);
                    if (align_omega > brake_env) align_omega = brake_env;
                    if (align_omega > tmp_chassis_omega_max) align_omega = tmp_chassis_omega_max;
                    // heading 为正 = 枪口在车头逆时针侧（左侧）⇒ 底盘逆时针（负向）转。
                    tmp_expect_direction_omega = (heading > 0.0f) ? -align_omega : align_omega;
                }
            }
        }

        // 速度斜坡函数

        // 底盘相对于云台角度
        /*float cos_yaw, sin_yaw;
        cos_yaw = arm_cos_f32(-Gimbal.Get_Now_Yaw_Angle());
        sin_yaw = arm_sin_f32(-Gimbal.Get_Now_Yaw_Angle());
        // 底盘相对于云台运动方向
        float chassis_now_vx, chassis_now_vy;
        chassis_now_vx = Chassis.Get_Now_Velocity_X() * cos_yaw + Chassis.Get_Now_Velocity_Y() * (-sin_yaw);
        chassis_now_vy = Chassis.Get_Now_Velocity_X() * sin_yaw + Chassis.Get_Now_Velocity_Y() * cos_yaw;
        // 规划速度
        Slope_Speed_X.Set_Now_Real(chassis_now_vx);
        Slope_Speed_Y.Set_Now_Real(chassis_now_vy);
        Slope_Speed_X.Set_Target(tmp_expect_direction_velocity_x);
        Slope_Speed_Y.Set_Target(tmp_expect_direction_velocity_y);
        Slope_Speed_X.TIM_Calculate_PeriodElapsedCallback();
        Slope_Speed_Y.TIM_Calculate_PeriodElapsedCallback();
        // 保存规划后结果
        tmp_planning_chassis_velocity_x = Slope_Speed_X.Get_Out();
        tmp_planning_chassis_velocity_y = Slope_Speed_Y.Get_Out();*/

        // 小陀螺模式前馈适配平动速度

        // 云台相对于底盘角度加前馈三角函数
        /*float cos_yaw_feedforward, sin_yaw_feedforward;
        if (Posture.AHRS_Chassis.Get_Status() == AHRS_BMI088_Status_ENABLE)
        {
            cos_yaw_feedforward = arm_cos_f32(Gimbal.Get_Now_Yaw_Angle() - Posture.Get_Chassis_Omega() * AHRS_Chassis_Omega_Feedforward);
            sin_yaw_feedforward = arm_sin_f32(Gimbal.Get_Now_Yaw_Angle() - Posture.Get_Chassis_Omega() * AHRS_Chassis_Omega_Feedforward);
        }
        else
        {
            cos_yaw_feedforward = arm_cos_f32(Gimbal.Get_Now_Yaw_Angle() - Posture.Get_Chassis_Omega() * Chassis_Omega_Feedforward);
            sin_yaw_feedforward = arm_sin_f32(Gimbal.Get_Now_Yaw_Angle() - Posture.Get_Chassis_Omega() * Chassis_Omega_Feedforward);
        }*/
        // 确保第一人称直线，乘上旋转矩阵
        //tmp_chassis_velocity_x = tmp_planning_chassis_velocity_x * cos_yaw_feedforward + tmp_planning_chassis_velocity_y * (-sin_yaw_feedforward);
        //tmp_chassis_velocity_y = tmp_planning_chassis_velocity_x * sin_yaw_feedforward + tmp_planning_chassis_velocity_y * cos_yaw_feedforward;

        // 角速度斜坡函数
        //Slope_Omega.Set_Target(tmp_expect_direction_omega);
        //Slope_Omega.Set_Now_Real(Posture.Get_Chassis_Omega());
        //Slope_Omega.TIM_Calculate_PeriodElapsedCallback();
        //tmp_planning_chassis_omega = Slope_Omega.Get_Out();

        //tmp_chassis_omega = tmp_planning_chassis_omega;

        //Chassis.Set_Target_Velocity_X(tmp_chassis_velocity_x);
        //Chassis.Set_Target_Velocity_Y(tmp_chassis_velocity_y);
        //Chassis.Set_Target_Omega(tmp_chassis_omega);
    // ── 完整速度规划链 ────────────────────────────────────────────────
    //
    //  摇杆给的是【云台坐标系】下的速度意图（操作员视角：前 = 云台枪口方向），
    //  而 Chassis.Set_Target_Velocity_X/Y 吃的是【底盘坐标系】。
    //  小陀螺时底盘在自转，两个系不重合，不换算的话推"前"车会斜着走。
    //
    //  这条链分五步：
    //    ① 摇杆 -> 云台系目标速度
    //    ② 底盘系实测速度 -> 云台系（斜坡的 Now_Real 必须和目标同系，否则斜坡会乱）
    //    ③ 在云台系里做斜坡（人手抖动在这里被平滑）
    //    ④ 云台系规划结果 -> 底盘系（乘旋转矩阵）
    //    ⑤ 角速度斜坡（底盘自转）
    //
    //  ④ 用的角度是 yaw - omega * T，不是裸 yaw：陀螺仪采样有延迟，
    //  减掉 omega*T 相当于把角度往前推一个采样周期，补偿小陀螺时的相位滞后。
    //  T 取 AHRS_Chassis_Omega_Feedforward（ita_robot.h，0.07 s）。

    // ① 云台系目标：左摇杆 Y = 前后，X = 左右
    // 左摇杆前推时 DR16 的 Left_Y 是负值（手柄 Y 轴向上为负），
    // 所以取反才是"往前"。
    // 平动摇杆做圆形限幅: X、Y 先看成平面向量, 模长超过 1 才按比例缩回单位圆。
    // 单轴满杆 (1,0) 模长仍为 1, 能达到满速度; 斜向满杆 (1,1) 缩成 (0.707,0.707),
    // 合成线速度仍为 v_max, 不会变成 square 对角线 √2*v_max。
    float stick_x = dr16_left_x;
    float stick_y = dr16_left_y;
    const float stick_norm = sqrtf(stick_x * stick_x + stick_y * stick_y);
    if (stick_norm > 1.0f)
    {
        stick_x /= stick_norm;
        stick_y /= stick_norm;
    }
    const float target_vx_g = -stick_y * tmp_chassis_velocity_max;
    const float target_vy_g = -stick_x * tmp_chassis_velocity_max;

    // ② 底盘系实测 -> 云台系
    //    yaw 取【相对车头基准】的角：0 = 枪口指向车头。
    //    这个角是【顺时针为正】：右摇杆右推=云台逆时针=>该角减小。
    //    底盘系的旋转矩阵按【逆时针为正】写，所以这里取反成逆时针角，
    //    换算出来的方向才和"云台转到哪，车就朝哪偏"一致。
    //    这样左摇杆推前，车就往枪口方向走（枪口模式）。
    // 底盘类现在输出的是 +X=车右 / +Y=车头。本函数下面的旋转矩阵仍用
    // “前进 vx / 左移 vy”这套操作员坐标，所以读出来先换回前进、左移两分量。
    const float chassis_forward_now = Chassis.Get_Now_Velocity_Y();
    const float chassis_left_now = -Chassis.Get_Now_Velocity_X();
    const float yaw_now = -Gimbal.Get_Yaw_Heading_Angle();
    const float cos_back = arm_cos_f32(-yaw_now);
    const float sin_back = arm_sin_f32(-yaw_now);
    const float now_vx_g = chassis_forward_now * cos_back +
                           chassis_left_now * (-sin_back);
    const float now_vy_g = chassis_forward_now * sin_back +
                           chassis_left_now * cos_back;

    // ③ 云台系斜坡
    Slope_Speed_X.Set_Now_Real(now_vx_g);
    Slope_Speed_Y.Set_Now_Real(now_vy_g);
    Slope_Speed_X.Set_Target(target_vx_g);
    Slope_Speed_Y.Set_Target(target_vy_g);
    Slope_Speed_X.TIM_Calculate_PeriodElapsedCallback();
    Slope_Speed_Y.TIM_Calculate_PeriodElapsedCallback();
    const float plan_vx_g = Slope_Speed_X.Get_Out();
    const float plan_vy_g = Slope_Speed_Y.Get_Out();

    // ④ 云台系规划 -> 底盘系，角度带采样延迟前馈
    //    Posture.Get_Chassis_Omega() 恒为 0（Posture 从未 Init），
    //    改用板载 BMI088 的实测角速度。
    const float chassis_omega_now = Chassis.Get_Now_AHRS_Omega();
    // 采样延迟补偿：把角度往前推一个采样周期。
    // yaw_now 是逆时针为正；Chassis.Get_Now_AHRS_Omega() 按执行器正方向返回顺时针为正。
    // 底盘顺时针自转会让 yaw_now 增大，所以外推一个采样周期用加号。
    const float yaw_feedforward =
        yaw_now + chassis_omega_now * AHRS_Chassis_Omega_Feedforward;
    const float cos_fwd = arm_cos_f32(yaw_feedforward);
    const float sin_fwd = arm_sin_f32(yaw_feedforward);
    const float tmp_chassis_velocity_x = plan_vx_g * cos_fwd + plan_vy_g * (-sin_fwd);
    const float tmp_chassis_velocity_y = plan_vx_g * sin_fwd + plan_vy_g * cos_fwd;

    // ⑤ 角速度斜坡（原来直接吃 tmp_expect_direction_omega，小陀螺起转会有阶跃）
    Slope_Omega.Set_Now_Real(chassis_omega_now);
    Slope_Omega.Set_Target(tmp_expect_direction_omega);
    Slope_Omega.TIM_Calculate_PeriodElapsedCallback();
    float tmp_chassis_omega = Slope_Omega.Get_Out();
    if (tmp_chassis_omega >  tmp_chassis_omega_max) tmp_chassis_omega =  tmp_chassis_omega_max;
    if (tmp_chassis_omega < -tmp_chassis_omega_max) tmp_chassis_omega = -tmp_chassis_omega_max;

    // ---- 写目标 ----
    // 上面算出的 tmp_chassis_velocity_x 是前进分量、tmp_chassis_velocity_y 是左移分量；
    // 底盘类吃 +X=车右 / +Y=车头，因此 右移 = −左移，前进 = +Y。
    Chassis.Set_Target_Velocity_X(-tmp_chassis_velocity_y);
    Chassis.Set_Target_Velocity_Y(tmp_chassis_velocity_x);
    Chassis.Set_Target_Omega(tmp_chassis_omega);
    }
}
