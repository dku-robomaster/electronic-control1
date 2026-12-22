/**
 * @file ita_referee_control.cpp
 * @brief 裁判系统上层交互：存活检测；旧版 Referee UI 绘制实现归档（当前未启用）
 */
#include "../robot/ita_robot.h"

/**
 * @brief 裁判系统 1 s 存活检测，由机器人 1000 ms 存活回调转发
 *
 * 当前 Referee.Init() 未启用，驱动内部保持 DISABLE，不会访问空串口指针。
 */
void Class_Robot::Referee_Alive_PeriodElapsedCallback()
{
    Referee.TIM_1000ms_Alive_PeriodElapsedCallback();
}

/* 以下为原 ita_robot.cpp 中的裁判系统 UI 实现。当前 Referee_Draw_Static_UI /
 * Referee_Draw_Dynamic_UI 的调用与 Referee.Init() 均未启用，整段只作归档保留，
 * 等重新接入裁判系统 UI 时再启用并核对图形协议。 */

/**
 * @brief 裁判系统画静态UI
 *
 */
 /*
void Class_Robot::Referee_Draw_Static_UI()
{
    // 底盘警戒线左
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_warning_left_line = Referee.Set_Referee_UI_Line(0, 0, Referee_Data_Interaction_Graphic_Color_ORANGE, 5, 400, 0, 660, 540);
    // 底盘警戒线右
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_warning_right_line = Referee.Set_Referee_UI_Line(0, 1, Referee_Data_Interaction_Graphic_Color_ORANGE, 5, 1550, 0, 1290, 540);
    // 弹道竖直线
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_booster_aiming_straight_line = Referee.Set_Referee_UI_Line(0, 2, Referee_Data_Interaction_Graphic_Color_MAIN, 2, 975, 350, 975, 500);
    // 近战准星直线
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_booster_near_line  = Referee.Set_Referee_UI_Line(0, 3, Referee_Data_Interaction_Graphic_Color_MAIN, 2, 975 - 140, 400, 975 + 140, 400);
    // 中距离准星矩形
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_booster_middle_rectangle = Referee.Set_Referee_UI_Rectangle(0, 4, Referee_Data_Interaction_Graphic_Color_MAIN, 2, 960, 540, 990, 500);
    // 发送当前五个图形
    Referee.UART_Send_Interaction_UI_Graphic_5(graphic_chassis_warning_left_line, graphic_chassis_warning_right_line, graphic_booster_aiming_straight_line, graphic_booster_near_line , graphic_booster_middle_rectangle);
    // 准备发送下一组
    HAL_Delay(34);

    // 云台航向指示直线
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_gimbal_vision_line = Referee.Set_Referee_UI_Line(1, 0, Referee_Data_Interaction_Graphic_Color_MAIN, 4, 960, 100, 960, 150);
    // 裁判系统备用状态标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_status_circle = Referee.Set_Referee_UI_Circle(2, 1, Referee_Data_Interaction_Graphic_Color_WHITE, 5, 1440 + 7 / 2 + 15, 375, 15);
    // 裁判系统备用颜色标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_color_status_circle = Referee.Set_Referee_UI_Circle(2, 2, Referee_Data_Interaction_Graphic_Color_WHITE, 5, 1440 + 7 / 2 + 15 * 6, 375, 15);
    // 裁判系统备用底盘标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_chassis_status_circle = Referee.Set_Referee_UI_Circle(2, 3, Referee_Data_Interaction_Graphic_Color_WHITE, 5, 1440 + 7 / 2 + 15 * 11, 375, 15);
    // 裁判系统备用发射机构标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_booster_status_circle = Referee.Set_Referee_UI_Circle(2, 4, Referee_Data_Interaction_Graphic_Color_WHITE, 5, 1440 + 7 / 2 + 15 * 15, 375, 15);
    // 发送当前五个图形
    Referee.UART_Send_Interaction_UI_Graphic_5(graphic_gimbal_vision_line, graphic_referee_status_circle, graphic_referee_color_status_circle, graphic_referee_chassis_status_circle, graphic_referee_booster_status_circle);
    // 准备发送下一组
    HAL_Delay(34);

    // 裁判系统备用字符串
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_ref_color_chs_bst_lv_string = Referee.Set_Referee_UI_String(2, 0, Referee_Data_Interaction_Graphic_Color_ORANGE, 3, 1440, 350, 15, 30);
    // 发送当前字符串
    Referee.UART_Send_Interaction_UI_Graphic_String(graphic_ref_color_chs_bst_lv_string, "ref_color_chs_bst_lv");
    // 准备发送下一组
    HAL_Delay(34);
}*/

/**
 * @brief 裁判系统画动态UI
 *
 */
 /*
void Class_Robot::Referee_Draw_Dynamic_UI()
{
    // 底盘速度模式字符串
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_speed_mode_string;
    // 发送当前字符串
    if(Supercap_Accelerate_Status == true && Supercap_Burst_Mode_Status == true)
    {
        graphic_chassis_speed_mode_string = Referee.Set_Referee_UI_String(3, 0, Referee_Data_Interaction_Graphic_Color_GREEN, 6, 1680, 640, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_chassis_speed_mode_string, "burst");
    }
    else if(Supercap_Accelerate_Status == true && Supercap_Burst_Mode_Status == false)
    {
        graphic_chassis_speed_mode_string = Referee.Set_Referee_UI_String(3, 0, Referee_Data_Interaction_Graphic_Color_GREEN, 6, 1680, 640, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_chassis_speed_mode_string, "accel");
    }
    else
    {
        graphic_chassis_speed_mode_string = Referee.Set_Referee_UI_String(3, 0, Referee_Data_Interaction_Graphic_Color_ORANGE, 4, 1680, 640, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_chassis_speed_mode_string, "normal");
    }
    // 准备发送下一组
    HAL_Delay(34);

    // 底盘姿态模式字符串
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_posture_mode_string;
    // 发送当前字符串
    if(Chassis_Gyroscope_Mode_Status == Robot_Gyroscope_Type_CLOCKWISE || Chassis_Gyroscope_Mode_Status == Robot_Gyroscope_Type_COUNTERCLOCKWISE)
    {
        // 小陀螺特殊模式
        graphic_chassis_posture_mode_string = Referee.Set_Referee_UI_String(3, 1, Referee_Data_Interaction_Graphic_Color_GREEN, 6, 1680, 560, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_chassis_posture_mode_string, "gyro");
    }
    else
    {
        // 非小陀螺
        graphic_chassis_posture_mode_string = Referee.Set_Referee_UI_String(3, 1, Referee_Data_Interaction_Graphic_Color_ORANGE, 4, 1680, 560, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_chassis_posture_mode_string, "normal");
    }
    // 准备发送下一组
    HAL_Delay(34);

    // 自瞄识别模式字符串
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_autoaiming_mode_string;
    // 发送当前字符串
    if(Manifold_Aiming_Priority == Manifold_Aiming_Priority_RUNE)
    {
        // 能量机关特殊模式
        graphic_autoaiming_mode_string = Referee.Set_Referee_UI_String(7, 1, Referee_Data_Interaction_Graphic_Color_GREEN, 6, 1680, 480, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_autoaiming_mode_string, "rune");
    }
    else
    {
        // 否则装甲板
        graphic_autoaiming_mode_string = Referee.Set_Referee_UI_String(7, 1, Referee_Data_Interaction_Graphic_Color_ORANGE, 4, 1680, 480, 40, 30);
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_autoaiming_mode_string, "armor");
    }
    // 准备发送下一组
    HAL_Delay(34);

    // 底盘功率标记整数
    bool tmp_chassis_alive_flag = true;
    for(int i = 0; i < 4; i++)
    {
        // 底盘掉线
        if(Chassis.Motor_Steer[i].Get_Status() == Motor_DJI_Status_DISABLE || Chassis.Motor_Wheel[i].Get_Status() == Motor_DJI_Status_DISABLE)
        {
            tmp_chassis_alive_flag = false;
            break;
        }
    }
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_power_integer;
    if(tmp_chassis_alive_flag == false)
    {
        // 底盘掉线
        graphic_chassis_power_integer = Referee.Set_Referee_UI_Integer(3, 2, Referee_Data_Interaction_Graphic_Color_PURPLE, 5, 1720, 750, 50, Referee.Get_Self_Chassis_Power_Max());
    }
    else
    {
        // 底盘在线
        graphic_chassis_power_integer = Referee.Set_Referee_UI_Integer(3, 2, Referee_Data_Interaction_Graphic_Color_GREEN, 5, 1720, 750, 50, Referee.Get_Self_Chassis_Power_Max());
    }
    // 底盘方向指示
    float delta_angle = Gimbal.Get_Now_Yaw_Angle();
    float tmp_x = 50 * arm_cos_f32(PI / 4.0f - delta_angle);
    float tmp_y = 50 * arm_sin_f32(PI / 4.0f - delta_angle);
    // 底盘方向指示线前
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_status_line_front;
    graphic_chassis_status_line_front = Referee.Set_Referee_UI_Line(3, 3, Referee_Data_Interaction_Graphic_Color_WHITE, 3, uint32_t(960 + tmp_x), uint32_t(100 + tmp_y), uint32_t(960 - tmp_y), uint32_t(100 + tmp_x));
    // 底盘方向指示线后
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_status_line_back;
    graphic_chassis_status_line_back = Referee.Set_Referee_UI_Line(3, 4, Referee_Data_Interaction_Graphic_Color_MAIN, 3, uint32_t(960 - tmp_x), uint32_t(100 - tmp_y), uint32_t(960 + tmp_y), uint32_t(100 - tmp_x));
    // 底盘方向指示线左
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_status_line_left;
    graphic_chassis_status_line_left = Referee.Set_Referee_UI_Line(3, 5, Referee_Data_Interaction_Graphic_Color_WHITE, 3, uint32_t(960 - tmp_x), uint32_t(100 - tmp_y), uint32_t(960 - tmp_y), uint32_t(100 + tmp_x));
    // 底盘方向指示线右
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_chassis_status_line_right;
    graphic_chassis_status_line_right = Referee.Set_Referee_UI_Line(3, 6, Referee_Data_Interaction_Graphic_Color_WHITE, 3, uint32_t(960 + tmp_x), uint32_t(100 + tmp_y), uint32_t(960 + tmp_y), uint32_t(100 - tmp_x));
    Referee.UART_Send_Interaction_UI_Graphic_5(graphic_chassis_power_integer, graphic_chassis_status_line_front, graphic_chassis_status_line_back, graphic_chassis_status_line_left, graphic_chassis_status_line_right);
    HAL_Delay(34);

    // 裁判系统备用状态标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_status_circle;
    if (Referee.Get_Status() == Referee_Status_DISABLE || Referee.Get_Referee_Trust_Status() == Referee_Data_Status_DISABLE)
    {
        // 裁判系统踢出
        graphic_referee_status_circle = Referee.Set_Referee_UI_Circle(5, 0, Referee_Data_Interaction_Graphic_Color_BLACK, 15, 1440 + 7 / 2 + 15, 375, 7);
    }
    else
    {
        // 裁判系统在线
        graphic_referee_status_circle = Referee.Set_Referee_UI_Circle(5, 0, Referee_Data_Interaction_Graphic_Color_MAIN, 15, 1440 + 7 / 2 + 15, 375, 7);
    }
    // 裁判系统备用颜色标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_color_status_circle;
    if (Manifold_Self_Color == Manifold_Enemy_Color_RED)
    {
        // 自家设定红色
        graphic_referee_color_status_circle = Referee.Set_Referee_UI_Circle(5, 1, Referee_Data_Interaction_Graphic_Color_PINK, 15, 1440 + 7 / 2 + 15 * 6, 375, 7);
    }
    else if (Manifold_Self_Color == Manifold_Enemy_Color_BLUE)
    {
        // 自家设定蓝色
        graphic_referee_color_status_circle = Referee.Set_Referee_UI_Circle(5, 1, Referee_Data_Interaction_Graphic_Color_CYAN, 15, 1440 + 7 / 2 + 15 * 6, 375, 7);
    }
    // 裁判系统备用底盘标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_chassis_status_circle;
    if (Robot_Chassis_Type == Robot_Chassis_Type_HP)
    {
        // 血量优先
        graphic_referee_chassis_status_circle = Referee.Set_Referee_UI_Circle(5, 2, Referee_Data_Interaction_Graphic_Color_CYAN, 15, 1440 + 7 / 2 + 15 * 11, 375, 7);
    }
    else if (Robot_Chassis_Type == Robot_Chassis_Type_POWER)
    {
        // 功率优先
        graphic_referee_chassis_status_circle = Referee.Set_Referee_UI_Circle(5, 2, Referee_Data_Interaction_Graphic_Color_PINK, 15, 1440 + 7 / 2 + 15 * 11, 375, 7);
    }
    // 裁判系统备用发射机构标记圆
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_booster_status_circle;
    if (Robot_Booster_Type == Robot_Booster_Type_CD)
    {
        // 冷却优先
        graphic_referee_booster_status_circle = Referee.Set_Referee_UI_Circle(5, 3, Referee_Data_Interaction_Graphic_Color_CYAN, 15, 1440 + 7 / 2 + 15 * 15, 375, 7);
    }
    else if (Robot_Booster_Type == Robot_Booster_Type_BURST)
    {
        // 爆发优先
        graphic_referee_booster_status_circle = Referee.Set_Referee_UI_Circle(5, 3, Referee_Data_Interaction_Graphic_Color_PINK, 15, 1440 + 7 / 2 + 15 * 15, 375, 7);
    }
    // 裁判系统备用等级整数
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_referee_level_status_integer = Referee.Set_Referee_UI_Integer(5, 4, Referee_Data_Interaction_Graphic_Color_GREEN, 3, 1440 + 15 * 18, 375, 15, Robot_Level);
    Referee.UART_Send_Interaction_UI_Graphic_5(graphic_referee_status_circle, graphic_referee_color_status_circle, graphic_referee_chassis_status_circle, graphic_referee_booster_status_circle, graphic_referee_level_status_integer);
    // 准备发送下一组
    HAL_Delay(34);

    // 超级电容放电状态矩形
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_supercap_working_status_rectangle;
    if (Supercap_Enable == false)
    {
        // 操作手踢出超级电容
        graphic_supercap_working_status_rectangle = Referee.Set_Referee_UI_Rectangle(6, 0, Referee_Data_Interaction_Graphic_Color_BLACK, 10, 760, 210, 760 + 1900 / 5, 180);
    }
    else if (Supercap.Get_Status() == false)
    {
        // 超级电容掉线
        graphic_supercap_working_status_rectangle = Referee.Set_Referee_UI_Rectangle(6, 0, Referee_Data_Interaction_Graphic_Color_PURPLE, 10, 760, 210, 760 + 1900 / 5, 180);
    }
    else if (Supercap_Accelerate_Status == true)
    {
        if(Supercap_Burst_Mode_Status == false)
        {
            // 加速模式
            graphic_supercap_working_status_rectangle = Referee.Set_Referee_UI_Rectangle(6, 0, Referee_Data_Interaction_Graphic_Color_YELLOW, 10, 760, 210, 760 + 1900 / 5, 180);
        }
        else if (Supercap_Burst_Mode_Status == true)
        {
            // 爆发模式
            graphic_supercap_working_status_rectangle = Referee.Set_Referee_UI_Rectangle(6, 0, Referee_Data_Interaction_Graphic_Color_ORANGE, 10, 760, 210, 760 + 1900 / 5, 180);
        }
    }
    else
    {
        // 常规工作模式
        graphic_supercap_working_status_rectangle = Referee.Set_Referee_UI_Rectangle(6, 0, Referee_Data_Interaction_Graphic_Color_WHITE, 10, 760, 210, 760 + 1900 / 5, 180);
    }
    // 超级电容能量矩形
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_supercap_energy_rectangle;
    if (Supercap.Get_Energy_Status() == Supercap_24_Energy_Status_NORMAL)
    {
        // 正常电量
        graphic_supercap_energy_rectangle = Referee.Set_Referee_UI_Rectangle(6, 1, Referee_Data_Interaction_Graphic_Color_GREEN, 20, 765, 195, 765 + Supercap.Get_Now_Energy() / 5, 195);
    }
    else if (Supercap.Get_Energy_Status() == Supercap_24_Energy_Status_WARNING)
    {
        // 警告电量
        graphic_supercap_energy_rectangle = Referee.Set_Referee_UI_Rectangle(6, 1, Referee_Data_Interaction_Graphic_Color_YELLOW, 20, 765, 195, 765 + Supercap.Get_Now_Energy() / 5, 195);
    }
    else
    {
        // 低电量
        graphic_supercap_energy_rectangle = Referee.Set_Referee_UI_Rectangle(6, 1, Referee_Data_Interaction_Graphic_Color_PURPLE, 20, 765, 195, 765 + Supercap.Get_Now_Energy() / 5, 195);
    }
    Referee.UART_Send_Interaction_UI_Graphic_2(graphic_supercap_working_status_rectangle, graphic_supercap_energy_rectangle);
    // 准备发送下一组
    HAL_Delay(34);

    // 超级电容电量整型
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_supercap_energy_integer;
    if (Supercap.Get_Energy_Status() == Supercap_24_Energy_Status_NORMAL)
    {
        // 正常电量
        graphic_supercap_energy_integer = Referee.Set_Referee_UI_Integer(6, 2, Referee_Data_Interaction_Graphic_Color_GREEN, 3, 765, 155, 30, Supercap.Get_Now_Energy());
    }
    else if (Supercap.Get_Energy_Status() == Supercap_24_Energy_Status_WARNING)
    {
        // 警告电量
        graphic_supercap_energy_integer = Referee.Set_Referee_UI_Integer(6, 2, Referee_Data_Interaction_Graphic_Color_YELLOW, 3, 765, 155, 30, Supercap.Get_Now_Energy());
    }
    else
    {
        // 低电量
        graphic_supercap_energy_integer = Referee.Set_Referee_UI_Integer(6, 2, Referee_Data_Interaction_Graphic_Color_PURPLE, 3, 765, 155, 30, Supercap.Get_Now_Energy());
    }
    // 云台灯条yaw角圆弧

    // 云台Pitch角浮点数
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_pitch_float;
    if(Gimbal.Motor_Yaw.Get_Status() == Motor_DJI_Status_DISABLE || Gimbal.Motor_Pitch.Get_Status() == Motor_DJI_Status_DISABLE)
    {
        // 云台掉线
        graphic_pitch_float = Referee.Set_Referee_UI_Float(4, 1, Referee_Data_Interaction_Graphic_Color_PURPLE, 5, 50, 780, 40, Math_Modulus_Normalization(Gimbal.Get_Now_Pitch_Angle(), 2.0f * PI) / DEG_TO_RAD);
    }
    else
    {
        // 云台在线
        graphic_pitch_float = Referee.Set_Referee_UI_Float(4, 1, Referee_Data_Interaction_Graphic_Color_GREEN, 5, 50, 780, 40, Math_Modulus_Normalization(Gimbal.Get_Now_Pitch_Angle(), 2.0f * PI) / DEG_TO_RAD);
    }
    // 自瞄方框
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_autoaiming_range_rectangle;
    if (Manifold.Get_Status() == Manifold_Status_DISABLE)
    {
        // 自瞄掉线
        graphic_autoaiming_range_rectangle = Referee.Set_Referee_UI_Rectangle(7, 0, Referee_Data_Interaction_Graphic_Color_PURPLE, 1, 700, 340, 1200, 750);
    }
    else
    {
        // 未抓到目标
        graphic_autoaiming_range_rectangle = Referee.Set_Referee_UI_Rectangle(7, 0, Referee_Data_Interaction_Graphic_Color_WHITE, 1, 700, 340, 1200, 750);
    }
    // 摩擦轮转速整型
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_friction_omega_integer;
    if(Booster.Motor_Friction_Right.Get_Status() == Motor_DJI_Status_DISABLE || Booster.Motor_Friction_Left.Get_Status() == Motor_DJI_Status_DISABLE || Booster.Motor_Driver.Get_Status() == Motor_DJI_Status_DISABLE)
    {
        // 发射机构掉线
        graphic_friction_omega_integer = Referee.Set_Referee_UI_Integer(8, 0, Referee_Data_Interaction_Graphic_Color_PURPLE, 5, 50, 850, 50, Booster.Get_Friction_Omega());
    }
    else if (FSM_Heat_Detector.Get_Now_Status_Serial() == FSM_Heat_Detector_Status_CLOSE)
    {
        // 发射机构在线但未启用
        graphic_friction_omega_integer = Referee.Set_Referee_UI_Integer(8, 0, Referee_Data_Interaction_Graphic_Color_WHITE, 5, 50, 850, 50, Booster.Get_Friction_Omega());
    }
    else
    {
        // 发射机构启用
        graphic_friction_omega_integer = Referee.Set_Referee_UI_Integer(8, 0, Referee_Data_Interaction_Graphic_Color_GREEN, 5, 50, 850, 50, Booster.Get_Friction_Omega());
    }
    Referee.UART_Send_Interaction_UI_Graphic_5(graphic_supercap_energy_integer, graphic_pitch_float, graphic_pitch_float, graphic_autoaiming_range_rectangle, graphic_friction_omega_integer);
    // 准备发送下一组
    HAL_Delay(34);

    // 系统警告信息
    Struct_Referee_Data_Interaction_Graphic_Config *graphic_competition_warning = Referee.Set_Referee_UI_String(9, 0, Referee_Data_Interaction_Graphic_Color_ORANGE, 4, 960 - 14 * 30 - 20, 800, 30, 30);
    // 发送当前字符串
    if (Referee.Get_Self_PM01_Booster_Status() == Referee_Data_Status_DISABLE)
    {
        // 发射机构未激活
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_competition_warning, "_____booster_deactivated_____");
    }
    else if (Referee.Get_17mm_Remaining() < 20)
    {
        // 缺子弹
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_competition_warning, "_________lack_bullet_________");
    }
    else if (Chassis_Gyroscope_Mode_Status != Robot_Gyroscope_Type_DISABLE && Chassis.Get_Now_Omega() < 0.5f)
    {
        // 小陀螺堵墙
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_competition_warning, "____gyro_fail,_leave wall____");
    }
    else
    {
        // 没有警告
        Referee.UART_Send_Interaction_UI_Graphic_String(graphic_competition_warning, " ");
    }
    // 准备发送下一组
    HAL_Delay(34);
}*/
