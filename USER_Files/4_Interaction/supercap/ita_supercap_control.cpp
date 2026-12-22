/**
 * @file ita_supercap_control.cpp
 * @brief 超级电容上层控制（当前未安装、未初始化；整段实现保持注释，等硬件接入再启用）
 */
#include "../robot/ita_robot.h"

/**
 * @brief 超级电容控制逻辑
 *
 */
 /*
// ⚠ 本车【没有装超级电容】，这个函数目前没有任何调用点
//   （下面 "//Supercap_Control();" 那行是注释掉的）。
//   函数体是照 USTC 框架留的，等装了超容、Supercap.Init() 打开之后再启用。
//   在装之前不要根据这里的 0.8f 系数去推断实际功率上限 ——
//   实际值来自 Chassis_Control() 里按等级查的那两张表。
void Class_Robot::Supercap_Control()
{
    // 根据裁判系统是否在线与可信决定功率
    if (Referee.Get_Status() == Referee_Status_DISABLE || Referee.Get_Referee_Trust_Status() == Referee_Data_Status_DISABLE)
    {
        if (Robot_Chassis_Type == Robot_Chassis_Type_POWER)
        {
            Supercap.Set_Power_Limit_Max(chassis_power_first_power[Robot_Level - 1] * 0.8f);
        }
        else if (Robot_Chassis_Type == Robot_Chassis_Type_HP)
        {
            Supercap.Set_Power_Limit_Max(chassis_hp_first_power[Robot_Level - 1] * 0.8f);
        }
    }
    else
    {
        Supercap.Set_Power_Limit_Max(Referee.Get_Self_Chassis_Power_Max() * 0.8f);
    }

    Supercap.Set_Buffer_Energy_Loop_Status(Supercap_24_Data_Status_ENABLE);
    Supercap.Set_Chassis_Buffer_Energy(Referee.Get_Chassis_Energy_Buffer());
    Supercap.Set_Power_Compensate_Max(300.0f);

    // 超级电容开启状态控制

    Enum_Supercap_24_Data_Status tmp_status = Supercap_24_Data_Status_ENABLE;

    // 只按"遥控器是否在线"判断。原来还带一个 || Get_Left_Switch() == DOWN，
    // 但采集端已经把 Switch_1 固定成下档（手柄没有物理拨档），
    // 那一半永远为真 —— 等于超容永远失能，是个死判断。
    if (DR16.Get_Status() == DR16_Status_DISABLE)
    {
        // 遥控器断掉则失能超级电容
        Supercap_Auto_Restart_Flag = false;
        tmp_status = Supercap_24_Data_Status_DISABLE;
    }
    else if (Supercap_Enable == false)
    {
        // 操作手手动关闭则失能超级电容
        Supercap_Auto_Restart_Flag = false;
        tmp_status = Supercap_24_Data_Status_DISABLE;
    }
    else if (Gimbal.Motor_Yaw.Get_Status() == Motor_DJI_Status_DISABLE && Gimbal.Motor_Pitch.Get_Status() == Motor_DJI_Status_DISABLE)
    {
        // 云台掉电则失能超级电容
        Supercap_Auto_Restart_Flag = false;
        tmp_status = Supercap_24_Data_Status_DISABLE;
    }
    else if(Referee.Get_Status() == Referee_Status_ENABLE && Referee.Get_Referee_Trust_Status() == Referee_Data_Status_ENABLE && Referee.Get_Self_PM01_Chassis_Status() == Referee_Data_Status_DISABLE)
    {
        // 底盘裁判系统掉电则失能超级电容
        Supercap_Auto_Restart_Flag = false;
        tmp_status = Supercap_24_Data_Status_DISABLE;
    }
    else
    {
        // 缓冲能量耗尽后超级电容的控制
        if (Referee.Get_Chassis_Energy_Buffer() <= Restrict_Enable_Buffer_Energy)
        {
            // 如果仅仅因为缓冲能量即将耗尽，则失能超级电容，同时准备下次开启
            Supercap_Auto_Restart_Flag = true;
            tmp_status = Supercap_24_Data_Status_DISABLE;
        }
        else if (Referee.Get_Chassis_Energy_Buffer() >= Restrict_Disable_Buffer_Energy && Supercap_Auto_Restart_Flag == true)
        {
            // 缓冲能量恢复满，且是仅仅因为缓冲能量即将耗尽而失能，则开启超级电容
            Supercap_Auto_Restart_Flag = false;
            tmp_status = Supercap_24_Data_Status_ENABLE;
        }
        else if (Supercap_Auto_Restart_Flag == true)
        {
            // 自动重启期间，超级电容关闭
            tmp_status = Supercap_24_Data_Status_DISABLE;
        }
    }
    Supercap.Set_Supercap_Enable_Status(tmp_status);
}
}*/
