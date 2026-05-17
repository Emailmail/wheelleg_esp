#include <Arduino.h>
#include "serial.h"
#include "imu.h"
#include "motor.h"
#include "legs.h"
#include "ctrl.h"
#include "adc.h"
#include "pid.h"
#include "kinematics.h"

#define MAX_SPEED           (0.6F)
#define MAX_YAWSPEED        (0.5F)
#define MAX_LEG_LENGTH      (0.115F)
#define MIN_LEG_LENGTH      (0.068F)
#define _constrain(amt,low,high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))
extern void Ctrl_StandupPrepareTask(void *arg);
extern void Ctrl_JumpPrepareTask(void *arg);
// 新增：直线运动停止任务（处理前进/后退）
static void StopLinearTask(void *pvParameters) {
    vTaskDelay(pdMS_TO_TICKS(2500));  // 延迟2秒
    target.speedCmd = 0;
    target.yawSpeedCmd = 0;               
    Serial.printf("自动停止运动\n");
    vTaskDelete(NULL);                // 任务完成后自我删除
}

// 新增：串口2指令处理任务
void UART2_CommandTask(void *pvParameters) {
    char rxBuffer[128] = {0};  // 接收缓冲区
    int bufIndex = 0;
    TickType_t lastWakeTime = xTaskGetTickCount();

    while (1) {
        // 读取串口2数据
        while (Serial2.available() > 0) {
            char c = Serial2.read();

            // 换行符作为指令结束标志
            if (c == '\n' || bufIndex >= 127) {
                rxBuffer[bufIndex] = '\0';
                Serial.printf("%s\n", rxBuffer);
                bufIndex = 0;

                // 解析指令（与蓝牙指令逻辑兼容）
                char *cmd = strtok(rxBuffer, ",");  // 尝试按逗号分割获取指令（兼容带参数的单个指令）
                if (!cmd) continue;

                // ROS运动学逆解算指令: ROS_IK:Vx,Vy,Vz
                if (strncmp(cmd, "ROS_IK:", 7) == 0) {
                    TwistCmd twCmd;
                    twCmd.Vx = atof(cmd + 7);   // Vx after "ROS_IK:"
                    char *vyStr = strtok(NULL, ",");
                    char *vzStr = strtok(NULL, ",");
                    twCmd.Vy = vyStr ? atof(vyStr) : 0.0f;
                    twCmd.Vz = vzStr ? atof(vzStr) : 0.0f;
                    Kinematics_Inverse(&twCmd);
                    Serial.printf("ROS_IK Vx=%.3f Vy=%.3f Vz=%.3f\n", twCmd.Vx, twCmd.Vy, twCmd.Vz);
                }
                // 各种指令处理分支（仅保留新指令逻辑）
                else if (strcmp(cmd, "GoForward") == 0) {  // 向前走
                    target.speedCmd = 0.3*MAX_SPEED;
                    Serial.printf("向前走\n");
                    xTaskCreate(StopLinearTask, "StopLinearTask", 4096, NULL, 1, NULL);  // 新增
                }
                else if (strcmp(cmd, "GoBack") == 0) {  // 向后退
                    target.speedCmd = -0.3*MAX_SPEED;
                    Serial.printf("向后走\n");
                    xTaskCreate(StopLinearTask, "StopLinearTask", 4096, NULL, 1, NULL);  // 新增
                }
                else if (strcmp(cmd, "TurnLeft") == 0) {  // 向左转
                    target.yawSpeedCmd = MAX_YAWSPEED;
                    Serial.printf("向左转\n");
                    xTaskCreate(StopLinearTask, "StopLinearTask", 4096, NULL, 1, NULL);  // 新增
                }
                else if (strcmp(cmd, "TurnRight") == 0) {  // 向右转
                    target.yawSpeedCmd = -MAX_YAWSPEED;
                    Serial.printf("向右转\n");
                    xTaskCreate(StopLinearTask, "StopLinearTask", 4096, NULL, 1, NULL);  // 新增
                }
                else if (strcmp(cmd, "Jump") == 0) {  // 跳跃指令
                    xTaskCreate(Ctrl_JumpPrepareTask, "Ctrl_JumpPrepareTask", 4096, NULL, 1, NULL);
                    Serial.printf("跳跃\n");
                }
                else if (strcmp(cmd, "StandUp") == 0) {  // 起立指令
                    if(standupState == StandupState_None) {
                        xTaskCreate(Ctrl_StandupPrepareTask, "StandupPrepare_Task", 4096, NULL, 1, NULL);
                        standupState = StandupState_Standup;
                        Serial.printf("起立\n");
                    }
                }
                else if (strcmp(cmd, "CrossLeg") == 0) {  // 交叉腿切换
                    target.legLength = _constrain(target.legLength + 0.02f, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
                    target.crossStepEnabled = true;
                    Serial.printf("交叉腿切换\n");
                }
                else if (strcmp(cmd, "STOP") == 0) {  // 停止指令
                    target.speedCmd = 0;
                    target.yawSpeedCmd = 0;
                    target.crossStepEnabled = false;  // 显式关闭交叉步
                    Serial.printf("停止\n");
                }
                else if (strcmp(cmd, "IncreaseLegLength") == 0) {  // 增加腿长（固定+10mm）
                    target.legLength = _constrain(target.legLength + 0.02f, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
                    Serial.printf("增加腿长\n");
                }
                else if (strcmp(cmd, "DecreaseLegLength") == 0) {  // 减少腿长（固定-10mm）
                    target.legLength = _constrain(target.legLength - 0.02f, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
                    Serial.printf("减少腿长\n");
                }
                else {  // 未匹配到单个指令，视为连续动作队列（直接解析整个缓冲区）
                    char *sequence = rxBuffer;  // 整个接收缓冲区作为动作队列字符串
                    char *saveptr;  // strtok_r 的状态指针
                    char *subCmd = strtok_r(sequence, ";", &saveptr);  // 改用 strtok_r 分割

                    while (subCmd != NULL) {
                        Serial.printf("处理子指令: %s\n", subCmd);  // 调试输出
                        char *subType = strtok(subCmd, ",");  // 子指令类型（可能带参数）
                        char *subParam = strtok(NULL, ",");    // 子指令参数（可选）

                        // 新增：判断是否是最后一个子指令（通过临时获取下一个指令判断）
                        char *tempSaveptr = saveptr;  // 保存当前解析状态
                        char *nextSubCmd = strtok_r(NULL, ";", &tempSaveptr);  // 尝试获取下一个子指令
                        bool isLast = (nextSubCmd == NULL);  // 标记是否是最后一个子指令

                        if (subType != NULL) {
                            // 处理子指令（与单个指令逻辑一致）
                            if (strncmp(subType, "ROS_IK:", 7) == 0) {
                                TwistCmd twCmd;
                                twCmd.Vx = atof(subType + 7);
                                char *vyStr = strtok(NULL, ",");
                                char *vzStr = strtok(NULL, ",");
                                twCmd.Vy = vyStr ? atof(vyStr) : 0.0f;
                                twCmd.Vz = vzStr ? atof(vzStr) : 0.0f;
                                Kinematics_Inverse(&twCmd);
                                Serial.printf("ROS_IK Vx=%.3f Vy=%.3f Vz=%.3f\n", twCmd.Vx, twCmd.Vy, twCmd.Vz);
                            }
                            else if (strcmp(subType, "GoForward") == 0) {
                                target.speedCmd = 0.3*MAX_SPEED;
                                Serial.printf("向前走\n");
                                xTaskCreate(StopLinearTask, "StopLinearTask", 4096, NULL, 1, NULL);
                            }
                            else if (strcmp(subType, "GoBack") == 0) {
                                target.speedCmd =-0.3*MAX_SPEED;
                                Serial.printf("向后走\n");
                                xTaskCreate(StopLinearTask, "StopLinearTask", 4096, NULL, 1, NULL);  // 仅最后一个触发
                            }
                            else if (strcmp(subType, "TurnLeft") == 0) {
                                target.yawSpeedCmd = MAX_YAWSPEED;
                                Serial.printf("向左转\n");
                                xTaskCreate(StopLinearTask, "StopLinearTask", 4096, NULL, 1, NULL);  // 仅最后一个触发
                            }
                            else if (strcmp(subType, "TurnRight") == 0) {
                                target.yawSpeedCmd = -MAX_YAWSPEED;
                                Serial.printf("向右转\n");
                                xTaskCreate(StopLinearTask, "StopLinearTask", 4096, NULL, 1, NULL);  // 仅最后一个触发
                            }
                            else if (strcmp(subType, "Jump") == 0) {
                                xTaskCreate(Ctrl_JumpPrepareTask, "Ctrl_JumpPrepareTask", 4096, NULL, 1, NULL);
                                Serial.printf("跳跃\n");
                            }
                            else if (strcmp(subType, "StandUp") == 0) {
                                if(standupState == StandupState_None) {
                                    xTaskCreate(Ctrl_StandupPrepareTask, "StandupPrepare_Task", 4096, NULL, 1, NULL);
                                    standupState = StandupState_Standup;
                                    Serial.printf("起立\n");
                                    xTaskCreate(StopLinearTask, "StopLinearTask", 4096, NULL, 1, NULL);
                                }
                            }
                            else if (strcmp(subType, "CrossLeg") == 0) {
                                target.legLength = _constrain(target.legLength + 0.01f, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
                                target.crossStepEnabled = true;     
                                xTaskCreate(StopLinearTask, "StopLinearTask", 4096, NULL, 1, NULL);                          
                                Serial.printf("交叉腿切换\n");
                            }
                            else if (strcmp(subType, "STOP") == 0) {
                                target.crossStepEnabled = false;  // 显式关闭交叉步;
                                target.speedCmd = 0;
                                target.yawSpeedCmd = 0;
                                
                                Serial.printf("停止\n");
                            }
                            else if (strcmp(subType, "IncreaseLegLength") == 0) {
                                target.legLength = _constrain(target.legLength + 0.02f, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
                                Serial.printf("增加腿长\n");
                            }
                            else if (strcmp(subType, "DecreaseLegLength") == 0) {
                                target.legLength = _constrain(target.legLength - 0.02f, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
                                Serial.printf("减少腿长\n");
                            }
                        }

                        subCmd = strtok_r(NULL, ";", &saveptr);  // 用 strtok_r 获取下一个子指令
                        //vTaskDelay(pdMS_TO_TICKS(2000));  // 子指令执行间隔
                    }
                }

            }  // <-- 这里添加了缺少的闭合括号
            else {  // 现在这个else属于处理换行符的if语句
                rxBuffer[bufIndex++] = c;  // 存储字符到缓冲区
            }
        }
        
        vTaskDelayUntil(&lastWakeTime, pdMS_TO_TICKS(10));  // 10ms轮询
    }
}

//串口定时发送任务(调试用)
void Serial_Task(void *pvParameters)
{
    while (1)
    {
        //Serial.printf("向前走\n");
        //Serial.printf("%f\r\n",leftLegPos.length);
        // Serial.printf("%f\r\n",rightLegPos.length);
        //Serial.printf("%.3f,%.3f,%.3f,%.3f\n",leftJoint[0].angle,leftJoint[1].angle,rightJoint[0].angle,rightJoint[1].angle);	//调参

        //Serial.printf("%.3f,%.3f\n",leftJoint[0].angle,leftJoint[1].angle);	
        //Serial.printf("%.3f,%.3f\n",rightJoint[0].angle,rightJoint[1].angle);	
        //Serial.printf("%.3f\n",leftWheel.angle);	
        // Serial.printf("%.3f\n",rightWheel.angle);	

        //Serial.printf("%.3f,%.3f\r\n",leftJoint[0].voltage,leftJoint[1].voltage);
        //Serial.printf("%.3f,%.3f\r\n",rightJoint[0].voltage,rightJoint[1].voltage);
        //Serial.printf("%.3f,%.3f\r\n",leftWheel.voltage,rightWheel.voltage);


        // Serial.printf("%f,%f,%f,%f,%f,%f\r\n",stateVar.theta,stateVar.dTheta,stateVar.x,stateVar.dx,stateVar.phi,stateVar.dPhi);

        //Serial.printf("%.3f,%.3f,%.3f\r\n",target.yawAngle, imuData.yaw,yawPID.output);
        //Serial.printf("%.3f,%.3f\n",vot,motorOutRatio);
        //Serial.printf("%.3f\n",leftWheel.angle);	//测量2805反电动势
        //Serial.printf("%f\n",leftJoint[0].speed);	//测量4310反电动势
        //Serial.printf("%f,%f,%f\n",imuData.pitchSpd,imuData.rollSpd,imuData.yawSpd); 	//查看角速度 确保IMU方向
        //Serial2.printf("%f,%f,%f\n",imuData.pitch,imuData.roll,imuData.yaw); 	//查看角速度 确保IMU方向

        //Serial.printf("Hello\r\n");
        vTaskDelay(50);
    }
} 

//串口模块初始化
void Serial_Init(void)
{
    Serial.begin(115200);          // 原串口1（USB调试）初始化
    Serial.setTimeout(10);
    
    // 新增串口2初始化（引脚16/RX，17/TX）
    Serial2.begin(115200, SERIAL_8N1, 16, 17);
    // 创建串口2指令处理任务
    xTaskCreate(UART2_CommandTask, "UART2_CommandTask", 4096, NULL, 1, NULL);
    // 原有串口调试任务
    xTaskCreate(Serial_Task, "Serial_Task", 4096, NULL, 1, NULL);
}
