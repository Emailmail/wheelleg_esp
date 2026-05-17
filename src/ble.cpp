#include <Arduino.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>
#include "ctrl.h"
#include "serial.h"  // 引入串口控制中的任务和宏定义
#include "imu.h"
#include "motor.h"
#include "legs.h"
#include "adc.h"
#include "pid.h"
// 替换为你的Xbox手柄MAC地址
XboxSeriesXControllerESP32_asukiaaa::Core xboxController("9D:4C:88:F7:FD:72");

// 控制参数与serial.cpp保持一致
#define MAX_SPEED           (0.6F)
#define MAX_YAWSPEED        (0.5F)
#define MAX_LEG_LENGTH      (0.115F)
#define MIN_LEG_LENGTH      (0.068F)
#define LEG_ADJ_STEP        (0.005F)  // 腿长调整步长
#define _constrain(amt,low,high) ((amt)<(low)?(low):((amt)>(high)?(high):(amt)))

// 外部声明必要的任务和变量
extern void Ctrl_StandupPrepareTask(void *arg);
extern void Ctrl_JumpPrepareTask(void *arg);
static void StopLinearTask(void *pvParameters) {
    vTaskDelay(pdMS_TO_TICKS(2500));  // 延迟2秒
    target.speedCmd = 0;
    target.yawSpeedCmd = 0;               
    Serial.printf("自动停止运动\n");
    vTaskDelete(NULL);                // 任务完成后自我删除
}
extern Target target;
extern StandupState standupState;

// 手柄状态变量（用于检测按键边沿）
struct XboxState {
  bool btnA = false;
  bool btnB = false;
  bool btnX = false;
  bool btnY = false;
  bool btnLB = false;
  bool btnRB = false;
  bool btnStart = false;
  bool btnSelect = false;
} prevState;

// 振动反馈函数
void setVibration(uint8_t leftPower, uint8_t rightPower, uint8_t duration = 50) {
  XboxSeriesXHIDReportBuilder_asukiaaa::ReportBase repo;
  repo.setAllOff();
  repo.v.select.left = true;
  repo.v.select.right = true;
  repo.v.power.left = leftPower;
  repo.v.power.right = rightPower;
  repo.v.timeActive = duration;
  xboxController.writeHIDReport(repo);
}

// 手柄数据处理函数
void processXboxInput() {
  const auto& notif = xboxController.xboxNotif;
  XboxState currState;

  // 读取当前按键状态
  currState.btnA = notif.btnA;
  currState.btnB = notif.btnB;
  currState.btnX = notif.btnX;
  currState.btnY = notif.btnY;
  currState.btnLB = notif.btnLB;
  currState.btnRB = notif.btnRB;
  currState.btnStart = notif.btnStart;
  currState.btnSelect = notif.btnSelect;

  // 1. 起立指令 (Y键 上升沿触发)
  if (currState.btnY && !prevState.btnY) {
    if (standupState == StandupState_None) {
      xTaskCreate(Ctrl_StandupPrepareTask, "StandupPrepare_Task", 4096, NULL, 1, NULL);
      standupState = StandupState_Standup;
      Serial.println("执行起立动作");
      setVibration(30, 30, 30);  // 振动反馈
    }
  }

  // 2. 跳跃指令 (A键 上升沿触发)
  if (currState.btnA && !prevState.btnA) {
    xTaskCreate(Ctrl_JumpPrepareTask, "Ctrl_JumpPrepareTask", 4096, NULL, 1, NULL);
    Serial.println("执行跳跃动作");
    setVibration(50, 50, 50);  // 更强的振动反馈
  }

  // 3. 紧急停止 (B键 上升沿触发)
  if (currState.btnB && !prevState.btnB) {
    target.speedCmd = 0;
    target.yawSpeedCmd = 0;
    target.crossStepEnabled = false;
    Serial.println("紧急停止");
    setVibration(100, 100, 100);  // 强烈振动反馈
  }
  

  // 4. 交叉腿切换 (X键 上升沿触发)
  if (currState.btnX && !prevState.btnX) {
    target.crossStepEnabled = !target.crossStepEnabled;
    target.legLength = _constrain(target.legLength + (target.crossStepEnabled ? 0.02f : -0.02f), 
                                 MIN_LEG_LENGTH, MAX_LEG_LENGTH);
    Serial.printf("交叉步%s\n", target.crossStepEnabled ? "开启" : "关闭");
    setVibration(20, 20, 30);
  }

  // 5. 腿长调整 (LB减小, RB增大 上升沿触发)
  if (currState.btnLB && !prevState.btnLB) {
    target.legLength = _constrain(target.legLength - LEG_ADJ_STEP, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
    Serial.printf("腿长减少: %.3fm\n", target.legLength);
    setVibration(0, 30, 20);
  }
  if (currState.btnRB && !prevState.btnRB) {
    target.legLength = _constrain(target.legLength + LEG_ADJ_STEP, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
    Serial.printf("腿长增加: %.3fm\n", target.legLength);
    setVibration(30, 0, 20);
  }

  // 6. 方向控制 (左摇杆)
  /// 原始值（0~65535）→ 偏移量（-32768~32768）→ 归一化（-1~1）→ 乘以最大速度
  float linear = (float)(32767 - notif.joyLVert) / 65535 * MAX_SPEED;
  float angular = (float)(32767 - notif.joyLHori) / 65535 * MAX_YAWSPEED*2;

  // 死区处理 (小值忽略)
  if (fabs(linear) < 0.05f) linear = 0;
  if (fabs(angular) < 0.05f) angular = 0;

  // 更新目标速度
  target.speedCmd = linear;
  target.yawSpeedCmd = angular;

  // 有输入时创建自动停止任务
  if ((linear != 0 || angular != 0) && 
      (prevState.btnStart || prevState.btnSelect)) {  // 防止重复创建任务
    xTaskCreate(StopLinearTask, "StopLinearTask", 4096, NULL, 1, NULL);
  }

  // 保存当前状态用于下次边沿检测
  prevState = currState;
}

// 手柄连接状态监控任务
void Xbox_MonitorTask(void *arg) {
  while (1) {
    xboxController.onLoop();
    
    if (xboxController.isConnected()) {
      if (!xboxController.isWaitingForFirstNotification()) {
        processXboxInput();  // 处理手柄输入
      }
    } else {
      // 断开连接时停止运动
      target.speedCmd = 0;
      target.yawSpeedCmd = 0;
      Serial.println("手柄未连接");
      
      // 多次连接失败重启
      if (xboxController.getCountFailedConnection() > 3) {
        Serial.println("连接失败次数过多，重启设备");
        ESP.restart();
      }
    }
    
    vTaskDelay(50);  // 20Hz刷新频率
  }
}

// 初始化Xbox手柄控制
void XBOX_Init(void) {
  Serial.println("初始化Xbox手柄控制...");
  xboxController.begin();
  xTaskCreate(Xbox_MonitorTask, "Xbox_MonitorTask", 4096, NULL, 2, NULL);
}