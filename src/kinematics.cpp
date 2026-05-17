#include <Arduino.h>
#include "kinematics.h"
#include "ctrl.h"
#include "legs.h"
#include "motor.h"
#include "imu.h"

volatile bool rosControlActive = false;

static uint32_t lastRosCmdTime = 0;

void Kinematics_Forward(Twist *out)
{
    float legLength = (leftLegPos.length + rightLegPos.length) / 2.0f;

    out->Vx = stateVar.dx;
    out->Vy = legLength * imuData.rollSpd;
    out->Vz = (rightWheel.speed - leftWheel.speed) * WHEEL_RADIUS / TRACK_WIDTH;
}

void Kinematics_Inverse(const TwistCmd *cmd)
{
    target.speedCmd = cmd->Vx;
    target.yawSpeedCmd = cmd->Vz;
    lastRosCmdTime = millis();
    rosControlActive = true;
}

static void ROS_StateReportTask(void *arg)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (1) {
        Twist tw;
        Kinematics_Forward(&tw);

        Serial2.printf("ROS_FK:%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
            tw.Vx, tw.Vy, tw.Vz,
            imuData.pitch, imuData.roll, imuData.yaw,
            leftLegPos.length, rightLegPos.length,
            leftLegPos.angle, rightLegPos.angle);

        if (rosControlActive && (millis() - lastRosCmdTime > 500)) {
            target.speedCmd = 0.0f;
            target.yawSpeedCmd = 0.0f;
            rosControlActive = false;
        }

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(20));
    }
}

void Kinematics_Init(void)
{
    xTaskCreate(ROS_StateReportTask, "ROS_StateReport", 4096, NULL, 2, NULL);
}
