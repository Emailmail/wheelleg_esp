#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <stdbool.h>

#define WHEEL_RADIUS    (0.0325f)
#define TRACK_WIDTH     (0.12f)

typedef struct {
    float Vx; // m/s,  body forward velocity
    float Vy; // m/s,  body lateral velocity
    float Vz; // rad/s, body yaw rate
} Twist;

typedef struct {
    float Vx; // m/s
    float Vy; // m/s (reserved, not directly controllable)
    float Vz; // rad/s
} TwistCmd;

extern volatile bool rosControlActive;

void Kinematics_Init(void);
void Kinematics_Forward(Twist *out);
void Kinematics_Inverse(const TwistCmd *cmd);

#endif
