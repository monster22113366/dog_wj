#ifndef PD_H
#define PD_H

float pd_torque(float kp, float kd, float q_error, float dq_error, float feedforward);

#endif
