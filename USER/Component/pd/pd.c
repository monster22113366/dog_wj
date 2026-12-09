#include "pd.h"

float pd_torque(float kp, float kd, float q_error, float dq_error, float feedforward)
{
    return kp * q_error + kd * dq_error + feedforward;
}
