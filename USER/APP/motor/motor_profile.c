#include "motor_policy.h"

/* N6014B-12.6 gives the physical reduction. Harness and travel still need calibration. */
#define UNVERIFIED_JOINT { .bus = MOTOR_UNMAPPED, .id = MOTOR_UNMAPPED, .ratio = 38.0f / 3.0f }
const motor_profile_t motor_profile = {
    .feedback_age_ms = 6, /* Provisional diagnostic freshness threshold, including STOP-only builds. */
    .joint = {
        [FR_ROLL] = UNVERIFIED_JOINT, [FR_HIP] = UNVERIFIED_JOINT, [FR_KNEE_MOTOR] = UNVERIFIED_JOINT,
        [RR_ROLL] = UNVERIFIED_JOINT, [RR_HIP] = UNVERIFIED_JOINT, [RR_KNEE_MOTOR] = UNVERIFIED_JOINT,
        [RL_ROLL] = UNVERIFIED_JOINT, [RL_HIP] = UNVERIFIED_JOINT, [RL_KNEE_MOTOR] = UNVERIFIED_JOINT,
        [FL_ROLL] = UNVERIFIED_JOINT, [FL_HIP] = UNVERIFIED_JOINT, [FL_KNEE_MOTOR] = UNVERIFIED_JOINT,
    },
};
