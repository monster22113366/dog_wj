#include "g3_test.h"
#include "eskf.h"
#include "sbus.h"

#include <math.h>

volatile unsigned g3_self_test_result;

bool g3_self_test(void)
{
    eskf_t f;
    const float up[3]={0,0,ESKF_G}, still[3]={0};
    float down[3];
    eskf_reset(&f,eskf_default);
    if (!eskf_start(&f,up,still) || !eskf_predict(&f,still,.001f) ||
        eskf_accel(&f,up)!=ESKF_ACCEPTED) return false;
    eskf_gravity(&f,down);
    if (fabsf(down[0])+fabsf(down[1])+fabsf(down[2]+1)>1e-5f) return false;
    const uint8_t frame[SBUS_FRAME_LEN]={[0]=0x0f,[1]=0xff,[2]=7,[23]=5};
    sbus_frame_t rx;
    if (!sbus_decode(frame,&rx) || rx.ch[0]!=2047 || !rx.ch17 || !rx.lost || rx.failsafe) return false;
    g3_self_test_result=1U;
    return true;
}
