#include "internal.h"
#include <assert.h>
#include <stdio.h>
static float desired(const dw_params *p, int axis) {
    dw_context ctx;
    dw_input in={0};
    dw_output output={0};
    assert(ctrl_init(&ctx, p));
    ctx.R[0][0]=ctx.R[1][1]=ctx.R[2][2]=1;
    ctx.body_ref[0]=.03f; ctx.body_ref[1]=-.02f;
    ctx.x[3]=-.1f; ctx.x[4]=.2f; ctx.x[5]=-.1f;
    ctx.diag.height=.33f; ctx.diag.height_ref=.37f;
    assert(actuate(&ctx,&in,&output));
    return ctx.diag.desired_wrench[axis];
}
int main(void) {
    for (int ax=0; ax<3; ++ax) {
        dw_params changed=dw_default_params;
        changed.control.position_gain[ax]*=2;
        changed.control.velocity_gain[ax]*=2;
        float a=desired(&dw_default_params,ax),b=desired(&changed,ax);
        printf("%c: base=%f doubled_px_dx_gain=%f delta=%f\n",'X'+ax,a,b,b-a);
        assert(a!=b);
    }
}
