// Offline adapter. Only stamped IMU bytes enter the shared G01 estimator.
#include "eskf.h"
#include <stdio.h>

int main(void) {
    eskf_t f;
    float rest[3]={0,0,ESKF_G}, bias[3]={0};
    eskf_reset(&f,eskf_default);
    if (!eskf_start(&f,rest,bias)) return 2;
    long us,last=-1;
    float g[3],a[3];
    puts("capture_us,w,x,y,z,update,innovation,nis");
    while (scanf("%ld %f %f %f %f %f %f",&us,g,g+1,g+2,a,a+1,a+2)==7) {
        if (last>=0) {
            if (us-last!=1000 || !eskf_predict(&f,g,(us-last)*1e-6f)) return 3;
            eskf_accel(&f,a);
        }
        printf("%ld,%.17g,%.17g,%.17g,%.17g,%d,%.17g,%.17g\n",
               us,f.q[0],f.q[1],f.q[2],f.q[3],f.update,f.innovation,f.nis);
        last=us;
    }
    return !feof(stdin) || last<0;
}
