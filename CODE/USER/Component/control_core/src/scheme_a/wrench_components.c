#include "motion_capacity.h"
#include <math.h>

void wrench_components(int count,const double arms[4][3],const double desired[6],
                       const double allocated[6],double *axis_nm,double *controllable_n)
{
    /* 0.30 m is the nominal trunk-to-ground moment arm. */
    const double length=0.30;
    double error[6],axis[3],normal[6],norm=0;
    for(int i=0;i<6;i++)error[i]=(desired[i]-allocated[i])/(i<3?1:length);
    *axis_nm=0;
    if(count<=0){*controllable_n=0;return;}
    if(count==1){
        /* A=[I; skew(r)/L]. The inverse of A' A has a rank-one form. */
        double projected[3],r2=0,along=0,missing2=0;
        const double *r=arms[0];
        for(int i=0;i<3;i++){
            int j=(i+1)%3,k=(i+2)%3;
            projected[i]=error[i]+(error[3+j]*r[k]-error[3+k]*r[j])/length;
            along+=r[i]*projected[i];r2+=r[i]*r[i];
            double missing=desired[3+i]-(r[j]*desired[k]-r[k]*desired[j]);
            missing2+=missing*missing;
        }
        for(int i=0;i<3;i++)error[i]=(projected[i]+r[i]*along/(length*length))/(1+r2/(length*length));
        for(int i=0;i<3;i++){
            int j=(i+1)%3,k=(i+2)%3;
            error[3+i]=(r[j]*error[k]-r[k]*error[j])/length;
        }
        *axis_nm=sqrt(missing2);
    }else if(count==2){
        for(int i=0;i<3;i++){axis[i]=arms[1][i]-arms[0][i];norm+=axis[i]*axis[i];}
        if(norm>1e-8){
            double dot=0,den=0;
            for(int i=0;i<3;i++)axis[i]/=sqrt(norm);
            for(int i=0;i<3;i++){
                int j=(i+1)%3,k=(i+2)%3;
                normal[i]=arms[0][j]*axis[k]-arms[0][k]*axis[j];
                normal[i+3]=length*axis[i];
            }
            for(int i=0;i<6;i++){
                dot+=normal[i]*error[i];den+=normal[i]*normal[i];
                *axis_nm+=normal[i]*desired[i]/(i<3?1:length);
            }
            for(int i=0;i<6;i++)error[i]-=normal[i]*dot/den;
        }
    }
    norm=0;for(int i=0;i<6;i++)norm+=error[i]*error[i];
    *controllable_n=sqrt(norm);
}
