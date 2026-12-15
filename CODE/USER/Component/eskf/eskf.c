#include "eskf.h"

#include <math.h>
#include <string.h>

const eskf_config_t eskf_default = { .gyro_noise = .006f, .bias_walk = .001f,
                                    .accel_noise = .045f, .adaptive = true };

// Same quiet-rate window as APP initial alignment, measured by gyro time.
enum { QUIET_100US = 3500 };

static bool finite3(const float v[3])
{
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

static float dot(const float a[3], const float b[3])
{
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

static void skew(const float v[3], float a[3][3])
{
    a[0][0]=0; a[0][1]=-v[2]; a[0][2]=v[1];
    a[1][0]=v[2]; a[1][1]=0; a[1][2]=-v[0];
    a[2][0]=-v[1]; a[2][1]=v[0]; a[2][2]=0;
}

static bool normalize(float q[4])
{
    float n = sqrtf(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
    if (!isfinite(n) || n < .5f) return false;
    for (unsigned i=0; i<4; ++i) q[i] /= n;
    return true;
}

/* Hamilton wxyz 约定，名义旋转将机体坐标转换为世界坐标。 */
static bool inject(float q[4], const float angle[3])
{
    float alpha = .5f * sqrtf(dot(angle, angle));
    float v = alpha < 1e-5f ? .5f : .5f * sinf(alpha) / alpha;
    float w = cosf(alpha), x = v*angle[0], y = v*angle[1], z = v*angle[2];
    float result[4] = {
        q[0]*w-q[1]*x-q[2]*y-q[3]*z, q[0]*x+q[1]*w+q[2]*z-q[3]*y,
        q[0]*y-q[1]*z+q[2]*w+q[3]*x, q[0]*z+q[1]*y-q[2]*x+q[3]*w,
    };
    if (!normalize(result)) return false;
    memcpy(q, result, sizeof(result));
    return true;
}

void eskf_reset(eskf_t *f, eskf_config_t config)
{
    memset(f, 0, sizeof(*f));
    f->config = config;
    f->q[0] = 1;
    f->r_scale = 1;
}

bool eskf_start(eskf_t *f, const float accel[3], const float bias[3])
{
    float n = sqrtf(dot(accel, accel));
    if (!isfinite(n) || fabsf(n - ESKF_G) > .15f * ESKF_G || !finite3(bias)) return false;
    eskf_reset(f, f->config);
    float roll = atan2f(accel[1], accel[2]);
    float pitch = atan2f(-accel[0], sqrtf(accel[1]*accel[1]+accel[2]*accel[2]));
    float c = cosf(roll*.5f), s = sinf(roll*.5f);
    float d = cosf(pitch*.5f), t = sinf(pitch*.5f);
    f->q[0]=d*c; f->q[1]=d*s; f->q[2]=t*c; f->q[3]=-t*s;
    memcpy(f->bias, bias, sizeof(f->bias));
    for (unsigned i=0; i<3; ++i) {
        f->P[i][i] = .04f;
        f->P[i+3][i+3] = .004f;
    }
    f->valid = normalize(f->q);
    return f->valid;
}

void eskf_gravity(const eskf_t *f, float down[3])
{
    float w=f->q[0], x=f->q[1], y=f->q[2], z=f->q[3];
    down[0]=2*(w*y-x*z);
    down[1]=-2*(w*x+y*z);
    down[2]=2*(x*x+y*y)-1;
}

/* 对称合同变换 A P A^T。 */
static void congruence(float out[6][6], float a[6][6], float p[6][6])
{
    float ap[6][6] = {{0}};
    for (unsigned i=0; i<6; ++i)
        for (unsigned j=0; j<6; ++j)
            for (unsigned k=0; k<6; ++k) ap[i][j] += a[i][k]*p[k][j];
    for (unsigned i=0; i<6; ++i) {
        for (unsigned j=i; j<6; ++j) {
            float v=0;
            for (unsigned k=0; k<6; ++k) v += ap[i][k]*a[j][k];
            out[i][j]=out[j][i]=v;
        }
    }
}

static bool covariance_ok(float p[6][6])
{
    for (unsigned i=0; i<6; ++i) {
        if (p[i][i] < 0) return false;
        for (unsigned j=i; j<6; ++j)
            if (!isfinite(p[i][j])) return false;
    }
    return true;
}

bool eskf_predict(eskf_t *f, const float gyro[3], float dt)
{
    if (!f->valid || !finite3(gyro) || !isfinite(dt) || dt <= 0 || dt > .010f) return false;
    float rotation[3];
    for (unsigned i=0; i<3; ++i) rotation[i] = dt * (gyro[i]-f->bias[i]);
    if (dot(rotation,rotation) > 1.0f || !inject(f->q, rotation)) return false;
    if (dot(rotation,rotation) > (.12f*dt)*(.12f*dt))
        f->quiet_100us = 0;
    else if (f->quiet_100us < QUIET_100US)
        f->quiet_100us += (uint16_t)(dt*10000.f + .5f);
    float cross[3][3], F[6][6]={{0}}, next[6][6];
    skew(rotation, cross);
    for (unsigned i=0; i<3; ++i) {
        for (unsigned j=0; j<3; ++j) F[i][j]=(i==j)-cross[i][j];
        F[i][i+3]=-dt;
        F[i+3][i+3]=1;
    }
    congruence(next, F, f->P);
    float vb = f->config.bias_walk*f->config.bias_walk*dt;
    float vg = f->config.gyro_noise*f->config.gyro_noise*dt;
    for (unsigned i=0; i<3; ++i) {
        next[i][i] += vg + vb*dt*dt/3;
        next[i+3][i+3] += vb;
        next[i][i+3] -= vb*dt*.5f;
        next[i+3][i] = next[i][i+3];
    }
    f->valid = covariance_ok(next);
    if (f->valid) memcpy(f->P, next, sizeof(next));
    f->dt = dt;
    return f->valid;
}

static bool cholesky(float l[3][3], float s[3][3], float noise)
{
    for (unsigned i=0; i<3; ++i) {
        for (unsigned j=0; j<=i; ++j) {
            float v=s[i][j]+(i==j ? noise : 0);
            for (unsigned k=0; k<j; ++k) v -= l[i][k]*l[j][k];
            if (i==j) {
                if (!isfinite(v) || v <= 1e-10f) return false;
                l[i][j]=sqrtf(v);
            } else {
                l[i][j]=v/l[j][j];
            }
        }
    }
    return true;
}

static void solve(float out[3], float l[3][3], const float b[3])
{
    for (unsigned i=0; i<3; ++i) {
        float v=b[i];
        for (unsigned j=0; j<i; ++j) v -= l[i][j]*out[j];
        out[i]=v/l[i][i];
    }
    for (int i=2; i>=0; --i) {
        for (unsigned j=(unsigned)i+1; j<3; ++j) out[i] -= l[j][i]*out[j];
        out[i] /= l[i][i];
    }
}

static eskf_update_t reject(eskf_t *f, eskf_update_t result)
{
    ++f->rejected;
    f->update = result;
    if (result == ESKF_NUMERIC_ERROR) f->valid = false;
    return result;
}

eskf_update_t eskf_accel(eskf_t *f, const float accel[3])
{
    float n = sqrtf(dot(accel,accel));
    f->accel_norm = n;
    f->nis = 0;
    f->innovation = 0;
    f->r_scale = 1;
    if (!f->valid || !isfinite(n) || n < 1e-4f) return reject(f, ESKF_REJECTED);

    float up[3], innovation[3], H[3][3], ph[6][3]={{0}}, s[3][3]={{0}};
    eskf_gravity(f, up);
    for (unsigned i=0; i<3; ++i) {
        up[i] = -up[i];
        innovation[i] = accel[i]/n - up[i];
    }
    skew(up, H);
    f->innovation = sqrtf(dot(innovation,innovation));
    float mag_error = fabsf(n / ESKF_G - 1.0f);
    // A large residual with uncertain tilt can be a bad initialization.
    // Do not let this joint gate veto every subsequent gravity observation.
    bool conflict = f->innovation > .65f && mag_error > f->config.accel_noise;
    if (f->config.adaptive && (mag_error > .35f || (conflict &&
        (mag_error > .15f || f->quiet_100us < QUIET_100US)))) {
        f->r_scale = 64;
        return reject(f, ESKF_REJECTED);
    }

    for (unsigned i=0; i<6; ++i)
        for (unsigned j=0; j<3; ++j)
            for (unsigned k=0; k<3; ++k) ph[i][j] += f->P[i][k]*H[j][k];
    for (unsigned i=0; i<3; ++i)
        for (unsigned j=0; j<3; ++j)
            for (unsigned k=0; k<3; ++k) s[i][j] += H[i][k]*ph[k][j];

    float l[3][3], r = f->config.accel_noise*f->config.accel_noise;
    float mag_scale = 1 + 16*mag_error*mag_error/.01f;
    // Raw specific-force residual in g: |a/g - up|^2. A large prior P
    // can hide a dynamic direction error in NIS, even at exactly 1 g.
    // Quartic inflation redescends without a permanent direction veto.
    float energy = mag_error*mag_error + (n/ESKF_G)*dot(innovation,innovation);
    float normalized = fminf(energy/r, 100.0f);

    // Average predicted variance in the two observable tilt directions.
    // Limit the extra direction penalty to a ~2 s recapture time constant
    // at regular 1 kHz updates. The magnitude penalty remains independent.
    float tilt_var = .5f*(s[0][0]+s[1][1]+s[2][2]);
    // The influence bound also applies while the initial tilt variance
    // exceeds the sensor noise (e.g. immediately after free fall).
    float scale = fmaxf(mag_scale, 1 + normalized*normalized*fmaxf(1, tilt_var/r));
    if (f->dt > 0)
        scale = fminf(scale, fmaxf(mag_scale, tilt_var*2.0f/(r*f->dt)));
    // For conflicting observations require propagated uncertainty at least
    // as large as nominal observation noise. Keep the slow recovery gain.
    if (f->config.adaptive && conflict && (tilt_var < r || f->dt <= 0)) {
        f->r_scale = scale;
        return reject(f, ESKF_REJECTED);
    }
    float noise = r * (f->config.adaptive ? scale : 1);
    float z[3];
    if (!cholesky(l,s,noise)) return reject(f, ESKF_NUMERIC_ERROR);
    solve(z,l,innovation);
    float nis = dot(z,innovation);
    if (f->config.adaptive && nis > 7.8f) {
        noise = fmaxf(noise, fminf(64*r, noise * nis / 7.8f));
        if (!cholesky(l,s,noise)) return reject(f, ESKF_NUMERIC_ERROR);
        solve(z,l,innovation);
        nis = dot(z,innovation);
    }
    f->r_scale = noise/r;
    f->nis = nis;
    if (!isfinite(nis)) return reject(f, ESKF_NUMERIC_ERROR);
    if (f->config.adaptive && nis > 16) return reject(f, ESKF_REJECTED);

    float K[6][3], correction[6], A[6][6]={{0}}, p[6][6], reset[6][6]={{0}}, cross[3][3];
    for (unsigned i=0; i<6; ++i) {
        solve(K[i],l,ph[i]);
        if (i>=3 && f->config.adaptive) {
            /* Bias is much slower than tilt. Use a narrower residual scale
               (sigma/8) to avoid learning gradual acceleration as gyro drift. */
            for (unsigned j=0; j<3; ++j) K[i][j] /= f->r_scale*f->r_scale*(1+64*energy/r);
        }
    }
    /* Gravity supplies no heading observation. Use the projected gain
       for both right injection and Joseph covariance update. */
    if (f->config.adaptive) for (unsigned j=0;j<3;j++) {
        float along=0;
        for (unsigned i=0;i<3;i++) along+=up[i]*K[i][j];
        for (unsigned i=0;i<3;i++) K[i][j]-=up[i]*along;
        along=0;
        for (unsigned i=0;i<3;i++) along+=up[i]*K[i+3][j];
        for (unsigned i=0;i<3;i++) K[i+3][j]-=up[i]*along;
    }
    for (unsigned i=0;i<6;i++) {
        correction[i]=dot(K[i],innovation);
        A[i][i]=1;
        for (unsigned j=0; j<3; ++j)
            for (unsigned k=0; k<3; ++k) A[i][j] -= K[i][k]*H[k][j];
    }
    congruence(p,A,f->P);
    for (unsigned i=0; i<6; ++i)
        for (unsigned j=i; j<6; ++j) {
            p[i][j]+=noise*dot(K[i],K[j]);
            p[j][i]=p[i][j];
        }

    /* 注入误差后重置右乘误差坐标。 */
    skew(correction,cross);
    for (unsigned i=0; i<3; ++i) {
        for (unsigned j=0; j<3; ++j) reset[i][j]=(i==j)-.5f*cross[i][j];
        reset[i+3][i+3]=1;
    }
    if (!inject(f->q,correction)) return reject(f, ESKF_NUMERIC_ERROR);
    if (f->config.adaptive) {
        /* Preserve the unobservable yaw direction across retraction.
           Minimum Frobenius correction enforcing G up_old = up_new. */
        float down[3];
        eskf_gravity(f,down);
        for(unsigned i=0;i<3;i++){
            float e=-down[i]-dot(reset[i],up);
            for(unsigned j=0;j<3;j++) reset[i][j]+=e*up[j];
        }
    }
    congruence(f->P,reset,p);
    for (unsigned i=0; i<3; ++i) f->bias[i]+=correction[i+3];
    if (!covariance_ok(f->P) || !finite3(f->bias))
        return reject(f, ESKF_NUMERIC_ERROR);

    ++f->accepted;
    f->update = ESKF_ACCEPTED;
    return f->update;
}
