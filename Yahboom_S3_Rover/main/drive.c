#include "drive.h"
#include <math.h>
#include <string.h>

// ROS REP-103: x forward, y left, yaw CCW. X rollers. Order FL, RL, FR, RR.
void inverse(Geometry g, Twist v, float s[4])
{
    float r = g.k*v.w;
    s[0] = v.x - r - (g.four ? v.y : 0);
    s[1] = g.four ? v.x + v.y - r : v.x + r;
    s[2] = g.four ? v.x + v.y + r : 0;
    s[3] = g.four ? v.x - v.y + r : 0;
}

Twist forward(Geometry g, const float s[4])
{
    if (!g.four)
        return (Twist){(s[0]+s[1])/2, 0, (s[1]-s[0])/(2*g.k)};
    return (Twist){(s[0]+s[1]+s[2]+s[3])/4, (-s[0]+s[1]+s[2]-s[3])/4,
                   (-s[0]-s[1]+s[2]+s[3])/(4*g.k)};
}

static Reason stop(Drive *d, Reason why)
{
    d->armed = why == READY;
    d->run_at = 0;
    memset(d->integral,0,sizeof d->integral);
    memset(d->pwm,0,sizeof d->pwm);
    memset(d->stalled,0,sizeof d->stalled);
    return why;
}

static Reason feedback_trip(Drive *d, int wheel, int64_t now, float dt,
                            const int ticks[4], const int prior[4], float raw, float ref)
{
    WheelFault *f=&d->fault;
    *f=(WheelFault){.at=now,.wheel=wheel+1,.dt=dt,.raw=raw,.ref=ref,
        .overspeed=(ref==0),.filtered=d->filtered[wheel],.stalled=d->stalled[wheel]};
    for (int i=0;i<4;i++) {
        f->stall[i]=d->stalled[i];
        f->filt[i]=d->filtered[i];
        int s=0;
        unsigned n=0;
        for (int k=0;k<40;k++) {
            int h=d->hist[i][k];
            s+=h;
            n+=h!=0;
        }
        f->sum[i]=s;
        f->nz[i]=n;
    }
    memcpy(f->pwm,prior,sizeof f->pwm);
    memcpy(f->delta,ticks,sizeof f->delta);
    return stop(d,d->latch=FEEDBACK);
}

Reason control(Drive *d, Geometry g, Input in, int64_t now, float dt, const int ticks[4])
{
    // Keep raw counts observable during a latched stop. Never re-arm here.
    for (int i=0;i<(g.four?4:2);i++) {
        d->counts[i]+=ticks[i];
        d->hist[i][d->hidx]=(int16_t)ticks[i];
    }
    d->hidx=(uint8_t)((d->hidx+1)%40);
    if (in.estop) d->latch = ESTOP;
    if (d->latch) return stop(d,d->latch);
    if (!(dt>0 && dt<=0.05f)) return stop(d,OVERRUN);
    // PWM of the preceding interval, before any wheel is updated this pass.
    int prior[4];
    memcpy(prior,d->pwm,sizeof prior);
    float ds[4] = {0};
    for (int i=0; i<(g.four?4:2); i++) {
        ds[i] = ticks[i]*g.metres_per_tick;
        float speed = ds[i]/dt;
        d->filtered[i] += 0.35f*(speed-d->filtered[i]);
        if (fabsf(speed)>1.5f) return feedback_trip(d,i,now,dt,ticks,prior,speed,0);
    }
    Twist b = forward(g,ds);
    float a = d->pose.w+b.w/2;
    d->pose.x += b.x*cosf(a)-b.y*sinf(a);
    d->pose.y += b.x*sinf(a)+b.y*cosf(a);
    d->pose.w = remainderf(d->pose.w+b.w,6.283185307f);
    d->measured = forward(g,d->filtered);
    if (!in.enabled) return stop(d,DISABLED);
    if (!in.link) return stop(d,NO_LINK);
    if (!in.scan_at || now-in.scan_at>350000) return stop(d,NO_SCAN);
    if (in.near) return stop(d,OBSTACLE);
    if (!in.covered) return stop(d,BLIND);
    if (!in.received || now-in.received>250000) return stop(d,TIMEOUT);
    Twist v = in.cmd;
    if (!in.valid || !isfinite(v.x) || !isfinite(v.y) || !isfinite(v.w) ||
        hypotf(v.x,v.y)>0.200001f || fabsf(v.w)>0.600001f || (!g.four && v.y!=0))
        return stop(d,INVALID);
    if (v.x==0 && v.y==0 && v.w==0) return stop(d,READY);
    if (!d->armed) return stop(d,NEED_ZERO);
    if (!d->run_at) d->run_at=now;
    if (now-d->run_at>=2000000) return stop(d,RUN_LIMIT);
    float target[4];
    inverse(g,v,target);
    float peak=0.32f;
    for (int i=0;i<4;i++) peak=fmaxf(peak,fabsf(target[i]));
    for (int i=0;i<4;i++) {
        float ref=target[i]*0.32f/peak;
        if (fabsf(ref)<0.005f || d->pwm[i]*ref<0) {
            // An entire control interval with both inputs low before reversing.
            d->pwm[i]=0;
            d->integral[i]=d->stalled[i]=0;
            continue;
        }
        int sign=ref>0?1:-1;
        float along=sign*d->filtered[i];
        // Compensated low-speed commands can also produce substantial duty.
        if ((fabsf(ref)>=0.04f || g.deadband>0) && along<0.01f) d->stalled[i]+=dt;
        else d->stalled[i]=0;
        if (d->stalled[i]>0.4f) return feedback_trip(d,i,now,dt,ticks,prior,ds[i]/dt,ref);
        float e=fabsf(ref)-along;
        float u=g.deadband + (1023-g.deadband)*fabsf(ref)/0.5f + 310*e + d->integral[i];
        if ((u<g.ceiling || e<0) && (u>0 || e>0))
            d->integral[i]=fminf(140,fmaxf(-140,d->integral[i]+600*e*dt));
        int want=(int)fmaxf(0,fminf(g.ceiling,u));
        int last=d->pwm[i]*sign;
        d->pwm[i]=sign*(want>last+45 ? last+45 : want);
    }
    return READY;
}
