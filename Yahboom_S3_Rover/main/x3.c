#include "x3.h"
#include <math.h>
#include <string.h>
static unsigned le(const uint8_t *s) { return s[0] | (s[1]<<8); }

static bool close_scan(Parser *p, int64_t now, Scan *out)
{
    bool complete=p->start!=0;
    if (complete) {
        memcpy(out->ranges,p->ranges,sizeof out->ranges);
        out->at=now;
        out->period=(now-p->start)*1e-6f;
        out->minimum=INFINITY;
        int occupied=0;
        unsigned mask=0;
        for (int i=0;i<BINS;i++) {
            float m=out->ranges[i];
            if (m>0) {
                out->minimum=fminf(m,out->minimum);
                occupied++;
                mask|=1u<<((i%X3_TURN)/(30*X3_SCALE));
            }
        }
        out->sector_mask=mask;
        out->covered=!p->corrupt && occupied>=90 && mask==0xfff &&
                     out->period>=0.06f && out->period<=0.32f;
    }
    p->start=now;
    p->corrupt=false;
    memset(p->ranges,0,sizeof p->ranges);
    return complete;
}

ParseEvent x3_feed(Parser *p, uint8_t b, int64_t now, Scan *out)
{
    uint8_t *q=p->buf;
    if (!p->pos && b!=0xaa) return PARTIAL;
    if (p->pos==1 && b!=0x55) {
        p->pos=(b==0xaa);
        return PARTIAL;
    }
    q[p->pos++]=b;
    if (p->pos<4) return PARTIAL;
    int n=q[3];
    if (n==0 || n>80) goto bad;
    if (p->pos<10+2*n) return PARTIAL;
    unsigned f=le(q+4), l=le(q+6);
    unsigned sum=0x55aa^le(q+2)^f^l;
    for (int i=0;i<n;i++) sum^=le(q+10+2*i);
    if (sum!=le(q+8) || (f>>1)>360*64 || (l>>1)>360*64) goto bad;
    p->pos=0;
    p->good++;
    p->points+=n;
    bool full=(q[2]&1) && close_scan(p,now,out);
    float start=(f>>1)/64.f, end=(l>>1)/64.f;
    if (end<start) end+=360;
    float step=n>1 ? (end-start)/(n-1) : 0;
    p->last_min=INFINITY;
    for (int i=0;i<n;i++) {
        unsigned raw=le(q+10+2*i);
        float mm=raw*0.25f, m=mm*0.001f;
        if (raw>3 && m<0.05f) p->last_min=0; // below rated range: inhibit
        if (m<0.05f || m>12) continue;
        p->last_min=fminf(m,p->last_min);
        float a=start+step*i+atanf(21.8f*(155.3f-mm)/(155.3f*mm))*57.29577951f;
        // Quantize once, after the distance-dependent angle correction.
        // No interpolation. A collision retains the nearer physical return.
        int bin=((int)lroundf(a*X3_SCALE)+X3_TURN)%X3_TURN;
        int index=bin>X3_TURN/2 ? bin-X3_TURN/2 : bin+X3_TURN/2;
        float *slot=&p->ranges[index];
        if (!*slot || *slot>m) *slot=m;
    }
    return full ? REVOLUTION : PACKET;
bad:
    p->pos=(b==0xaa);
    p->bad++;
    p->corrupt=true;
    return CORRUPT;
}
