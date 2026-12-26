#include "drive.h"
#include "x3.h"
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
static void close_f(float a,float b) { assert(fabsf(a-b)<1e-5f); }
static void replay(const char *file)
{
    Parser p={0}; Scan s={0};
    FILE *f=fopen(file,"rb"); assert(f);
    int b,bytes=0,turns=0,near=0,covered=0;
    while((b=fgetc(f))!=EOF) {
        if(x3_feed(&p,b,1000000+(int64_t)++bytes*1000000/9213,&s)==REVOLUTION) {
            turns++;
            assert(s.minimum>=.099f && s.minimum<.104f);
            assert(!(s.sector_mask & (1u<<4)));
            near+=s.minimum<0.35f;
            covered+=s.covered;
        }
    }
    fclose(f);
    printf("X3 bytes=%d good=%u bad=%u points=%u complete=%d near=%d covered=%d\n",
        bytes,p.good,p.bad,p.points,turns,near,covered);
    assert(p.good==454 && p.bad==0 && p.points==16140 && turns==24 && near==turns);
    p=(Parser){0};
    unsigned char pkt[]={0xaa,0x55,0,1,1,0,1,0,0,0,0xa0,0x0f};
    for(size_t i=0;i<sizeof pkt;i++) x3_feed(&p,pkt[i],1,&s);
    assert(p.bad==1 && !p.good);
    unsigned c=0x55aa^256^4000;
    pkt[8]=c; pkt[9]=c>>8;
    for(size_t i=0;i<sizeof pkt;i++) x3_feed(&p,pkt[i],2,&s);
    assert(p.good==1 && p.bad==1 && p.last_min==1);
    for(int i=0;i<300000;i++) x3_feed(&p,(i%4==0?0xaa:i%4==1?0x55:i>>2),i,&s);
}
static ParseEvent packet(Parser *p, Scan *s, int deg, int64_t now)
{
    unsigned raw=4000, f=deg*128+1, ct=deg==0;
    unsigned c=0x55aa^(256+ct)^raw;
    unsigned char q[]={0xaa,0x55,ct,1,f,f>>8,f,f>>8,c,c>>8,raw,raw>>8};
    ParseEvent e=PARTIAL;
    for(size_t i=0;i<sizeof q;i++) e=x3_feed(p,q[i],now,s);
    return e;
}
static void synthetic(void)
{
    Parser p={0}; Scan s={0};
    for (int i=0;i<360;i++) assert(packet(&p,&s,i,1000+i*450)==PACKET);
    assert(packet(&p,&s,0,163000)==REVOLUTION && s.covered);
    close_f(s.minimum,1.f);
    for(int i=1;i<270;i++) packet(&p,&s,i,163000+i*450);
    assert(packet(&p,&s,0,325000)==REVOLUTION && !s.covered);
    puts("synthetic full and missing sector scans passed");
}
static void motor_replay(int offset, int expected)
{
    Geometry g={true,.255f,.2042f/1040,offset,650};
    Input x={.enabled=true,.link=true,.valid=true,.covered=true,.received=1000000,.scan_at=1000000};
    int ticks[4]={0};
    Drive d={0};
    assert(control(&d,g,x,x.received,.01f,ticks)==READY);
    x.cmd.y=.08f;
    int peak=0;
    for(int i=1;i<=50;i++) {
        x.received=x.scan_at=1000000+i*10000;
        Reason r=control(&d,g,x,x.received,.01f,ticks);
        if(i<=40) {
            assert(r==READY && d.pwm[1]>0 && d.pwm[1]<=g.ceiling);
            assert(d.pwm[0]==-d.pwm[1] && d.pwm[2]==d.pwm[1] && d.pwm[3]==d.pwm[0]);
            assert(d.pwm[1]<=peak+45);
            if(d.pwm[1]>peak)peak=d.pwm[1];
        } else {
            assert(r==FEEDBACK);
            for(int j=0;j<4;j++)assert(!d.pwm[j]);
        }
    }
    assert(peak==expected);
    assert(d.fault.wheel==1 && !d.fault.overspeed && d.fault.at==1410000);
    assert(d.fault.pwm[0]==-peak && d.fault.ref<0 && d.fault.stalled>.4f);
    // Equal stall: M1 is checked first and trips. The snapshot carries the
    // other wheels one period behind, with no movement in the 400 ms window.
    assert(d.fault.stall[0]>.4f && d.fault.stall[1]>.39f && d.fault.stall[1]<d.fault.stall[0]);
    for(int j=0;j<4;j++) assert(!d.fault.sum[j] && !d.fault.nz[j] && d.fault.filt[j]==0);
    ticks[2]=3;
    assert(control(&d,g,x,x.received+10000,.01f,ticks)==FEEDBACK && d.counts[2]==3);
    assert(d.fault.delta[2]==0 && d.fault.at==1410000);
    printf("Left 0.08 m/s no feedback, offset=%d peak=%d/1024 latch=410ms\n",offset,peak);
}
static void wheel_signs(void)
{
    Geometry g={true,.255f,.2042f/1040,512,650};
    const Twist v[]={{.08f,0,0},{0,.08f,0},{0,0,.30f}};
    const int signs[][4]={{1,1,1,1},{-1,1,1,-1},{-1,-1,1,1}};
    for(int i=0;i<3;i++) {
        Input x={.enabled=true,.link=true,.valid=true,.covered=true,.received=1000000,.scan_at=1000000};
        Drive d={0};
        int ticks[4]={0};
        assert(control(&d,g,x,x.received,.01f,ticks)==READY);
        x.cmd=v[i];
        for(int n=1;n<=50;n++){
            x.received=x.scan_at=1000000+n*10000;
            if(n>=16)for(int j=0;j<4;j++) ticks[j]=4*signs[i][j];
            assert(control(&d,g,x,x.received,.01f,ticks)==READY);
            for(int j=0;j<4;j++)assert(d.pwm[j]*signs[i][j]>0 && d.pwm[j]*signs[i][j]<=650);
        }
        x.near=true;
        assert(control(&d,g,x,x.received+10000,.01f,ticks)==OBSTACLE);
        for(int j=0;j<4;j++)assert(!d.pwm[j]);
    }
}
static void fault_snapshot(void)
{
    Geometry g={true,.255f,.2042f/1040,512,650};
    Input x={.enabled=true,.link=true,.valid=true,.covered=true,.received=1000000,.scan_at=1000000};
    Drive d={0};
    int ticks[4]={0,0,-80,0};
    assert(control(&d,g,x,1000000,.01f,ticks)==FEEDBACK);
    assert(d.fault.overspeed && d.fault.wheel==3 && d.fault.raw < -1.5f && d.fault.delta[2]==-80);
    d=(Drive){.armed=true,.stalled={0,0,0,.399f},.pwm={251,252,253,254}};
    x.cmd.x=.08f;
    ticks[2]=4; ticks[3]=-4;
    assert(control(&d,g,x,1000000,.01f,ticks)==FEEDBACK);
    assert(!d.fault.overspeed && d.fault.wheel==4 && d.fault.ref>0 && d.fault.filtered<0);
    for(int i=0;i<4;i++) assert(!d.pwm[i] && d.fault.pwm[i]==251+i);
    assert(d.fault.stall[3]>.4f && d.fault.stall[2]==0);
    assert(d.fault.sum[0]==0 && d.fault.sum[2]==4 && d.fault.sum[3]==-4);
    assert(d.fault.nz[2]==1 && d.fault.nz[3]==1 && d.fault.filt[3]<0);
    assert(control(&d,g,x,1010000,.01f,ticks)==FEEDBACK && d.fault.at==1000000);
    puts("feedback trip snapshot and latch passed");
}
static void m2_stall_isolation(void)
{
    Geometry g={true,.255f,.2042f/1040,512,650};
    Input x={.enabled=true,.link=true,.valid=true,.covered=true,.received=1000000,.scan_at=1000000};
    Drive d={0};
    int ticks[4]={0};
    assert(control(&d,g,x,x.received,.01f,ticks)==READY);
    x.cmd.y=.08f; // strafe left: M1,M4 negative; M2,M3 positive
    for(int i=1;i<=50;i++) {
        x.received=x.scan_at=1000000+i*10000;
        ticks[0]=-4; ticks[1]=0; ticks[2]=4; ticks[3]=-4;
        Reason r=control(&d,g,x,x.received,.01f,ticks);
        if(i<41) assert(r==READY);
        else assert(r==FEEDBACK);
    }
    // Only M2 stalls while the other three count every period: M2 must trip
    // alone, and the snapshot must keep the other wheels' activity visible.
    assert(d.fault.wheel==2 && !d.fault.overspeed && d.fault.stall[1]>.4f);
    for(int j=0;j<4;j++) if(j!=1) assert(d.fault.stall[j]==0);
    assert(d.fault.sum[0]==-160 && d.fault.sum[1]==0 && d.fault.sum[2]==160 && d.fault.sum[3]==-160);
    assert(d.fault.nz[0]==40 && d.fault.nz[1]==0 && d.fault.nz[2]==40 && d.fault.nz[3]==40);
    assert(d.fault.filt[1]==0 && d.fault.filt[0]<0 && d.fault.filt[2]>0);
    puts("M2-only stall isolated with per-wheel snapshot");
}
int main(int argc,char **argv)
{
    assert(argc==2);
    assert(x3_near(0,200) && x3_near(.19975f,200));
    assert(x3_near(800*.25f*.001f,200) && !x3_near(.20025f,200));
    assert(!x3_near(INFINITY,200) && x3_near(.31f,350));
    fault_snapshot();
    motor_replay(0,207); motor_replay(512,637); wheel_signs();
    m2_stall_isolation();
    Geometry g={true,.255f,.2042f/1040,0,650};
    for(int i=-10;i<11;i++) for(int j=-10;j<11;j++) for(int k=-10;k<11;k++) {
        Twist v={i*.01f,j*.01f,k*.04f};
        float wheel[4];
        inverse(g,v,wheel);
        Twist got=forward(g,wheel);
        close_f(got.x,v.x); close_f(got.y,v.y); close_f(got.w,v.w);
    }
    float w[4];
    inverse(g,(Twist){0,.1f,0},w);
    assert(w[0]<0 && w[1]>0 && w[2]>0 && w[3]<0);
    inverse(g,(Twist){0,0,.5f},w);
    assert(w[0]<0 && w[1]<0 && w[2]>0 && w[3]>0);
    int ticks[4]={0};
    Drive d={0};
    Input x={.enabled=true,.valid=true,.link=true,.covered=true,.scan_at=900000,.received=990000};
    Input y=x;
    y.cmd.x=.1f;
    #define RUN(expr,reason) do{assert(control(&d,g,(expr),1000000,.01f,ticks)==(reason));\
        if((reason)!=READY) for(int j=0;j<4;j++) assert(!d.pwm[j]);}while(0)
    RUN(y,NEED_ZERO); RUN(x,READY); RUN(y,READY);
    assert(d.pwm[0]==45);
    Input bad=y;
    bad.near=true; RUN(bad,OBSTACLE); RUN(y,NEED_ZERO);
    bad=y;bad.link=false; RUN(bad,NO_LINK);
    bad=y;bad.enabled=false; RUN(bad,DISABLED);
    bad=y;bad.covered=false; RUN(bad,BLIND);
    bad=y;bad.scan_at=600000; RUN(bad,NO_SCAN);
    bad=y;bad.received=749999; RUN(bad,TIMEOUT);
    bad=y;bad.cmd.y=NAN; RUN(bad,INVALID);
    bad=y;bad.cmd.w=INFINITY; RUN(bad,INVALID);
    bad=y;bad.cmd.y=.2f; RUN(bad,INVALID);
    RUN(x,READY); RUN(y,READY);
    assert(control(&d,g,y,1001000,.06f,ticks)==OVERRUN && !d.pwm[0]);
    RUN(x,READY); RUN(y,READY);
    bad=y;bad.cmd.x=-.1f;RUN(bad,READY);assert(!d.pwm[0]);
    RUN(bad,READY);assert(d.pwm[0]<0);
    d.run_at=-1000001;RUN(y,RUN_LIMIT);
    RUN(x,READY);RUN(y,READY);
    bad=y;bad.estop=true;RUN(bad,ESTOP);RUN(x,ESTOP);
    d=(Drive){0};RUN(x,READY);
    for(int i=0;i<39;i++) RUN(y,READY);
    for(int i=0;i<3;i++) control(&d,g,y,1000000,.01f,ticks);
    RUN(x,FEEDBACK);
    d=(Drive){0};g.four=false;RUN(x,READY);
    bad=y;bad.cmd.y=.01f;RUN(bad,INVALID);
    printf("kinematics 9261 cases and protection tests passed\n");
    synthetic();
    replay(argv[1]);
}
