#include "rover.h"
#include <math.h>
#include <stdio.h>
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "uros_network_interfaces.h"

static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static Input demand;
static State latest={.reason=DISABLED};
static WheelFault wheel_fault;
static Scan scan;
static bool have_scan, agent, wifi;
static unsigned disconnects;
static int64_t danger_until;
static const Geometry geom={
    .four=N_MOTORS==4,
    .k=(CONFIG_ROVER_TRACK_MM+(N_MOTORS==4?CONFIG_ROVER_LENGTH_MM:0))*0.0005f,
    .metres_per_tick=CONFIG_ROVER_CIRCUM_MM10*0.0001f/CONFIG_ROVER_TICKS,
    .deadband=CONFIG_ROVER_DUTY_MIN,.ceiling=CONFIG_ROVER_DUTY_CAP
};
_Static_assert(CONFIG_ROVER_DUTY_MIN<CONFIG_ROVER_DUTY_CAP,"check deadband and cap");
_Static_assert(CONFIG_FREERTOS_HZ>=100,"100 Hz control requires >=100 Hz ticks");

void on_command(Twist v,bool valid)
{
    taskENTER_CRITICAL(&lock);
    if (wifi && agent) {
        demand.cmd=v;
        demand.valid=valid;
        demand.received=esp_timer_get_time();
    }
    taskEXIT_CRITICAL(&lock);
}
void on_estop(void)
{
    taskENTER_CRITICAL(&lock);
    demand.estop=true;
    taskEXIT_CRITICAL(&lock);
}
void on_link(bool up)
{
    taskENTER_CRITICAL(&lock);
    agent=up;
    if(!up) disconnects++;
    demand.received=0;
    taskEXIT_CRITICAL(&lock);
}
void on_lidar(ParseEvent e,const Scan *s,float m)
{
    int64_t now=esp_timer_get_time();
    taskENTER_CRITICAL(&lock);
    if (e==CORRUPT) demand.covered=false;
    if (e==REVOLUTION) {
        scan=*s;
        have_scan=true;
        demand.scan_at=s->at;
        demand.covered=s->covered;
        if (x3_near(s->minimum,CONFIG_ROVER_STOP_MM)) danger_until=now+350000;
    }
    if (x3_near(m,CONFIG_ROVER_STOP_MM)) danger_until=now+350000;
    taskEXIT_CRITICAL(&lock);
}
bool read_scan(Scan *s)
{
    taskENTER_CRITICAL(&lock);
    bool ok=have_scan;
    if (ok) *s=scan;
    have_scan=false;
    taskEXIT_CRITICAL(&lock);
    return ok;
}
void read_state(State *s)
{
    taskENTER_CRITICAL(&lock);
    *s=latest;
    taskEXIT_CRITICAL(&lock);
}
static void motion_task(void *arg)
{
    Drive d={0};
    TickType_t next=xTaskGetTickCount();
    int64_t last=esp_timer_get_time();
    unsigned prior_disconnects=0;
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    for (;;) {
        vTaskDelayUntil(&next,pdMS_TO_TICKS(10));
        taskENTER_CRITICAL(&lock);
        Input in=demand;
        int64_t now=esp_timer_get_time();
        in.link=wifi && agent && prior_disconnects==disconnects;
        prior_disconnects=disconnects;
        in.near=now<danger_until;
        taskEXIT_CRITICAL(&lock);
#ifdef CONFIG_ROVER_ENABLE
        in.enabled=true;
#endif
        int ticks[4]={0};
        for(int i=0;i<N_MOTORS;i++) ticks[i]=enc_read_delta(i);
        float dt=(now-last)*1e-6f;
        last=now;
        if (dt>0.05f) next=xTaskGetTickCount();
        Reason r=control(&d,geom,in,now,dt,ticks);
        bool active=false;
        for(int i=0;i<N_MOTORS;i++) {
            motor_set(i,d.pwm[i]);
            active|=d.pwm[i]!=0;
        }
        taskENTER_CRITICAL(&lock);
        if (r==FEEDBACK && !wheel_fault.wheel) wheel_fault=d.fault;
        latest=(State){.at=now,.pose=d.pose,.velocity=d.measured,.reason=r,.active=active};
        memcpy(latest.pwm,d.pwm,sizeof latest.pwm);
        memcpy(latest.ticks,d.counts,sizeof latest.ticks);
        if (r!=READY && r!=NEED_ZERO && demand.received==in.received)
            demand.received=0;
        taskEXIT_CRITICAL(&lock);
        ESP_ERROR_CHECK(esp_task_wdt_reset());
    }
}
// Diagnostics only. No new ROS publisher, no command input and no socket in drive.
// Send unicast to the configured Agent PC. A dropped packet is retried on the
// next periodic report. Only wheel_diag_task owns this socket.
static void wheel_log_udp(const char *line)
{
    static int fd=-1;
    struct sockaddr_in dst={.sin_family=AF_INET,.sin_port=htons(10001)};
    if (inet_pton(AF_INET,CONFIG_MICRO_ROS_AGENT_IP,&dst.sin_addr)!=1) return;
    taskENTER_CRITICAL(&lock);
    bool online=wifi;
    taskEXIT_CRITICAL(&lock);
    if (!online) return;
    if (fd<0) fd=socket(AF_INET,SOCK_DGRAM,IPPROTO_UDP);
    if (fd<0) return;
    if (sendto(fd,line,strlen(line),MSG_DONTWAIT,(struct sockaddr *)&dst,sizeof(dst))<0) {
        close(fd);
        fd=-1;
    }
}

// Sample the published snapshot from a lower-priority task. Never print in the servo loop.
static void wheel_diag_task(void *arg)
{
    static const char *const names[]={"READY","DISABLED","NO_LINK","NO_SCAN","BLIND",
        "OBSTACLE","TIMEOUT","INVALID","NEED_ZERO","RUN_LIMIT","ESTOP","FEEDBACK","OVERRUN"};
    State prev={0};
    static int64_t beacon_ticks[4];
    int64_t next_report=0, next_beacon=0;
    static char line[384];
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(50));
        State s;
        read_state(&s);
        if (!prev.at || s.reason!=prev.reason || s.active || prev.active ||
            memcmp(prev.ticks,s.ticks,sizeof s.ticks)!=0) {
            ESP_LOGI("wheel_diag","%s dt_ms=%lld pwm=%d,%d,%d,%d dH=%lld,%lld,%lld,%lld",
                names[s.reason],(long long)((s.at-prev.at)/1000),
                s.pwm[0],s.pwm[1],s.pwm[2],s.pwm[3],
                (long long)(s.ticks[0]-prev.ticks[0]),(long long)(s.ticks[1]-prev.ticks[1]),
                (long long)(s.ticks[2]-prev.ticks[2]),(long long)(s.ticks[3]-prev.ticks[3]));
        }
        // Keep the first trip available even if an E-stop later masks FEEDBACK.
        if (s.at>=next_report && (s.reason==FEEDBACK || s.reason==ESTOP)) {
            taskENTER_CRITICAL(&lock);
            WheelFault f=wheel_fault;
            taskEXIT_CRITICAL(&lock);
            next_report=s.at+3000000;
            if (f.wheel) {
                int n=snprintf(line,sizeof(line),"wheel_fault trip_ms=%lld first=M%d cause=%s dt_us=%d low_ms=%d "
                    "ref_mm_s=%d raw_mm_s=%d filtered_mm_s=%d prior_pwm=%d,%d,%d,%d step_dH=%d,%d,%d,%d "
                    "stall_ms=%d,%d,%d,%d filt_mm_s=%d,%d,%d,%d dH_400ms=%d,%d,%d,%d nz_400ms=%u,%u,%u,%u",
                    (long long)(f.at/1000),f.wheel,f.overspeed?"SPEED_SPIKE":"LOW_OR_REVERSE",
                    (int)lroundf(f.dt*1e6f),(int)lroundf(f.stalled*1000),
                    (int)lroundf(f.ref*1000),(int)lroundf(f.raw*1000),(int)lroundf(f.filtered*1000),
                    f.pwm[0],f.pwm[1],f.pwm[2],f.pwm[3],f.delta[0],f.delta[1],f.delta[2],f.delta[3],
                    (int)lroundf(f.stall[0]*1000),(int)lroundf(f.stall[1]*1000),
                    (int)lroundf(f.stall[2]*1000),(int)lroundf(f.stall[3]*1000),
                    (int)lroundf(f.filt[0]*1000),(int)lroundf(f.filt[1]*1000),
                    (int)lroundf(f.filt[2]*1000),(int)lroundf(f.filt[3]*1000),
                    f.sum[0],f.sum[1],f.sum[2],f.sum[3],f.nz[0],f.nz[1],f.nz[2],f.nz[3]);
                if (n>0 && n<(int)sizeof(line)) {
                    ESP_LOGW("wheel_fault","%s",line+sizeof("wheel_fault ")-1);
                    wheel_log_udp(line);
                }
            }
        }
        if (s.at>=next_beacon) {
            next_beacon=s.at+3000000;
            snprintf(line,sizeof(line),"wheel_status uptime_ms=%lld reason=%s dH=%lld,%lld,%lld,%lld",
                     (long long)(s.at/1000),names[s.reason],
                     (long long)(s.ticks[0]-beacon_ticks[0]),(long long)(s.ticks[1]-beacon_ticks[1]),
                     (long long)(s.ticks[2]-beacon_ticks[2]),(long long)(s.ticks[3]-beacon_ticks[3]));
            memcpy(beacon_ticks,s.ticks,sizeof beacon_ticks);
            wheel_log_udp(line);
        }
        prev=s;
    }
}
static void wifi_event(void *arg,esp_event_base_t base,int32_t id,void *data)
{
    bool up=base==IP_EVENT && id==IP_EVENT_STA_GOT_IP;
    if (up || (base==WIFI_EVENT && id==WIFI_EVENT_STA_DISCONNECTED)) {
        taskENTER_CRITICAL(&lock);
        wifi=up;
        if(!up) disconnects++;
        demand.received=0;
        taskEXIT_CRITICAL(&lock);
        if (!up) {
            const wifi_event_sta_disconnected_t *dis=data;
            ESP_LOGW("link_diag","STA_DISCONNECTED reason=%d rssi=%d",
                dis?(int)dis->reason:-1,dis?(int)dis->rssi:0);
        } else if (data) {
            ESP_LOGI("link_diag","IP_EVENT_STA_GOT_IP");
        }
    }
}

void app_main(void)
{
    board_init();
    if(xTaskCreatePinnedToCore(motion_task,"drive",4096,NULL,12,NULL,1)!=pdPASS ||
       xTaskCreate(lidar_task,"x3",5120,NULL,8,NULL)!=pdPASS) abort();
    ESP_LOGI("rover","motors=%d, wheel PWM %s, domain=%d",N_MOTORS,
#ifdef CONFIG_ROVER_ENABLE
             "enabled after checks",
#else
             "disabled",
#endif
             CONFIG_ROVER_DOMAIN);
    ESP_LOGI("rover","offset=%d cap=%d stop_mm=%d ticks_rev=%d order=M1,M2,M3,M4",
             geom.deadband,geom.ceiling,CONFIG_ROVER_STOP_MM,CONFIG_ROVER_TICKS);
    if(xTaskCreate(wheel_diag_task,"wheel_diag",6144,NULL,2,NULL)!=pdPASS) abort();
    if (!strlen(CONFIG_ESP_WIFI_SSID)) {
        ESP_LOGW("rover","SSID empty: sensor diagnostics only");
        for (;;) {
            State s;
            read_state(&s);
            ESP_LOGI("stand","counts=%lld,%lld,%lld,%lld",(long long)s.ticks[0],
                (long long)s.ticks[1],(long long)s.ticks[2],(long long)s.ticks[3]);
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    ESP_ERROR_CHECK(uros_network_interface_initialize());
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT,WIFI_EVENT_STA_DISCONNECTED,wifi_event,NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT,IP_EVENT_STA_GOT_IP,wifi_event,NULL));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap)==ESP_OK) wifi_event(NULL,IP_EVENT,IP_EVENT_STA_GOT_IP,NULL);
    if(xTaskCreate(micro_ros_task,"uros",16384,NULL,5,NULL)!=pdPASS) abort();
    for(;;) {
        vTaskDelay(pdMS_TO_TICKS(3000));
        State s;
        read_state(&s);
        ESP_LOGI("rover","state=%d active=%d counts=%lld,%lld,%lld,%lld heap=%lu",s.reason,s.active,
            (long long)s.ticks[0],(long long)s.ticks[1],(long long)s.ticks[2],(long long)s.ticks[3],
            (unsigned long)esp_get_free_heap_size());
        if (esp_wifi_sta_get_ap_info(&ap)!=ESP_OK) esp_wifi_connect();
    }
}
