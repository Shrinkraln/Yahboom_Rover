#include "rover.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include <math.h>
#include <string.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/u_int32.h>

#define TYPE(pkg,name) ROSIDL_GET_MSG_TYPE_SUPPORT(pkg,msg,name)
#define FRAME(dst,str) do{(dst).data=(char *)(str); (dst).size=sizeof(str)-1; (dst).capacity=sizeof(str);}while(0)
static nav_msgs__msg__Odometry odom;
static sensor_msgs__msg__Imu imu;
static sensor_msgs__msg__LaserScan laser;
static Scan sweep;
static State last;
static int64_t offset_ns;

static void cmd_callback(const void *p)
{
    const geometry_msgs__msg__Twist *t=p;
    bool valid=t->linear.z==0 && t->angular.x==0 && t->angular.y==0 &&
        isfinite(t->linear.x) && isfinite(t->linear.y) && isfinite(t->angular.z) &&
        hypot(t->linear.x,t->linear.y)<=0.200001 && fabs(t->angular.z)<=0.600001;
    Twist v={0};
    if(valid) v=(Twist){t->linear.x,t->linear.y,t->angular.z};
    on_command(v,valid);
}
static void stop_callback(const void *p)
{
    if (((const std_msgs__msg__Bool *)p)->data) on_estop();
}
static builtin_interfaces__msg__Time stamp(int64_t at)
{
    int64_t ns=offset_ns+at*1000;
    return (builtin_interfaces__msg__Time){.sec=ns/1000000000,.nanosec=ns%1000000000};
}
static void frames(void)
{
    FRAME(odom.header.frame_id,"odom");
    FRAME(odom.child_frame_id,"base_footprint");
    FRAME(imu.header.frame_id,"base_link");
    FRAME(laser.header.frame_id,"laser_frame");
    laser.angle_min=-3.14159265f;
    laser.angle_max=3.14159265f;
    laser.angle_increment=laser.angle_max/(X3_TURN/2);
    laser.range_min=0.05f;
    laser.range_max=12;
    laser.ranges.data=sweep.ranges;
    laser.ranges.size=laser.ranges.capacity=BINS;
    imu.orientation_covariance[0]=-1;
    imu.angular_velocity_covariance[0]=-1;
    imu.linear_acceleration_covariance[0]=-1;
}
// Diagnostic counters are owned by the micro-ROS task alone.
static unsigned pub_err[4];
static int last_pub_rc;
typedef struct {
    unsigned attempts, stale, max_wait_ms, max_call_ms;
} ScanStats;
static ScanStats scan_stats;
static void send_msg(rcl_publisher_t *p,const void *msg,unsigned slot)
{
    rcl_ret_t rc=rcl_publish(p,msg,NULL);
    if (rc!=RCL_RET_OK) {
        pub_err[slot]++;
        last_pub_rc=(int)rc;
        rcl_reset_error();
    }
}

static void trace_probe(unsigned sid,int rc,int elapsed_ms,int misses)
{
    wifi_ap_record_t ap;
    bool joined=esp_wifi_sta_get_ap_info(&ap)==ESP_OK;
    ESP_LOGI("link_diag","sid=%u ping_rc=%d elapsed_ms=%d misses=%d/4 ap=%d rssi=%d ch=%d pub_err=%u,%u,%u,%u last_pub_rc=%d",
        sid,rc,elapsed_ms,misses,joined,joined?(int)ap.rssi:0,joined?(int)ap.primary:0,
        pub_err[0],pub_err[1],pub_err[2],pub_err[3],last_pub_rc);
    ESP_LOGI("scan_diag","sid=%u attempts=%u stale=%u max_wait_ms=%u max_call_ms=%u",
        sid,scan_stats.attempts,scan_stats.stale,scan_stats.max_wait_ms,scan_stats.max_call_ms);
    scan_stats=(ScanStats){0};
    memset(pub_err,0,sizeof(pub_err));
    last_pub_rc=0;
}
static void publish_motion(rcl_publisher_t pub[4])
{
    State s;
    read_state(&s);
    odom.header.stamp=stamp(s.at);
    odom.pose.pose.position.x=s.pose.x;
    odom.pose.pose.position.y=s.pose.y;
    odom.pose.pose.orientation.z=sinf(s.pose.w/2);
    odom.pose.pose.orientation.w=cosf(s.pose.w/2);
    odom.twist.twist.linear.x=s.velocity.x;
    odom.twist.twist.linear.y=s.velocity.y;
    odom.twist.twist.angular.z=s.velocity.w;
    send_msg(&pub[0],&odom,0);
    // Diagnostic fields retained for the original scripts. No physical IMU.
    imu.header.stamp=odom.header.stamp;
    imu.orientation=odom.pose.pose.orientation;
    imu.linear_acceleration.x=s.ticks[0]-last.ticks[0];
    imu.linear_acceleration.y=s.ticks[1]-last.ticks[1];
    imu.linear_acceleration.z=9.81;
    imu.angular_velocity.x=s.ticks[2]-last.ticks[2];
    imu.angular_velocity.y=s.ticks[3]-last.ticks[3];
    imu.angular_velocity.z=s.velocity.w;
    last=s;
    send_msg(&pub[1],&imu,1);
}

static void publish_status(rcl_publisher_t pub[4])
{
    State s;
    read_state(&s);
    std_msgs__msg__UInt32 status={.data=s.reason|(s.active?256:0)|(N_MOTORS==4?512:0)};
    send_msg(&pub[3],&status,3);
}

static bool publish_scan(rcl_publisher_t pub[4])
{
    if (!read_scan(&sweep)) return false;
    int64_t start=esp_timer_get_time();
    int64_t wait=start-sweep.at;
    if (wait>=350000) {
        scan_stats.stale++;
        return false;
    }
    // LaserScan is stamped at the start of the revolution, not when polled.
    laser.header.stamp=stamp(sweep.at-(int64_t)(sweep.period*1e6f));
    laser.scan_time=sweep.period;
    scan_stats.attempts++;
    unsigned waited=(unsigned)(wait/1000);
    if (waited>scan_stats.max_wait_ms) scan_stats.max_wait_ms=waited;
    send_msg(&pub[2],&laser,2);
    unsigned elapsed=(unsigned)((esp_timer_get_time()-start)/1000);
    if (elapsed>scan_stats.max_call_ms) scan_stats.max_call_ms=elapsed;
    return true;
}

// At most one reliable publication per executor pass. Skip missed ticks.
static int64_t next_due(int64_t due,int64_t now,int64_t period)
{
    return due && now-due<period ? due+period : now+period;
}
static void telemetry(rcl_publisher_t pub[4],int64_t now,int64_t *motion_due,int64_t *status_due)
{
    if (now>=*status_due) {
        publish_status(pub);
        *status_due=next_due(*status_due,now,100000);
    }
    if (!publish_scan(pub) && now>=*motion_due) {
        publish_motion(pub);
        *motion_due=next_due(*motion_due,now,50000);
    }
}
#define TRY(call) do {if ((call)!=RCL_RET_OK) {ESP_LOGW("ROS","init failed line %d",__LINE__); goto done;}}while(0)
#define FIN(call) do {if ((call)!=RCL_RET_OK) rcl_reset_error();}while(0)
static void session(void)
{
    static unsigned serial;
    const unsigned sid=++serial;
    int spin_rc=0,misses=0;
    const char *why="setup";
    int64_t started=0;
    scan_stats=(ScanStats){0};
    memset(pub_err,0,sizeof(pub_err));
    last_pub_rc=0;
    rcl_allocator_t alloc=rcl_get_default_allocator();
    rcl_init_options_t opt=rcl_get_zero_initialized_init_options();
    rclc_support_t support={0};
    rcl_node_t node=rcl_get_zero_initialized_node();
    rcl_publisher_t pub[4]={0};
    rcl_subscription_t sub[2]={0};
    rclc_executor_t exec=rclc_executor_get_zero_initialized_executor();
    geometry_msgs__msg__Twist cmd={0};
    std_msgs__msg__Bool halt={0};
    bool options=false,context=false,created=false,executor=false;
    int np=0,ns=0;
    TRY(rcl_init_options_init(&opt,alloc));
    options=true;
    TRY(rcl_init_options_set_domain_id(&opt,CONFIG_ROVER_DOMAIN));
    rmw_init_options_t *rmw=rcl_init_options_get_rmw_init_options(&opt);
    if (!rmw || rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP,CONFIG_MICRO_ROS_AGENT_PORT,rmw)!=RMW_RET_OK) {
        why="address";
        goto done;
    }
    // A reconnect can use a new UDP port while the Agent still holds the old
    // session. Keep the XRCE identity stable per board, independent of DHCP.
    uint8_t mac[6];
    if (esp_wifi_get_mac(WIFI_IF_STA,mac)!=ESP_OK) {
        why="station_mac";
        goto done;
    }
    uint32_t key=((uint32_t)mac[2]<<24) | ((uint32_t)mac[3]<<16) |
                 ((uint32_t)mac[4]<<8) | mac[5];
    if (!key) key=0x53000000u | ((uint32_t)mac[0]<<8) | mac[1];
    if (rmw_uros_options_set_client_key(key,rmw)!=RMW_RET_OK) {
        why="client_key";
        goto done;
    }
    if (rmw_uros_ping_agent_options(500,2,rmw)!=RMW_RET_OK) {
        why="initial_probe";
        goto done;
    }
    TRY(rclc_support_init_with_options(&support,0,NULL,&opt,&alloc));
    context=true;
    TRY(rclc_node_init_default(&node,"s3_esp32","",&support));
    created=true;
    const rosidl_message_type_support_t *types[]={TYPE(nav_msgs,Odometry),TYPE(sensor_msgs,Imu),
        TYPE(sensor_msgs,LaserScan),TYPE(std_msgs,UInt32)};
    const char *topics[]={"/odom","/imu","/scan","/car/status"};
    for(;np<4;np++) {
        if(np==1 || np==3) {
            TRY(rclc_publisher_init_best_effort(&pub[np],&node,types[np],topics[np]));
        } else {
            TRY(rclc_publisher_init_default(&pub[np],&node,types[np],topics[np]));
        }
    }
    // Short, bounded ACK wait on the shared XRCE reliable stream.
    for (int i=0;i<=2;i+=2) {
        if (rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&pub[i]),12)!=RMW_RET_OK) {
            why="publisher_timeout";
            goto done;
        }
    }
    rmw_qos_profile_t qos=rmw_qos_profile_default;
    qos.depth=1;
    TRY(rclc_subscription_init(&sub[0],&node,TYPE(geometry_msgs,Twist),"/cmd_vel",&qos));
    ns++;
    TRY(rclc_subscription_init(&sub[1],&node,TYPE(std_msgs,Bool),"/car/estop",&qos));
    ns++;
    TRY(rclc_executor_init(&exec,&support.context,2,&alloc));
    executor=true;
    TRY(rclc_executor_add_subscription(&exec,&sub[1],&halt,stop_callback,ON_NEW_DATA));
    TRY(rclc_executor_add_subscription(&exec,&sub[0],&cmd,cmd_callback,ON_NEW_DATA));
    offset_ns=0;
    if (rmw_uros_sync_session(500)==RMW_RET_OK && rmw_uros_epoch_synchronized())
        offset_ns=rmw_uros_epoch_nanos()-esp_timer_get_time()*1000;
    else ESP_LOGW("ROS","clock not synchronized, using uptime");
    int64_t motion_due=0,status_due=0,ping=esp_timer_get_time();
    started=ping;
    read_state(&last);
    on_link(true);
    ESP_LOGI("ROS","/s3_esp32 online sid=%u key=sta",sid);
    for (;;) {
        rcl_ret_t rc=rclc_executor_spin_some(&exec,RCL_MS_TO_NS(4));
        if (rc!=RCL_RET_OK && rc!=RCL_RET_TIMEOUT) {
            spin_rc=(int)rc;
            why="executor";
            break;
        }
        int64_t now=esp_timer_get_time();
        telemetry(pub,now,&motion_due,&status_due);
        if(now-ping>=1000000) {
            ping=now;
            const int64_t before=esp_timer_get_time();
            const rmw_ret_t probe=rmw_uros_ping_agent(100,1);
            const int elapsed=(int)((esp_timer_get_time()-before)/1000);
            misses=probe==RMW_RET_OK ? 0 : misses+1;
            if(misses>=4) {
                why="heartbeat";
                on_link(false); // invalidate the previous command before doing any logging
                trace_probe(sid,(int)probe,elapsed,misses);
                goto report_exit;
            }
            trace_probe(sid,(int)probe,elapsed,misses);
        }
        vTaskDelay(1);
    }
done:
    on_link(false);
report_exit:
    ESP_LOGW("link_diag","sid=%u exit=%s spin_rc=%d misses=%d uptime_ms=%lld",
        sid,why,spin_rc,misses,started?(long long)((esp_timer_get_time()-started)/1000):0LL);
    rcl_reset_error();
    if(context) rmw_uros_set_context_entity_destroy_session_timeout(rcl_context_get_rmw_context(&support.context),0);
    if(executor) FIN(rclc_executor_fini(&exec));
    while(ns>0) FIN(rcl_subscription_fini(&sub[--ns],&node));
    while(np>0) FIN(rcl_publisher_fini(&pub[--np],&node));
    if(created) FIN(rcl_node_fini(&node));
    if(context) FIN(rclc_support_fini(&support));
    if(options) FIN(rcl_init_options_fini(&opt));
}
void micro_ros_task(void *arg)
{
    frames();
    for (;;) {
        session();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
