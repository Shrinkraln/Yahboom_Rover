#pragma once
#include "drive.h"
#include "x3.h"
#include "sdkconfig.h"
#ifdef CONFIG_ROVER_LAB2
#define N_MOTORS 4
#else
#define N_MOTORS 2
#endif

typedef struct {
    Twist pose, velocity;
    int64_t ticks[4];
    int pwm[4];
    Reason reason;
    int64_t at;
    bool active;
} State;
void board_init(void);
void motors_stop_all(void);
void motor_set(int index,int duty);
int enc_read_delta(int index);
void lidar_task(void *arg);
void on_lidar(ParseEvent event, const Scan *scan, float minimum);
void on_command(Twist v, bool valid);
void on_estop(void);
void on_link(bool up);
void read_state(State *s);
bool read_scan(Scan *s);
void micro_ros_task(void *arg);
