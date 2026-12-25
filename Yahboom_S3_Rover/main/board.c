#include "rover.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/mcpwm_prelude.h"
#include "driver/pulse_cnt.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

typedef struct { int fwd, rev, edge, level; } Pins;
#ifdef CONFIG_ROVER_LAB2
// M1B/A, M2B/A, M3A/B, M4A/B. Mirror right PCNT at the input, exactly once.
static const Pins pins[]={{5,4,6,7},{16,15,47,48},{9,10,12,11},{13,14,2,1}};
#else
static const Pins pins[]={{13,14,5,4},{11,12,7,6}};
#endif
_Static_assert(sizeof(pins)/sizeof(*pins)==N_MOTORS,"wrong board");
static pcnt_unit_handle_t unit[N_MOTORS];
static int prev[N_MOTORS];
#define CHECK ESP_ERROR_CHECK
#define LS LEDC_LOW_SPEED_MODE

static void encoders_init(void)
{
    for (int i=0;i<N_MOTORS;i++) {
        pcnt_unit_config_t cfg={.high_limit=30000,.low_limit=-30000,.flags.accum_count=true};
        CHECK(pcnt_new_unit(&cfg,&unit[i]));
        CHECK(pcnt_unit_add_watch_point(unit[i],30000));
        CHECK(pcnt_unit_add_watch_point(unit[i],-30000));
        pcnt_glitch_filter_config_t f={.max_glitch_ns=1000};
        CHECK(pcnt_unit_set_glitch_filter(unit[i],&f));
        for(int j=0;j<2;j++) {
            pcnt_chan_config_t c={
                .edge_gpio_num=j?pins[i].level:pins[i].edge,
                .level_gpio_num=j?pins[i].edge:pins[i].level};
            pcnt_channel_handle_t h;
            CHECK(pcnt_new_channel(unit[i],&c,&h));
            CHECK(pcnt_channel_set_edge_action(h,
                j?PCNT_CHANNEL_EDGE_ACTION_INCREASE:PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                j?PCNT_CHANNEL_EDGE_ACTION_DECREASE:PCNT_CHANNEL_EDGE_ACTION_INCREASE));
            CHECK(pcnt_channel_set_level_action(h,PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                 PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
        }
        CHECK(pcnt_unit_enable(unit[i]));
        CHECK(pcnt_unit_clear_count(unit[i]));
        CHECK(pcnt_unit_start(unit[i]));
    }
}
int enc_read_delta(int i)
{
    int n;
    CHECK(pcnt_unit_get_count(unit[i],&n));
    int diff=(int)((uint32_t)n-(uint32_t)prev[i]);
    prev[i]=n;
    return diff;
}
static void motors_init(void)
{
    ledc_timer_config_t t={.speed_mode=LS,.timer_num=LEDC_TIMER_0,
        .duty_resolution=LEDC_TIMER_10_BIT,.freq_hz=25000,.clk_cfg=LEDC_AUTO_CLK};
    CHECK(ledc_timer_config(&t));
    for(int i=0;i<N_MOTORS;i++) {
        for(int j=0;j<2;j++) {
            ledc_channel_config_t c={.speed_mode=LS,.timer_sel=LEDC_TIMER_0,
                .channel=2*i+j,.gpio_num=j?pins[i].rev:pins[i].fwd,.duty=0};
            CHECK(ledc_channel_config(&c));
        }
    }
}
void motor_set(int i,int duty)
{
    if (i<0 || i>=N_MOTORS) return;
    if (duty>CONFIG_ROVER_DUTY_CAP || duty< -CONFIG_ROVER_DUTY_CAP) duty=0;
#ifndef CONFIG_ROVER_ENABLE
    duty=0;
#endif
    int f=2*i, r=f+1;
    CHECK(ledc_set_duty(LS,duty<0?f:r,0));
    CHECK(ledc_update_duty(LS,duty<0?f:r));
    CHECK(ledc_set_duty(LS,duty<0?r:f,duty<0?-duty:duty));
    CHECK(ledc_update_duty(LS,duty<0?r:f));
}
void motors_stop_all(void)
{
    for(int i=0;i<N_MOTORS;i++) motor_set(i,0);
}

static void lidar_mctr_pwm_init(void)
{
#ifdef CONFIG_ROVER_LAB2
    // All 8 LEDC outputs belong to motors. 10 MHz / 1000 ticks = 10 kHz.
    mcpwm_timer_handle_t timer;
    mcpwm_oper_handle_t op;
    mcpwm_cmpr_handle_t cmp;
    mcpwm_gen_handle_t gen;
    mcpwm_timer_config_t t={.group_id=0,.clk_src=MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz=10000000,.count_mode=MCPWM_TIMER_COUNT_MODE_UP,.period_ticks=1000};
    mcpwm_operator_config_t o={.group_id=0};
    mcpwm_comparator_config_t c={.flags.update_cmp_on_tez=true};
    mcpwm_generator_config_t g={.gen_gpio_num=17};
    CHECK(mcpwm_new_timer(&t,&timer));
    CHECK(mcpwm_new_operator(&o,&op));
    CHECK(mcpwm_operator_connect_timer(op,timer));
    CHECK(mcpwm_new_comparator(op,&c,&cmp));
    CHECK(mcpwm_comparator_set_compare_value(cmp,370));
    CHECK(mcpwm_new_generator(op,&g,&gen));
    CHECK(mcpwm_generator_set_action_on_timer_event(gen,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,MCPWM_TIMER_EVENT_EMPTY,MCPWM_GEN_ACTION_HIGH)));
    CHECK(mcpwm_generator_set_action_on_compare_event(gen,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,cmp,MCPWM_GEN_ACTION_LOW)));
    CHECK(mcpwm_timer_enable(timer));
    CHECK(mcpwm_timer_start_stop(timer,MCPWM_TIMER_START_NO_STOP));
#else
    ledc_timer_config_t t={.speed_mode=LS,.timer_num=LEDC_TIMER_1,
        .duty_resolution=LEDC_TIMER_10_BIT,.freq_hz=10000,.clk_cfg=LEDC_AUTO_CLK};
    CHECK(ledc_timer_config(&t));
    ledc_channel_config_t c={.gpio_num=17,.speed_mode=LS,.channel=LEDC_CHANNEL_4,
        .timer_sel=LEDC_TIMER_1,.duty=1023*37/100};
    CHECK(ledc_channel_config(&c));
#endif
}
static void lidar_uart_init(void)
{
    uart_config_t cfg={.baud_rate=115200,.data_bits=UART_DATA_8_BITS,.parity=UART_PARITY_DISABLE,
        .stop_bits=UART_STOP_BITS_1,.flow_ctrl=UART_HW_FLOWCTRL_DISABLE,.source_clk=UART_SCLK_DEFAULT};
    CHECK(uart_param_config(UART_NUM_1,&cfg));
    CHECK(uart_set_pin(UART_NUM_1,UART_PIN_NO_CHANGE,18,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE));
    CHECK(uart_driver_install(UART_NUM_1,4096,0,0,NULL,0));
    CHECK(gpio_set_pull_mode(GPIO_NUM_18,GPIO_PULLUP_ONLY));
}

void board_init(void)
{
    motors_init();
    motors_stop_all();
    encoders_init();
    lidar_uart_init();
    lidar_mctr_pwm_init();
}

void lidar_task(void *arg)
{
    static Parser parser;
    static Scan scan;
    unsigned turns=0;
    uint8_t buf[256];
    int64_t last=0;
    for (;;) {
        int n=uart_read_bytes(UART_NUM_1,buf,sizeof buf,pdMS_TO_TICKS(12));
        int64_t now=esp_timer_get_time();
        for(int i=0;i<n;i++) {
            ParseEvent e=x3_feed(&parser,buf[i],now,&scan);
            if(e==REVOLUTION) turns++;
            if(e!=PARTIAL) on_lidar(e,&scan,parser.last_min);
        }
        if(now-last>3000000) {
            ESP_LOGI("X3","ok=%u bad=%u min=%.3fm sectors_ok=%d missing=0x%03x period_ms=%.1f age_ms=%lld turns=%u",
                     parser.good,parser.bad,scan.minimum,scan.covered,0xfffu^scan.sector_mask,
                     1000.0*scan.period,(long long)((now-scan.at)/1000),turns);
            last=now;
        }
    }
}
