#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <ctype.h>
#include <stdatomic.h>

#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "motion.h"
#include "pin_def.h"
#include "scurve.h"
#include "compress.h"

static const char *TAG = "motion";

#define EMM42_TEST_ENABLED 1
#define EMM42_BAUD_RATE 115200
#define EMM42_ACK 0x6B
#define EMM42_READ_POS 0x36
#define EMM42_READ_STATUS 0x3A
#define EMM42_READ_PHASE_CURRENT 0x27
#define EMM42_ENABLE 0xF3
#define EMM42_MOVE_REL 0xFD
#define EMM42_SYNC 0xFF
#define EMM42_DEFAULT_SAFE_SPEED 12
#define EMM42_DEFAULT_SAFE_ACCEL 5
#define EMM42_DEFAULT_FAST_SPEED_FACTOR 1
#define EMM42_DEFAULT_FAST_ACCEL_FACTOR 1
#define EMM42_DEFAULT_OPEN_OVERLAP_PERCENT 70
#define EMM42_DEFAULT_CLAMP_OVERLAP_PERCENT 100
#define EMM42_SINGLE_JOG_PULSES 32
#define EMM42_SINGLE_JOG_MIN_DELTA 200
#define EMM42_SYNC_TEST_PULSES 40
#define EMM42_SYNC_TEST_MIN_DELTA 100
#define EMM42_STEP06_FINGER_PULSES 120
#define EMM42_STEP06_FINGER_SPEED 24
#define EMM42_STEP06_FINGER_ACCEL 5
#define EMM42_STEP06_FINGER_MIN_DELTA 80
#define EMM42_STEP06_RETRY_COUNT 2
#define EMM42_STEP06_SETTLE_MS 1400
#define EMM42_BUS_GAP_MS 12
#define EMM42_READ_TIMEOUT_MS 250
#define EMM42_MOVE_TIMEOUT_MS 500
#define EMM42_SPIN_STOP_MIN_DELTA 60
#define EMM42_SPIN_STOP_CONFIRM_COUNT 3
#define EMM42_CLAMP_DETECT_ERROR_MM 3.0f
#define EMM42_CLAMP_CONTACT_MAX_ERROR_MM 12.0f
#define EMM42_CLAMP_CONTACT_GRACE_US 80000
#define EMM42_GRIPPER_CLAMP_MIN_CURRENT_MA 100
#define EMM42_GRIPPER_CLAMP_MAX_CURRENT_MA 200
#define EMM42_GRIPPER_CLAMP_MIN_F1_CURRENT_MA 100
#define EMM42_GRIPPER_CLAMP_MIN_F3_CURRENT_MA 100
#define EMM42_GRIPPER_CLAMP_MAX_F1_CURRENT_MA 650
#define EMM42_GRIPPER_CLAMP_MAX_F3_CURRENT_MA 600
#define EMM42_STALL_CURRENT_MA 800
#define EMM42_KEEP_SIDE_GRIP_CURRENT_MA 200
#define GRIPPER_PREPARE_OPEN_COUNTS 2000
#define GRIPPER_DEBUG_RELEASE_EXTRA_MM 2.0f
#define GRIPPER_DEBUG_CLAMP_EXTRA_MM 2.0f
#define MOTION_CFG_RUNTIME_PATH "/spiffs/motion.cfg"
#define MOTION_CFG_TMP_PATH "/spiffs/motion.cfg.tmp"
#define MAX_TRANSLATED_MOTION_COMMANDS 512

static const float EMM42_ENCODER_PER_CMD_PULSE = 20.48f;
#define EMM42_ENCODER_PER_REV 65536
#define LEGACY_ARM_ENCODER_PER_REV 32768
#define EMM42_ENCODER_PER_90_DEG 16384
#define EMM42_ENCODER_PER_180_DEG 32768
#define EMM42_ENCODER_PER_DEG (65536.0f / 360.0f)
#define EMM42_DEFAULT_SETTLE_POS_ERROR 48
#define EMM42_DEFAULT_STABLE_DELTA 24
#define EMM42_DEFAULT_NEAR_TARGET_ERROR 256
#define EMM42_DEFAULT_SETTLE_CONFIRM_COUNT 2
#define EMM42_STALL_GRACE_US 120000
#define EMM42_STALL_POLL_MS 20
#define EMM42_STALL_RELIEF_COUNTS 512
#define EMM42_STALL_RELIEF_WAIT_MS 260
#define EMM42_FINAL_CORRECT_MAX_ERROR 1024
#define EMM42_FINAL_CORRECT_SPEED 6
#define EMM42_FINAL_CORRECT_ACCEL 2
#define EMM42_WAIT_F1 0x01
#define EMM42_WAIT_A2 0x02
#define EMM42_WAIT_F3 0x04
#define EMM42_WAIT_A4 0x08
#define EMM42_WAIT_ARMS (EMM42_WAIT_A2 | EMM42_WAIT_A4)
#define EMM42_WAIT_ALL (EMM42_WAIT_F1 | EMM42_WAIT_A2 | EMM42_WAIT_F3 | EMM42_WAIT_A4)
#define EMM42_SYNC_FLIP_ACTIVE_DELAY_MS 80

#define WAIT_NO_SPACE 1
#define WAIT_BLOCK 2
#define WAIT_MOTION_FINISH 3

static int send_data_two_block(int node_id_1, int32_t *data_1, int node_id_2, int32_t *data_2,
                               int length, bool *first_block, bool stop_when_block, int current);
static int wait_for_fifo_space_or_block(int node_id, int required_space,
                                        int32_t *pos, int32_t *error, bool exit_on_block);
static int gripper_save_target_to_motion_cfg(const char *key, float value_mm);
static int gripper_save_target_encoder_to_motion_cfg(const char *key, int32_t value);
#if EMM42_TEST_ENABLED
static int emm42_hold_all_axes_current(void);
#endif

// ----------------------------------- 配置文件解析 -----------------------------------
// 转速单位转换 RPM -> 编码器计数/控制周期
static const float RPM_TO_SPEED = 65536.0f / 5000.0f / 60.0f;
static const float FINGER_FACTOR = 16384.0f / (2 * 31.416f); // 手指电机每转一圈，手指移动距离31.4mm，两手指间距增加2 * 31.4mm
#define FINGER_DIST2ENC(x) roundf((x - 52.0f) * FINGER_FACTOR)

typedef struct {
    int len;
    int16_t *arm;
}motion_table_1;

typedef struct {
    int len;
    int16_t *finger;
    int16_t *arm;
}motion_table_2;

typedef struct {
    int len;
    int16_t *finger;
    int16_t *arm;
    // int16_t *finger2; (=arm2/2)
    int16_t *arm2;
}motion_table_3;

typedef struct {
    // 零点位置
    int arm4_zero;
    int arm2_zero;
    int offset_finger1_zero;
    int offset_finger3_zero;
    
    // 位置参数（已转换为编码器值）
    int finger_clamp;
    int finger_init;
    int release_offset_f1;
    int release_offset_f3;
    int clamp_offset_f1;
    int clamp_offset_f3;
    int prepare_offset_f1;
    int prepare_offset_f3;
    int arm_finger_coupling_right_num;
    int arm_finger_coupling_right_den;
    int arm_finger_coupling_left_num;
    int arm_finger_coupling_left_den;
    int twist_arm_factor_num;
    int twist_arm_factor_den;
    int clamp_contact_max_mm;
    int clamp_current_min_ma;
    int clamp_current_max_ma;
    int clamp_current_min_f1_ma;
    int clamp_current_min_f3_ma;
    int clamp_current_max_f1_ma;
    int clamp_current_max_f3_ma;
    int stall_current_ma;
    
    // 电流参数(取值范围0-7)
    int max_current;
    int clamp_current;
    int single_clamp_current;

    // 速度比例的倒数，数值越大运动越慢
    float speed_factor;
    int32_t motion_stage_delay_ms;
    int32_t emm42_safe_speed;
    int32_t emm42_safe_accel;
    int32_t emm42_fast_speed;
    int32_t emm42_fast_accel;
    int32_t emm42_open_overlap_percent;
    int32_t emm42_clamp_overlap_percent;
    int32_t twist_direct_speed;
    int32_t twist_direct_accel;
    int32_t arm_settle_pos_error;
    int32_t arm_stable_delta;
    int32_t arm_near_target_error;
    int32_t arm_settle_confirm_count;

    // 除了回零点，其他所有的运动控制都是确定的片段，采用查表法实现
    // 旋转臂空转控制表
    motion_table_2 table_no_load;
    // 翻面控制表
    motion_table_2 table_flip_90;
    motion_table_2 table_flip_180;
    // 翻面+对侧手指空转(注意这里的90/N90指的是对侧手臂的方向)控制表
    motion_table_2 table_flip_adjust_90;
    motion_table_2 table_flip_adjust_n90;
    motion_table_3 table_flip_adjust_180;
    // 拧魔方控制表
    motion_table_1 table_twist_90;
    motion_table_1 table_twist_180;

} motion_cfg;

// 全局配置实例
static motion_cfg mcfg={0};

// float get_speed_factor(void){
//     return mcfg.speed_factor;
// }
static inline int max(int a, int b) {
    return (a > b) ? a : b;
}
static inline int min(int a, int b) {
    return (a < b) ? a : b;
}

static int32_t emm42_effective_safe_speed(void)
{
    return (int32_t)max(1, (int)mcfg.emm42_safe_speed);
}

static int32_t emm42_effective_safe_accel(void)
{
    return (int32_t)max(1, (int)mcfg.emm42_safe_accel);
}

static int32_t emm42_effective_fast_speed(void)
{
    return (int32_t)max(1, (int)mcfg.emm42_fast_speed);
}

static int32_t emm42_effective_fast_accel(void)
{
    return (int32_t)max(1, (int)mcfg.emm42_fast_accel);
}

static int32_t emm42_near_target_error_for_node(int node_id)
{
    if (node_id == 1 || node_id == 3) {
        return max(mcfg.arm_near_target_error, (int)lroundf(FINGER_FACTOR));
    }
    return mcfg.arm_near_target_error;
}

static bool emm42_reached_motion_overlap(int32_t start_pos, int32_t target_pos,
                                         int32_t current_pos, int32_t percent)
{
    int32_t total_delta = target_pos - start_pos;
    if (abs(total_delta) <= mcfg.arm_settle_pos_error) {
        return true;
    }
    int32_t required_delta = (int32_t)lroundf((float)total_delta *
                                             (float)percent / 100.0f);
    int32_t trigger_pos = start_pos + required_delta;
    return total_delta > 0 ? current_pos >= trigger_pos : current_pos <= trigger_pos;
}

static bool emm42_reached_open_overlap(int32_t start_pos, int32_t target_pos, int32_t current_pos)
{
    return emm42_reached_motion_overlap(start_pos, target_pos, current_pos,
                                        mcfg.emm42_open_overlap_percent);
}

static bool emm42_reached_clamp_overlap(int32_t start_pos, int32_t target_pos, int32_t current_pos)
{
    return emm42_reached_motion_overlap(start_pos, target_pos, current_pos,
                                        mcfg.emm42_clamp_overlap_percent);
}

static int emm42_load_target_move_with_profile(uint8_t node_id, int32_t target_pos,
                                               int32_t speed, int32_t accel);
static int emm42_sync_start(void);
int motion_read_positions(int32_t pos[4]);

#define RIGHT    0
#define LEFT     1

static int32_t arm_finger_coupling_offset(int side, int32_t arm_offset)
{
    int num = (side == LEFT) ? mcfg.arm_finger_coupling_left_num : mcfg.arm_finger_coupling_right_num;
    int den = (side == LEFT) ? mcfg.arm_finger_coupling_left_den : mcfg.arm_finger_coupling_right_den;
    if (den == 0) {
        den = 1;
    }
    return (int32_t)lroundf((float)arm_offset * (float)num / (float)den);
}

static int32_t finger_width_offset_from_motor(int side, int32_t finger_offset, int32_t arm_offset)
{
    return finger_offset - arm_finger_coupling_offset(side, arm_offset);
}

static int32_t finger_motor_offset_from_width(int side, int32_t width_offset, int32_t arm_offset)
{
    return width_offset + arm_finger_coupling_offset(side, arm_offset);
}

static int32_t twist_arm_scaled_offset(int32_t table_offset)
{
    int den = mcfg.twist_arm_factor_den;
    if (den == 0) {
        den = 1;
    }
    return (int32_t)lroundf((float)table_offset * (float)mcfg.twist_arm_factor_num / (float)den);
}

static int32_t legacy_arm_table_to_emm42_offset(int32_t table_offset)
{
    return (int32_t)lroundf((float)table_offset *
                           (float)EMM42_ENCODER_PER_REV /
                           (float)LEGACY_ARM_ENCODER_PER_REV);
}

// 加载表格数据（辅助函数）
int16_t *load_table(int size, FILE *f) {
    // 分配SPIRAM内存（外部内存）
    int16_t *table = heap_caps_malloc(size * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (!table) {
        ESP_LOGE(TAG, "内存分配失败（SPIRAM）");
        return NULL;
    }

    int count = 0;
    char line[256];
    while (count < size && fgets(line, sizeof(line), f)) {
        // 移除行尾的换行符（兼容LF、CR、CRLF）
        char *newline = strpbrk(line, "\r\n");
        if (newline) *newline = '\0';
        
        // 跳过注释和空行
        if (line[0] == '#' || line[0] == '\0') continue;
        
        // ESP_LOGI(TAG, "count=%d, line=%s", count, line);
        
        // 移除行尾的逗号
        int len = strlen(line);
        if (len > 0 && line[len-1] == ',') {  // 检查行尾逗号
            line[len-1] = '\0';               // 移除末尾逗号
        }
        
        // 逐行解析逗号分隔的整数
        char *token = strtok(line, ",");
        while (token && count < size) {
            // 去除首尾空格
            char *endptr;
            long val = strtol(token, &endptr, 10);
            if (endptr != token && val >= -32768 && val <= 32767) {
                table[count++] = (int16_t)val;
            }else{
                ESP_LOGE(TAG, "数据格式错误");
                heap_caps_free(table);
                return NULL;
            }
            token = strtok(NULL, ",");
        }
    }

    // 校验数据完整性
    if (count != size) {
        ESP_LOGE(TAG, "表格数据不足：需要%d个值，仅找到%d个", size, count);
        heap_caps_free(table);
        return NULL;
    }
    return table;
}

static int load_table_2(FILE *file, motion_table_2 *table, int table_size)
{
    // 释放旧内存（如果存在）
    heap_caps_free(table->finger);
    table->finger = NULL;
    heap_caps_free(table->arm);
    table->arm = NULL;
    // 加载新数据
    table->finger = load_table(table_size, file);
    if (!table->finger) {
        return -1;
    }
    table->arm = load_table(table_size, file);
    if (!table->arm) {
        heap_caps_free(table->finger);
        table->finger = NULL;
        return -1;
    }
    // 记录数据长度
    table->len = table_size;
    return 0;
}
static int load_table_3(FILE *file, motion_table_3 *table, int table_size)
{
    // 释放旧内存（如果存在）
    heap_caps_free(table->finger);
    table->finger = NULL;
    heap_caps_free(table->arm);
    table->arm = NULL;
    heap_caps_free(table->arm2);
    table->arm2 = NULL;
    // 加载新数据
    table->finger = load_table(table_size, file);
    if (!table->finger) {
        return -1;
    }
    table->arm = load_table(table_size, file);
    if (!table->arm) {
        heap_caps_free(table->finger);
        table->finger = NULL;
        return -1;
    }
    table->arm2 = load_table(table_size, file);
    if (!table->arm2) {
        heap_caps_free(table->finger);
        heap_caps_free(table->arm);
        table->finger = NULL;
        table->arm = NULL;
        return -1;
    }
    // 记录数据长度
    table->len = table_size;
    return 0;
}
static int scale_table_2(motion_table_2 *table, float speed_factor)
{
    // 数值过小，内存使用量会失控，避免发生这个情况
    if(speed_factor < 0.01f){
        speed_factor = 0.01;
    }
    // 计算缩放后的长度
    int new_length = (int)round(table->len / speed_factor);
    // 分配存放缩放后数据的内存
    int16_t* new_data_arm = (int16_t*)heap_caps_malloc(new_length * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (!new_data_arm) {
        ESP_LOGE(TAG, "内存分配失败（SPIRAM）");
        return -1;
    }
    int16_t* new_data_finger = (int16_t*)heap_caps_malloc(new_length * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (!new_data_finger) {
        ESP_LOGE(TAG, "内存分配失败（SPIRAM）");
        return -1;
    }
    // 进行缩放
    if(scale_table(table->arm, table->len, new_data_arm, new_length) != 0){
        heap_caps_free(new_data_arm);
        heap_caps_free(new_data_finger);
        printf("缩放arm数据失败\n");
        return -1;
    }
    if(scale_table(table->finger, table->len, new_data_finger, new_length) != 0){
        heap_caps_free(new_data_arm);
        heap_caps_free(new_data_finger);
        printf("缩放finger数据失败\n");
        return -1;
    }
    // 释放缩放前的数据，更换为新数据
    heap_caps_free(table->arm);
    table->arm = new_data_arm;
    heap_caps_free(table->finger);
    table->finger = new_data_finger;
    table->len = new_length;
    return 0;
}
static int scale_table_3(motion_table_3 *table, float speed_factor)
{
    // 数值过小，内存使用量会失控，避免发生这个情况
    if(speed_factor < 0.01f){
        speed_factor = 0.01;
    }
    // 计算缩放后的长度
    int new_length = (int)round(table->len / speed_factor);
    // 分配存放缩放后数据的内存
    int16_t* new_data_arm = (int16_t*)heap_caps_malloc(new_length * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (!new_data_arm) {
        ESP_LOGE(TAG, "内存分配失败（SPIRAM）");
        return -1;
    }
    int16_t* new_data_arm2 = (int16_t*)heap_caps_malloc(new_length * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (!new_data_arm2) {
        ESP_LOGE(TAG, "内存分配失败（SPIRAM）");
        return -1;
    }
    int16_t* new_data_finger = (int16_t*)heap_caps_malloc(new_length * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (!new_data_finger) {
        ESP_LOGE(TAG, "内存分配失败（SPIRAM）");
        return -1;
    }
    // 进行缩放
    if(scale_table(table->arm, table->len, new_data_arm, new_length) != 0){
        heap_caps_free(new_data_arm);
        heap_caps_free(new_data_arm2);
        heap_caps_free(new_data_finger);
        printf("缩放arm数据失败\n");
        return -1;
    }
    if(scale_table(table->arm2, table->len, new_data_arm2, new_length) != 0){
        heap_caps_free(new_data_arm);
        heap_caps_free(new_data_arm2);
        heap_caps_free(new_data_finger);
        printf("缩放arm数据失败\n");
        return -1;
    }
    if(scale_table(table->finger, table->len, new_data_finger, new_length) != 0){
        heap_caps_free(new_data_arm);
        heap_caps_free(new_data_arm2);
        heap_caps_free(new_data_finger);
        printf("缩放finger数据失败\n");
        return -1;
    }
    // 释放缩放前的数据，更换为新数据
    heap_caps_free(table->arm);
    table->arm = new_data_arm;
    heap_caps_free(table->arm2);
    table->arm2 = new_data_arm2;
    heap_caps_free(table->finger);
    table->finger = new_data_finger;
    table->len = new_length;
    return 0;
}
static int calc_twist_table(float accel, float jerk, float speed, int target, 
                            int16_t **arm_table, int *table_size)
{
    // 检查参数
    if(!arm_table || !table_size ||
       !(target == EMM42_ENCODER_PER_90_DEG || target == EMM42_ENCODER_PER_180_DEG)){
        return -1;
    }

    const float Ts = 1.0f;
    scurve_t s;
    scurve_init(&s, Ts);
    scurve_setPositionOutput(&s, 0);
    scurve_setPositionTarget(&s, target);
    scurve_setVelocityStart(&s, 0);
    scurve_setVelocityStop(&s, 0);
    scurve_setVelocityMax(&s, speed);
    scurve_setAccelerationMax(&s, accel);
    scurve_setDecelerationMax(&s, accel);
    scurve_setJerkMax(&s, jerk);

    if (scurve_startProfile(&s) != CURVE_SUCCESS) {
        ESP_LOGE(TAG, "S曲线规划器参数有误");
        return -1;
    }


    int index = 0;
    int estimated_points = 0;
    while (true) {
        scurve_state_e state = scurve_run(&s);
        if (state == CURVE_BUSY || state == CURVE_ONEND) {
            if (index == 0){
                estimated_points = (int)ceilf(s.param.totalTime / Ts) + 5; // 多分配5个点
                // 分配内存（使用SPIRAM）
                if (*arm_table) {
                    heap_caps_free(*arm_table);
                }
                *arm_table = heap_caps_malloc(estimated_points * sizeof(int16_t), MALLOC_CAP_SPIRAM);
                if (*arm_table == NULL) {
                    ESP_LOGE(TAG, "SPIRAM内存分配失败");
                    return -1;
                }
            }
            if (index >= estimated_points) {
                ESP_LOGE(TAG, "分配的内存过小(%d)", estimated_points);
                return -1;
            }
            
            float pos = scurve_getPositionOutput(&s);
            (*arm_table)[index++] = (int16_t)roundf(pos);
            
        } else {
            break;
        }
    }

    *table_size = index;
    // ESP_LOGI(TAG, "estimated_points=%d, table_size=%d", estimated_points, *table_size);
    return 0;
}

// 加载运动配置（从文件）
int load_motion_cfg(const char *path) 
{
    FILE *file = fopen(path, "r");
    if (!file) {
        ESP_LOGE(TAG, "无法打开配置文件: %s", path);
        return -1;
    }

    // 定义所有配置项的标记
    typedef struct {
        bool arm4_zero;
        bool arm2_zero;
        bool offset_finger1_zero;
        bool offset_finger3_zero;
        bool finger_clamp;
        bool finger_init;
        bool release_offset_f1;
        bool release_offset_f3;
        bool clamp_offset_f1;
        bool clamp_offset_f3;
        bool prepare_offset_f1;
        bool prepare_offset_f3;
        bool arm_finger_coupling_right_num;
        bool arm_finger_coupling_right_den;
        bool arm_finger_coupling_left_num;
        bool arm_finger_coupling_left_den;
        bool twist_arm_factor_num;
        bool twist_arm_factor_den;
        bool clamp_contact_max_mm;
        bool clamp_current_min_ma;
        bool clamp_current_max_ma;
        bool clamp_current_min_f1_ma;
        bool clamp_current_min_f3_ma;
        bool clamp_current_max_f1_ma;
        bool clamp_current_max_f3_ma;
        bool stall_current_ma;
        bool max_current;
        bool clamp_current;
        bool single_clamp_current;
        bool v_twist;
        bool a_twist;
        bool speed_factor;
        bool motion_stage_delay_ms;
        bool emm42_safe_speed;
        bool emm42_safe_accel;
        bool emm42_fast_speed;
        bool emm42_fast_accel;
        bool emm42_open_overlap_percent;
        bool emm42_clamp_overlap_percent;
        bool arm_settle_pos_error;
        bool arm_stable_delta;
        bool arm_near_target_error;
        bool arm_settle_confirm_count;
        bool j_twist;
    } ConfigFlags;

    typedef struct {
        float v;
        float a;
        float j;
    } ConfigTwist;

    ConfigTwist twist = {0};
    ConfigFlags flags = {0};
    char line[256];
    int line_num = 0;
    int error_count = 0;
    
    while (fgets(line, sizeof(line), file)) {
        line_num++;
        // 跳过注释行和空行
        if (line[0] == '#' || line[0] == '\n') continue;
        
        // 处理数据
        int table_size = 0;
        char key[64], value[64];
        if (sscanf(line, "TABLE_NO_LOAD[%d]", &table_size) == 1) {
            if( load_table_2(file, &mcfg.table_no_load, table_size) != 0){
                ESP_LOGE(TAG, "加载NO_LOAD_ARM_TABLE失败");
                error_count++;
            }
        }
        else if (sscanf(line, "TABLE_FLIP_90[%d]", &table_size) == 1) {
            if( load_table_2(file, &mcfg.table_flip_90, table_size) != 0){
                ESP_LOGE(TAG, "加载TABLE_FLIP_90失败");
                error_count++;
            }
        }else if (sscanf(line, "TABLE_FLIP_180[%d]", &table_size) == 1) {
            if( load_table_2(file, &mcfg.table_flip_180, table_size) != 0){
                ESP_LOGE(TAG, "加载TABLE_FLIP_180失败");
                error_count++;
            }
        }else if (sscanf(line, "TABLE_FLIP_ADJUST_90[%d]", &table_size) == 1) {
            if( load_table_2(file, &mcfg.table_flip_adjust_90, table_size) != 0){
                ESP_LOGE(TAG, "加载TABLE_FLIP_ADJUST_90失败");
                error_count++;
            }
        }else if (sscanf(line, "TABLE_FLIP_ADJUST_N90[%d]", &table_size) == 1) {
            if( load_table_2(file, &mcfg.table_flip_adjust_n90, table_size) != 0){
                ESP_LOGE(TAG, "加载TABLE_FLIP_ADJUST_N90失败");
                error_count++;
            }
        }else if (sscanf(line, "TABLE_FLIP_ADJUST_180[%d]", &table_size) == 1) {
            if( load_table_3(file, &mcfg.table_flip_adjust_180, table_size) != 0){
                ESP_LOGE(TAG, "加载TABLE_FLIP_ADJUST_180失败");
                error_count++;
            }
        }else if (sscanf(line, "%63[^=]= %63[^\n]", key, value) == 2) {
            // 去除key中的尾部空格
            char *end = key + strlen(key) - 1;
            while (end > key && isspace((int)*end)) end--;
            *(end + 1) = '\0';
            // 解析并标记找到的配置项
            if (strcmp(key, "ARM4_ZERO") == 0) {
                mcfg.arm4_zero = atoi(value);
                flags.arm4_zero = true;
            }
            else if (strcmp(key, "ARM2_ZERO") == 0) {
                mcfg.arm2_zero = atoi(value);
                flags.arm2_zero = true;
            }
            else if (strcmp(key, "OFFSET_FINGER_1_ZERO") == 0) {
                mcfg.offset_finger1_zero = roundf(atof(value) * FINGER_FACTOR);
                flags.offset_finger1_zero = true;
            }
            else if (strcmp(key, "OFFSET_FINGER_3_ZERO") == 0) {
                mcfg.offset_finger3_zero = roundf(atof(value) * FINGER_FACTOR);
                flags.offset_finger3_zero = true;
            }
            else if (strcmp(key, "FINGER_CLAMP") == 0) {
                mcfg.finger_clamp  = FINGER_DIST2ENC(atof(value));
                flags.finger_clamp = true;
            }
            else if (strcmp(key, "FINGER_INIT") == 0) {
                mcfg.finger_init  = FINGER_DIST2ENC(atof(value));
                flags.finger_init = true;
            }
            else if (strcmp(key, "GRIPPER_RELEASE_OFFSET_F1") == 0) {
                mcfg.release_offset_f1 = atoi(value);
                flags.release_offset_f1 = true;
            }
            else if (strcmp(key, "GRIPPER_RELEASE_OFFSET_F3") == 0) {
                mcfg.release_offset_f3 = atoi(value);
                flags.release_offset_f3 = true;
            }
            else if (strcmp(key, "GRIPPER_CLAMP_OFFSET_F1") == 0) {
                mcfg.clamp_offset_f1 = atoi(value);
                flags.clamp_offset_f1 = true;
            }
            else if (strcmp(key, "GRIPPER_CLAMP_OFFSET_F3") == 0) {
                mcfg.clamp_offset_f3 = atoi(value);
                flags.clamp_offset_f3 = true;
            }
            else if (strcmp(key, "GRIPPER_PREPARE_OFFSET_F1") == 0) {
                mcfg.prepare_offset_f1 = atoi(value);
                flags.prepare_offset_f1 = true;
            }
            else if (strcmp(key, "GRIPPER_PREPARE_OFFSET_F3") == 0) {
                mcfg.prepare_offset_f3 = atoi(value);
                flags.prepare_offset_f3 = true;
            }
            else if (strcmp(key, "ARM_FINGER_COUPLING_RIGHT_NUM") == 0) {
                mcfg.arm_finger_coupling_right_num = atoi(value);
                flags.arm_finger_coupling_right_num = true;
            }
            else if (strcmp(key, "ARM_FINGER_COUPLING_RIGHT_DEN") == 0) {
                mcfg.arm_finger_coupling_right_den = atoi(value);
                flags.arm_finger_coupling_right_den = true;
            }
            else if (strcmp(key, "ARM_FINGER_COUPLING_LEFT_NUM") == 0) {
                mcfg.arm_finger_coupling_left_num = atoi(value);
                flags.arm_finger_coupling_left_num = true;
            }
            else if (strcmp(key, "ARM_FINGER_COUPLING_LEFT_DEN") == 0) {
                mcfg.arm_finger_coupling_left_den = atoi(value);
                flags.arm_finger_coupling_left_den = true;
            }
            else if (strcmp(key, "TWIST_ARM_FACTOR_NUM") == 0) {
                mcfg.twist_arm_factor_num = atoi(value);
                flags.twist_arm_factor_num = true;
            }
            else if (strcmp(key, "TWIST_ARM_FACTOR_DEN") == 0) {
                mcfg.twist_arm_factor_den = atoi(value);
                flags.twist_arm_factor_den = true;
            }
            else if (strcmp(key, "GRIPPER_CLAMP_CONTACT_MAX_MM") == 0) {
                mcfg.clamp_contact_max_mm = atoi(value);
                flags.clamp_contact_max_mm = true;
            }
            else if (strcmp(key, "GRIPPER_CLAMP_CURRENT_MIN_MA") == 0) {
                mcfg.clamp_current_min_ma = atoi(value);
                flags.clamp_current_min_ma = true;
            }
            else if (strcmp(key, "GRIPPER_CLAMP_CURRENT_MAX_MA") == 0) {
                mcfg.clamp_current_max_ma = atoi(value);
                flags.clamp_current_max_ma = true;
            }
            else if (strcmp(key, "GRIPPER_CLAMP_CURRENT_MIN_F1_MA") == 0) {
                mcfg.clamp_current_min_f1_ma = atoi(value);
                flags.clamp_current_min_f1_ma = true;
            }
            else if (strcmp(key, "GRIPPER_CLAMP_CURRENT_MIN_F3_MA") == 0) {
                mcfg.clamp_current_min_f3_ma = atoi(value);
                flags.clamp_current_min_f3_ma = true;
            }
            else if (strcmp(key, "GRIPPER_CLAMP_CURRENT_MAX_F1_MA") == 0) {
                mcfg.clamp_current_max_f1_ma = atoi(value);
                flags.clamp_current_max_f1_ma = true;
            }
            else if (strcmp(key, "GRIPPER_CLAMP_CURRENT_MAX_F3_MA") == 0) {
                mcfg.clamp_current_max_f3_ma = atoi(value);
                flags.clamp_current_max_f3_ma = true;
            }
            else if (strcmp(key, "GRIPPER_STALL_CURRENT_MA") == 0) {
                mcfg.stall_current_ma = atoi(value);
                flags.stall_current_ma = true;
            }
            else if (strcmp(key, "MAX_CURRENT") == 0) {
                mcfg.max_current = atoi(value);
                flags.max_current = true;
            }
            else if (strcmp(key, "CLAMP_CURRENT") == 0) {
                mcfg.clamp_current = atoi(value);
                flags.clamp_current = true;
            }
            else if (strcmp(key, "SINGLE_CLAMP_CURRENT") == 0) {
                mcfg.single_clamp_current = atoi(value);
                flags.single_clamp_current = true;
            }
            
            else if (strcmp(key, "SPEED_FACTOR") == 0) {
                mcfg.speed_factor = atof(value);
                if(mcfg.speed_factor < 0.01f){
                    mcfg.speed_factor = 0.01f;
                }
                flags.speed_factor = true;
            }
            else if (strcmp(key, "MOTION_STAGE_DELAY_MS") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.motion_stage_delay_ms = (int32_t)(parsed > 0 ? parsed : 0);
                flags.motion_stage_delay_ms = true;
            }
            else if (strcmp(key, "EMM42_SAFE_SPEED") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.emm42_safe_speed = (int32_t)(parsed > 1 ? parsed : 1);
                flags.emm42_safe_speed = true;
            }
            else if (strcmp(key, "EMM42_SAFE_ACCEL") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.emm42_safe_accel = (int32_t)(parsed > 1 ? parsed : 1);
                flags.emm42_safe_accel = true;
            }
            else if (strcmp(key, "EMM42_FAST_SPEED") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.emm42_fast_speed = (int32_t)(parsed > 1 ? parsed : 1);
                flags.emm42_fast_speed = true;
            }
            else if (strcmp(key, "EMM42_FAST_ACCEL") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.emm42_fast_accel = (int32_t)(parsed > 1 ? parsed : 1);
                flags.emm42_fast_accel = true;
            }
            else if (strcmp(key, "EMM42_OPEN_OVERLAP_PERCENT") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.emm42_open_overlap_percent = (int32_t)min(100, max(1, (int)parsed));
                flags.emm42_open_overlap_percent = true;
            }
            else if (strcmp(key, "EMM42_CLAMP_OVERLAP_PERCENT") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.emm42_clamp_overlap_percent = (int32_t)min(100, max(1, (int)parsed));
                flags.emm42_clamp_overlap_percent = true;
            }
            else if (strcmp(key, "ARM_SETTLE_POS_ERROR") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.arm_settle_pos_error = (int32_t)(parsed > 1 ? parsed : 1);
                flags.arm_settle_pos_error = true;
            }
            else if (strcmp(key, "ARM_STABLE_DELTA") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.arm_stable_delta = (int32_t)(parsed > 0 ? parsed : 0);
                flags.arm_stable_delta = true;
            }
            else if (strcmp(key, "ARM_NEAR_TARGET_ERROR") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.arm_near_target_error = (int32_t)(parsed > 1 ? parsed : 1);
                flags.arm_near_target_error = true;
            }
            else if (strcmp(key, "ARM_SETTLE_CONFIRM_COUNT") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.arm_settle_confirm_count = (int32_t)(parsed > 1 ? parsed : 1);
                flags.arm_settle_confirm_count = true;
            }
            else if (strcmp(key, "V_TWIST") == 0) {
                twist.v = atof(value) * RPM_TO_SPEED;
                flags.v_twist = true;
            }
            else if (strcmp(key, "A_TWIST") == 0) {
                twist.a = atof(value);
                flags.a_twist = true;
            }
            else if (strcmp(key, "J_TWIST") == 0) {
                twist.j = atof(value);
                flags.j_twist = true;
            } else {
                ESP_LOGW(TAG, "未知配置项 '%s' (行 %d)", key, line_num);
            }
        }
        // 忽略其他的情况，例如完全由空格组成的行
        // else {
        //     ESP_LOGW(TAG, "无效配置行: %s (行 %d)", line, line_num);
        //     error_count++;
        // }
    }
    fclose(file);
    // 检查所有必需的配置项
    #define CHECK_FLAG(flag, name) \
        if (!flag) { \
            ESP_LOGE(TAG, "缺少必需的配置项: %s", name); \
            error_count++; \
        }
    
    CHECK_FLAG(flags.arm4_zero, "ARM4_ZERO");
    CHECK_FLAG(flags.arm2_zero, "ARM2_ZERO");
    CHECK_FLAG(flags.offset_finger1_zero, "OFFSET_FINGER_1_ZERO");
    CHECK_FLAG(flags.offset_finger3_zero, "OFFSET_FINGER_3_ZERO");
    CHECK_FLAG(flags.finger_clamp, "FINGER_CLAMP");
    CHECK_FLAG(flags.finger_init, "FINGER_INIT");
    CHECK_FLAG(flags.single_clamp_current, "SINGLE_CLAMP_CURRENT");
    CHECK_FLAG(flags.max_current, "MAX_CURRENT");
    CHECK_FLAG(flags.speed_factor, "SPEED_FACTOR");
    CHECK_FLAG(flags.motion_stage_delay_ms, "MOTION_STAGE_DELAY_MS");
    CHECK_FLAG(flags.emm42_safe_speed, "EMM42_SAFE_SPEED");
    CHECK_FLAG(flags.emm42_safe_accel, "EMM42_SAFE_ACCEL");
    CHECK_FLAG(flags.clamp_current, "CLAMP_CURRENT");
    CHECK_FLAG(flags.v_twist, "V_TWIST");
    CHECK_FLAG(flags.a_twist, "A_TWIST");
    CHECK_FLAG(flags.j_twist, "J_TWIST");
    CHECK_FLAG(mcfg.table_no_load.arm, "TABLE_NO_LOAD");
    CHECK_FLAG(mcfg.table_flip_90.arm, "TABLE_FLIP_90");
    CHECK_FLAG(mcfg.table_flip_180.arm, "TABLE_FLIP_180");
    CHECK_FLAG(mcfg.table_flip_adjust_90.arm, "TABLE_FLIP_ADJUST_90");
    CHECK_FLAG(mcfg.table_flip_adjust_n90.arm, "TABLE_FLIP_ADJUST_N90");
    CHECK_FLAG(mcfg.table_flip_adjust_180.arm2, "TABLE_FLIP_ADJUST_180");

    #undef CHECK_FLAG

    if (!flags.release_offset_f1) {
        mcfg.release_offset_f1 = mcfg.finger_init;
    }
    if (!flags.release_offset_f3) {
        mcfg.release_offset_f3 = mcfg.finger_init;
    }
    if (!flags.clamp_offset_f1) {
        mcfg.clamp_offset_f1 = mcfg.finger_clamp;
    }
    if (!flags.clamp_offset_f3) {
        mcfg.clamp_offset_f3 = mcfg.finger_clamp;
    }
    if (!flags.prepare_offset_f1) {
        mcfg.prepare_offset_f1 = mcfg.clamp_offset_f1 - GRIPPER_PREPARE_OPEN_COUNTS;
    }
    if (!flags.prepare_offset_f3) {
        mcfg.prepare_offset_f3 = mcfg.clamp_offset_f3 - GRIPPER_PREPARE_OPEN_COUNTS;
    }
    if (!flags.arm_finger_coupling_right_num) {
        mcfg.arm_finger_coupling_right_num = 0;
    }
    if (!flags.arm_finger_coupling_right_den || mcfg.arm_finger_coupling_right_den == 0) {
        mcfg.arm_finger_coupling_right_den = 1;
    }
    if (!flags.arm_finger_coupling_left_num) {
        mcfg.arm_finger_coupling_left_num = 0;
    }
    if (!flags.arm_finger_coupling_left_den || mcfg.arm_finger_coupling_left_den == 0) {
        mcfg.arm_finger_coupling_left_den = 1;
    }
    if (!flags.twist_arm_factor_num) {
        mcfg.twist_arm_factor_num = 1;
    }
    if (!flags.twist_arm_factor_den || mcfg.twist_arm_factor_den == 0) {
        mcfg.twist_arm_factor_den = 1;
    }
    if (!flags.clamp_contact_max_mm || mcfg.clamp_contact_max_mm <= 0) {
        mcfg.clamp_contact_max_mm = (int)lroundf(EMM42_CLAMP_CONTACT_MAX_ERROR_MM);
    }
    if (!flags.clamp_current_min_ma || mcfg.clamp_current_min_ma <= 0) {
        mcfg.clamp_current_min_ma = EMM42_GRIPPER_CLAMP_MIN_CURRENT_MA;
    }
    if (!flags.clamp_current_max_ma || mcfg.clamp_current_max_ma <= 0) {
        mcfg.clamp_current_max_ma = EMM42_GRIPPER_CLAMP_MAX_CURRENT_MA;
    }
    if (!flags.clamp_current_min_f1_ma || mcfg.clamp_current_min_f1_ma <= 0) {
        mcfg.clamp_current_min_f1_ma = EMM42_GRIPPER_CLAMP_MIN_F1_CURRENT_MA;
    }
    if (!flags.clamp_current_min_f3_ma || mcfg.clamp_current_min_f3_ma <= 0) {
        mcfg.clamp_current_min_f3_ma = EMM42_GRIPPER_CLAMP_MIN_F3_CURRENT_MA;
    }
    if (!flags.clamp_current_max_f1_ma || mcfg.clamp_current_max_f1_ma <= 0) {
        mcfg.clamp_current_max_f1_ma = EMM42_GRIPPER_CLAMP_MAX_F1_CURRENT_MA;
    }
    if (!flags.clamp_current_max_f3_ma || mcfg.clamp_current_max_f3_ma <= 0) {
        mcfg.clamp_current_max_f3_ma = EMM42_GRIPPER_CLAMP_MAX_F3_CURRENT_MA;
    }
    if (!flags.stall_current_ma || mcfg.stall_current_ma <= 0) {
        mcfg.stall_current_ma = EMM42_STALL_CURRENT_MA;
    }
    if (!flags.emm42_safe_speed || mcfg.emm42_safe_speed <= 0) {
        mcfg.emm42_safe_speed = EMM42_DEFAULT_SAFE_SPEED;
    }
    if (!flags.emm42_safe_accel || mcfg.emm42_safe_accel <= 0) {
        mcfg.emm42_safe_accel = EMM42_DEFAULT_SAFE_ACCEL;
    }
    if (!flags.emm42_fast_speed || mcfg.emm42_fast_speed <= 0) {
        mcfg.emm42_fast_speed = max(1, mcfg.emm42_safe_speed * EMM42_DEFAULT_FAST_SPEED_FACTOR);
    }
    if (!flags.emm42_fast_accel || mcfg.emm42_fast_accel <= 0) {
        mcfg.emm42_fast_accel = max(1, mcfg.emm42_safe_accel * EMM42_DEFAULT_FAST_ACCEL_FACTOR);
    }
    if (!flags.emm42_open_overlap_percent ||
        mcfg.emm42_open_overlap_percent <= 0 ||
        mcfg.emm42_open_overlap_percent > 100) {
        mcfg.emm42_open_overlap_percent = EMM42_DEFAULT_OPEN_OVERLAP_PERCENT;
    }
    if (!flags.emm42_clamp_overlap_percent ||
        mcfg.emm42_clamp_overlap_percent <= 0 ||
        mcfg.emm42_clamp_overlap_percent > 100) {
        mcfg.emm42_clamp_overlap_percent = EMM42_DEFAULT_CLAMP_OVERLAP_PERCENT;
    }
    if (!flags.arm_settle_pos_error || mcfg.arm_settle_pos_error <= 0) {
        mcfg.arm_settle_pos_error = EMM42_DEFAULT_SETTLE_POS_ERROR;
    }
    if (!flags.arm_stable_delta || mcfg.arm_stable_delta < 0) {
        mcfg.arm_stable_delta = EMM42_DEFAULT_STABLE_DELTA;
    }
    if (!flags.arm_near_target_error || mcfg.arm_near_target_error <= 0) {
        mcfg.arm_near_target_error = EMM42_DEFAULT_NEAR_TARGET_ERROR;
    }
    if (!flags.arm_settle_confirm_count || mcfg.arm_settle_confirm_count <= 0) {
        mcfg.arm_settle_confirm_count = EMM42_DEFAULT_SETTLE_CONFIRM_COUNT;
    }
    
    if (error_count > 0) {
        ESP_LOGE(TAG, "配置文件 %s 有 %d 个错误", path, error_count);
        return -1;
    }

    // 根据参数，计算twist表
    float v = twist.v * mcfg.speed_factor;
    float a = twist.a * powf(mcfg.speed_factor, 2);
    float j = twist.j * powf(mcfg.speed_factor, 3);
    mcfg.twist_direct_speed = (int32_t)max(1, (int)lroundf(v));
    mcfg.twist_direct_accel = (int32_t)max(1, (int)lroundf(a));
    if(calc_twist_table(a, j, v, EMM42_ENCODER_PER_90_DEG, 
        &mcfg.table_twist_90.arm, &mcfg.table_twist_90.len) != 0){
            ESP_LOGI(TAG, "计算90度twist轨迹表失败");
        return -1;
    }
    if(calc_twist_table(a, j, v, EMM42_ENCODER_PER_180_DEG, 
        &mcfg.table_twist_180.arm, &mcfg.table_twist_180.len) != 0){
            ESP_LOGI(TAG, "计算180度twist轨迹表失败");
        return -1;
    }

    
    if(mcfg.speed_factor != 1.0f){
        // 缩放noload表
        if( scale_table_2(&mcfg.table_no_load, mcfg.speed_factor) != 0){
            ESP_LOGE(TAG, "缩放table_no_load失败");
            return -1;
        }
        // 缩放flip表
        if( scale_table_2(&mcfg.table_flip_90, mcfg.speed_factor) != 0){
            ESP_LOGE(TAG, "缩放table_flip_90失败");
            return -1;
        }
        if( scale_table_2(&mcfg.table_flip_180, mcfg.speed_factor) != 0){
            ESP_LOGE(TAG, "缩放table_flip_180失败");
            return -1;
        }
        // 缩放flip+adjust表
        if( scale_table_2(&mcfg.table_flip_adjust_n90, mcfg.speed_factor) != 0){
            ESP_LOGE(TAG, "缩放table_flip_adjust_n90失败");
            return -1;
        }
        if( scale_table_2(&mcfg.table_flip_adjust_90, mcfg.speed_factor) != 0){
            ESP_LOGE(TAG, "缩放table_flip_adjust_90失败");
            return -1;
        }
        if( scale_table_3(&mcfg.table_flip_adjust_180, mcfg.speed_factor) != 0){
            ESP_LOGE(TAG, "缩放table_flip_adjust_180失败");
            return -1;
        }
    }
    
    ESP_LOGI(TAG, "length of table_no_load         = %.1fms", 0.2f * mcfg.table_no_load.len);
    ESP_LOGI(TAG, "length of table_twist_90        = %.1fms", 0.2f * mcfg.table_twist_90.len);
    ESP_LOGI(TAG, "length of table_twist_180       = %.1fms", 0.2f * mcfg.table_twist_180.len);
    ESP_LOGI(TAG, "length of table_flip_90         = %.1fms", 0.2f * mcfg.table_flip_90.len);
    ESP_LOGI(TAG, "length of table_flip_180        = %.1fms", 0.2f * mcfg.table_flip_180.len);
    ESP_LOGI(TAG, "length of table_flip_adjust_n90 = %.1fms", 0.2f * mcfg.table_flip_adjust_n90.len);
    ESP_LOGI(TAG, "length of table_flip_adjust_90  = %.1fms", 0.2f * mcfg.table_flip_adjust_90.len);
    ESP_LOGI(TAG, "length of table_flip_adjust_180 = %.1fms", 0.2f * mcfg.table_flip_adjust_180.len);
    ESP_LOGI(TAG, "arm/finger coupling right=%d/%d left=%d/%d",
             mcfg.arm_finger_coupling_right_num, mcfg.arm_finger_coupling_right_den,
             mcfg.arm_finger_coupling_left_num, mcfg.arm_finger_coupling_left_den);
    ESP_LOGI(TAG, "twist arm factor=%d/%d",
             mcfg.twist_arm_factor_num, mcfg.twist_arm_factor_den);
    ESP_LOGI(TAG, "twist table profile speed=%ld accel=%ld",
             (long)mcfg.twist_direct_speed, (long)mcfg.twist_direct_accel);
    ESP_LOGI(TAG, "emm42 safe speed=%ld accel=%ld",
             (long)emm42_effective_safe_speed(), (long)emm42_effective_safe_accel());
    ESP_LOGI(TAG, "emm42 fast speed=%ld accel=%ld",
             (long)emm42_effective_fast_speed(), (long)emm42_effective_fast_accel());
    ESP_LOGI(TAG, "emm42 open overlap percent=%ld",
             (long)mcfg.emm42_open_overlap_percent);
    ESP_LOGI(TAG, "emm42 clamp overlap percent=%ld",
             (long)mcfg.emm42_clamp_overlap_percent);
    ESP_LOGI(TAG, "emm42 settle pos_error=%ld stable_delta=%ld near_target=%ld confirm=%ld",
             (long)mcfg.arm_settle_pos_error, (long)mcfg.arm_stable_delta,
             (long)mcfg.arm_near_target_error, (long)mcfg.arm_settle_confirm_count);


    return 0;
}

// ----------------------------------- 485通信逻辑 -----------------------------------
// 运动控制结构体
typedef struct {
    bool init;// = true表示已经初始化
    int32_t finger_zero[2]; // [0]: finger1, [1]: finger3
    int32_t arm_zero[2];    // [0]: arm2, [1]: arm4
    int32_t finger_offset[2]; // [0]: finger1, [1]: finger3
    int32_t arm_offset[2];    // [0]: arm2, [1]: arm4
} MotionCtrl;

// 运动控制结构体，存储电机零点和当前位置信息
MotionCtrl mc = {0};

// 当前电机角度，用于web界面显示
int32_t g_angles[4] = {0};
static gripper_debug_params_t g_gripper_params = {0};
static gripper_status_t g_gripper_status = {0};
static atomic_bool g_gripper_stop_requested = ATOMIC_VAR_INIT(false);
static atomic_bool g_emm42_spin_active = ATOMIC_VAR_INIT(false);
static atomic_bool g_current_monitor_active = ATOMIC_VAR_INIT(false);
static SemaphoreHandle_t g_emm42_bus_mutex = NULL;
static bool g_gripper_params_ready = false;
static int32_t g_gripper_home_reference[4] = {0};
static bool g_gripper_home_reference_valid = false;

#if EMM42_TEST_ENABLED
static bool emm42_abort_if_requested(const char *context)
{
    if (!atomic_load(&g_gripper_stop_requested)) {
        return false;
    }
    ESP_LOGW(TAG, "[motion] stop requested during %s; hold all axes",
             context != NULL ? context : "motion");
    emm42_hold_all_axes_current();
    return true;
}
#endif

int32_t *get_g_angle(void){
    return g_angles;
}

// 通信接口配置
#define RS485_TX_BUF_SIZE 129
#define RS485_RX_BUF_SIZE 129
#define RS485_BAUD_RATE   (EMM42_TEST_ENABLED ? EMM42_BAUD_RATE : 1000000)
#define RS485_UART_PORT   2  // UART0默认是调试串口，UART1和UART2可用
#define RS485_READ_TICS   (50 / portTICK_PERIOD_MS)
// Timeout threshold for UART = number of symbols (~10 tics) with unchanged state on receive pin
#define RS485_READ_TOUT   (3) // 3.5T * 8 = 28 ticks, TOUT=3 -> ~24..33 ticks

void init_rs485(void)
{
    const int uart_num = RS485_UART_PORT;
    if (g_emm42_bus_mutex == NULL) {
        g_emm42_bus_mutex = xSemaphoreCreateMutex();
        if (g_emm42_bus_mutex == NULL) {
            ESP_LOGE(TAG, "failed to create EMM42 bus mutex");
        }
    }
    const uart_config_t uart_config = {
        .baud_rate = RS485_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 122,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(uart_num, RS485_TX_BUF_SIZE, RS485_RX_BUF_SIZE, 0, NULL, 0));
    // Configure UART parameters
    ESP_ERROR_CHECK(uart_param_config(uart_num, &uart_config));
    // Set UART pins as per KConfig settings
    ESP_ERROR_CHECK(uart_set_pin(uart_num, RS485_TXD, RS485_RXD, RS485_EN, -1));
    // 启用RX引脚内部上拉电阻（RS485接口芯片发送期间，RX是高阻状态）
    gpio_set_pull_mode(RS485_RXD, GPIO_PULLUP_ONLY);
    // Set RS485 half duplex mode
    ESP_ERROR_CHECK(uart_set_mode(uart_num, UART_MODE_RS485_HALF_DUPLEX));
    // Set read timeout of UART TOUT feature
    ESP_ERROR_CHECK(uart_set_rx_timeout(uart_num, RS485_READ_TOUT));
}

// CRC8计算
#if EMM42_TEST_ENABLED
static int32_t g_emm42_target_pos[4] = {0};
static bool g_emm42_target_valid[4] = {false};
static bool g_emm42_enabled[4] = {false};
static bool g_motion_grip_state_valid = false;
static bool g_motion_side_clamped[2] = {false, false};
static int64_t g_emm42_last_bus_use_us = 0;

static int emm42_read_exact(uint8_t *buffer, size_t expected_len, int timeout_ms)
{
    size_t offset = 0;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;

    while (offset < expected_len && esp_timer_get_time() < deadline) {
        int remain_ms = (int)((deadline - esp_timer_get_time()) / 1000);
        if (remain_ms < 10) {
            remain_ms = 10;
        }
        int n = uart_read_bytes(RS485_UART_PORT,
                                buffer + offset,
                                expected_len - offset,
                                pdMS_TO_TICKS(remain_ms));
        if (n > 0) {
            offset += (size_t)n;
        }
    }

    return offset == expected_len ? 0 : -1;
}

static int emm42_txrx(const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len, int timeout_ms)
{
    if (g_emm42_bus_mutex != NULL) {
        if (xSemaphoreTake(g_emm42_bus_mutex, pdMS_TO_TICKS(timeout_ms + 200)) != pdTRUE) {
            ESP_LOGE(TAG, "Emm42 bus mutex timeout");
            return -1;
        }
    }

    int64_t now = esp_timer_get_time();
    int64_t bus_ready_us = g_emm42_last_bus_use_us + (int64_t)EMM42_BUS_GAP_MS * 1000;
    if (now < bus_ready_us) {
        vTaskDelay(pdMS_TO_TICKS((int)((bus_ready_us - now + 999) / 1000)));
    }

    uart_flush(RS485_UART_PORT);
    int written = uart_write_bytes(RS485_UART_PORT, tx, tx_len);
    if (written != (int)tx_len) {
        ESP_LOGE(TAG, "Emm42 write failed, expect=%d actual=%d", (int)tx_len, written);
        if (g_emm42_bus_mutex != NULL) {
            xSemaphoreGive(g_emm42_bus_mutex);
        }
        return -1;
    }
    uart_wait_tx_done(RS485_UART_PORT, pdMS_TO_TICKS(100));
    if (rx_len == 0) {
        g_emm42_last_bus_use_us = esp_timer_get_time();
        if (g_emm42_bus_mutex != NULL) {
            xSemaphoreGive(g_emm42_bus_mutex);
        }
        return 0;
    }
    int result = emm42_read_exact(rx, rx_len, timeout_ms);
    g_emm42_last_bus_use_us = esp_timer_get_time();
    if (g_emm42_bus_mutex != NULL) {
        xSemaphoreGive(g_emm42_bus_mutex);
    }
    return result;
}

static int emm42_read_status_flag(uint8_t node_id, uint8_t *status_flag)
{
    const uint8_t cmd[3] = {node_id, EMM42_READ_STATUS, EMM42_ACK};
    uint8_t resp[4];
    if (emm42_txrx(cmd, sizeof(cmd), resp, sizeof(resp), EMM42_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "Emm42 node %d read status timeout", node_id);
        return -1;
    }
    if (resp[0] != node_id || resp[1] != EMM42_READ_STATUS || resp[3] != EMM42_ACK) {
        ESP_LOGE(TAG, "Emm42 node %d status response invalid: %02X %02X %02X %02X",
                 node_id, resp[0], resp[1], resp[2], resp[3]);
        return -1;
    }
    *status_flag = resp[2];
    return 0;
}

static int emm42_read_position(uint8_t node_id, int32_t *position)
{
    const uint8_t cmd[3] = {node_id, EMM42_READ_POS, EMM42_ACK};
    uint8_t resp[8];
    if (emm42_txrx(cmd, sizeof(cmd), resp, sizeof(resp), EMM42_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "Emm42 node %d read position timeout", node_id);
        return -1;
    }
    if (resp[0] != node_id || resp[1] != EMM42_READ_POS || resp[7] != EMM42_ACK) {
        ESP_LOGE(TAG, "Emm42 node %d position response invalid", node_id);
        return -1;
    }
    *position = (int32_t)((uint32_t)resp[3] << 24 |
                          (uint32_t)resp[4] << 16 |
                          (uint32_t)resp[5] << 8 |
                          (uint32_t)resp[6]);
    if (resp[2] != 0) {
        *position = -*position;
    }
    return 0;
}

static int emm42_read_position_retry(uint8_t node_id, int32_t *position, int retries)
{
    for (int i = 0; i < retries; i++) {
        if (emm42_read_position(node_id, position) == 0) {
            return 0;
        }
        uart_flush(RS485_UART_PORT);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    ESP_LOGE(TAG, "Emm42 node %d read position failed after %d tries", node_id, retries);
    return -1;
}

static int emm42_read_phase_current(uint8_t node_id, uint16_t *current_ma)
{
    const uint8_t cmd[3] = {node_id, EMM42_READ_PHASE_CURRENT, EMM42_ACK};
    uint8_t resp[5];
    if (emm42_txrx(cmd, sizeof(cmd), resp, sizeof(resp), EMM42_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "Emm42 node %d read phase current timeout", node_id);
        return -1;
    }
    if (resp[0] != node_id || resp[1] != EMM42_READ_PHASE_CURRENT || resp[4] != EMM42_ACK) {
        ESP_LOGE(TAG, "Emm42 node %d phase current response invalid: %02X %02X %02X %02X %02X",
                 node_id, resp[0], resp[1], resp[2], resp[3], resp[4]);
        return -1;
    }
    *current_ma = ((uint16_t)resp[2] << 8) | resp[3];
    return 0;
}

static int gripper_clamp_min_current_for_node(uint8_t node_id)
{
    if (node_id == 1 && g_gripper_params.clamp_current_min_f1_ma > 0) {
        return g_gripper_params.clamp_current_min_f1_ma;
    }
    if (node_id == 3 && g_gripper_params.clamp_current_min_f3_ma > 0) {
        return g_gripper_params.clamp_current_min_f3_ma;
    }
    return g_gripper_params.clamp_current_min_ma > 0 ?
        g_gripper_params.clamp_current_min_ma : EMM42_GRIPPER_CLAMP_MIN_CURRENT_MA;
}

static int gripper_clamp_max_current_for_node(uint8_t node_id)
{
    if (node_id == 1 && g_gripper_params.clamp_current_max_f1_ma > 0) {
        return g_gripper_params.clamp_current_max_f1_ma;
    }
    if (node_id == 3 && g_gripper_params.clamp_current_max_f3_ma > 0) {
        return g_gripper_params.clamp_current_max_f3_ma;
    }
    return g_gripper_params.clamp_current_max_ma > 0 ?
        g_gripper_params.clamp_current_max_ma : EMM42_GRIPPER_CLAMP_MAX_CURRENT_MA;
}

static void emm42_current_monitor_task(void *arg)
{
    int interval_ms = (int)(intptr_t)arg;
    if (interval_ms < 50) {
        interval_ms = 50;
    }

    const int64_t start_us = esp_timer_get_time();
    ESP_LOGW(TAG, "[current] monitor start interval=%dms, gstop to stop", interval_ms);
    while (atomic_load(&g_current_monitor_active)) {
        int current_ma[4] = {-1, -1, -1, -1};
        int32_t pos[4] = {0, 0, 0, 0};
        bool pos_ok[4] = {false, false, false, false};

        for (int node_id = 1; node_id <= 4; node_id++) {
            uint16_t current = 0;
            int32_t node_pos = 0;
            int idx = node_id - 1;
            if (emm42_read_phase_current((uint8_t)node_id, &current) == 0) {
                current_ma[idx] = current;
            }
            if (emm42_read_position_retry((uint8_t)node_id, &node_pos, 2) == 0) {
                pos[idx] = node_pos;
                pos_ok[idx] = true;
            }
        }

        ESP_LOGI(TAG,
                 "[current] t=%lldms f1=%dmA a2=%dmA f3=%dmA a4=%dmA pos=(f1=%s%ld,a2=%s%ld,f3=%s%ld,a4=%s%ld)",
                 (long long)((esp_timer_get_time() - start_us) / 1000),
                 current_ma[0], current_ma[1], current_ma[2], current_ma[3],
                 pos_ok[0] ? "" : "err:", (long)pos[0],
                 pos_ok[1] ? "" : "err:", (long)pos[1],
                 pos_ok[2] ? "" : "err:", (long)pos[2],
                 pos_ok[3] ? "" : "err:", (long)pos[3]);

        vTaskDelay(pdMS_TO_TICKS(interval_ms));
    }
    ESP_LOGW(TAG, "[current] monitor stopped");
    vTaskDelete(NULL);
}

static int emm42_set_enable(uint8_t node_id, bool enable)
{
    if (node_id < 1 || node_id > 4) {
        return -1;
    }
    if (g_emm42_enabled[node_id - 1] == enable) {
        return 0;
    }
    const uint8_t cmd[6] = {
        node_id,
        EMM42_ENABLE,
        0xAB,
        enable ? 0x01 : 0x00,
        0x00,
        EMM42_ACK,
    };
    uint8_t resp[4];
    if (emm42_txrx(cmd, sizeof(cmd), resp, sizeof(resp), EMM42_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "Emm42 node %d %s timeout", node_id, enable ? "enable" : "disable");
        return -1;
    }
    if (resp[0] != node_id || resp[1] != EMM42_ENABLE || resp[2] != 0x02 || resp[3] != EMM42_ACK) {
        ESP_LOGE(TAG, "Emm42 node %d %s response invalid", node_id, enable ? "enable" : "disable");
        return -1;
    }
    g_emm42_enabled[node_id - 1] = enable;
    ESP_LOGI(TAG, "Emm42 node %d %s ok.", node_id, enable ? "enable" : "disable");
    return 0;
}

static int emm42_set_enable_retry(uint8_t node_id, bool enable, int retries)
{
    for (int i = 0; i < retries; i++) {
        if (emm42_set_enable(node_id, enable) == 0) {
            return 0;
        }
        uart_flush(RS485_UART_PORT);
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    ESP_LOGE(TAG, "Emm42 node %d %s failed after %d tries",
             node_id, enable ? "enable" : "disable", retries);
    return -1;
}

static int emm42_move_relative(uint8_t node_id, bool cw, int32_t speed,
                               int32_t accel, uint32_t pulses, bool sync)
{
    uint16_t speed_u16 = (uint16_t)min(65535, max(1, speed));
    uint8_t accel_u8 = (uint8_t)min(255, max(1, accel));
    uint8_t cmd[13] = {
        node_id,
        EMM42_MOVE_REL,
        cw ? 0x00 : 0x01,
        (uint8_t)(speed_u16 >> 8),
        (uint8_t)(speed_u16 & 0xFF),
        accel_u8,
        (uint8_t)((pulses >> 24) & 0xFF),
        (uint8_t)((pulses >> 16) & 0xFF),
        (uint8_t)((pulses >> 8) & 0xFF),
        (uint8_t)(pulses & 0xFF),
        0x02,
        sync ? 0x01 : 0x00,
        EMM42_ACK,
    };
    uint8_t resp[4];
    if (emm42_txrx(cmd, sizeof(cmd), resp, sizeof(resp), EMM42_MOVE_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "Emm42 node %d move command timeout", node_id);
        return -1;
    }
    if (resp[0] != node_id || resp[1] != EMM42_MOVE_REL || resp[2] != 0x02 || resp[3] != EMM42_ACK) {
        ESP_LOGE(TAG, "Emm42 node %d move ack invalid: %02X %02X %02X %02X",
                 node_id, resp[0], resp[1], resp[2], resp[3]);
        return -1;
    }
    return 0;
}

static int emm42_wait_idle(uint8_t node_id, int timeout_ms)
{
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (esp_timer_get_time() < deadline) {
        if (emm42_abort_if_requested("wait idle")) {
            return -1;
        }
        uint8_t status = 0;
        if (emm42_read_status_flag(node_id, &status) != 0) {
            return -1;
        }
        if ((status & 0x02) != 0) {
            return 0;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    ESP_LOGE(TAG, "Emm42 node %d wait idle timeout", node_id);
    return -1;
}

static int emm42_wait_motion_settle(uint8_t node_id, int32_t target_pos, int timeout_ms, int32_t *final_pos)
{
    const int32_t settle_pos_error = mcfg.arm_settle_pos_error;
    const int32_t settle_delta = mcfg.arm_stable_delta;
    const int32_t stall_pos_error = emm42_near_target_error_for_node(node_id);
    const int settle_confirm_count = (int)mcfg.arm_settle_confirm_count;
    const int64_t stall_grace_us = EMM42_STALL_GRACE_US;

    int64_t start_us = esp_timer_get_time();
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    int stable_count = 0;
    int32_t last_pos = 0;
    bool have_last = false;

    while (esp_timer_get_time() < deadline) {
        if (emm42_abort_if_requested("motion settle")) {
            return -1;
        }
        uint8_t status = 0;
        int32_t pos = 0;
        if (emm42_read_status_flag(node_id, &status) != 0 ||
            emm42_read_position_retry(node_id, &pos, 3) != 0) {
            return -1;
        }
        if (final_pos != NULL) {
            *final_pos = pos;
        }

        int32_t target_error_now = abs(target_pos - pos);
        if (target_error_now <= settle_pos_error) {
            return 0;
        }

        if (have_last && abs(pos - last_pos) <= settle_delta) {
            stable_count++;
            if (stable_count >= settle_confirm_count) {
                int32_t target_error = abs(target_pos - pos);
                uint16_t phase_current_ma = 0;
                bool have_current = emm42_read_phase_current(node_id, &phase_current_ma) == 0;
                int stall_current_ma = g_gripper_params.stall_current_ma > 0 ?
                    g_gripper_params.stall_current_ma : EMM42_STALL_CURRENT_MA;
                ESP_LOGW(TAG,
                         "Emm42 node %d motion stable without idle: pos=%ld target=%ld err=%ld delta=%ld stable=%d current=%umA",
                         node_id, (long)pos, (long)target_pos, (long)target_error,
                         (long)(pos - last_pos), stable_count,
                         have_current ? (unsigned)phase_current_ma : 0U);
                if (target_error <= stall_pos_error) {
                    return 0;
                }
                if ((status & 0x02) != 0) {
                    if (target_error <= EMM42_FINAL_CORRECT_MAX_ERROR) {
                        ESP_LOGW(TAG,
                                 "Emm42 node %d idle target correction: pos=%ld target=%ld err=%ld limit=%ld",
                                 node_id, (long)pos, (long)target_pos, (long)target_error,
                                 (long)stall_pos_error);
                        if (emm42_load_target_move_with_profile((uint8_t)node_id, target_pos,
                                                                EMM42_FINAL_CORRECT_SPEED,
                                                                EMM42_FINAL_CORRECT_ACCEL) != 0 ||
                            emm42_sync_start() != 0) {
                            return -1;
                        }
                        stable_count = 0;
                        have_last = false;
                        vTaskDelay(pdMS_TO_TICKS(EMM42_STALL_POLL_MS));
                        continue;
                    }
                    ESP_LOGE(TAG,
                             "Emm42 node %d idle but target error too large: pos=%ld target=%ld err=%ld limit=%ld",
                             node_id, (long)pos, (long)target_pos, (long)target_error,
                             (long)stall_pos_error);
                    return -1;
                }
                if (have_current && phase_current_ma >= stall_current_ma) {
                    ESP_LOGE(TAG,
                             "Emm42 node %d current stall: pos=%ld target=%ld err=%ld current=%umA threshold=%dmA",
                             node_id, (long)pos, (long)target_pos, (long)target_error,
                             (unsigned)phase_current_ma, stall_current_ma);
                    return -1;
                }
                if (!have_current && esp_timer_get_time() - start_us >= stall_grace_us) {
                    ESP_LOGE(TAG,
                             "Emm42 node %d early stall without current data: pos=%ld target=%ld err=%ld stable=%d",
                             node_id, (long)pos, (long)target_pos, (long)target_error,
                             stable_count);
                    return -1;
                }
            }
        } else {
            stable_count = 0;
        }

        last_pos = pos;
        have_last = true;
        vTaskDelay(pdMS_TO_TICKS(EMM42_STALL_POLL_MS));
    }

    ESP_LOGE(TAG, "Emm42 node %d wait motion settle timeout: target=%ld last=%ld",
             node_id, (long)target_pos, (long)last_pos);
    if (final_pos != NULL && have_last) {
        *final_pos = last_pos;
    }
    return -1;
}

static int emm42_wait_gripper_clamp_settle(uint8_t node_id, int32_t target_pos,
                                           int timeout_ms, int32_t *final_pos,
                                           bool *contact_detected,
                                           uint16_t *final_current_ma)
{
    const int32_t settle_pos_error = mcfg.arm_settle_pos_error;
    const int32_t settle_delta = mcfg.arm_stable_delta;
    const int settle_confirm_count = (int)mcfg.arm_settle_confirm_count;

    int64_t start_us = esp_timer_get_time();
    int64_t deadline = start_us + (int64_t)timeout_ms * 1000;
    int stable_count = 0;
    int32_t last_pos = 0;
    bool have_last = false;

    if (contact_detected != NULL) {
        *contact_detected = false;
    }
    if (final_current_ma != NULL) {
        *final_current_ma = 0;
    }

    while (esp_timer_get_time() < deadline) {
        if (emm42_abort_if_requested("gripper clamp settle")) {
            return -1;
        }
        uint8_t status = 0;
        int32_t pos = 0;
        uint16_t phase_current_ma = 0;
        bool have_current = false;
        if (emm42_read_status_flag(node_id, &status) != 0 ||
            emm42_read_position_retry(node_id, &pos, 3) != 0) {
            return -1;
        }
        have_current = emm42_read_phase_current(node_id, &phase_current_ma) == 0;
        if (have_current && final_current_ma != NULL) {
            *final_current_ma = phase_current_ma;
        }
        if (final_pos != NULL) {
            *final_pos = pos;
        }

        int32_t target_error = abs(target_pos - pos);
        if ((status & 0x02) != 0 || target_error <= settle_pos_error) {
            return 0;
        }

        if (have_last && abs(pos - last_pos) <= settle_delta) {
            stable_count++;
            int clamp_min_current_ma = gripper_clamp_min_current_for_node(node_id);
            int clamp_max_current_ma = gripper_clamp_max_current_for_node(node_id);
            if (have_current &&
                phase_current_ma >= clamp_max_current_ma &&
                esp_timer_get_time() - start_us >= EMM42_CLAMP_CONTACT_GRACE_US) {
                ESP_LOGE(TAG,
                         "[gripper] clamp current too high node=%d current=%umA max=%dmA pos=%ld target=%ld err=%ld",
                         node_id, (unsigned)phase_current_ma, clamp_max_current_ma,
                         (long)pos, (long)target_pos, (long)target_error);
                return -2;
            }
            if (stable_count >= settle_confirm_count &&
                esp_timer_get_time() - start_us >= EMM42_CLAMP_CONTACT_GRACE_US &&
                have_current &&
                phase_current_ma >= clamp_min_current_ma) {
                if (contact_detected != NULL) {
                    *contact_detected = true;
                }
                ESP_LOGW(TAG,
                         "[gripper] clamp contact current node=%d pos=%ld target=%ld err=%ld stable=%d current=%umA",
                         node_id, (long)pos, (long)target_pos, (long)target_error,
                         stable_count, (unsigned)phase_current_ma);
                return 0;
            }
        } else {
            stable_count = 0;
        }

        last_pos = pos;
        have_last = true;
        vTaskDelay(pdMS_TO_TICKS(EMM42_STALL_POLL_MS));
    }

    ESP_LOGE(TAG, "Emm42 node %d clamp wait timeout: target=%ld last=%ld",
             node_id, (long)target_pos, (long)last_pos);
    if (final_pos != NULL && have_last) {
        *final_pos = last_pos;
    }
    return -1;
}

static int emm42_wait_gripper_clamp_overlap(uint8_t node_id, int32_t start_pos,
                                            int32_t target_pos, int timeout_ms,
                                            int32_t *final_pos,
                                            uint16_t *final_current_ma)
{
    if (mcfg.emm42_clamp_overlap_percent >= 100) {
        return emm42_wait_gripper_clamp_settle(node_id, target_pos, timeout_ms,
                                               final_pos, NULL, final_current_ma);
    }

    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    int clamp_max_current_ma = gripper_clamp_max_current_for_node(node_id);
    int32_t last_pos = start_pos;
    while (esp_timer_get_time() < deadline) {
        if (emm42_abort_if_requested("gripper clamp overlap")) {
            return -1;
        }
        uint8_t status = 0;
        int32_t pos = 0;
        uint16_t phase_current_ma = 0;
        bool have_current = false;
        if (emm42_read_status_flag(node_id, &status) != 0 ||
            emm42_read_position_retry(node_id, &pos, 3) != 0) {
            return -1;
        }
        have_current = emm42_read_phase_current(node_id, &phase_current_ma) == 0;
        if (final_current_ma != NULL && have_current) {
            *final_current_ma = phase_current_ma;
        }
        if (final_pos != NULL) {
            *final_pos = pos;
        }
        last_pos = pos;

        if (have_current && phase_current_ma >= clamp_max_current_ma) {
            ESP_LOGE(TAG,
                     "[motion] clamp overlap current too high node=%d current=%umA max=%dmA pos=%ld target=%ld",
                     node_id, (unsigned)phase_current_ma, clamp_max_current_ma,
                     (long)pos, (long)target_pos);
            return -2;
        }

        if (emm42_reached_clamp_overlap(start_pos, target_pos, pos)) {
            ESP_LOGW(TAG,
                     "[motion] clamp overlap reached node=%d start=%ld pos=%ld target=%ld percent=%ld current=%umA",
                     node_id, (long)start_pos, (long)pos, (long)target_pos,
                     (long)mcfg.emm42_clamp_overlap_percent,
                     have_current ? (unsigned)phase_current_ma : 0U);
            return 0;
        }

        if ((status & 0x02) != 0 && abs(target_pos - pos) <= mcfg.arm_settle_pos_error) {
            return 0;
        }
        vTaskDelay(pdMS_TO_TICKS(EMM42_STALL_POLL_MS));
    }

    if (final_pos != NULL) {
        *final_pos = last_pos;
    }
    ESP_LOGE(TAG, "Emm42 node %d clamp overlap timeout: target=%ld last=%ld",
             node_id, (long)target_pos, (long)last_pos);
    return -1;
}

static int emm42_wait_motion_targets_mask(const int32_t target_pos[4], int timeout_ms,
                                          int32_t final_pos[4], uint8_t wait_mask)
{
    const int32_t settle_pos_error = mcfg.arm_settle_pos_error;
    const int32_t settle_delta = mcfg.arm_stable_delta;
    const int settle_confirm_count = (int)mcfg.arm_settle_confirm_count;
    const int64_t stall_grace_us = EMM42_STALL_GRACE_US;

    int64_t start_us = esp_timer_get_time();
    int64_t deadline = start_us + (int64_t)timeout_ms * 1000;
    int stable_count[4] = {0};
    int32_t last_pos[4] = {0};
    bool have_last[4] = {false};
    bool done[4] = {false};
    for (int idx = 0; idx < 4; idx++) {
        if ((wait_mask & (1u << idx)) == 0) {
            done[idx] = true;
            final_pos[idx] = target_pos[idx];
            g_angles[idx] = target_pos[idx];
        }
    }

    while (esp_timer_get_time() < deadline) {
        if (emm42_abort_if_requested("motion target wait")) {
            return -1;
        }
        bool all_done = true;
        for (int node_id = 1; node_id <= 4; node_id++) {
            int idx = node_id - 1;
            if (done[idx]) {
                continue;
            }

            uint8_t status = 0;
            int32_t pos = 0;
            if (emm42_read_status_flag((uint8_t)node_id, &status) != 0 ||
                emm42_read_position_retry((uint8_t)node_id, &pos, 3) != 0) {
                return -1;
            }
            final_pos[idx] = pos;
            g_angles[idx] = pos;

            int32_t target_error = abs(target_pos[idx] - pos);
            if (target_error <= settle_pos_error) {
                done[idx] = true;
                continue;
            }

            all_done = false;
            if (have_last[idx] && abs(pos - last_pos[idx]) <= settle_delta) {
                stable_count[idx]++;
                if (stable_count[idx] >= settle_confirm_count) {
                    int32_t stall_pos_error = emm42_near_target_error_for_node(node_id);
                    uint16_t phase_current_ma = 0;
                    bool have_current = emm42_read_phase_current((uint8_t)node_id, &phase_current_ma) == 0;
                    int stall_current_ma = g_gripper_params.stall_current_ma > 0 ?
                        g_gripper_params.stall_current_ma : EMM42_STALL_CURRENT_MA;
                    ESP_LOGW(TAG,
                             "Emm42 node %d motion stable without idle: pos=%ld target=%ld err=%ld delta=%ld stable=%d current=%umA",
                             node_id, (long)pos, (long)target_pos[idx], (long)target_error,
                             (long)(pos - last_pos[idx]), stable_count[idx],
                             have_current ? (unsigned)phase_current_ma : 0U);
                    if (target_error <= stall_pos_error) {
                        done[idx] = true;
                    } else if ((status & 0x02) != 0) {
                        if (target_error <= EMM42_FINAL_CORRECT_MAX_ERROR) {
                            ESP_LOGW(TAG,
                                     "Emm42 node %d idle target correction: pos=%ld target=%ld err=%ld limit=%ld",
                                     node_id, (long)pos, (long)target_pos[idx],
                                     (long)target_error, (long)stall_pos_error);
                            if (emm42_load_target_move_with_profile((uint8_t)node_id, target_pos[idx],
                                                                    EMM42_FINAL_CORRECT_SPEED,
                                                                    EMM42_FINAL_CORRECT_ACCEL) != 0 ||
                                emm42_sync_start() != 0) {
                                return -1;
                            }
                            stable_count[idx] = 0;
                            have_last[idx] = false;
                            continue;
                        }
                        ESP_LOGE(TAG,
                                 "Emm42 node %d idle but target error too large: pos=%ld target=%ld err=%ld limit=%ld",
                                 node_id, (long)pos, (long)target_pos[idx],
                                 (long)target_error, (long)stall_pos_error);
                        return -1;
                    } else if (have_current && phase_current_ma >= stall_current_ma) {
                        ESP_LOGE(TAG,
                                 "Emm42 node %d current stall: pos=%ld target=%ld err=%ld current=%umA threshold=%dmA",
                                 node_id, (long)pos, (long)target_pos[idx],
                                 (long)target_error, (unsigned)phase_current_ma, stall_current_ma);
                        return -1;
                    } else if (!have_current && esp_timer_get_time() - start_us >= stall_grace_us) {
                        ESP_LOGE(TAG,
                                 "Emm42 node %d early stall without current data: pos=%ld target=%ld err=%ld stable=%d",
                                 node_id, (long)pos, (long)target_pos[idx],
                                 (long)target_error, stable_count[idx]);
                        return -1;
                    }
                }
            } else {
                stable_count[idx] = 0;
            }

            last_pos[idx] = pos;
            have_last[idx] = true;
        }

        if (all_done || (done[0] && done[1] && done[2] && done[3])) {
            return 0;
        }
        vTaskDelay(pdMS_TO_TICKS(EMM42_STALL_POLL_MS));
    }

    ESP_LOGE(TAG,
             "Emm42 wait motion targets timeout: target=(%ld,%ld,%ld,%ld) last=(%ld,%ld,%ld,%ld)",
             (long)target_pos[0], (long)target_pos[1], (long)target_pos[2], (long)target_pos[3],
             (long)final_pos[0], (long)final_pos[1], (long)final_pos[2], (long)final_pos[3]);
    return -1;
}

static int emm42_wait_motion_targets_open_overlap(const int32_t target_pos[4],
                                                  const int32_t start_pos[4],
                                                  int timeout_ms, int32_t final_pos[4],
                                                  uint8_t wait_mask, uint8_t open_overlap_mask)
{
    const int32_t settle_pos_error = mcfg.arm_settle_pos_error;
    const int32_t settle_delta = mcfg.arm_stable_delta;
    const int settle_confirm_count = (int)mcfg.arm_settle_confirm_count;
    const int64_t stall_grace_us = EMM42_STALL_GRACE_US;

    int64_t start_us = esp_timer_get_time();
    int64_t deadline = start_us + (int64_t)timeout_ms * 1000;
    int stable_count[4] = {0};
    int32_t last_pos[4] = {0};
    bool have_last[4] = {false};
    bool done[4] = {false};
    for (int idx = 0; idx < 4; idx++) {
        if ((wait_mask & (1u << idx)) == 0) {
            done[idx] = true;
            final_pos[idx] = target_pos[idx];
            g_angles[idx] = target_pos[idx];
        }
    }

    while (esp_timer_get_time() < deadline) {
        if (emm42_abort_if_requested("motion overlap wait")) {
            return -1;
        }
        bool all_done = true;
        for (int node_id = 1; node_id <= 4; node_id++) {
            int idx = node_id - 1;
            if (done[idx]) {
                continue;
            }

            uint8_t status = 0;
            int32_t pos = 0;
            if (emm42_read_status_flag((uint8_t)node_id, &status) != 0 ||
                emm42_read_position_retry((uint8_t)node_id, &pos, 3) != 0) {
                return -1;
            }
            final_pos[idx] = pos;
            g_angles[idx] = pos;

            int32_t target_error = abs(target_pos[idx] - pos);
            if ((open_overlap_mask & (1u << idx)) != 0 &&
                emm42_reached_open_overlap(start_pos[idx], target_pos[idx], pos)) {
                final_pos[idx] = target_pos[idx];
                g_angles[idx] = pos;
                done[idx] = true;
                ESP_LOGW(TAG,
                         "Emm42 node %d open overlap reached: start=%ld pos=%ld target=%ld percent=%ld",
                         node_id, (long)start_pos[idx], (long)pos, (long)target_pos[idx],
                         (long)mcfg.emm42_open_overlap_percent);
                continue;
            }
            if (target_error <= settle_pos_error) {
                done[idx] = true;
                continue;
            }

            all_done = false;
            if (have_last[idx] && abs(pos - last_pos[idx]) <= settle_delta) {
                stable_count[idx]++;
                if (stable_count[idx] >= settle_confirm_count) {
                    int32_t stall_pos_error = emm42_near_target_error_for_node(node_id);
                    uint16_t phase_current_ma = 0;
                    bool have_current = emm42_read_phase_current((uint8_t)node_id, &phase_current_ma) == 0;
                    int stall_current_ma = g_gripper_params.stall_current_ma > 0 ?
                        g_gripper_params.stall_current_ma : EMM42_STALL_CURRENT_MA;
                    ESP_LOGW(TAG,
                             "Emm42 node %d motion stable without idle: pos=%ld target=%ld err=%ld delta=%ld stable=%d current=%umA",
                             node_id, (long)pos, (long)target_pos[idx], (long)target_error,
                             (long)(pos - last_pos[idx]), stable_count[idx],
                             have_current ? (unsigned)phase_current_ma : 0U);
                    if (target_error <= stall_pos_error) {
                        done[idx] = true;
                    } else if ((status & 0x02) != 0) {
                        if (target_error <= EMM42_FINAL_CORRECT_MAX_ERROR) {
                            ESP_LOGW(TAG,
                                     "Emm42 node %d idle target correction: pos=%ld target=%ld err=%ld limit=%ld",
                                     node_id, (long)pos, (long)target_pos[idx],
                                     (long)target_error, (long)stall_pos_error);
                            if (emm42_load_target_move_with_profile((uint8_t)node_id, target_pos[idx],
                                                                    EMM42_FINAL_CORRECT_SPEED,
                                                                    EMM42_FINAL_CORRECT_ACCEL) != 0 ||
                                emm42_sync_start() != 0) {
                                return -1;
                            }
                            stable_count[idx] = 0;
                            have_last[idx] = false;
                            continue;
                        }
                        ESP_LOGE(TAG,
                                 "Emm42 node %d idle but target error too large: pos=%ld target=%ld err=%ld limit=%ld",
                                 node_id, (long)pos, (long)target_pos[idx],
                                 (long)target_error, (long)stall_pos_error);
                        return -1;
                    } else if (have_current && phase_current_ma >= stall_current_ma) {
                        ESP_LOGE(TAG,
                                 "Emm42 node %d current stall: pos=%ld target=%ld err=%ld current=%umA threshold=%dmA",
                                 node_id, (long)pos, (long)target_pos[idx],
                                 (long)target_error, (unsigned)phase_current_ma, stall_current_ma);
                        return -1;
                    } else if (!have_current && esp_timer_get_time() - start_us >= stall_grace_us) {
                        ESP_LOGE(TAG,
                                 "Emm42 node %d early stall without current data: pos=%ld target=%ld err=%ld stable=%d",
                                 node_id, (long)pos, (long)target_pos[idx],
                                 (long)target_error, stable_count[idx]);
                        return -1;
                    }
                }
            } else {
                stable_count[idx] = 0;
            }

            last_pos[idx] = pos;
            have_last[idx] = true;
        }

        if (all_done || (done[0] && done[1] && done[2] && done[3])) {
            return 0;
        }
        vTaskDelay(pdMS_TO_TICKS(EMM42_STALL_POLL_MS));
    }

    ESP_LOGE(TAG,
             "Emm42 wait motion open-overlap timeout: target=(%ld,%ld,%ld,%ld) last=(%ld,%ld,%ld,%ld)",
             (long)target_pos[0], (long)target_pos[1], (long)target_pos[2], (long)target_pos[3],
             (long)final_pos[0], (long)final_pos[1], (long)final_pos[2], (long)final_pos[3]);
    return -1;
}

static int emm42_sync_start(void)
{
    const uint8_t cmd[4] = {0x00, EMM42_SYNC, 0x66, EMM42_ACK};
    if (emm42_txrx(cmd, sizeof(cmd), NULL, 0, EMM42_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "Emm42 sync trigger write failed");
        return -1;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    uart_flush(RS485_UART_PORT);
    return 0;
}

static uint32_t emm42_encoder_delta_to_cmd_pulses(int32_t delta)
{
    uint32_t pulses = (uint32_t)lroundf(fabsf((float)delta) / EMM42_ENCODER_PER_CMD_PULSE);
    return pulses == 0 ? 1 : pulses;
}

static int emm42_load_target_move_with_profile(uint8_t node_id, int32_t target_pos,
                                               int32_t speed, int32_t accel)
{
    int32_t current_pos = 0;
    if (emm42_read_position_retry(node_id, &current_pos, 5) != 0) {
        ESP_LOGE(TAG, "Emm42 node %d target move failed: current position unreadable", node_id);
        return -1;
    }

    int32_t delta = target_pos - current_pos;
    if (abs(delta) <= 2) {
        g_emm42_target_pos[node_id - 1] = target_pos;
        g_emm42_target_valid[node_id - 1] = true;
        return 0;
    }

    uint32_t pulses = emm42_encoder_delta_to_cmd_pulses(delta);
    for (int attempt = 1; attempt <= 3; attempt++) {
        if (emm42_move_relative(node_id, delta > 0, speed, accel, pulses, true) == 0) {
            g_emm42_target_pos[node_id - 1] = target_pos;
            g_emm42_target_valid[node_id - 1] = true;
            return 0;
        }
        ESP_LOGW(TAG,
                 "Emm42 node %d target move retry %d/3 failed: current=%ld target=%ld delta=%ld pulses=%lu",
                 node_id, attempt, (long)current_pos, (long)target_pos, (long)delta,
                 (unsigned long)pulses);
        uart_flush(RS485_UART_PORT);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    ESP_LOGE(TAG, "Emm42 node %d target move failed after retries: current=%ld target=%ld delta=%ld",
             node_id, (long)current_pos, (long)target_pos, (long)delta);
    return -1;
}

static int emm42_load_target_move(uint8_t node_id, int32_t target_pos)
{
    return emm42_load_target_move_with_profile(node_id, target_pos,
                                               emm42_effective_safe_speed(),
                                               emm42_effective_safe_accel());
}

static int emm42_load_target_move_fast(uint8_t node_id, int32_t target_pos)
{
    return emm42_load_target_move_with_profile(node_id, target_pos,
                                               emm42_effective_fast_speed(),
                                               emm42_effective_fast_accel());
}

static int emm42_hold_current_position(uint8_t node_id, int32_t *held_pos)
{
    int32_t current_pos = 0;
    if (emm42_read_position_retry(node_id, &current_pos, 5) != 0) {
        ESP_LOGE(TAG, "Emm42 node %d hold failed: position unreadable", node_id);
        return -1;
    }
    if (emm42_load_target_move(node_id, current_pos) != 0) {
        ESP_LOGE(TAG, "Emm42 node %d hold failed: target freeze rejected", node_id);
        return -1;
    }
    g_angles[node_id - 1] = current_pos;
    if (held_pos != NULL) {
        *held_pos = current_pos;
    }
    return 0;
}

static int emm42_relieve_stall_load(const int32_t target_pos[4], int32_t relieved_pos[4])
{
    int32_t current_pos[4] = {0};
    int32_t relief_target[4] = {0};
    bool ok = true;

    for (int node_id = 1; node_id <= 4; node_id++) {
        int idx = node_id - 1;
        if (emm42_read_position_retry((uint8_t)node_id, &current_pos[idx], 5) != 0) {
            ok = false;
            relief_target[idx] = 0;
            continue;
        }

        int32_t error = target_pos[idx] - current_pos[idx];
        if (abs(error) > mcfg.arm_near_target_error) {
            int32_t away = (error > 0) ? -EMM42_STALL_RELIEF_COUNTS : EMM42_STALL_RELIEF_COUNTS;
            relief_target[idx] = current_pos[idx] + away;
        } else {
            relief_target[idx] = current_pos[idx];
        }
    }

    for (int node_id = 1; node_id <= 4; node_id++) {
        int idx = node_id - 1;
        if (emm42_set_enable_retry((uint8_t)node_id, true, 3) != 0 ||
            emm42_load_target_move((uint8_t)node_id, relief_target[idx]) != 0) {
            ok = false;
        }
    }

    if (emm42_sync_start() == 0) {
        vTaskDelay(pdMS_TO_TICKS(EMM42_STALL_RELIEF_WAIT_MS));
    } else {
        ok = false;
    }

    for (int node_id = 1; node_id <= 4; node_id++) {
        int idx = node_id - 1;
        if (emm42_hold_current_position((uint8_t)node_id, &relieved_pos[idx]) != 0) {
            relieved_pos[idx] = current_pos[idx];
            ok = false;
        }
    }

    ESP_LOGW(TAG,
             "[motion] Emm42 stall relief target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld) relieved=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
             (long)relief_target[0], (long)relief_target[1],
             (long)relief_target[2], (long)relief_target[3],
             (long)relieved_pos[0], (long)relieved_pos[1],
             (long)relieved_pos[2], (long)relieved_pos[3]);

    if (ok) {
        mc.finger_offset[RIGHT] = relieved_pos[0] - mc.finger_zero[RIGHT];
        mc.arm_offset[RIGHT]    = relieved_pos[1] - mc.arm_zero[RIGHT];
        mc.finger_offset[LEFT]  = relieved_pos[2] - mc.finger_zero[LEFT];
        mc.arm_offset[LEFT]     = relieved_pos[3] - mc.arm_zero[LEFT];
    }
    return ok ? 0 : -1;
}

int emm42_test_id_scan(void)
{
    ESP_LOGW(TAG, "========== EMM42 STEP 01 ID SCAN START ==========");
    ESP_LOGW(TAG, "Expected wiring: RS485 A/B connected, common GND recommended, node ids=1,2,3,4.");
    ESP_LOGW(TAG, "This step only reads status and position. Motors are not enabled.");

    int online = 0;
    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        uint8_t status = 0;
        int32_t position = 0;
        if (emm42_read_status_flag(node_id, &status) == 0 &&
            emm42_read_position(node_id, &position) == 0) {
            online++;
            g_angles[node_id - 1] = position;
            ESP_LOGI(TAG, "Emm42 node %d online: status=0x%02X pos=%ld",
                     node_id, status, (long)position);
        } else {
            ESP_LOGW(TAG, "Emm42 node %d offline or unreadable.", node_id);
        }
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    ESP_LOGW(TAG, "Emm42 step 01 scan result: %d/4 nodes online.", online);
    if (online == 4) {
        ESP_LOGW(TAG, "========== EMM42 STEP 01 ID SCAN PASS ==========");
        return 0;
    }
    ESP_LOGE(TAG, "========== EMM42 STEP 01 ID SCAN FAIL ==========");
    return -1;
}

int emm42_test_comm_health(void)
{
    ESP_LOGW(TAG, "========== EMM42 STEP 02 COMM HEALTH START ==========");
    ESP_LOGW(TAG, "This step reads status and position for nodes 1..4 for 100 rounds.");

    const int rounds = 100;
    for (int round = 0; round < rounds; round++) {
        for (uint8_t node_id = 1; node_id <= 4; node_id++) {
            uint8_t status = 0;
            int32_t position = 0;
            if (emm42_read_status_flag(node_id, &status) != 0 ||
                emm42_read_position(node_id, &position) != 0) {
                ESP_LOGE(TAG, "Emm42 comm health failed: round=%d node=%d", round, node_id);
                ESP_LOGE(TAG, "========== EMM42 STEP 02 COMM HEALTH FAIL ==========");
                return -1;
            }
            g_angles[node_id - 1] = position;
            if (round == 0 || round == rounds - 1 || round % 10 == 0) {
                ESP_LOGI(TAG, "Emm42 health round=%d node=%d status=0x%02X pos=%ld",
                         round, node_id, status, (long)position);
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }

    ESP_LOGW(TAG, "========== EMM42 STEP 02 COMM HEALTH PASS ==========");
    return 0;
}

int emm42_test_enable_disable(void)
{
    ESP_LOGW(TAG, "========== EMM42 STEP 03 ENABLE DISABLE START ==========");
    ESP_LOGW(TAG, "This step enables and disables nodes 1..4. No movement command is sent.");

    if (emm42_test_comm_health() != 0) {
        ESP_LOGE(TAG, "Emm42 enable test stopped because communication health failed.");
        return -1;
    }

    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        if (emm42_set_enable_retry(node_id, true, 3) != 0) {
            ESP_LOGE(TAG, "========== EMM42 STEP 03 ENABLE DISABLE FAIL ==========");
            return -1;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    vTaskDelay(pdMS_TO_TICKS(500));
    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        if (emm42_set_enable_retry(node_id, false, 3) != 0) {
            ESP_LOGE(TAG, "========== EMM42 STEP 03 ENABLE DISABLE FAIL ==========");
            return -1;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    ESP_LOGW(TAG, "========== EMM42 STEP 03 ENABLE DISABLE PASS ==========");
    return 0;
}

int emm42_test_single_axis_jog(int node_id, bool cw)
{
    if (node_id < 1 || node_id > 4) {
        ESP_LOGE(TAG, "Emm42 jog invalid node id=%d", node_id);
        return -1;
    }

    ESP_LOGW(TAG, "========== EMM42 STEP 04 SINGLE AXIS JOG START ==========");
    ESP_LOGW(TAG, "Node=%d dir=%s pulses=%d speed=%ld accel=%ld",
             node_id, cw ? "CW" : "CCW", EMM42_SINGLE_JOG_PULSES,
             (long)emm42_effective_safe_speed(), (long)emm42_effective_safe_accel());

    int32_t before = 0;
    int32_t after = 0;
    if (emm42_read_position((uint8_t)node_id, &before) != 0) {
        return -1;
    }
    if (!g_emm42_enabled[node_id - 1]) {
        if (emm42_set_enable_retry((uint8_t)node_id, true, 3) != 0) {
            return -1;
        }
    }
    vTaskDelay(pdMS_TO_TICKS(150));
    bool move_ack_ok = emm42_move_relative((uint8_t)node_id, cw, emm42_effective_safe_speed(),
                                           emm42_effective_safe_accel(), EMM42_SINGLE_JOG_PULSES,
                                           false) == 0;
    if (!move_ack_ok) {
        ESP_LOGW(TAG, "Emm42 node %d move ack missing, verifying by position readback", node_id);
    }
    // During a short jog some Emm42 units do not answer status queries reliably.
    // For this conservative bring-up step, wait longer than the small move needs
    // and then verify the final position with retries instead of polling status.
    vTaskDelay(pdMS_TO_TICKS(1200));
    if (emm42_read_position_retry((uint8_t)node_id, &after, 5) != 0) {
        ESP_LOGE(TAG, "Emm42 node %d jog position readback failed", node_id);
        emm42_set_enable_retry((uint8_t)node_id, false, 2);
        return -1;
    }

    g_angles[node_id - 1] = after;
    int32_t delta = after - before;
    bool direction_ok = cw ? (delta > EMM42_SINGLE_JOG_MIN_DELTA)
                           : (delta < -EMM42_SINGLE_JOG_MIN_DELTA);
    if (!direction_ok) {
        ESP_LOGE(TAG, "Emm42 node %d jog delta invalid: before=%ld after=%ld delta=%ld",
                 node_id, (long)before, (long)after, (long)delta);
        emm42_set_enable_retry((uint8_t)node_id, false, 2);
        return -1;
    }

    ESP_LOGW(TAG, "Emm42 jog done: node=%d before=%ld after=%ld delta=%ld ack=%s",
             node_id, (long)before, (long)after, (long)delta,
             move_ack_ok ? "ok" : "missed");
    ESP_LOGW(TAG, "========== EMM42 STEP 04 SINGLE AXIS JOG PASS ==========");
    return 0;
}

void emm42_test_disable_all(void)
{
    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        emm42_set_enable_retry(node_id, false, 3);
        vTaskDelay(pdMS_TO_TICKS(150));
    }
}

int emm42_test_broadcast_sync(void)
{
    ESP_LOGW(TAG, "========== EMM42 STEP 05 BROADCAST SYNC START ==========");
    ESP_LOGW(TAG, "All nodes move CW %d pulses, then CCW %d pulses.", EMM42_SYNC_TEST_PULSES, EMM42_SYNC_TEST_PULSES);

    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        if (emm42_set_enable_retry(node_id, true, 3) != 0) {
            emm42_test_disable_all();
            return -1;
        }
        vTaskDelay(pdMS_TO_TICKS(80));
    }

    for (int pass = 0; pass < 2; pass++) {
        bool cw = pass == 0;
        int32_t before[4] = {0};
        int32_t after[4] = {0};
        for (uint8_t node_id = 1; node_id <= 4; node_id++) {
            if (emm42_read_position_retry(node_id, &before[node_id - 1], 5) != 0) {
                emm42_test_disable_all();
                return -1;
            }
            vTaskDelay(pdMS_TO_TICKS(30));
        }

        ESP_LOGW(TAG, "Emm42 sync pass=%d preload dir=%s", pass, cw ? "CW" : "CCW");
        for (uint8_t node_id = 1; node_id <= 4; node_id++) {
            if (emm42_move_relative(node_id, cw, emm42_effective_safe_speed(), emm42_effective_safe_accel(),
                                    EMM42_SYNC_TEST_PULSES, true) != 0) {
                emm42_test_disable_all();
                return -1;
            }
            ESP_LOGI(TAG, "Emm42 sync pass=%d node=%d preload ok", pass, node_id);
            vTaskDelay(pdMS_TO_TICKS(80));
        }
        if (emm42_sync_start() != 0) {
            emm42_test_disable_all();
            return -1;
        }
        ESP_LOGW(TAG, "Emm42 sync pass=%d trigger sent, waiting for motion to settle.", pass);
        vTaskDelay(pdMS_TO_TICKS(1500));

        for (uint8_t node_id = 1; node_id <= 4; node_id++) {
            if (emm42_read_position_retry(node_id, &after[node_id - 1], 5) != 0) {
                emm42_test_disable_all();
                return -1;
            }
            int32_t delta = after[node_id - 1] - before[node_id - 1];
            bool direction_ok = cw ? (delta > EMM42_SYNC_TEST_MIN_DELTA)
                                   : (delta < -EMM42_SYNC_TEST_MIN_DELTA);
            if (!direction_ok) {
                ESP_LOGE(TAG, "Emm42 sync pass=%d node=%d delta invalid: before=%ld after=%ld delta=%ld",
                         pass, node_id, (long)before[node_id - 1],
                         (long)after[node_id - 1], (long)delta);
                emm42_test_disable_all();
                return -1;
            }
            g_angles[node_id - 1] = after[node_id - 1];
            ESP_LOGI(TAG, "Emm42 sync pass=%d node=%d before=%ld after=%ld delta=%ld",
                     pass, node_id, (long)before[node_id - 1],
                     (long)after[node_id - 1], (long)delta);
            vTaskDelay(pdMS_TO_TICKS(30));
        }
        vTaskDelay(pdMS_TO_TICKS(300));
    }

    emm42_test_disable_all();
    ESP_LOGW(TAG, "========== EMM42 STEP 05 BROADCAST SYNC PASS ==========");
    return 0;
}

static int emm42_test_finger_limited_move(bool clamp)
{
    if (!mc.init) {
        ESP_LOGE(TAG, "Emm42 step 06 needs soft zero first. Click home before finger test.");
        return -1;
    }

    const int32_t max_delta = (int32_t)lroundf(EMM42_STEP06_FINGER_PULSES * EMM42_ENCODER_PER_CMD_PULSE);
    const uint8_t nodes[2] = {1, 3};
    int32_t before[2] = {0};
    int32_t after[2] = {0};
    bool any_motion = false;

    ESP_LOGW(TAG, "========== EMM42 STEP 06 %s FINGER TEST START ==========",
             clamp ? "CLAMP" : "RELEASE");
    ESP_LOGW(TAG, "Finger test uses %d command pulses per click.", EMM42_STEP06_FINGER_PULSES);

    for (int i = 0; i < 2; i++) {
        if (emm42_set_enable_retry(nodes[i], true, 3) != 0) {
            emm42_test_disable_all();
            return -1;
        }
        vTaskDelay(pdMS_TO_TICKS(80));
    }

    for (int i = 0; i < 2; i++) {
        if (emm42_read_position_retry(nodes[i], &before[i], 5) != 0) {
            emm42_test_disable_all();
            return -1;
        }

        int32_t requested_delta = clamp ? max_delta : -max_delta;
        any_motion = true;
        bool moved_ok = false;
        for (int attempt = 1; attempt <= EMM42_STEP06_RETRY_COUNT; attempt++) {
            uint32_t pulses = emm42_encoder_delta_to_cmd_pulses(requested_delta);
            bool move_ack_ok = emm42_move_relative(nodes[i], requested_delta > 0,
                                                   EMM42_STEP06_FINGER_SPEED, EMM42_STEP06_FINGER_ACCEL,
                                                   pulses, false) == 0;
            if (!move_ack_ok) {
                ESP_LOGW(TAG, "Emm42 finger node=%d move ack missing on attempt %d, verifying by position readback",
                         nodes[i], attempt);
            }
            ESP_LOGI(TAG, "Emm42 finger node=%d move delta=%ld pulses=%lu attempt=%d ack=%s",
                     nodes[i], (long)requested_delta, (unsigned long)pulses,
                     attempt, move_ack_ok ? "ok" : "missed");

            vTaskDelay(pdMS_TO_TICKS(EMM42_STEP06_SETTLE_MS));
            if (emm42_read_position_retry(nodes[i], &after[i], 5) != 0) {
                emm42_test_disable_all();
                return -1;
            }

            int32_t actual_delta = after[i] - before[i];
            bool direction_ok = requested_delta > 0
                ? (actual_delta > EMM42_STEP06_FINGER_MIN_DELTA)
                : (actual_delta < -EMM42_STEP06_FINGER_MIN_DELTA);
            if (direction_ok) {
                moved_ok = true;
                break;
            }

            ESP_LOGW(TAG, "Emm42 finger node=%d no clear motion on attempt %d: requested=%ld actual=%ld",
                     nodes[i], attempt, (long)requested_delta, (long)actual_delta);
            uart_flush(RS485_UART_PORT);
            vTaskDelay(pdMS_TO_TICKS(200));
        }

        int32_t actual_delta = after[i] - before[i];
        if (!moved_ok) {
            ESP_LOGE(TAG, "Emm42 finger node=%d delta invalid after retries: requested=%ld actual=%ld",
                     nodes[i], (long)requested_delta, (long)actual_delta);
            emm42_test_disable_all();
            return -1;
        }
        g_angles[nodes[i] - 1] = after[i];
        ESP_LOGW(TAG, "Emm42 finger node=%d before=%ld after=%ld delta=%ld mode=%s",
                 nodes[i], (long)before[i], (long)after[i],
                 (long)actual_delta, clamp ? "clamp" : "release");
    }

    if (!any_motion) {
        ESP_LOGW(TAG, "Emm42 step 06 %s skipped: both fingers are already near target.",
                 clamp ? "clamp" : "release");
    }

    mc.finger_offset[0] += after[0] - before[0];
    mc.finger_offset[1] += after[1] - before[1];
    ESP_LOGW(TAG, "========== EMM42 STEP 06 %s FINGER TEST PASS ==========",
             clamp ? "CLAMP" : "RELEASE");
    return 0;
}

int emm42_test_finger_release(void)
{
    return emm42_test_finger_limited_move(false);
}

int emm42_test_finger_clamp(void)
{
    return emm42_test_finger_limited_move(true);
}

int emm42_test_finger_spin(int node_id, bool cw)
{
    if (node_id != 1 && node_id != 3) {
        ESP_LOGE(TAG, "Emm42 finger spin only supports node 1 or 3");
        return -1;
    }

    atomic_store(&g_emm42_spin_active, true);
    gripper_clear_stop_request();
    if (emm42_set_enable_retry((uint8_t)node_id, true, 3) != 0) {
        atomic_store(&g_emm42_spin_active, false);
        return -1;
    }

    ESP_LOGW(TAG, "========== EMM42 STEP 06 FINGER SPIN START ==========");
    ESP_LOGW(TAG, "Finger spin node=%d dir=%s pulses=%d speed=%ld accel=%ld, send gstop to stop.",
             node_id, cw ? "CW" : "CCW", EMM42_SINGLE_JOG_PULSES,
             (long)emm42_effective_safe_speed(), (long)emm42_effective_safe_accel());

    int loop_count = 0;
    int weak_delta_count = 0;
    bool stopped_by_protection = false;
    bool stopped_by_request = false;
    bool frozen_at_current = false;
    int32_t frozen_pos = 0;
    int32_t last_pos = 0;
    if (emm42_read_position_retry((uint8_t)node_id, &last_pos, 5) != 0) {
        emm42_set_enable_retry((uint8_t)node_id, false, 2);
        atomic_store(&g_emm42_spin_active, false);
        return -1;
    }
    while (!gripper_stop_requested()) {
        if (emm42_move_relative((uint8_t)node_id, cw, emm42_effective_safe_speed(),
                                emm42_effective_safe_accel(), EMM42_SINGLE_JOG_PULSES, false) != 0) {
            ESP_LOGE(TAG, "Emm42 finger spin node=%d move failed at loop=%d", node_id, loop_count);
            emm42_set_enable_retry((uint8_t)node_id, false, 2);
            atomic_store(&g_emm42_spin_active, false);
            return -1;
        }
        loop_count++;
        vTaskDelay(pdMS_TO_TICKS(40));

        int32_t pos = 0;
        if (emm42_read_position_retry((uint8_t)node_id, &pos, 5) != 0) {
            ESP_LOGE(TAG, "Emm42 finger spin node=%d readback failed at loop=%d", node_id, loop_count);
            emm42_set_enable_retry((uint8_t)node_id, false, 2);
            atomic_store(&g_emm42_spin_active, false);
            return -1;
        }
        g_angles[node_id - 1] = pos;

        int32_t delta = pos - last_pos;
        bool direction_ok = cw ? (delta > 0) : (delta < 0);
        int32_t abs_delta = abs(delta);
        if (!direction_ok || abs_delta < EMM42_SPIN_STOP_MIN_DELTA) {
            weak_delta_count++;
        } else {
            weak_delta_count = 0;
        }
        last_pos = pos;

        if ((loop_count % 10) == 0 || weak_delta_count > 0) {
            ESP_LOGI(TAG,
                     "Emm42 finger spin node=%d loop=%d pos=%ld delta=%ld weak=%d/%d",
                     node_id, loop_count, (long)pos, (long)delta,
                     weak_delta_count, EMM42_SPIN_STOP_CONFIRM_COUNT);
        }

        if (weak_delta_count >= EMM42_SPIN_STOP_CONFIRM_COUNT) {
            ESP_LOGW(TAG,
                     "Emm42 finger spin node=%d auto stop: delta dropped to %ld for %d loops, likely contact or stall.",
                     node_id, (long)delta, weak_delta_count);
            gripper_request_stop();
            stopped_by_protection = true;
            break;
        }
    }

    if (gripper_stop_requested()) {
        stopped_by_request = true;
    }
    if (emm42_hold_current_position((uint8_t)node_id, &frozen_pos) == 0) {
        frozen_at_current = true;
    } else {
        ESP_LOGE(TAG, "Emm42 finger spin node=%d failed to freeze at current position before exit", node_id);
    }
    atomic_store(&g_emm42_spin_active, false);
    if (stopped_by_protection) {
        ESP_LOGW(TAG,
                 "Emm42 finger spin node=%d stopped by protection, freeze_pos=%ld motor remains enabled.",
                 node_id, (long)frozen_pos);
    } else if (stopped_by_request) {
        ESP_LOGW(TAG,
                 "Emm42 finger spin node=%d stopped by gstop, freeze_pos=%ld motor remains enabled.",
                 node_id, (long)frozen_pos);
    } else {
        ESP_LOGW(TAG,
                 "Emm42 finger spin node=%d stopped normally, freeze_pos=%ld motor remains enabled.",
                 node_id, (long)frozen_pos);
    }
    if (!frozen_at_current) {
        ESP_LOGW(TAG, "Emm42 finger spin node=%d exited without confirmed freeze.", node_id);
    }
    ESP_LOGW(TAG, "========== EMM42 STEP 06 FINGER SPIN STOP ==========");
    return 0;
}

bool emm42_test_spin_active(void)
{
    return atomic_load(&g_emm42_spin_active);
}
#endif

static uint8_t crc8(const uint8_t *datagram, int datagramLength)
{
    int i, j;
    uint8_t currentByte;
    uint8_t crc = 0;
    for (i = 0; i < datagramLength; i++)
    {                              // Execute for all bytes of a message
        currentByte = datagram[i]; // Retrieve a byte to be sent from Array
        for (j = 0; j < 8; j++)
        {
            if ((crc >> 7) ^ (currentByte & 0x01)) // update CRC based result of XOR operation
            {
                crc = (crc << 1) ^ 0x07;
            }
            else
            {
                crc = (crc << 1);
            }
            currentByte = currentByte >> 1;
        } // for CRC bit
    }
    return crc;
}

/*  
    构造主机到电机控制器的数据帧
    :param node_id:      电机的ID, 0表示广播
    :param command_type: 指令类型
    :param data:         指令附加数据
    :param data_length:  指令附加的长度
    :param output:       用于存放构造的数据帧
    :return:             构建的数据帧的长度

    ===== 主机→电机控制器数据帧格式 =====
    [字头] + [数据长度] + [指令类型 + ID号] + [数据] + [CRC8]

    [01字头]             uint16_t 固定值0xFFFF（2字节）
    [2 数据长度]          uint8_t len（1字节），指数据包的总长度，含0xFFFF和校验和
    [3 指令类型 + ID号]   低4bit：取值范围1-4，0用于广播
                        高4bit：指令类型
    [n-1 数据]           uint8_t data[250] 最大250字节
    [n CRC8]            uint8_t 校验值（含字头）
    注：每个电机仅处理ID匹配的指令块，其他忽略
*/
static int build_command_frame(int node_id, uint8_t command_type, 
                        const uint8_t *data, int data_length, uint8_t *output) {
    // 检查数据有效性
    int error = 0;
    if (node_id < 0 || node_id > 4) {
        error |= 1;
    }
    if (data_length < 0 || data_length > 250) {
        error |= 2;
    }
    if (command_type > 0x0F) {
        error |= 4;
    }
    if(error != 0){
        ESP_LOGE(TAG, "build_command_frame数据有误，错误代码：%d", error);
        return -1;
    }
    // 计算指令块总长度
    int total_length = 5 + data_length;
    
    // 构建帧
    uint8_t *ptr = output;
    *ptr++ = 0xFF;
    *ptr++ = 0xFF;
    *ptr++ = (uint8_t)total_length;
    *ptr++ = (command_type<<4) | node_id;

    // 复制数据字段(如果存在)
    if (data_length > 0) {
        if(data != NULL){
            memcpy(ptr, data, data_length);
        }
        ptr += data_length;
    }
    
    // 计算并添加CRC
    uint8_t crc = crc8(output, ptr - output);
    *ptr++ = crc;
    
    return (int)(ptr - output);
}

// 接收响应
static int receive_response(uint8_t *buffer, int expected_length) {
    int state = 0;  // 0: 等待帧头第一字节，1: 等待帧头第二字节，2: 接收数据体
    int count = 0;
    while (true) {
        uint8_t byte;
        int n = uart_read_bytes(RS485_UART_PORT, &byte, 1, RS485_READ_TICS);// 最长50ms等待
        if (n != 1) {
            ESP_LOGE(TAG, "读取串口失败");
            return -1;
        }

        // 状态机处理
        switch (state) {
            case 0:  // 等待帧头0xFF
                if (byte == 0xFF) {
                    buffer[0] = byte;
                    state = 1;
                }
                break;
                
            case 1:  // 等待第二个0xFF
                if (byte == 0xFF) {
                    buffer[1] = byte;
                    state = 2;
                    count = 2;
                } else {
                    // 非连续0xFF，重置状态
                    state = (byte == 0xFF) ? 1 : 0;
                }
                break;
                
            case 2:  // 接收数据体
                buffer[count] = byte;
                if (++count >= expected_length) {
                    return count;
                }
                break;
        }
    }
    return 0;
}

// 定义状态响应结构体
// [0] cmd_count  : uint8_t  历史指令计数（0-255循环）
// [1-2] max_error: uint16_t 最大控制误差（小端序）
// [3-4] fifo_status: uint16_t 
//          - bit15：运动状态（1=运行，0=停止）
//          - bit14：堵转（1=堵转，0=正常）
//          - bit0-13：FIFO剩余空间
// [5] temperature: int8_t   温度值（℃）
// [6-9] pos      : int32_t  当前位置（小端序）
// [10-11] voltage: int16_t  电源电压（mV，小端序）
typedef struct {
    uint8_t cmd_count;
    uint16_t pos_error;
    bool run_status;
    bool block;
    uint16_t fifo_count;
    int8_t temperature;
    int32_t position;
    int16_t voltage;
} StatResponse;

// 解析状态响应，响应帧长度应为17字节
static int parse_stat_response(const uint8_t *frame, StatResponse *response) 
{
    // 提取数据部分和CRC（前16字节为数据，最后1字节为CRC）
    uint8_t calculated_crc = crc8(frame, 16);
    if (calculated_crc != frame[16]) {
        ESP_LOGE(TAG, "CRC校验失败: 计算值%02X, 接收值%02X", calculated_crc, frame[16]);
        return -1;
    }
    
    if (frame[0] != 0xFF || frame[1] != 0xFF) {
        ESP_LOGE(TAG, "帧头必须为0xFF 0xFF");
        return -1;
    }
    
    if (frame[2] != 17) {
        ESP_LOGE(TAG, "长度标识应为17，实际为%d", frame[2]);
        return -1;
    }
    
    if (frame[3] != 0xFF) {
        ESP_LOGE(TAG, "从机标志位不为0xFF, 实际为%02X", frame[3]);
        return -1;
    }
    
    response->cmd_count = frame[4];
    response->pos_error = (frame[6] << 8) | frame[5];
    uint16_t fifo_status = (frame[8] << 8) | frame[7];
    response->run_status = (fifo_status & 0x8000) != 0;
    response->block = (fifo_status & 0x4000) != 0;
    response->fifo_count = fifo_status & 0x3FFF;
    response->temperature = (int8_t)frame[9];
    response->position = (int32_t)((frame[13] << 24) | (frame[12] << 16) | 
                                  (frame[11] << 8) | frame[10]);
    response->voltage = (int16_t)((frame[15] << 8) | frame[14]);
    
    return 0;
}

static int parse_other_response(const uint8_t *frame) 
{
    // 检查CRC
    uint8_t calculated_crc = crc8(frame, 4);
    if (calculated_crc != frame[4]) {
        ESP_LOGE(TAG, "CRC校验失败: 计算值%02X, 接收值%02X", calculated_crc, frame[4]);
        return -1;
    }
    
    // 检查标志位
    if (frame[3] != 0xFF) {
        ESP_LOGE(TAG, "从机标志位不为0xFF, 实际为%02X", frame[3]);
        return -1;
    }
    
    return 0;
}

typedef enum{
    RS485_CMD_STAT = 0,
    RS485_CMD_ENABLE = 1,
    RS485_CMD_DISABLE = 2,
    RS485_CMD_RESET = 3,
    RS485_CMD_CLEAR_FIFO = 4,
    RS485_CMD_SYNC = 5,
    RS485_CMD_FIFO = 6,
}rs485_cmd;

// 处理不带有附加数据，也没有附加返回数据的指令
static int simple_cmd(int node_id, uint8_t command_type)
{
    // 构造指令
    const int FRAME_LENGTH = 5;
    uint8_t frame[FRAME_LENGTH];
    if (build_command_frame(node_id, command_type, NULL, 0, frame) != FRAME_LENGTH) {
        return -1;
    }

    // 发送数据
    int bytes_written = uart_write_bytes(RS485_UART_PORT, frame, FRAME_LENGTH);
    if (bytes_written != FRAME_LENGTH) {
        ESP_LOGE(TAG, "simple_cmd发送命令失败");
    }

    // 接收响应
    const int RESPONSE_FRAME_LENGTH = 5;
    uint8_t response[RESPONSE_FRAME_LENGTH];
    int response_length = receive_response(response, sizeof(response));
    if (response_length < RESPONSE_FRAME_LENGTH) {
        ESP_LOGE(TAG, "simple_cmd接收响应失败");
        return -1;
    }
    
    // 检查响应
    if (parse_other_response(response) != 0) {
        return -1;
    }
    return 0;
}
// 发送同步控制命令到下位机（移除电流设置）
static int cmd_sync(int node_id_mask, bool stop_when_block)
{
#if EMM42_TEST_ENABLED
    (void)node_id_mask;
    (void)stop_when_block;
    return emm42_sync_start();
#else
    // P[4] bit 7 : 堵转时是否暂停，==1暂停
    // P[4] bit 6 : 预留，忽略
    // P[4] bit 5 : 预留，忽略
    // P[4] bit 4 : 控制电机4
    // P[4] bit 3 : 控制电机3
    // P[4] bit 2 : 控制电机2
    // P[4] bit 1 : 控制电机1
    // P[4] bit 0 : 预留，忽略
    uint8_t p4;
    p4 = node_id_mask & 0b00011110;
    if(stop_when_block){
        p4 |= 0x80;
    }

    // 构造指令
    const int FRAME_LENGTH = 5+1;
    uint8_t frame[FRAME_LENGTH];
    if (build_command_frame(0, RS485_CMD_SYNC, &p4, 1, frame) != FRAME_LENGTH) {
        return -1;
    }

    // 发送数据
    int bytes_written = uart_write_bytes(RS485_UART_PORT, frame, FRAME_LENGTH);
    if (bytes_written != FRAME_LENGTH) {
        ESP_LOGE(TAG, "cmd_sync发送命令失败");
    }
    return 0;
#endif
}
static int cmd_enable(int node_id){
#if EMM42_TEST_ENABLED
    return emm42_set_enable((uint8_t)node_id, true);
#else
    return simple_cmd(node_id, RS485_CMD_ENABLE);
#endif
}
static int cmd_disable(int node_id){
#if EMM42_TEST_ENABLED
    return emm42_set_enable((uint8_t)node_id, false);
#else
    return simple_cmd(node_id, RS485_CMD_DISABLE);
#endif
}
static int cmd_reset(int node_id){
#if EMM42_TEST_ENABLED
    if (node_id >= 1 && node_id <= 4) {
        g_emm42_target_valid[node_id - 1] = false;
    }
    return 0;
#else
    return simple_cmd(node_id, RS485_CMD_RESET);
#endif
}
static int cmd_clear_fifo(int node_id){
#if EMM42_TEST_ENABLED
    if (node_id >= 1 && node_id <= 4) {
        g_emm42_target_valid[node_id - 1] = false;
    }
    return 0;
#else
    return simple_cmd(node_id, RS485_CMD_CLEAR_FIFO);
#endif
}

// 查询状态
static int cmd_stat(int node_id, StatResponse *response) 
{
#if EMM42_TEST_ENABLED
    if (node_id < 1 || node_id > 4) {
        return -1;
    }
    uint8_t status_flag = 0;
    int32_t position = 0;
    if (emm42_read_status_flag((uint8_t)node_id, &status_flag) != 0 ||
        emm42_read_position((uint8_t)node_id, &position) != 0) {
        return -1;
    }
    memset(response, 0, sizeof(*response));
    response->cmd_count = 1;
    response->run_status = (status_flag & 0x02) == 0;
    response->block = false;
    response->fifo_count = 0;
    response->temperature = 0;
    response->position = position;
    response->voltage = 24000;
    if (g_emm42_target_valid[node_id - 1]) {
        response->pos_error = (uint16_t)min(abs(g_emm42_target_pos[node_id - 1] - position), 0xFFFF);
    }
    g_angles[node_id - 1] = response->position;
    return 0;
#else
    // 查询指令禁止广播
    if(node_id == 0){
        return -1;
    }
    // 构造指令
    const int FRAME_LENGTH = 5;
    uint8_t frame[FRAME_LENGTH];
    if (build_command_frame(node_id, RS485_CMD_STAT, NULL, 0, frame) != FRAME_LENGTH) {
        return -1;
    }

    // 发送数据
    int bytes_written = uart_write_bytes(RS485_UART_PORT, frame, FRAME_LENGTH);
    if (bytes_written != FRAME_LENGTH) {
            ESP_LOGE(TAG, "cmd_stat发送命令失败");
    }

    // 接收响应
    const int RESPONSE_FRAME_LENGTH = 17;
    uint8_t response_frame[RESPONSE_FRAME_LENGTH];
    int response_length = receive_response(response_frame, sizeof(response_frame));
    if (response_length < RESPONSE_FRAME_LENGTH) {
        ESP_LOGE(TAG, "cmd_stat接收响应失败");
        return -1;
    }
    
    // 检查响应
    if (parse_stat_response(response_frame, response) != 0) {
        return -1;
    }

    // 更新电机角度信息，用于web界面显示
    g_angles[node_id - 1] = response->position;
    return 0;
#endif
}

// 获取当前位置
static int cmd_get_pos(int node_id, int32_t *pos) {
    StatResponse response;
    
    if (cmd_stat(node_id, &response) == 0) {
        *pos = response.position;
        return 0;
    }else{
        return -1;
    }
}

static const char *gripper_action_to_string(gripper_action_t action)
{
    switch (action) {
        case GRIPPER_ACTION_HOME: return "home";
        case GRIPPER_ACTION_RELEASE: return "release";
        case GRIPPER_ACTION_PREPARE: return "prepare";
        case GRIPPER_ACTION_CLAMP: return "clamp";
        case GRIPPER_ACTION_CYCLE: return "cycle";
        default: return "none";
    }
}

static const char *gripper_result_to_string(gripper_result_t result)
{
    switch (result) {
        case GRIPPER_RESULT_OK_RELEASE: return "ok_release";
        case GRIPPER_RESULT_OK_CLAMP_WITH_OBJECT: return "ok_clamp_with_object";
        case GRIPPER_RESULT_FAIL_EMPTY_CLAMP: return "fail_empty_clamp";
        case GRIPPER_RESULT_FAIL_MOTION_OR_TIMEOUT: return "fail_motion_or_timeout";
        default: return "none";
    }
}

static const char *gripper_fail_reason_to_string(gripper_fail_reason_t reason)
{
    switch (reason) {
        case GRIPPER_FAIL_TIMEOUT: return "timeout";
        case GRIPPER_FAIL_NOT_IDLE: return "not_idle";
        case GRIPPER_FAIL_POS_READ_FAIL: return "pos_read_fail";
        case GRIPPER_FAIL_DELTA_TOO_SMALL: return "delta_too_small";
        case GRIPPER_FAIL_DRIFT_OUT_OF_WINDOW: return "drift_out_of_window";
        case GRIPPER_FAIL_EMPTY_CLAMP: return "empty_clamp";
        case GRIPPER_FAIL_ASYMMETRY_LEFT_RIGHT: return "asymmetry_left_right";
        case GRIPPER_FAIL_STOP_REQUESTED: return "stop_requested";
        case GRIPPER_FAIL_CURRENT_TOO_LOW: return "current_too_low";
        case GRIPPER_FAIL_CURRENT_TOO_HIGH: return "current_too_high";
        default: return "none";
    }
}

static void gripper_reset_status(void)
{
    memset(&g_gripper_status, 0, sizeof(g_gripper_status));
}

static int gripper_save_target_to_motion_cfg(const char *key, float value_mm)
{
    if (key == NULL) {
        return -1;
    }

    FILE *src = fopen(MOTION_CFG_RUNTIME_PATH, "r");
    if (src == NULL) {
        ESP_LOGE(TAG, "gripper save failed: cannot open %s", MOTION_CFG_RUNTIME_PATH);
        return -1;
    }

    FILE *dst = fopen(MOTION_CFG_TMP_PATH, "w");
    if (dst == NULL) {
        fclose(src);
        ESP_LOGE(TAG, "gripper save failed: cannot open %s", MOTION_CFG_TMP_PATH);
        return -1;
    }

    char line[512];
    bool replaced = false;
    while (fgets(line, sizeof(line), src) != NULL) {
        char parsed_key[64] = {0};
        if (sscanf(line, " %63[^=]= ", parsed_key) == 1) {
            char *end = parsed_key + strlen(parsed_key) - 1;
            while (end >= parsed_key && isspace((unsigned char)*end)) {
                *end-- = '\0';
            }
            if (strcmp(parsed_key, key) == 0) {
                if (fprintf(dst, "%s = %.3f\n", key, value_mm) < 0) {
                    fclose(src);
                    fclose(dst);
                    remove(MOTION_CFG_TMP_PATH);
                    ESP_LOGE(TAG, "gripper save failed: write error for key %s", key);
                    return -1;
                }
                replaced = true;
                continue;
            }
        }
        if (fputs(line, dst) == EOF) {
            fclose(src);
            fclose(dst);
            remove(MOTION_CFG_TMP_PATH);
            ESP_LOGE(TAG, "gripper save failed: copy error");
            return -1;
        }
    }

    fclose(src);
    if (!replaced) {
        if (fprintf(dst, "%s = %.3f\n", key, value_mm) < 0) {
            fclose(dst);
            remove(MOTION_CFG_TMP_PATH);
            ESP_LOGE(TAG, "gripper save failed: append error for key %s", key);
            return -1;
        }
    }
    if (fclose(dst) != 0) {
        remove(MOTION_CFG_TMP_PATH);
        ESP_LOGE(TAG, "gripper save failed: flush error");
        return -1;
    }

    remove(MOTION_CFG_RUNTIME_PATH);
    if (rename(MOTION_CFG_TMP_PATH, MOTION_CFG_RUNTIME_PATH) != 0) {
        remove(MOTION_CFG_TMP_PATH);
        ESP_LOGE(TAG, "gripper save failed: replace %s", MOTION_CFG_RUNTIME_PATH);
        return -1;
    }

    if (load_motion_cfg(MOTION_CFG_RUNTIME_PATH) != 0) {
        ESP_LOGE(TAG, "gripper save warning: reload motion.cfg failed after saving %s", key);
        return -1;
    }

    return 0;
}

static int gripper_save_target_encoder_to_motion_cfg(const char *key, int32_t value)
{
    if (key == NULL) {
        return -1;
    }

    FILE *src = fopen(MOTION_CFG_RUNTIME_PATH, "r");
    if (src == NULL) {
        ESP_LOGE(TAG, "gripper save failed: cannot open %s", MOTION_CFG_RUNTIME_PATH);
        return -1;
    }

    FILE *dst = fopen(MOTION_CFG_TMP_PATH, "w");
    if (dst == NULL) {
        fclose(src);
        ESP_LOGE(TAG, "gripper save failed: cannot open %s", MOTION_CFG_TMP_PATH);
        return -1;
    }

    char line[512];
    bool replaced = false;
    while (fgets(line, sizeof(line), src) != NULL) {
        char parsed_key[64] = {0};
        if (sscanf(line, " %63[^=]= ", parsed_key) == 1) {
            char *end = parsed_key + strlen(parsed_key) - 1;
            while (end >= parsed_key && isspace((unsigned char)*end)) {
                *end-- = '\0';
            }
            if (strcmp(parsed_key, key) == 0) {
                if (fprintf(dst, "%s = %ld\n", key, (long)value) < 0) {
                    fclose(src);
                    fclose(dst);
                    remove(MOTION_CFG_TMP_PATH);
                    ESP_LOGE(TAG, "gripper save failed: write error for key %s", key);
                    return -1;
                }
                replaced = true;
                continue;
            }
        }
        if (fputs(line, dst) == EOF) {
            fclose(src);
            fclose(dst);
            remove(MOTION_CFG_TMP_PATH);
            ESP_LOGE(TAG, "gripper save failed: copy error");
            return -1;
        }
    }

    fclose(src);
    if (!replaced) {
        if (fprintf(dst, "%s = %ld\n", key, (long)value) < 0) {
            fclose(dst);
            remove(MOTION_CFG_TMP_PATH);
            ESP_LOGE(TAG, "gripper save failed: append error for key %s", key);
            return -1;
        }
    }
    if (fclose(dst) != 0) {
        remove(MOTION_CFG_TMP_PATH);
        ESP_LOGE(TAG, "gripper save failed: flush error");
        return -1;
    }

    remove(MOTION_CFG_RUNTIME_PATH);
    if (rename(MOTION_CFG_TMP_PATH, MOTION_CFG_RUNTIME_PATH) != 0) {
        remove(MOTION_CFG_TMP_PATH);
        ESP_LOGE(TAG, "gripper save failed: replace %s", MOTION_CFG_RUNTIME_PATH);
        return -1;
    }

    if (load_motion_cfg(MOTION_CFG_RUNTIME_PATH) != 0) {
        ESP_LOGE(TAG, "gripper save warning: reload motion.cfg failed after saving %s", key);
        return -1;
    }

    return 0;
}

static void gripper_init_params_if_needed(void)
{
    if (g_gripper_params_ready) {
        return;
    }
    // Keep shell release/clamp targets identical to the values persisted by
    // commands `1` and `2` so they remain fixed offsets relative to `gh`.
    g_gripper_params.finger_init = mcfg.finger_init;
    g_gripper_params.finger_clamp = mcfg.finger_clamp;
    g_gripper_params.release_offset_f1 = mcfg.release_offset_f1;
    g_gripper_params.release_offset_f3 = mcfg.release_offset_f3;
    g_gripper_params.clamp_offset_f1 = mcfg.clamp_offset_f1;
    g_gripper_params.clamp_offset_f3 = mcfg.clamp_offset_f3;
    g_gripper_params.prepare_offset_f1 = mcfg.prepare_offset_f1;
    g_gripper_params.prepare_offset_f3 = mcfg.prepare_offset_f3;
    g_gripper_params.clamp_detect_error_mm = EMM42_CLAMP_DETECT_ERROR_MM;
    g_gripper_params.clamp_contact_max_mm = mcfg.clamp_contact_max_mm > 0 ?
        (float)mcfg.clamp_contact_max_mm : EMM42_CLAMP_CONTACT_MAX_ERROR_MM;
    g_gripper_params.clamp_current_min_ma = mcfg.clamp_current_min_ma > 0 ?
        mcfg.clamp_current_min_ma : EMM42_GRIPPER_CLAMP_MIN_CURRENT_MA;
    g_gripper_params.clamp_current_max_ma = mcfg.clamp_current_max_ma > 0 ?
        mcfg.clamp_current_max_ma : EMM42_GRIPPER_CLAMP_MAX_CURRENT_MA;
    g_gripper_params.clamp_current_min_f1_ma = mcfg.clamp_current_min_f1_ma > 0 ?
        mcfg.clamp_current_min_f1_ma : EMM42_GRIPPER_CLAMP_MIN_F1_CURRENT_MA;
    g_gripper_params.clamp_current_min_f3_ma = mcfg.clamp_current_min_f3_ma > 0 ?
        mcfg.clamp_current_min_f3_ma : EMM42_GRIPPER_CLAMP_MIN_F3_CURRENT_MA;
    g_gripper_params.clamp_current_max_f1_ma = mcfg.clamp_current_max_f1_ma > 0 ?
        mcfg.clamp_current_max_f1_ma : EMM42_GRIPPER_CLAMP_MAX_F1_CURRENT_MA;
    g_gripper_params.clamp_current_max_f3_ma = mcfg.clamp_current_max_f3_ma > 0 ?
        mcfg.clamp_current_max_f3_ma : EMM42_GRIPPER_CLAMP_MAX_F3_CURRENT_MA;
    g_gripper_params.stall_current_ma = mcfg.stall_current_ma > 0 ?
        mcfg.stall_current_ma : EMM42_STALL_CURRENT_MA;
    g_gripper_params.settle_ms = 10;
    g_gripper_params.release_verify_window = 1.0f;
    g_gripper_params.clamp_verify_window = 1.0f;
    g_gripper_params.repeat_delay_ms = 120;
    g_gripper_params_ready = true;
}

static float gripper_enc_to_mm(int32_t value)
{
    return (float)value / FINGER_FACTOR;
}

static float gripper_offset_to_width_mm(int32_t offset)
{
    return 52.0f + gripper_enc_to_mm(offset);
}

static int32_t gripper_mm_to_enc(float value_mm)
{
    return (int32_t)lroundf(value_mm * FINGER_FACTOR);
}

static int gripper_read_all_positions(int32_t pos[4])
{
    for (int i = 1; i <= 4; i++) {
        if (cmd_get_pos(i, &pos[i - 1]) != 0) {
            return -1;
        }
    }
    return 0;
}

static float gripper_current_width_mm(void)
{
    if (!mc.init) {
        return 0.0f;
    }
    return gripper_offset_to_width_mm(
        finger_width_offset_from_motor(RIGHT, mc.finger_offset[RIGHT], mc.arm_offset[RIGHT]));
}

static void gripper_capture_home_reference(const int32_t pos[4], bool overwrite);

static int gripper_capture_current_target(bool capture_release)
{
    if (!mc.init) {
        ESP_LOGE(TAG, "capture target requires cmd_zero first");
        return -1;
    }

    int32_t pos[4] = {0};
    if (motion_read_positions(pos) != 0) {
        ESP_LOGE(TAG, "capture target failed: position read failed");
        return -1;
    }

    const int32_t measured_offset_f1 = finger_width_offset_from_motor(
        RIGHT, pos[0] - mc.finger_zero[RIGHT], mc.arm_offset[RIGHT]);
    const int32_t measured_offset_f3 = finger_width_offset_from_motor(
        LEFT, pos[2] - mc.finger_zero[LEFT], mc.arm_offset[LEFT]);
    const bool use_f1_as_master = abs(measured_offset_f1) >= abs(measured_offset_f3);
    const int32_t mirrored_target_offset = use_f1_as_master ? measured_offset_f1 : measured_offset_f3;
    const float width_mm = gripper_offset_to_width_mm(mirrored_target_offset);
    const char *cfg_key = capture_release ? "FINGER_INIT" : "FINGER_CLAMP";

    gripper_init_params_if_needed();
    if (capture_release) {
        g_gripper_params.finger_init = mirrored_target_offset;
        g_gripper_params.release_offset_f1 = mirrored_target_offset;
        g_gripper_params.release_offset_f3 = mirrored_target_offset;
        mcfg.finger_init = mirrored_target_offset;
        mcfg.release_offset_f1 = mirrored_target_offset;
        mcfg.release_offset_f3 = mirrored_target_offset;
        gripper_capture_home_reference(pos, true);
        ESP_LOGW(TAG,
                 "[gripper] captured release target: measured_f1=%ld measured_f3=%ld mirrored=%ld source=%s width=%.3fmm f1=%ld a2=%ld f3=%ld a4=%ld",
                 (long)measured_offset_f1, (long)measured_offset_f3, (long)mirrored_target_offset,
                 use_f1_as_master ? "f1" : "f3", width_mm,
                 (long)pos[0], (long)pos[1], (long)pos[2], (long)pos[3]);
    } else {
        g_gripper_params.finger_clamp = mirrored_target_offset;
        g_gripper_params.clamp_offset_f1 = mirrored_target_offset;
        g_gripper_params.clamp_offset_f3 = mirrored_target_offset;
        mcfg.finger_clamp = mirrored_target_offset;
        mcfg.clamp_offset_f1 = mirrored_target_offset;
        mcfg.clamp_offset_f3 = mirrored_target_offset;
        ESP_LOGW(TAG,
                 "[gripper] captured clamp target: measured_f1=%ld measured_f3=%ld mirrored=%ld source=%s width=%.3fmm f1=%ld a2=%ld f3=%ld a4=%ld",
                 (long)measured_offset_f1, (long)measured_offset_f3, (long)mirrored_target_offset,
                 use_f1_as_master ? "f1" : "f3", width_mm,
                 (long)pos[0], (long)pos[1], (long)pos[2], (long)pos[3]);
    }
    if (gripper_save_target_to_motion_cfg(cfg_key, width_mm) != 0) {
        ESP_LOGE(TAG, "[gripper] failed to persist %s=%.3fmm to motion.cfg", cfg_key, width_mm);
        return -1;
    }
    if ((capture_release &&
         (gripper_save_target_encoder_to_motion_cfg("GRIPPER_RELEASE_OFFSET_F1", mirrored_target_offset) != 0 ||
          gripper_save_target_encoder_to_motion_cfg("GRIPPER_RELEASE_OFFSET_F3", mirrored_target_offset) != 0)) ||
        (!capture_release &&
         (gripper_save_target_encoder_to_motion_cfg("GRIPPER_CLAMP_OFFSET_F1", mirrored_target_offset) != 0 ||
          gripper_save_target_encoder_to_motion_cfg("GRIPPER_CLAMP_OFFSET_F3", mirrored_target_offset) != 0))) {
        ESP_LOGE(TAG, "[gripper] failed to persist exact offsets for %s", cfg_key);
        return -1;
    }
    ESP_LOGW(TAG, "[gripper] persisted %s=%.3fmm to motion.cfg", cfg_key, width_mm);
    return 0;
}

static void gripper_capture_home_reference(const int32_t pos[4], bool overwrite)
{
    if (pos == NULL) {
        g_gripper_home_reference_valid = false;
        return;
    }
    if (g_gripper_home_reference_valid && !overwrite) {
        return;
    }
    memcpy(g_gripper_home_reference, pos, sizeof(g_gripper_home_reference));
    g_gripper_home_reference_valid = true;
}

static void gripper_log_status(const gripper_status_t *status)
{
    ESP_LOGI(TAG,
             "[gripper] action=%s cycle=%d/%d result=%s reason=%s elapsed=%lldms target_width=%.3fmm end_width=%.3fmm",
             gripper_action_to_string(status->action),
             status->cycle_index,
             status->cycle_total,
             gripper_result_to_string(status->result),
             gripper_fail_reason_to_string(status->fail_reason),
             (long long)status->elapsed_ms,
             status->target_width_mm,
             status->end_width_mm);
    ESP_LOGI(TAG,
             "[gripper] start=(f1=%ld,a2=%ld,f3=%ld,a4=%ld) target=(f1=%ld,f3=%ld) end=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
             (long)status->start_pos[0], (long)status->start_pos[1],
             (long)status->start_pos[2], (long)status->start_pos[3],
             (long)status->target_pos[0], (long)status->target_pos[1],
             (long)status->end_pos[0], (long)status->end_pos[1],
             (long)status->end_pos[2], (long)status->end_pos[3]);
    ESP_LOGI(TAG,
             "[gripper] error left=%.3fmm right=%.3fmm min=%.3fmm max=%.3fmm asym=%.3fmm drift=%.3fmm success=%d first_fail=%d max_error=%.3fmm max_asym=%.3fmm",
             status->left_error_mm,
             status->right_error_mm,
             status->min_error_mm,
             status->max_error_side_mm,
             status->asymmetry_mm,
             status->drift_mm,
             status->success_count,
             status->first_fail_cycle,
             status->max_error_mm,
             status->max_asymmetry_mm);
    ESP_LOGI(TAG,
             "[gripper] current f1=%dmA f3=%dmA max=%dmA",
             status->current_f1_ma,
             status->current_f3_ma,
             status->max_current_ma);
}

static int gripper_safe_release_from_stop(void)
{
    if (!mc.init) {
        return -1;
    }
    return two_finger_init();
}

static void gripper_restore_or_hold_offsets(const int32_t original_finger_offset[2],
                                            const int32_t original_arm_offset[2])
{
#if EMM42_TEST_ENABLED
    if (emm42_hold_all_axes_current() == 0) {
        return;
    }
#endif
    mc.finger_offset[0] = original_finger_offset[0];
    mc.finger_offset[1] = original_finger_offset[1];
    mc.arm_offset[0] = original_arm_offset[0];
    mc.arm_offset[1] = original_arm_offset[1];
}

static int gripper_move_and_verify(gripper_action_t action, int32_t target, int current,
                                   gripper_result_t ok_result, gripper_result_t fail_result,
                                   float verify_window_mm, bool require_clamp_detection,
                                   int cycle_index, int cycle_total)
{
    gripper_init_params_if_needed();
    gripper_reset_status();
    g_gripper_status.action = action;
    g_gripper_status.cycle_index = cycle_index;
    g_gripper_status.cycle_total = cycle_total;

    if (gripper_stop_requested()) {
        g_gripper_status.result = GRIPPER_RESULT_FAIL_MOTION_OR_TIMEOUT;
        g_gripper_status.fail_reason = GRIPPER_FAIL_STOP_REQUESTED;
        gripper_log_status(&g_gripper_status);
        return -1;
    }
    if (!mc.init) {
        g_gripper_status.result = GRIPPER_RESULT_FAIL_MOTION_OR_TIMEOUT;
        g_gripper_status.fail_reason = GRIPPER_FAIL_NOT_IDLE;
        gripper_log_status(&g_gripper_status);
        return -1;
    }

    if (gripper_read_all_positions(g_gripper_status.start_pos) != 0) {
        g_gripper_status.result = GRIPPER_RESULT_FAIL_MOTION_OR_TIMEOUT;
        g_gripper_status.fail_reason = GRIPPER_FAIL_POS_READ_FAIL;
        gripper_log_status(&g_gripper_status);
        return -1;
    }

    const int32_t original_finger_offset[2] = {mc.finger_offset[0], mc.finger_offset[1]};
    const int32_t original_arm_offset[2] = {mc.arm_offset[0], mc.arm_offset[1]};
    int32_t saved_offset_left = target;
    int32_t saved_offset_right = target;
    if (action == GRIPPER_ACTION_RELEASE) {
        saved_offset_left = g_gripper_params.release_offset_f1;
        saved_offset_right = g_gripper_params.release_offset_f3;
    } else if (action == GRIPPER_ACTION_PREPARE) {
        saved_offset_left = g_gripper_params.prepare_offset_f1;
        saved_offset_right = g_gripper_params.prepare_offset_f3;
    } else if (action == GRIPPER_ACTION_CLAMP) {
        saved_offset_left = g_gripper_params.clamp_offset_f1;
        saved_offset_right = g_gripper_params.clamp_offset_f3;
    }
    const int32_t target_offset_left = finger_motor_offset_from_width(
        RIGHT, saved_offset_left, mc.arm_offset[RIGHT]);
    const int32_t target_offset_right = finger_motor_offset_from_width(
        LEFT, saved_offset_right, mc.arm_offset[LEFT]);
    const int32_t target_left = mc.finger_zero[RIGHT] + target_offset_left;
    const int32_t target_right = mc.finger_zero[LEFT] + target_offset_right;
    g_gripper_status.target_pos[0] = target_left;
    g_gripper_status.target_pos[1] = target_right;
    g_gripper_status.target_width_mm = gripper_offset_to_width_mm(
        (int32_t)lroundf(((float)saved_offset_left + (float)saved_offset_right) / 2.0f));

    const int64_t start_us = esp_timer_get_time();
    int32_t finger1_now = mc.finger_zero[0] + mc.finger_offset[0];
    int32_t finger3_now = mc.finger_zero[1] + mc.finger_offset[1];
    int32_t finger1_real = 0;
    int32_t finger3_real = 0;
    bool clamp_contact_1 = false;
    bool clamp_contact_3 = false;
#if EMM42_TEST_ENABLED
    ESP_LOGW(TAG,
             "[gripper] Emm42 direct move action=%s profile=(speed=%ld,accel=%ld) current=(f1=%ld,f3=%ld) target=(f1=%ld,f3=%ld)",
             gripper_action_to_string(action),
             (long)(action == GRIPPER_ACTION_CLAMP ? emm42_effective_safe_speed() : emm42_effective_fast_speed()),
             (long)(action == GRIPPER_ACTION_CLAMP ? emm42_effective_safe_accel() : emm42_effective_fast_accel()),
             (long)finger1_now, (long)finger3_now,
             (long)target_left, (long)target_right);
    uint16_t clamp_current_1 = 0;
    uint16_t clamp_current_3 = 0;
    if (emm42_set_enable_retry(1, true, 3) != 0 ||
        emm42_set_enable_retry(3, true, 3) != 0 ||
        (action == GRIPPER_ACTION_CLAMP ?
            emm42_load_target_move(1, target_left) :
            emm42_load_target_move_fast(1, target_left)) != 0 ||
        (action == GRIPPER_ACTION_CLAMP ?
            emm42_load_target_move(3, target_right) :
            emm42_load_target_move_fast(3, target_right)) != 0 ||
        emm42_sync_start() != 0) {
        gripper_restore_or_hold_offsets(original_finger_offset, original_arm_offset);
        g_gripper_status.result = fail_result;
        g_gripper_status.fail_reason = GRIPPER_FAIL_TIMEOUT;
        gripper_log_status(&g_gripper_status);
        return -1;
    }
    if (action == GRIPPER_ACTION_CLAMP) {
        int clamp_wait_1 = emm42_wait_gripper_clamp_settle(1, target_left, 15000, &finger1_real, &clamp_contact_1, &clamp_current_1);
        int clamp_wait_3 = emm42_wait_gripper_clamp_settle(3, target_right, 15000, &finger3_real, &clamp_contact_3, &clamp_current_3);
        if (clamp_wait_1 != 0 || clamp_wait_3 != 0) {
            gripper_restore_or_hold_offsets(original_finger_offset, original_arm_offset);
            g_gripper_status.result = fail_result;
            g_gripper_status.fail_reason = (clamp_wait_1 == -2 || clamp_wait_3 == -2) ?
                GRIPPER_FAIL_CURRENT_TOO_HIGH : GRIPPER_FAIL_TIMEOUT;
            g_gripper_status.current_f1_ma = clamp_current_1;
            g_gripper_status.current_f3_ma = clamp_current_3;
            g_gripper_status.max_current_ma = max((int)clamp_current_1, (int)clamp_current_3);
            gripper_log_status(&g_gripper_status);
            return -1;
        }
    } else if (emm42_wait_motion_settle(1, target_left, 15000, &finger1_real) != 0 ||
               emm42_wait_motion_settle(3, target_right, 15000, &finger3_real) != 0) {
        gripper_restore_or_hold_offsets(original_finger_offset, original_arm_offset);
        g_gripper_status.result = fail_result;
        g_gripper_status.fail_reason = GRIPPER_FAIL_TIMEOUT;
        gripper_log_status(&g_gripper_status);
        return -1;
    }
    if (action == GRIPPER_ACTION_CLAMP) {
        int32_t hold_pos_1 = finger1_real;
        int32_t hold_pos_3 = finger3_real;
        if (emm42_hold_current_position(1, &hold_pos_1) == 0) {
            finger1_real = hold_pos_1;
        }
        if (emm42_hold_current_position(3, &hold_pos_3) == 0) {
            finger3_real = hold_pos_3;
        }
        g_gripper_status.current_f1_ma = clamp_current_1;
        g_gripper_status.current_f3_ma = clamp_current_3;
        g_gripper_status.max_current_ma = max((int)clamp_current_1, (int)clamp_current_3);
    } else {
        uint16_t current_1 = 0;
        uint16_t current_3 = 0;
        if (emm42_read_phase_current(1, &current_1) == 0) {
            g_gripper_status.current_f1_ma = current_1;
        }
        if (emm42_read_phase_current(3, &current_3) == 0) {
            g_gripper_status.current_f3_ma = current_3;
        }
        g_gripper_status.max_current_ma = max(g_gripper_status.current_f1_ma,
                                              g_gripper_status.current_f3_ma);
    }
#else
    const float jerk = 0.1f;
    const float v_finger = 250 * RPM_TO_SPEED;
    const float a_finger = 1.0f;
    scurve_t s;
    scurve_init(&s, 1.0f);
    scurve_setPositionOutput(&s, 0);
    scurve_setPositionTarget(&s, target_left - finger1_now);
    scurve_setVelocityStart(&s, 0);
    scurve_setVelocityStop(&s, 0);
    scurve_setVelocityMax(&s, v_finger);
    scurve_setAccelerationMax(&s, a_finger);
    scurve_setDecelerationMax(&s, a_finger);
    scurve_setJerkMax(&s, jerk);
    if (scurve_startProfile(&s) != CURVE_SUCCESS) {
        g_gripper_status.result = GRIPPER_RESULT_FAIL_MOTION_OR_TIMEOUT;
        g_gripper_status.fail_reason = GRIPPER_FAIL_NOT_IDLE;
        gripper_log_status(&g_gripper_status);
        return -1;
    }

    const int BLOCK_SIZE = 256;
    int32_t buffer_finger1[BLOCK_SIZE];
    int32_t buffer_finger3[BLOCK_SIZE];
    int index = 0;
    bool first_block = true;

    while (true) {
        scurve_state_e state = scurve_run(&s);
        if (state == CURVE_BUSY || state == CURVE_ONEND) {
            int32_t finger_offset = (int32_t)roundf(scurve_getPositionOutput(&s));
            buffer_finger1[index] = finger1_now + finger_offset;
            buffer_finger3[index] = finger3_now + finger_offset;
            index++;
            if (index >= BLOCK_SIZE) {
                if (send_data_two_block(1, buffer_finger1, 3, buffer_finger3,
                                        BLOCK_SIZE, &first_block, false, current) != 0) {
                    gripper_restore_or_hold_offsets(original_finger_offset, original_arm_offset);
                    g_gripper_status.result = fail_result;
                    g_gripper_status.fail_reason = GRIPPER_FAIL_TIMEOUT;
                    gripper_log_status(&g_gripper_status);
                    return -1;
                }
                index = 0;
            }
        } else {
            break;
        }
    }

    if (index > 0) {
        if (send_data_two_block(1, buffer_finger1, 3, buffer_finger3,
                                index, &first_block, false, current) != 0) {
            gripper_restore_or_hold_offsets(original_finger_offset, original_arm_offset);
            g_gripper_status.result = fail_result;
            g_gripper_status.fail_reason = GRIPPER_FAIL_TIMEOUT;
            gripper_log_status(&g_gripper_status);
            return -1;
        }
    }

    int finger1_result = wait_for_fifo_space_or_block(1, -1, &finger1_real, NULL, false);
    int finger3_result = wait_for_fifo_space_or_block(3, -1, &finger3_real, NULL, false);
    if (finger1_result != WAIT_MOTION_FINISH || finger3_result != WAIT_MOTION_FINISH) {
        gripper_restore_or_hold_offsets(original_finger_offset, original_arm_offset);
        g_gripper_status.result = fail_result;
        g_gripper_status.fail_reason = GRIPPER_FAIL_TIMEOUT;
        gripper_log_status(&g_gripper_status);
        return -1;
    }
#endif

    if (g_gripper_params.settle_ms > 0) {
        vTaskDelay(pdMS_TO_TICKS(g_gripper_params.settle_ms));
    }

    g_angles[0] = finger1_real;
    g_angles[2] = finger3_real;

    if (gripper_read_all_positions(g_gripper_status.end_pos) != 0) {
        gripper_restore_or_hold_offsets(original_finger_offset, original_arm_offset);
        g_gripper_status.result = fail_result;
        g_gripper_status.fail_reason = GRIPPER_FAIL_POS_READ_FAIL;
        gripper_log_status(&g_gripper_status);
        return -1;
    }

    mc.finger_offset[RIGHT] = g_gripper_status.end_pos[0] - mc.finger_zero[RIGHT];
    mc.finger_offset[LEFT] = g_gripper_status.end_pos[2] - mc.finger_zero[LEFT];

    int32_t left_error = abs(target_left - g_gripper_status.end_pos[0]);
    int32_t right_error = abs(target_right - g_gripper_status.end_pos[2]);
    g_gripper_status.left_error_mm = gripper_enc_to_mm(left_error);
    g_gripper_status.right_error_mm = gripper_enc_to_mm(right_error);
    g_gripper_status.min_error_mm = gripper_enc_to_mm(min(left_error, right_error));
    g_gripper_status.max_error_side_mm = gripper_enc_to_mm(max(left_error, right_error));
    g_gripper_status.asymmetry_mm = fabsf(g_gripper_status.left_error_mm - g_gripper_status.right_error_mm);
    g_gripper_status.end_width_mm = gripper_offset_to_width_mm(
        (finger_width_offset_from_motor(RIGHT,
             g_gripper_status.end_pos[0] - mc.finger_zero[RIGHT], mc.arm_offset[RIGHT]) +
         finger_width_offset_from_motor(LEFT,
             g_gripper_status.end_pos[2] - mc.finger_zero[LEFT], mc.arm_offset[LEFT])) / 2);
    g_gripper_status.elapsed_ms = (esp_timer_get_time() - start_us) / 1000;

    if (g_gripper_home_reference_valid && action == GRIPPER_ACTION_RELEASE) {
        int32_t finger1_drift = abs(g_gripper_status.end_pos[0] - g_gripper_home_reference[0]);
        int32_t finger3_drift = abs(g_gripper_status.end_pos[2] - g_gripper_home_reference[2]);
        g_gripper_status.drift_mm = gripper_enc_to_mm(max(finger1_drift, finger3_drift));
    }

    if (require_clamp_detection) {
        const int clamp_min_f1_ma = gripper_clamp_min_current_for_node(1);
        const int clamp_min_f3_ma = gripper_clamp_min_current_for_node(3);
        const int clamp_max_f1_ma = gripper_clamp_max_current_for_node(1);
        const int clamp_max_f3_ma = gripper_clamp_max_current_for_node(3);
        const float contact_max_mm = g_gripper_params.clamp_contact_max_mm > 0.0f ?
            g_gripper_params.clamp_contact_max_mm : EMM42_CLAMP_CONTACT_MAX_ERROR_MM;
        const bool reached_target = g_gripper_status.max_error_side_mm <= g_gripper_params.clamp_verify_window;
        const bool contact_position_ok =
            (clamp_contact_1 || clamp_contact_3) &&
            g_gripper_status.min_error_mm >= g_gripper_params.clamp_detect_error_mm &&
            g_gripper_status.max_error_side_mm <= contact_max_mm;
        const bool position_ok = reached_target || contact_position_ok;
        const bool current_ok = g_gripper_status.current_f1_ma >= clamp_min_f1_ma &&
            g_gripper_status.current_f3_ma >= clamp_min_f3_ma;

        if (g_gripper_status.current_f1_ma >= clamp_max_f1_ma ||
            g_gripper_status.current_f3_ma >= clamp_max_f3_ma) {
            g_gripper_status.result = fail_result;
            g_gripper_status.fail_reason = GRIPPER_FAIL_CURRENT_TOO_HIGH;
            gripper_log_status(&g_gripper_status);
            return -1;
        }
        if (!position_ok) {
            g_gripper_status.result = reached_target ? GRIPPER_RESULT_FAIL_EMPTY_CLAMP : fail_result;
            g_gripper_status.fail_reason =
                g_gripper_status.min_error_mm <= g_gripper_params.clamp_detect_error_mm ?
                GRIPPER_FAIL_EMPTY_CLAMP : GRIPPER_FAIL_DRIFT_OUT_OF_WINDOW;
            gripper_log_status(&g_gripper_status);
            return -1;
        }
        if (!current_ok) {
            g_gripper_status.result = GRIPPER_RESULT_FAIL_EMPTY_CLAMP;
            g_gripper_status.fail_reason = GRIPPER_FAIL_CURRENT_TOO_LOW;
            gripper_log_status(&g_gripper_status);
            return -1;
        }
    } else if (g_gripper_status.max_error_side_mm > g_gripper_params.release_verify_window) {
        g_gripper_status.result = fail_result;
        g_gripper_status.fail_reason = GRIPPER_FAIL_DRIFT_OUT_OF_WINDOW;
        gripper_log_status(&g_gripper_status);
        return -1;
    }

    g_gripper_status.result = ok_result;
    g_gripper_status.fail_reason = GRIPPER_FAIL_NONE;
    if (action == GRIPPER_ACTION_RELEASE && !g_gripper_home_reference_valid) {
        gripper_capture_home_reference(g_gripper_status.end_pos, false);
        g_gripper_status.drift_mm = 0.0f;
    }
    gripper_log_status(&g_gripper_status);
    return 0;
}

// 压缩并且发送运动路径 RS485_CMD_FIFO
// current_data和fixed_current二选一，当current_data==NULL时自动选择fixed_current
static int cmd_fifo(int node_id, int32_t *raw_date, uint8_t *current_data, int fixed_current, int length) 
{
#if EMM42_TEST_ENABLED
    (void)current_data;
    (void)fixed_current;
    if (node_id < 1 || node_id > 4 || raw_date == NULL || length <= 0) {
        return -1;
    }
    if (emm42_load_target_move((uint8_t)node_id, raw_date[length - 1]) != 0) {
        ESP_LOGE(TAG, "Emm42 node %d target move failed in FIFO shim", node_id);
        return -1;
    }
    return 0;
#else
    if(length > 256 || length <= 0){
        return -1;
    }
    const int MAX_FRAME_LENGTH = 128; // 至少104 + 5 + 额外的电流控制信息
    uint8_t frame[MAX_FRAME_LENGTH]; 
    int frame_length = MAX_FRAME_LENGTH - 5; // 可用输出缓冲大小
    int ret = compress_data(raw_date, current_data, fixed_current, length, &frame[4], &frame_length);
    if(ret != 0 || frame_length == 0){
        ESP_LOGE(TAG, "压缩数据失败，错误代码%d", ret);
    }
    // 构造指令
    // 通过向build_command_frame的data参数传递NULL，可以跳过复制数据的环节，使用预先放置的数据
    if (build_command_frame(node_id, RS485_CMD_FIFO, NULL, frame_length, frame) != frame_length + 5) {
        return -1;
    }

    // 发送数据
    int bytes_written = uart_write_bytes(RS485_UART_PORT, frame, frame_length + 5);
    if (bytes_written != frame_length + 5) {
        ESP_LOGE(TAG, "cmd_fifo发送命令失败");
    }

    // 接收响应
    const int RESPONSE_FRAME_LENGTH = 5;
    uint8_t response[RESPONSE_FRAME_LENGTH];
    int response_length = receive_response(response, sizeof(response));
    if (response_length < RESPONSE_FRAME_LENGTH) {
        ESP_LOGE(TAG, "cmd_fifo接收响应失败");
        return -1;
    }
    
    // 检查响应
    if (parse_other_response(response) != 0) {
        return -1;
    }
    return 0;
#endif
}

// ----------------------------------- 回零点 -----------------------------------
// 计算旋转臂最短路径目标位置函数
static int32_t calculate_arm_target(int32_t current_pos, int32_t target_zero, int32_t full_steps)
{
    // 1. 映射当前位置到单圈范围 [0, full_steps)
    int32_t current_normalized = current_pos % full_steps;
    if (current_normalized < 0) current_normalized += full_steps;
    
    // 2. 映射目标零点到单圈范围
    int32_t target_normalized = target_zero % full_steps;
    if (target_normalized < 0) target_normalized += full_steps;
    
    // 3. 计算两个可能方向的差值
    int32_t diff_forward = target_normalized - current_normalized;
    int32_t diff_backward = (target_normalized > current_normalized) ? 
        (target_normalized - full_steps - current_normalized) : 
        (full_steps - current_normalized + target_normalized);
    
    // 4. 选择最短路径
    int32_t min_diff = (abs(diff_forward) < abs(diff_backward)) ? 
        diff_forward : diff_backward;
    
    // 5. 计算最终目标位置
    return current_pos + min_diff;
}

static int32_t calculate_arm_home_equivalent_target(int32_t current_pos, int32_t arm_zero)
{
    const int32_t candidates[3] = {
        calculate_arm_target(current_pos, arm_zero, EMM42_ENCODER_PER_REV),
        calculate_arm_target(current_pos, arm_zero + EMM42_ENCODER_PER_180_DEG, EMM42_ENCODER_PER_REV),
        calculate_arm_target(current_pos, arm_zero - EMM42_ENCODER_PER_180_DEG, EMM42_ENCODER_PER_REV),
    };

    int32_t best_target = candidates[0];
    int32_t best_delta = abs(candidates[0] - current_pos);
    for (int i = 1; i < 3; i++) {
        int32_t delta = abs(candidates[i] - current_pos);
        if (delta < best_delta) {
            best_delta = delta;
            best_target = candidates[i];
        }
    }
    return best_target;
}

static bool arm_offset_is_near_quarter_turn(int32_t arm_offset)
{
    const int32_t tolerance = (int32_t)(EMM42_ENCODER_PER_DEG * 12.0f);
    int32_t normalized = arm_offset % EMM42_ENCODER_PER_REV;
    if (normalized > EMM42_ENCODER_PER_180_DEG) {
        normalized -= EMM42_ENCODER_PER_REV;
    } else if (normalized < -EMM42_ENCODER_PER_180_DEG) {
        normalized += EMM42_ENCODER_PER_REV;
    }
    return abs(abs(normalized) - EMM42_ENCODER_PER_90_DEG) <= tolerance;
}

static int32_t arm_offset_normalize_signed(int32_t arm_offset)
{
    int32_t normalized = arm_offset % EMM42_ENCODER_PER_REV;
    if (normalized > EMM42_ENCODER_PER_180_DEG) {
        normalized -= EMM42_ENCODER_PER_REV;
    } else if (normalized < -EMM42_ENCODER_PER_180_DEG) {
        normalized += EMM42_ENCODER_PER_REV;
    }
    return normalized;
}

static bool arm_offset_is_near_home(int32_t arm_offset)
{
    const int32_t tolerance = (int32_t)(EMM42_ENCODER_PER_DEG * 12.0f);
    int32_t normalized = arm_offset_normalize_signed(arm_offset);
    return abs(normalized) <= tolerance || abs(abs(normalized) - EMM42_ENCODER_PER_180_DEG) <= tolerance;
}

static bool arm_separation_is_safe_for_sync(int32_t right_arm_offset, int32_t left_arm_offset)
{
    const int32_t min_safe_separation = (int32_t)(EMM42_ENCODER_PER_DEG * 80.0f);
    const int32_t max_safe_separation = (int32_t)(EMM42_ENCODER_PER_DEG * 100.0f);
    // Left and right arm encoders are mechanically mirrored. Convert left arm
    // to the same physical sign before checking the real arm separation.
    int32_t diff = abs(arm_offset_normalize_signed(right_arm_offset + left_arm_offset));
    return diff >= min_safe_separation && diff <= max_safe_separation;
}

static int32_t lerp_i32(int32_t start, int32_t end, int sample, int sample_count)
{
    int64_t delta = (int64_t)end - (int64_t)start;
    return start + (int32_t)((delta * sample + sample_count / 2) / sample_count);
}

static bool sync_flip_path_is_safe(int32_t right_start, int32_t left_start,
                                   int32_t right_end, int32_t left_end,
                                   int free_side)
{
    const int samples = 8;
    for (int i = 0; i <= samples; i++) {
        int32_t right = lerp_i32(right_start, right_end, i, samples);
        int32_t left = lerp_i32(left_start, left_end, i, samples);
        int32_t right_offset = right - mc.arm_zero[RIGHT];
        int32_t left_offset = left - mc.arm_zero[LEFT];

        if (!arm_separation_is_safe_for_sync(right_offset, left_offset)) {
            ESP_LOGW(TAG,
                     "[motion] sync flip unsafe separation sample=%d/%d right=%ld left=%ld physical_diff=%ld",
                     i, samples, (long)right_offset, (long)left_offset,
                     (long)arm_offset_normalize_signed(right_offset + left_offset));
            return false;
        }

        int32_t free_offset = (free_side == RIGHT) ? right_offset : left_offset;
        int32_t other_offset = (free_side == RIGHT) ? left_offset : right_offset;
        if (arm_offset_is_near_quarter_turn(free_offset) &&
            !arm_offset_is_near_home(other_offset)) {
            ESP_LOGW(TAG,
                     "[motion] sync flip unsafe open-finger clearance sample=%d/%d free_side=%s free=%ld other=%ld",
                     i, samples, free_side == RIGHT ? "right" : "left",
                     (long)free_offset, (long)other_offset);
            return false;
        }
    }
    return true;
}

// 辅助函数：等待FIFO有足够空间、堵转、耗尽数据自然停止
#define WAIT_BLOCK         2
#define WAIT_MOTION_FINISH 3
static int wait_for_fifo_space_or_block(int node_id, int required_space, 
                                        int32_t *pos, int32_t *error, bool exit_on_block) {
    StatResponse response;
    int64_t start_time = esp_timer_get_time();
    if(error) *error = 0;
#if EMM42_TEST_ENABLED
    (void)required_space;
    (void)exit_on_block;
    while (esp_timer_get_time() - start_time < 15000 * 1000) {
        if (cmd_stat(node_id, &response) != 0) {
            return -1;
        }
        if (pos) {
            *pos = response.position;
        }
        if (error && response.pos_error > *error) {
            *error = response.pos_error;
        }
        if (response.run_status == false) {
            return WAIT_MOTION_FINISH;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    ESP_LOGE(TAG, "Emm42 wait node %d motion finish timeout", node_id);
    return -1;
#else
    // 256个数据，对应时间是51.2ms，此处超时设置为100ms
    while (esp_timer_get_time() - start_time < 100*1000) {
        // 获取状态
        if (cmd_stat(node_id, &response) != 0) {
            return -1;
        }
        // 记录当前位置
        if(pos){
            *pos = response.position;
        }
        // 记录最大误差
        if(error){
            if(response.pos_error > *error){
                *error = response.pos_error;
            }
            // ESP_LOGI(TAG, "node=%d, error=%ld", node_id, *error);
        }
        // 是否堵转?
        if(exit_on_block && response.block){
            ESP_LOGI(TAG, "%d号电机堵转", node_id);
            return WAIT_BLOCK; 
        }
        // 是否耗尽数据停止？
        if(response.run_status == false){
            return WAIT_MOTION_FINISH;
        }
        // FIFO中是否有充足空间？
        if(required_space > 0){
            // FIFO剩余空间 = FIFO总容量 - 当前数据量
            // FIFO总容量为512 (2 * BLOCK_SIZE)
            int free_space = 512 - response.fifo_count;
            if (free_space >= required_space) {
                return 0; // 有足够空间
            }
        }
        
        vTaskDelay(1);
    }
    ESP_LOGE(TAG, "等待FIFO空间超时");
    return -1;
}
// 辅助函数：发送数据块并处理同步,完成后返回当前位置信息
#endif
#if EMM42_TEST_ENABLED
}
#endif
static int send_data_block(int node_id, int32_t *data, int length, bool *first_block, 
                           bool stop_when_block, int current, int32_t *pos) {
    if (*first_block){
        // 如果是第一个块，需要清空FIFO
        if (cmd_clear_fifo(node_id) != 0) {
            ESP_LOGE(TAG, "清空FIFO失败");
            return -1;
        }
    } else {
        // 如果不是第一个块，需要等待FIFO有足够空间
        int wait_result = wait_for_fifo_space_or_block(node_id, length, pos, NULL, stop_when_block);
        if (wait_result != 0) {
            return wait_result;
        }
    }
    // 发送数据
    if (cmd_fifo(node_id, data, NULL, current, length) != 0) {
        ESP_LOGE(TAG, "发送FIFO数据失败");
        return -1;
    }
    
    // 第一次发送后立即同步
    if (*first_block) {
        if (cmd_sync(1<<node_id, stop_when_block) != 0) {
            ESP_LOGE(TAG, "发送同步命令失败");
            return -1;
        }
        *first_block = false;
    }
    
    return 0;
}
// 
static int send_data_two_block(int node_id_1, int32_t *data_1, int node_id_2, int32_t *data_2, 
                               int length, bool *first_block, 
                               bool stop_when_block, int current) {
    if (*first_block){
        // 如果是第一个块，需要清空FIFO
        if (cmd_clear_fifo(node_id_1) != 0 || cmd_clear_fifo(node_id_2) != 0) {
            ESP_LOGE(TAG, "清空FIFO失败");
            return -1;
        }
    } else {
        // 如果不是第一个块，需要等待FIFO有足够空间
        int wait_result_1 = wait_for_fifo_space_or_block(node_id_1, length, NULL, NULL, stop_when_block);
        int wait_result_2 = wait_for_fifo_space_or_block(node_id_2, length, NULL, NULL, stop_when_block);
        if (wait_result_1 != 0 || wait_result_2 != 0) {
            return -1;
        }
    }
    
    // 发送数据
    int cmd_fifo_result_1 = cmd_fifo(node_id_1, data_1, NULL, current, length);
    int cmd_fifo_result_2 = cmd_fifo(node_id_2, data_2, NULL, current, length);
    if (cmd_fifo_result_1 != 0 || cmd_fifo_result_2 != 0) {
        ESP_LOGE(TAG, "发送FIFO数据失败");
        return -1;
    }
    
    // 第一次发送后立即同步
    if (*first_block) {
        int node_id_mask = (1<<node_id_1) | (1<<node_id_2);
        if (cmd_sync(node_id_mask, stop_when_block) != 0) {
            ESP_LOGE(TAG, "发送同步命令失败");
            return -1;
        }
        *first_block = false;
    }
    
    return 0;
}

static int move_one_finger(int node_id, int current, int32_t start, int32_t stop,
    float accel, float jerk, float speed, int32_t *final_pos)
{
    if(node_id != 1 && node_id != 3){
        return -1;
    }

    // 初始化S曲线规划器
    scurve_t s;
    scurve_init(&s, 1.0f);
    scurve_setPositionOutput(&s, 0);
    scurve_setPositionTarget(&s, stop - start);
    scurve_setVelocityStart(&s, 0);
    scurve_setVelocityStop(&s, 0);
    scurve_setVelocityMax(&s, speed);
    scurve_setAccelerationMax(&s, accel);
    scurve_setDecelerationMax(&s, accel);
    scurve_setJerkMax(&s, jerk);

    if (scurve_startProfile(&s) != CURVE_SUCCESS) {
        ESP_LOGE(TAG, "S曲线规划器参数有误");
        return -1;
    }

    const int BLOCK_SIZE = 256;
    int32_t buffer[BLOCK_SIZE];
    int index = 0;
    bool first_block = true;  // 标记是否为第一个数据块

    while(true){
        scurve_state_e state = scurve_run(&s);
        if (state == CURVE_BUSY || state == CURVE_ONEND) {
            int32_t pos = start + (int32_t)roundf(scurve_getPositionOutput(&s));
            buffer[index++] = pos;
            
            // 缓冲区满时发送数据
            if (index >= BLOCK_SIZE) {
                int result = send_data_block(node_id, buffer, BLOCK_SIZE, &first_block, true, current, final_pos);
                if (result != 0) {
                    return result; // 堵转或者错误时返回
                }
                index = 0;
            }
        } else {
            break;
        }
    }
    
    // 处理剩余数据
    if (index > 0) {
        int result = send_data_block(node_id, buffer, index, &first_block, true, current, final_pos);
        if (result != 0) {
            return result;
        }
    }
    // 等待自然停止、或者堵转停止
    return wait_for_fifo_space_or_block(node_id, -1, final_pos,  NULL, true);
}

static int move_arm_and_finger(int finger_node_id, int current, 
    int32_t start_arm, int32_t start_finger, int32_t arm_offset,
    float accel, float jerk, float speed)
{
    if(finger_node_id != 1 && finger_node_id != 3){
        return -1;
    }
    int arm_node_id = finger_node_id + 1;
    int side = (finger_node_id == 1) ? RIGHT : LEFT;

    // 初始化S曲线规划器
    scurve_t s;
    scurve_init(&s, 1.0f);
    scurve_setPositionOutput(&s, 0);
    scurve_setPositionTarget(&s, arm_offset);
    scurve_setVelocityStart(&s, 0);
    scurve_setVelocityStop(&s, 0);
    scurve_setVelocityMax(&s, speed);
    scurve_setAccelerationMax(&s, accel);
    scurve_setDecelerationMax(&s, accel);
    scurve_setJerkMax(&s, jerk);

    if (scurve_startProfile(&s) != CURVE_SUCCESS) {
        ESP_LOGE(TAG, "S曲线规划器参数有误");
        return -1;
    }

    const int BLOCK_SIZE = 256;
    int32_t buffer_arm[BLOCK_SIZE];
    int32_t buffer_finger[BLOCK_SIZE];
    int index = 0;
    bool first_block = true;  // 标记是否为第一个数据块

    while(true){
        scurve_state_e state = scurve_run(&s);
        if (state == CURVE_BUSY || state == CURVE_ONEND) {
            int32_t offset = roundf(scurve_getPositionOutput(&s));
            // 减速比为2:1
            int32_t pos_arm = start_arm + offset;
            int32_t pos_finger = start_finger + arm_finger_coupling_offset(side, offset);
            buffer_arm[index] = pos_arm;
            buffer_finger[index] = pos_finger;
            index++;
            // 缓冲区满时发送数据
            if (index >= BLOCK_SIZE) {
                if(send_data_two_block(arm_node_id, buffer_arm, finger_node_id, buffer_finger,
                                    BLOCK_SIZE, &first_block, true, current) != 0){
                    return -1;
                }
                index = 0;
            }
        } else {
            break;
        }
    }
    
    // 处理剩余数据
    if (index > 0) {
        if(send_data_two_block(arm_node_id, buffer_arm, finger_node_id, buffer_finger,
                           index, &first_block, true, current) != 0){
            return -1;
        }
    }
    // 等待自然停止、或者堵转停止
    int arm_result = wait_for_fifo_space_or_block(arm_node_id, -1, NULL, NULL, true);
    int finger_result = wait_for_fifo_space_or_block(finger_node_id, -1, NULL, NULL, true);
    if(arm_result == WAIT_MOTION_FINISH && finger_result == WAIT_MOTION_FINISH){
        return 0;
    }else{
        return -1;
    }
}

void enable_all(void)
{
    for(int i = 1; i <= 4; i++){
        if (cmd_enable(i) != 0){
            ESP_LOGE(TAG, "使能%d号电机失败", i);
        }
    }
}

void disable_all(void)
{
    for(int i = 1; i <= 4; i++){
        if (cmd_disable(i) != 0){
            ESP_LOGE(TAG, "禁用%d号电机失败", i);
        }
    }
}

int cmd_zero(void) 
{
#if EMM42_TEST_ENABLED
    ESP_LOGW(TAG, "Emm42 soft zero: manually place robot at the repeatable gh reference pose before clicking home.");
    enable_all();

    int32_t pos[4] = {0};
    for (int i = 1; i <= 4; i++) {
        if (cmd_get_pos(i, &pos[i - 1]) != 0) {
            ESP_LOGE(TAG, "Emm42 soft zero failed: node %d position unreadable", i);
            return -1;
        }
    }

    // Treat `gh` as a pure reference pose. Commands `gr`/`gc` will then move to
    // the saved `1`/`2` targets as offsets relative to this reference.
    mc.finger_zero[0]   = pos[0];
    mc.arm_zero[0]      = pos[1];
    mc.finger_zero[1]   = pos[2];
    mc.arm_zero[1]      = pos[3];
    mc.finger_offset[0] = 0;
    mc.finger_offset[1] = 0;
    mc.arm_offset[0]    = 0;
    mc.arm_offset[1]    = 0;
    mc.init = true;
    gripper_init_params_if_needed();
    gripper_clear_stop_request();

    ESP_LOGI(TAG, "Emm42 soft zero done: f1=%ld arm2=%ld f3=%ld arm4=%ld",
             (long)pos[0], (long)pos[1], (long)pos[2], (long)pos[3]);
    return 0;
#else
    // 无限位回零电流，取值范围0-7，
    // 对应的百分比为100% * (1 + current_low) / 8
    const int current_low = 0; // 12.5%
    const int current_high = mcfg.max_current;

    const float accel = 0.02f;
    const float jerk = 0.02f;
    const float speed_slow = 50 * RPM_TO_SPEED;
    const float speed_fast = 150 * RPM_TO_SPEED;
    // 禁用全部电机
    disable_all();
    // ----------------- 手指1回零 -----------------
    // 同时使能手指1和旋转臂2
    for(int i = 1; i <= 2; i++){
        if (cmd_enable(i) != 0){
            return -1;
        }
    }
    int32_t finger1_pos_old, current_finger1_pos;
    if(cmd_get_pos(1, &finger1_pos_old) != 0){
        return -1;
    }
    if(move_one_finger(1, current_low, finger1_pos_old, finger1_pos_old-10000, 
                      accel, jerk, speed_slow, &current_finger1_pos) != WAIT_BLOCK){
        ESP_LOGE(TAG, "手指1未检测到堵转事件");
        return -1;
    }

    int32_t motion_distance = current_finger1_pos - finger1_pos_old;
    ESP_LOGI(TAG, "手指1回零移动距离: %ld, 当前位置: %ld", motion_distance, current_finger1_pos);
    
    if (abs(motion_distance) > 9500) {
        ESP_LOGE(TAG, "手指1移动距离过长，回零失败");
        return -1;
    }

    // 补偿偏移
    finger1_pos_old = current_finger1_pos;
    current_finger1_pos += mcfg.offset_finger1_zero;
    if(move_one_finger(1, current_high, finger1_pos_old, current_finger1_pos, 
                       accel, jerk, speed_slow, NULL) != WAIT_MOTION_FINISH){
        ESP_LOGE(TAG, "手指1补偿偏移失败");
        return -1;
    }

    // 获取旋转臂2当前位置
    int32_t arm2_old;
    if(cmd_get_pos(2, &arm2_old) != 0){
        return -1;
    }
    
    // 计算旋转臂2目标位置（考虑多圈）
    int32_t arm2_zero_pos = calculate_arm_target(arm2_old, mcfg.arm2_zero, EMM42_ENCODER_PER_REV);
    int32_t arm2_offset = arm2_zero_pos - arm2_old;
    int32_t finger1_target = current_finger1_pos + arm_finger_coupling_offset(RIGHT, arm2_offset);
    if(arm2_offset != 0){
        if(move_arm_and_finger(1, current_high, 
                               arm2_old, current_finger1_pos, arm2_offset,
                               accel, jerk, speed_fast) != 0){
            ESP_LOGE(TAG, "旋转臂2回零点失败");
            return -1;
        }
    }
    
    // ----------------- 手指2回零 -----------------
    // 同时使能手指3和旋转臂4
    for(int i = 3; i <= 4; i++){
        if (cmd_enable(i) != 0){
            return -1;
        }
    }
    int32_t finger3_pos_old, current_finger3_pos;
    if(cmd_get_pos(3, &finger3_pos_old) != 0){
        return -1;
    }
    if(move_one_finger(3, current_low, finger3_pos_old, finger3_pos_old-10000, 
                      accel, jerk, speed_slow, &current_finger3_pos) != WAIT_BLOCK){
        ESP_LOGE(TAG, "手指3未检测到堵转事件");
        return -1;
    }

    motion_distance = current_finger3_pos - finger3_pos_old;
    ESP_LOGI(TAG, "手指3回零移动距离: %ld, 当前位置: %ld", motion_distance, current_finger3_pos);
    
    if (abs(motion_distance) > 9500) {
        ESP_LOGE(TAG, "手指3移动距离过长，回零失败");
        return -1;
    }

    // 补偿偏移
    finger3_pos_old = current_finger3_pos;
    current_finger3_pos += mcfg.offset_finger3_zero;
    if(move_one_finger(3, current_high, finger3_pos_old, current_finger3_pos, 
                       accel, jerk, speed_slow, NULL) != WAIT_MOTION_FINISH){
        ESP_LOGE(TAG, "手指3补偿偏移失败");
        return -1;
    }

    // 获取旋转臂4当前位置
    int32_t arm4_old;
    if(cmd_get_pos(4, &arm4_old) != 0){
        return -1;
    }
    
    // 计算旋转臂4目标位置（考虑多圈）
    int32_t arm4_zero_pos = calculate_arm_target(arm4_old, mcfg.arm4_zero, EMM42_ENCODER_PER_REV);
    int32_t arm4_offset = arm4_zero_pos - arm4_old;
    int32_t finger3_target = current_finger3_pos + arm_finger_coupling_offset(LEFT, arm4_offset);
    if(arm4_offset != 0){
        if(move_arm_and_finger(3, current_high, 
                               arm4_old, current_finger3_pos, arm4_offset,
                               accel, jerk, speed_fast) != 0){
            ESP_LOGE(TAG, "旋转臂4回零点失败");
            return -1;
        }
    }
  
    ESP_LOGI(TAG, "回零点成功:");
    ESP_LOGI(TAG, "  手指1位置: %ld", finger1_target);
    ESP_LOGI(TAG, "  旋转臂2位置: %ld", arm2_zero_pos);
    ESP_LOGI(TAG, "  手指3位置: %ld", finger3_target);
    ESP_LOGI(TAG, "  旋转臂4位置: %ld", arm4_zero_pos);

    // 初始化运动控制
    mc.finger_zero[0]   = finger1_target;
    mc.arm_zero[0]      = arm2_zero_pos;
    mc.finger_zero[1]   = finger3_target;
    mc.arm_zero[1]      = arm4_zero_pos;
    mc.finger_offset[0] = 0;
    mc.finger_offset[1] = 0;
    mc.arm_offset[0]    = 0;
    mc.arm_offset[1]    = 0;
    mc.init = true;

    return 0;
#endif
}

// ----------------------------------- 夹紧、松开魔方 -----------------------------------
// 移动两个手指
static int move_two_finger_raw(int32_t target, int *error, int current) 
{
    if (!mc.init) {
        ESP_LOGE(TAG, "需要先调用cmd_zero");
        return -1;
    }
    if(error == NULL &&
       finger_width_offset_from_motor(RIGHT, mc.finger_offset[RIGHT], mc.arm_offset[RIGHT]) == target &&
       finger_width_offset_from_motor(LEFT, mc.finger_offset[LEFT], mc.arm_offset[LEFT]) == target ){
        ESP_LOGI(TAG, "two fingers already at target");
        return 0;
    }
    if(finger_width_offset_from_motor(RIGHT, mc.finger_offset[RIGHT], mc.arm_offset[RIGHT]) == target &&
       finger_width_offset_from_motor(LEFT, mc.finger_offset[LEFT], mc.arm_offset[LEFT]) == target ){
        // 已经在指定位置了，无需处理
        *error = 512; // 随便报一个误差，防止后续代码报错
        ESP_LOGI(TAG, "两个手指已经处于指定位置");
        return 0;
    }
    int32_t finger1_now = mc.finger_zero[0] + mc.finger_offset[0];
    int32_t finger3_now = mc.finger_zero[1] + mc.finger_offset[1];

    mc.finger_offset[RIGHT] = finger_motor_offset_from_width(RIGHT, target, mc.arm_offset[RIGHT]);
    mc.finger_offset[LEFT] = finger_motor_offset_from_width(LEFT, target, mc.arm_offset[LEFT]);
    
    int32_t finger1_target = mc.finger_zero[0] + mc.finger_offset[0];
    int32_t finger3_target = mc.finger_zero[1] + mc.finger_offset[1];
    
    // 这个函数不会频繁调用，对性能影响很小
    // 初始化S曲线规划器，处于简化代码考虑，使用固定参数
    const float jerk = 0.1f;
    const float v_finger = 250 * RPM_TO_SPEED;
    const float a_finger = 1.0f;
    scurve_t s;
    scurve_init(&s, 1.0f);
    scurve_setPositionOutput(&s, 0);
    scurve_setPositionTarget(&s, finger1_target - finger1_now);
    scurve_setVelocityStart(&s, 0);
    scurve_setVelocityStop(&s, 0);
    scurve_setVelocityMax(&s, v_finger);
    scurve_setAccelerationMax(&s, a_finger);
    scurve_setDecelerationMax(&s, a_finger);
    scurve_setJerkMax(&s, jerk);

    if (scurve_startProfile(&s) != CURVE_SUCCESS) {
        ESP_LOGE(TAG, "S曲线规划器参数有误");
        return -1;
    }

    const int BLOCK_SIZE = 256;
    int32_t buffer_finger1[BLOCK_SIZE];
    int32_t buffer_finger3[BLOCK_SIZE];
    int index = 0;
    bool first_block = true;  // 标记是否为第一个数据块

    while(true){
        scurve_state_e state = scurve_run(&s);
        if (state == CURVE_BUSY || state == CURVE_ONEND) {
            int32_t finger_offset = roundf(scurve_getPositionOutput(&s));
            buffer_finger1[index] = finger1_now + finger_offset;
            buffer_finger3[index] = finger3_now + finger_offset;
            index++;
            // 缓冲区满时发送数据
            if (index >= BLOCK_SIZE) {
                if(send_data_two_block(1, buffer_finger1, 3, buffer_finger3,
                                    BLOCK_SIZE, &first_block, false, current) != 0){
                    return -1;
                }
                index = 0;
            }
        } else {
            break;
        }
    }
    
    // 处理剩余数据
    if (index > 0) {
        if(send_data_two_block(1, buffer_finger1, 3, buffer_finger3,
                               index, &first_block, false, current) != 0){
            return -1;
        }
    }
    // 等待自然停止、或者堵转停止
    int32_t finger1_real = 0, finger3_real = 0;
    int finger1_result = wait_for_fifo_space_or_block(1, -1, &finger1_real, NULL, false);
    int finger3_result = wait_for_fifo_space_or_block(3, -1, &finger3_real, NULL, false);
    int finger1_error = abs(finger1_target - finger1_real);
    int finger3_error = abs(finger3_target - finger3_real);
    // ESP_LOGI(TAG, "手指1位置误差: %d, 手指3位置误差: %d", finger1_error, finger3_error);
    if(error){
        *error = min(finger1_error, finger3_error);
    }
    if(finger1_result == WAIT_MOTION_FINISH && finger3_result == WAIT_MOTION_FINISH){
        return 0;
    }else{
        return -1;
    }
}
// 手指初始化位置
int two_finger_init(void) 
{   
    gripper_init_params_if_needed();
    return gripper_move_and_verify(GRIPPER_ACTION_RELEASE,
                                   g_gripper_params.finger_init,
                                   mcfg.max_current,
                                   GRIPPER_RESULT_OK_RELEASE,
                                   GRIPPER_RESULT_FAIL_MOTION_OR_TIMEOUT,
                                   g_gripper_params.release_verify_window,
                                   false,
                                   0,
                                   0);
}

int two_finger_prepare(void)
{
    gripper_init_params_if_needed();
    return gripper_move_and_verify(GRIPPER_ACTION_PREPARE,
                                   g_gripper_params.finger_clamp,
                                   mcfg.max_current,
                                   GRIPPER_RESULT_OK_RELEASE,
                                   GRIPPER_RESULT_FAIL_MOTION_OR_TIMEOUT,
                                   g_gripper_params.release_verify_window,
                                   false,
                                   0,
                                   0);
}

// 手指夹紧
int two_finger_clamp(void) 
{
    gripper_init_params_if_needed();
    return gripper_move_and_verify(GRIPPER_ACTION_CLAMP,
                                   g_gripper_params.finger_clamp,
                                   mcfg.clamp_current,
                                   GRIPPER_RESULT_OK_CLAMP_WITH_OBJECT,
                                   GRIPPER_RESULT_FAIL_MOTION_OR_TIMEOUT,
                                   g_gripper_params.clamp_verify_window,
                                   true,
                                   0,
                                   0);
}

// ----------------------------------- 运动轨迹控制代码 -----------------------------------
// 同时控制4个电机
// 全部电机配置为堵转后电流减半，防止损坏部件
// 每发完一个block，控制程序都会检查上一个block的控制误差，超标后会触发堵转保护
// TODO检查误差是否超标
static int send_data_four_block(int32_t data[4][256], int length, bool *first_block, 
                                int arm_current, uint8_t finger_current_1[256], uint8_t finger_current_3[256], 
                                int32_t error[4]) 
{
    if (*first_block){
        // 如果是第一个块，需要清空FIFO
        for(int i=1; i<=4; i++){
            if (cmd_clear_fifo(i) != 0) {
                ESP_LOGE(TAG, "清空电机控制板%d的FIFO失败", i);
                return -1;
            }
        }
    } else {
        // 如果不是第一个块，需要等待FIFO有足够空间
        for(int i=4; i>=1; i--){
            int wait_result = wait_for_fifo_space_or_block(i, length, NULL, &error[i-1], false);
            if (wait_result != 0) {
                ESP_LOGE(TAG, "等待电机控制板%d的FIFO有足够空间时出错，错误代码%d", i, wait_result);
                return -1;
            }
        }
    }
    // 发送数据
    int result[4];
    result[0] = cmd_fifo(1, data[0], finger_current_1, 0, length);
    result[1] = cmd_fifo(2, data[1], NULL, arm_current, length);
    result[2] = cmd_fifo(3, data[2], finger_current_3, 0, length);
    result[3] = cmd_fifo(4, data[3], NULL, arm_current, length);
    for(int i=0; i<4; i++){
        if (result[i] != 0) {
            ESP_LOGE(TAG, "发送电机控制板%d的FIFO数据失败", i+1);
            return -1;
        }
    }

    // 第一次发送后立即同步
    if (*first_block) {
        const int node_id_mask = (1<<1) | (1<<2) | (1<<3) | (1<<4);
        if (cmd_sync(node_id_mask, false) != 0) {
            ESP_LOGE(TAG, "发送同步命令失败");
            return -1;
        }
        *first_block = false;
    }
    
    return 0;
}

#define DIR_N90   0
#define DIR_90    1
#define DIR_180   2

#define TYPE_ARM_BACK      0
#define TYPE_TWIST         1
#define TYPE_FLIP          2
#define TYPE_FLIP_ADJUST   3
#define TYPE_FLIP_SYNC     4
#define TYPE_FLIP_SYNC_DELAYED 5

#define RIGHT_FINGER_1 0 // pos_offset[0] 右手指，1号
#define RIGHT_ARM_2    1 // pos_offset[1] 右手臂，2号
#define LEFT_FINGER_3  2 // pos_offset[2] 左手指，3号
#define LEFT_ARM_4     3 // pos_offset[3] 左手臂，4号

typedef union {
    uint8_t cmd;
    struct{
        uint8_t type       : 3;
        uint8_t left_right : 1;
        uint8_t dir        : 2;
        uint8_t rsv        : 2;
    };
} motion_cmd;
static_assert(sizeof(motion_cmd) == 1);

static void motion_grip_state_reset(bool both_clamped)
{
    g_motion_grip_state_valid = true;
    g_motion_side_clamped[RIGHT] = both_clamped;
    g_motion_side_clamped[LEFT] = both_clamped;
}

static void motion_grip_state_invalidate(void)
{
    g_motion_grip_state_valid = false;
}

static bool motion_grip_state_can_skip_keep_clamp(int keep_side)
{
    return g_motion_grip_state_valid &&
           (keep_side == RIGHT || keep_side == LEFT) &&
           g_motion_side_clamped[keep_side];
}

static void motion_grip_state_mark_clamped(int side)
{
    if (side == RIGHT || side == LEFT) {
        g_motion_grip_state_valid = true;
        g_motion_side_clamped[side] = true;
    }
}

static void motion_grip_state_mark_open(int side)
{
    if (side == RIGHT || side == LEFT) {
        g_motion_grip_state_valid = true;
        g_motion_side_clamped[side] = false;
    }
}

static void motion_grip_state_update_after_cmd(motion_cmd cmd)
{
    if (!g_motion_grip_state_valid) {
        return;
    }
    const int other_side = (cmd.left_right == RIGHT) ? LEFT : RIGHT;
    switch (cmd.type) {
        case TYPE_ARM_BACK:
            motion_grip_state_mark_open(cmd.left_right);
            motion_grip_state_mark_clamped(other_side);
            break;
        case TYPE_FLIP:
        case TYPE_FLIP_ADJUST:
        case TYPE_FLIP_SYNC:
            motion_grip_state_mark_clamped(cmd.left_right);
            motion_grip_state_mark_open(other_side);
            break;
        case TYPE_FLIP_SYNC_DELAYED:
            // DSF names the free/open side. The opposite side stays clamped.
            motion_grip_state_mark_open(cmd.left_right);
            motion_grip_state_mark_clamped(other_side);
            break;
        case TYPE_TWIST:
            motion_grip_state_mark_clamped(cmd.left_right);
            break;
        default:
            motion_grip_state_invalidate();
            break;
    }
}

// 从控制板加载位置数据
// 返回 0：成功，后面还有数据
// 返回 1：成功，最后一个数据
// 返回其他：失败
static int get_pos_from_table(int32_t pos_offset[4], uint8_t *finger_1_current, uint8_t *finger_3_current, int i, motion_cmd cmd)
{
    int status = -1;
    if(cmd.type == TYPE_ARM_BACK){
        // 单侧手臂空转90°，手指避开魔方
        // .type = TYPE_ARM_BACK, .left_right = LEFT/RIGHT
        int len = mcfg.table_no_load.len;
        int32_t pos_arm = mcfg.table_no_load.arm[i];
        // 从数组中取出相对开始位置的偏移量
        if(cmd.left_right == RIGHT){
            pos_offset[RIGHT_ARM_2]    = pos_arm    + mc.arm_offset[RIGHT];
            pos_offset[RIGHT_FINGER_1] = finger_motor_offset_from_width(
                RIGHT, 0, pos_offset[RIGHT_ARM_2]);
            pos_offset[LEFT_FINGER_3]  = mc.finger_offset[LEFT];
            pos_offset[LEFT_ARM_4]     = mc.arm_offset[LEFT];
        }else{
            pos_offset[RIGHT_FINGER_1] = mc.finger_offset[RIGHT];
            pos_offset[RIGHT_ARM_2]    = mc.arm_offset[RIGHT];
            pos_offset[LEFT_ARM_4]     = pos_arm    + mc.arm_offset[LEFT];
            pos_offset[LEFT_FINGER_3] = finger_motor_offset_from_width(
                LEFT, 0, pos_offset[LEFT_ARM_4]);
        }
        // 判断是否处于夹紧状态，如果是，减小电流
        int finger_1_offset = finger_width_offset_from_motor(
            RIGHT, pos_offset[RIGHT_FINGER_1], pos_offset[RIGHT_ARM_2]);
        *finger_1_current = finger_1_offset > mcfg.finger_init ? mcfg.max_current : mcfg.clamp_current;
        int finger_3_offset = finger_width_offset_from_motor(
            LEFT, pos_offset[LEFT_FINGER_3], pos_offset[LEFT_ARM_4]);
        *finger_3_current = finger_3_offset > mcfg.finger_init ? mcfg.max_current : mcfg.clamp_current;
        if(i < len - 1){
            // 增大对侧(对侧，其他分支有本侧的，注意区分)手指的驱动电流，减小魔方“低头”的现象
            uint8_t curr = mcfg.single_clamp_current;
            if(cmd.left_right == RIGHT){
                if(*finger_3_current < curr) *finger_3_current = curr;
            }else if(cmd.left_right == LEFT){
                if(*finger_1_current < curr) *finger_1_current = curr;
            }
            status = 0;
        }else{
            // 在处理最后一个数据时，还原正常的驱动电流，使用上一个步骤设置的，而不进行覆盖操作
            status = 1;
        }
    }else if(cmd.type == TYPE_TWIST){
        // 拧魔方，旋转魔方的其中一层
        //  .type = TYPE_TWIST, .left_right = LEFT/RIGHT, .cw_ccw = CCW90/CW90/CW180
        int len;
        int32_t pos;  
        switch (cmd.dir)
        {
        case DIR_N90:
            pos = -mcfg.table_twist_90.arm[i];
            len = mcfg.table_twist_90.len;
            break;
        case DIR_90:
            pos = mcfg.table_twist_90.arm[i];
            len = mcfg.table_twist_90.len;
            break;
        case DIR_180:
            pos = mcfg.table_twist_180.arm[i];
            len = mcfg.table_twist_180.len;
            break;
        default:
            return -1;
        }
        pos = twist_arm_scaled_offset(pos);
        if(cmd.left_right == RIGHT){
            pos_offset[RIGHT_FINGER_1] = arm_finger_coupling_offset(RIGHT, pos) + mc.finger_offset[RIGHT];
            pos_offset[RIGHT_ARM_2]    = pos   + mc.arm_offset[RIGHT];
            pos_offset[LEFT_FINGER_3]  = mc.finger_offset[LEFT];
            pos_offset[LEFT_ARM_4]     = mc.arm_offset[LEFT];
        }else{
            pos_offset[RIGHT_FINGER_1] = mc.finger_offset[RIGHT];
            pos_offset[RIGHT_ARM_2]    = mc.arm_offset[RIGHT];
            pos_offset[LEFT_FINGER_3]  = arm_finger_coupling_offset(LEFT, pos) + mc.finger_offset[LEFT];
            pos_offset[LEFT_ARM_4]     = pos   + mc.arm_offset[LEFT];
        }
        // 整个过程中都是夹紧的状态
        *finger_1_current = mcfg.clamp_current;
        *finger_3_current = mcfg.clamp_current;
        if(i < len - 1){
            status = 0;
        }else{
            status = 1;
        }
    }else if(cmd.type == TYPE_FLIP){
        // 翻转魔方，同时旋转魔方的三层
        //  .type = TYPE_FLIP, .left_right = LEFT/RIGHT, .cw_ccw = CCW90/CW90/CW180
        int len;
        int32_t arm;
        switch (cmd.dir)
        {
        case DIR_N90:
            arm = -mcfg.table_flip_90.arm[i];
            len = mcfg.table_flip_90.len;
            break;
        case DIR_90:
            arm = mcfg.table_flip_90.arm[i];
            len = mcfg.table_flip_90.len;
            break;
        case DIR_180:
            arm = mcfg.table_flip_180.arm[i];
            len = mcfg.table_flip_180.len;
            break;
        default:
            return -1;
        }
        arm = legacy_arm_table_to_emm42_offset(arm);
        if(cmd.left_right == RIGHT){
            pos_offset[RIGHT_FINGER_1] = arm_finger_coupling_offset(RIGHT, arm) + mc.finger_offset[RIGHT];
            pos_offset[RIGHT_ARM_2]    = arm    + mc.arm_offset[RIGHT];
            pos_offset[LEFT_ARM_4]     = mc.arm_offset[LEFT];
            pos_offset[LEFT_FINGER_3]  = finger_motor_offset_from_width(
                LEFT, 0, pos_offset[LEFT_ARM_4]);
        }else{
            pos_offset[RIGHT_ARM_2]    = mc.arm_offset[RIGHT];
            pos_offset[RIGHT_FINGER_1] = finger_motor_offset_from_width(
                RIGHT, 0, pos_offset[RIGHT_ARM_2]);
            pos_offset[LEFT_FINGER_3]  = arm_finger_coupling_offset(LEFT, arm) + mc.finger_offset[LEFT];
            pos_offset[LEFT_ARM_4]     = arm   + mc.arm_offset[LEFT];
        }
        // 判断是否处于夹紧状态，如果是，减小电流
        int finger_1_offset = finger_width_offset_from_motor(
            RIGHT, pos_offset[RIGHT_FINGER_1], pos_offset[RIGHT_ARM_2]);
        *finger_1_current = finger_1_offset > mcfg.finger_init ? mcfg.max_current : mcfg.clamp_current;
        int finger_3_offset = finger_width_offset_from_motor(
            LEFT, pos_offset[LEFT_FINGER_3], pos_offset[LEFT_ARM_4]);
        *finger_3_current = finger_3_offset > mcfg.finger_init ? mcfg.max_current : mcfg.clamp_current;
        // 增大本侧(不是对侧)手指的驱动电流，减小魔方“低头”的现象
        if(i < len - 1){
            uint8_t curr = mcfg.single_clamp_current;
            if(cmd.left_right == LEFT){
                if(*finger_3_current < curr) *finger_3_current = curr;
            }else if(cmd.left_right == RIGHT){
                if(*finger_1_current < curr) *finger_1_current = curr;
            }
            status = 0;
        }else{
            // 在处理最后一个数据时，还原正常的驱动电流，使用上一个步骤设置的，而不进行覆盖操作
            status = 1;
        }
    }else if(cmd.type == TYPE_FLIP_ADJUST || cmd.type == TYPE_FLIP_SYNC || cmd.type == TYPE_FLIP_SYNC_DELAYED){
        // 翻转魔方，同时旋转魔方的三层
        // 与此同时，对侧手臂旋转90°
        //  .type = TYPE_FLIP, .left_right = LEFT/RIGHT, .cw_ccw = CCW90/CW90/CW180
        int len;
        int32_t arm_flip, arm_no_load;
       
        switch (cmd.dir)
        {        
        case DIR_N90:
            // 注意cmd.dir是翻转的手臂的方向，table_flip_adjust_n90/90是对侧空转手臂的方向，正好相反
            // DIR_N90对应的是table_flip_adjust_90
            // DIR_90对应的是table_flip_adjust_n90
            arm_flip = - mcfg.table_flip_adjust_90.arm[i];
            arm_no_load = -mcfg.table_flip_adjust_90.arm[i];
            len = mcfg.table_flip_adjust_90.len;
            break;
        case DIR_90:
            // 左右旋转臂方向相反，角度一致，因此arm_flip带有负号
            arm_flip = - mcfg.table_flip_adjust_n90.arm[i];
            arm_no_load = mcfg.table_flip_adjust_n90.arm[i];
            len = mcfg.table_flip_adjust_n90.len;
            break;
        case DIR_180:
            // 180°
            arm_flip = mcfg.table_flip_adjust_180.arm2[i];
            arm_no_load = -mcfg.table_flip_adjust_180.arm[i];
            len = mcfg.table_flip_adjust_180.len;
            break;
        default:
            return -1;
        }
        arm_flip = legacy_arm_table_to_emm42_offset(arm_flip);
        arm_no_load = legacy_arm_table_to_emm42_offset(arm_no_load);
        if(cmd.left_right == RIGHT){
            pos_offset[RIGHT_FINGER_1] = arm_finger_coupling_offset(RIGHT, arm_flip) + mc.finger_offset[RIGHT];
            pos_offset[RIGHT_ARM_2]    = arm_flip    + mc.arm_offset[RIGHT];
            pos_offset[LEFT_ARM_4]     = arm_no_load + mc.arm_offset[LEFT];
            pos_offset[LEFT_FINGER_3]  = finger_motor_offset_from_width(
                LEFT, 0, pos_offset[LEFT_ARM_4]);
        }else{
            pos_offset[RIGHT_ARM_2]    = arm_no_load + mc.arm_offset[RIGHT];
            pos_offset[RIGHT_FINGER_1] = finger_motor_offset_from_width(
                RIGHT, 0, pos_offset[RIGHT_ARM_2]);
            pos_offset[LEFT_FINGER_3]  = arm_finger_coupling_offset(LEFT, arm_flip) + mc.finger_offset[LEFT];
            pos_offset[LEFT_ARM_4]     = arm_flip   + mc.arm_offset[LEFT];
        }
        // 判断是否处于夹紧状态，如果是，减小电流
        int finger_1_offset = finger_width_offset_from_motor(
            RIGHT, pos_offset[RIGHT_FINGER_1], pos_offset[RIGHT_ARM_2]);
        *finger_1_current = finger_1_offset > mcfg.finger_init ? mcfg.max_current : mcfg.clamp_current;
        int finger_3_offset = finger_width_offset_from_motor(
            LEFT, pos_offset[LEFT_FINGER_3], pos_offset[LEFT_ARM_4]);
        *finger_3_current = finger_3_offset > mcfg.finger_init ? mcfg.max_current : mcfg.clamp_current;
        // 增大本侧(不是对侧)手指的驱动电流，减小魔方“低头”的现象
        if(i < len - 1){
            uint8_t curr = mcfg.single_clamp_current;
            if(cmd.left_right == LEFT){
                if(*finger_3_current < curr) *finger_3_current = curr;
            }else if(cmd.left_right == RIGHT){
                if(*finger_1_current < curr) *finger_1_current = curr;
            }
            status = 0;
        }else{
            // 在处理最后一个数据时，还原正常的驱动电流，使用上一个步骤设置的，而不进行覆盖操作
            status = 1;
        }
    }
    
    return status;
}

#if EMM42_TEST_ENABLED
static int get_motion_table_last_index(motion_cmd cmd)
{
    int len = 0;
    switch (cmd.type) {
        case TYPE_ARM_BACK:
            len = mcfg.table_no_load.len;
            break;
        case TYPE_TWIST:
            len = (cmd.dir == DIR_180) ? mcfg.table_twist_180.len : mcfg.table_twist_90.len;
            break;
        case TYPE_FLIP:
            len = (cmd.dir == DIR_180) ? mcfg.table_flip_180.len : mcfg.table_flip_90.len;
            break;
        case TYPE_FLIP_ADJUST:
        case TYPE_FLIP_SYNC:
        case TYPE_FLIP_SYNC_DELAYED:
            if (cmd.dir == DIR_180) {
                len = mcfg.table_flip_adjust_180.len;
            } else if (cmd.dir == DIR_90) {
                len = mcfg.table_flip_adjust_n90.len;
            } else {
                len = mcfg.table_flip_adjust_90.len;
            }
            break;
        default:
            return -1;
    }
    return len > 0 ? (len - 1) : -1;
}

static int emm42_get_motion_final_target(motion_cmd cmd, int32_t target_pos[4])
{
    int last_index = get_motion_table_last_index(cmd);
    if (last_index < 0) {
        return -1;
    }

    int32_t pos_offset[4] = {0};
    uint8_t finger_1_current = 0;
    uint8_t finger_3_current = 0;
    int status = get_pos_from_table(pos_offset, &finger_1_current, &finger_3_current, last_index, cmd);
    if (status < 0) {
        return -1;
    }

    target_pos[RIGHT_FINGER_1] = mc.finger_zero[RIGHT] + pos_offset[RIGHT_FINGER_1];
    target_pos[RIGHT_ARM_2]    = mc.arm_zero[RIGHT] + pos_offset[RIGHT_ARM_2];
    target_pos[LEFT_FINGER_3]  = mc.finger_zero[LEFT] + pos_offset[LEFT_FINGER_3];
    target_pos[LEFT_ARM_4]     = mc.arm_zero[LEFT] + pos_offset[LEFT_ARM_4];
    return 0;
}

static int emm42_get_motion_target_at_index(motion_cmd cmd, int index, int32_t target_pos[4])
{
    int32_t pos_offset[4] = {0};
    uint8_t finger_1_current = 0;
    uint8_t finger_3_current = 0;
    if (index < 0) {
        return -1;
    }

    int status = get_pos_from_table(pos_offset, &finger_1_current, &finger_3_current, index, cmd);
    if (status < 0) {
        return -1;
    }

    target_pos[RIGHT_FINGER_1] = mc.finger_zero[RIGHT] + pos_offset[RIGHT_FINGER_1];
    target_pos[RIGHT_ARM_2]    = mc.arm_zero[RIGHT] + pos_offset[RIGHT_ARM_2];
    target_pos[LEFT_FINGER_3]  = mc.finger_zero[LEFT] + pos_offset[LEFT_FINGER_3];
    target_pos[LEFT_ARM_4]     = mc.arm_zero[LEFT] + pos_offset[LEFT_ARM_4];
    return 0;
}

static void emm42_get_current_motion_target(int32_t target_pos[4])
{
    target_pos[RIGHT_FINGER_1] = mc.finger_zero[RIGHT] + mc.finger_offset[RIGHT];
    target_pos[RIGHT_ARM_2]    = mc.arm_zero[RIGHT] + mc.arm_offset[RIGHT];
    target_pos[LEFT_FINGER_3]  = mc.finger_zero[LEFT] + mc.finger_offset[LEFT];
    target_pos[LEFT_ARM_4]     = mc.arm_zero[LEFT] + mc.arm_offset[LEFT];
}

static int emm42_move_motion_target_with_profile_mask(const int32_t target_pos[4], int32_t final_pos[4],
                                                      int32_t speed, int32_t accel, uint8_t wait_mask)
{
    for (int node_id = 1; node_id <= 4; node_id++) {
        if (emm42_set_enable_retry((uint8_t)node_id, true, 3) != 0) {
            return -1;
        }
    }
    for (int node_id = 1; node_id <= 4; node_id++) {
        if (emm42_load_target_move_with_profile((uint8_t)node_id, target_pos[node_id - 1],
                                                speed, accel) != 0) {
            return -1;
        }
    }
    if (emm42_sync_start() != 0) {
        return -1;
    }
    if (emm42_wait_motion_targets_mask(target_pos, 15000, final_pos, wait_mask) != 0) {
        if (gripper_stop_requested()) {
            emm42_hold_all_axes_current();
            return -1;
        }
        int32_t relieved_pos[4] = {0};
        if (emm42_relieve_stall_load(target_pos, relieved_pos) == 0) {
            for (int i = 0; i < 4; i++) {
                final_pos[i] = relieved_pos[i];
            }
        }
        return -1;
    }

    mc.finger_offset[RIGHT] = final_pos[RIGHT_FINGER_1] - mc.finger_zero[RIGHT];
    mc.arm_offset[RIGHT]    = final_pos[RIGHT_ARM_2] - mc.arm_zero[RIGHT];
    mc.finger_offset[LEFT]  = final_pos[LEFT_FINGER_3] - mc.finger_zero[LEFT];
    mc.arm_offset[LEFT]     = final_pos[LEFT_ARM_4] - mc.arm_zero[LEFT];
    return 0;
}

static int emm42_move_motion_target_with_profile_mask_open_overlap(const int32_t target_pos[4],
                                                                   int32_t final_pos[4],
                                                                   int32_t speed, int32_t accel,
                                                                   uint8_t wait_mask,
                                                                   uint8_t open_overlap_mask)
{
    int32_t start_pos[4] = {0};
    if (motion_read_positions(start_pos) != 0) {
        return -1;
    }

    for (int node_id = 1; node_id <= 4; node_id++) {
        if (emm42_set_enable_retry((uint8_t)node_id, true, 3) != 0) {
            return -1;
        }
    }
    for (int node_id = 1; node_id <= 4; node_id++) {
        if (emm42_load_target_move_with_profile((uint8_t)node_id, target_pos[node_id - 1],
                                                speed, accel) != 0) {
            return -1;
        }
    }
    if (emm42_sync_start() != 0) {
        return -1;
    }
    if (emm42_wait_motion_targets_open_overlap(target_pos, start_pos, 15000,
                                               final_pos, wait_mask,
                                               open_overlap_mask) != 0) {
        if (gripper_stop_requested()) {
            emm42_hold_all_axes_current();
            return -1;
        }
        int32_t relieved_pos[4] = {0};
        if (emm42_relieve_stall_load(target_pos, relieved_pos) == 0) {
            for (int i = 0; i < 4; i++) {
                final_pos[i] = relieved_pos[i];
            }
        }
        return -1;
    }

    mc.finger_offset[RIGHT] = final_pos[RIGHT_FINGER_1] - mc.finger_zero[RIGHT];
    mc.arm_offset[RIGHT]    = final_pos[RIGHT_ARM_2] - mc.arm_zero[RIGHT];
    mc.finger_offset[LEFT]  = final_pos[LEFT_FINGER_3] - mc.finger_zero[LEFT];
    mc.arm_offset[LEFT]     = final_pos[LEFT_ARM_4] - mc.arm_zero[LEFT];
    return 0;
}

static int emm42_move_motion_target_with_profile(const int32_t target_pos[4], int32_t final_pos[4],
                                                 int32_t speed, int32_t accel)
{
    return emm42_move_motion_target_with_profile_mask(target_pos, final_pos, speed, accel, EMM42_WAIT_ALL);
}

static int emm42_move_motion_target_fast_with_open_overlap(const int32_t target_pos[4],
                                                           int32_t final_pos[4],
                                                           uint8_t wait_mask,
                                                           uint8_t open_overlap_mask)
{
    return emm42_move_motion_target_with_profile_mask_open_overlap(target_pos, final_pos,
                                                                   emm42_effective_fast_speed(),
                                                                   emm42_effective_fast_accel(),
                                                                   wait_mask,
                                                                   open_overlap_mask);
}

static int emm42_move_motion_target(const int32_t target_pos[4], int32_t final_pos[4])
{
    return emm42_move_motion_target_with_profile(target_pos, final_pos,
                                                 emm42_effective_safe_speed(),
                                                 emm42_effective_safe_accel());
}

static int emm42_move_motion_target_fast(const int32_t target_pos[4], int32_t final_pos[4])
{
    return emm42_move_motion_target_with_profile(target_pos, final_pos,
                                                 emm42_effective_fast_speed(),
                                                 emm42_effective_fast_accel());
}

static int emm42_start_motion_target_axes(const int32_t target_pos[4], uint8_t load_mask,
                                          int32_t speed, int32_t accel)
{
    for (int node_id = 1; node_id <= 4; node_id++) {
        if ((load_mask & (1u << (node_id - 1))) == 0) {
            continue;
        }
        if (emm42_set_enable_retry((uint8_t)node_id, true, 3) != 0 ||
            emm42_load_target_move_with_profile((uint8_t)node_id, target_pos[node_id - 1],
                                                speed, accel) != 0) {
            return -1;
        }
    }
    return emm42_sync_start();
}

static int emm42_refine_before_sync_flip(void)
{
    const int32_t target_error_limit[4] = {
        max(mcfg.arm_settle_pos_error, (int32_t)lroundf(FINGER_FACTOR)),
        (int32_t)(EMM42_ENCODER_PER_DEG * 0.35f),
        max(mcfg.arm_settle_pos_error, (int32_t)lroundf(FINGER_FACTOR)),
        (int32_t)(EMM42_ENCODER_PER_DEG * 0.35f),
    };
    int32_t target_pos[4] = {0};
    int32_t current_pos[4] = {0};
    int32_t final_pos[4] = {0};
    bool needs_refine = false;

    emm42_get_current_motion_target(target_pos);
    if (motion_read_positions(current_pos) != 0) {
        ESP_LOGE(TAG, "Emm42 sync flip precheck failed: position read failed");
        return -1;
    }

    for (int i = 0; i < 4; i++) {
        int32_t error = labs(target_pos[i] - current_pos[i]);
        if (error > target_error_limit[i]) {
            needs_refine = true;
            break;
        }
    }

    if (!needs_refine) {
        for (int i = 0; i < 4; i++) {
            final_pos[i] = current_pos[i];
            g_angles[i] = current_pos[i];
        }
        mc.finger_offset[RIGHT] = current_pos[RIGHT_FINGER_1] - mc.finger_zero[RIGHT];
        mc.arm_offset[RIGHT]    = current_pos[RIGHT_ARM_2] - mc.arm_zero[RIGHT];
        mc.finger_offset[LEFT]  = current_pos[LEFT_FINGER_3] - mc.finger_zero[LEFT];
        mc.arm_offset[LEFT]     = current_pos[LEFT_ARM_4] - mc.arm_zero[LEFT];
        return 0;
    }

    ESP_LOGW(TAG,
             "[motion] sync flip pre-refine current=(f1=%ld,a2=%ld,f3=%ld,a4=%ld) target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
             (long)current_pos[RIGHT_FINGER_1], (long)current_pos[RIGHT_ARM_2],
             (long)current_pos[LEFT_FINGER_3], (long)current_pos[LEFT_ARM_4],
             (long)target_pos[RIGHT_FINGER_1], (long)target_pos[RIGHT_ARM_2],
             (long)target_pos[LEFT_FINGER_3], (long)target_pos[LEFT_ARM_4]);

    if (emm42_move_motion_target_with_profile_mask(target_pos, final_pos,
                                                   EMM42_FINAL_CORRECT_SPEED,
                                                   EMM42_FINAL_CORRECT_ACCEL,
                                                   EMM42_WAIT_ALL) != 0) {
        ESP_LOGE(TAG, "Emm42 sync flip pre-refine failed");
        return -1;
    }

    return 0;
}

static int emm42_hold_all_axes_current(void)
{
    int32_t held[4] = {0};
    bool ok[4] = {false, false, false, false};
    for (int node_id = 1; node_id <= 4; node_id++) {
        if (emm42_hold_current_position((uint8_t)node_id, &held[node_id - 1]) == 0) {
            ok[node_id - 1] = true;
        }
    }

    if ((ok[0] || ok[1] || ok[2] || ok[3]) && emm42_sync_start() != 0) {
        ESP_LOGE(TAG, "[motion] failed to trigger held-position targets");
        return -1;
    }

    if (ok[RIGHT_FINGER_1] && ok[RIGHT_ARM_2] && ok[LEFT_FINGER_3] && ok[LEFT_ARM_4]) {
        mc.finger_offset[RIGHT] = held[RIGHT_FINGER_1] - mc.finger_zero[RIGHT];
        mc.arm_offset[RIGHT]    = held[RIGHT_ARM_2] - mc.arm_zero[RIGHT];
        mc.finger_offset[LEFT]  = held[LEFT_FINGER_3] - mc.finger_zero[LEFT];
        mc.arm_offset[LEFT]     = held[LEFT_ARM_4] - mc.arm_zero[LEFT];
    }

    ESP_LOGW(TAG,
             "[motion] Emm42 stall protect hold=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
             (long)held[RIGHT_FINGER_1], (long)held[RIGHT_ARM_2],
             (long)held[LEFT_FINGER_3], (long)held[LEFT_ARM_4]);
    return (ok[RIGHT_FINGER_1] && ok[RIGHT_ARM_2] && ok[LEFT_FINGER_3] && ok[LEFT_ARM_4]) ? 0 : -1;
}

static int emm42_execute_motion_cmd_direct(motion_cmd cmd, int32_t error[4])
{
    int32_t target_pos[4] = {0};
    int32_t final_pos[4] = {0};
    if (emm42_get_motion_final_target(cmd, target_pos) != 0) {
        ESP_LOGE(TAG, "Emm42 direct motion target build failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    int32_t profile_speed = emm42_effective_safe_speed();
    int32_t profile_accel = emm42_effective_safe_accel();

    ESP_LOGW(TAG,
             "[motion] Emm42 direct cmd=0x%02X profile=(speed=%ld,accel=%ld) target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
             cmd.cmd,
             (long)profile_speed, (long)profile_accel,
             (long)target_pos[RIGHT_FINGER_1], (long)target_pos[RIGHT_ARM_2],
             (long)target_pos[LEFT_FINGER_3], (long)target_pos[LEFT_ARM_4]);

    if (emm42_move_motion_target_with_profile(target_pos, final_pos,
                                              profile_speed, profile_accel) != 0) {
        emm42_hold_all_axes_current();
        ESP_LOGE(TAG, "Emm42 direct motion failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    for (int i = 0; i < 4; i++) {
        error[i] = abs(target_pos[i] - final_pos[i]);
    }

    const int32_t max_direct_finger_error = 2 * FINGER_FACTOR;      // 2mm
    if (error[RIGHT_FINGER_1] > max_direct_finger_error ||
        error[LEFT_FINGER_3] > max_direct_finger_error) {
        ESP_LOGW(TAG,
                 "[motion] Emm42 finger stall protect: err_f1=%ld err_f3=%ld",
                 (long)error[RIGHT_FINGER_1], (long)error[LEFT_FINGER_3]);
        emm42_hold_all_axes_current();
        return -1;
    }

    const int32_t max_arm_error = (int32_t)(EMM42_ENCODER_PER_DEG * 15.0f);
    if (error[RIGHT_ARM_2] > max_arm_error || error[LEFT_ARM_4] > max_arm_error) {
        ESP_LOGW(TAG,
                 "[motion] Emm42 arm stall protect: err_a2=%ld err_a4=%ld",
                 (long)error[RIGHT_ARM_2], (long)error[LEFT_ARM_4]);
        emm42_hold_all_axes_current();
        return -1;
    }
    return 0;
}

static int emm42_clamp_side_before_arm_back(int keep_side);

static int emm42_execute_flip_cmd_staged(motion_cmd cmd, int32_t error[4])
{
    int32_t final_target[4] = {0};
    int32_t stage_target[4] = {0};
    int32_t final_pos[4] = {0};

    if (emm42_clamp_side_before_arm_back(cmd.left_right) != 0) {
        ESP_LOGE(TAG, "Emm42 staged flip aborted before clearance: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (emm42_get_motion_final_target(cmd, final_target) != 0) {
        ESP_LOGE(TAG, "Emm42 staged flip target build failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    vTaskDelay(pdMS_TO_TICKS(mcfg.motion_stage_delay_ms));
    emm42_get_current_motion_target(stage_target);
    if (cmd.left_right == RIGHT) {
        stage_target[LEFT_FINGER_3] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, 0, mc.arm_offset[LEFT]);
    } else {
        stage_target[RIGHT_FINGER_1] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, 0, mc.arm_offset[RIGHT]);
    }

    ESP_LOGW(TAG,
             "[motion] staged flip clearance cmd=0x%02X target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
             cmd.cmd,
             (long)stage_target[RIGHT_FINGER_1], (long)stage_target[RIGHT_ARM_2],
             (long)stage_target[LEFT_FINGER_3], (long)stage_target[LEFT_ARM_4]);
    uint8_t clearance_wait_mask = EMM42_WAIT_ARMS |
        (cmd.left_right == RIGHT ? EMM42_WAIT_F3 : EMM42_WAIT_F1);
    uint8_t clearance_open_mask = cmd.left_right == RIGHT ? EMM42_WAIT_F3 : EMM42_WAIT_F1;
    if (emm42_move_motion_target_fast_with_open_overlap(stage_target, final_pos,
                                                        clearance_wait_mask,
                                                        clearance_open_mask) != 0) {
        emm42_hold_all_axes_current();
        ESP_LOGE(TAG, "Emm42 staged flip clearance failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    vTaskDelay(pdMS_TO_TICKS(mcfg.motion_stage_delay_ms));

    int32_t arm_stage_target[4] = {0};
    if (cmd.type == TYPE_FLIP_ADJUST) {
        emm42_get_current_motion_target(arm_stage_target);
        if (cmd.left_right == RIGHT) {
            arm_stage_target[LEFT_FINGER_3] = final_target[LEFT_FINGER_3];
            arm_stage_target[LEFT_ARM_4] = final_target[LEFT_ARM_4];
        } else {
            arm_stage_target[RIGHT_FINGER_1] = final_target[RIGHT_FINGER_1];
            arm_stage_target[RIGHT_ARM_2] = final_target[RIGHT_ARM_2];
        }

        ESP_LOGW(TAG,
                 "[motion] staged flip no-load arm cmd=0x%02X target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
                 cmd.cmd,
                 (long)arm_stage_target[RIGHT_FINGER_1], (long)arm_stage_target[RIGHT_ARM_2],
                 (long)arm_stage_target[LEFT_FINGER_3], (long)arm_stage_target[LEFT_ARM_4]);
        if (emm42_move_motion_target_fast(arm_stage_target, final_pos) != 0) {
            emm42_hold_all_axes_current();
            ESP_LOGE(TAG, "Emm42 staged flip no-load arm failed: cmd=0x%02X", cmd.cmd);
            return -1;
        }

        vTaskDelay(pdMS_TO_TICKS(mcfg.motion_stage_delay_ms));
    }

    emm42_get_current_motion_target(arm_stage_target);
    if (cmd.left_right == RIGHT) {
        arm_stage_target[RIGHT_FINGER_1] = final_target[RIGHT_FINGER_1];
        arm_stage_target[RIGHT_ARM_2] = final_target[RIGHT_ARM_2];
    } else {
        arm_stage_target[LEFT_FINGER_3] = final_target[LEFT_FINGER_3];
        arm_stage_target[LEFT_ARM_4] = final_target[LEFT_ARM_4];
    }

    ESP_LOGW(TAG,
             "[motion] staged flip active arm cmd=0x%02X target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
             cmd.cmd,
             (long)arm_stage_target[RIGHT_FINGER_1], (long)arm_stage_target[RIGHT_ARM_2],
             (long)arm_stage_target[LEFT_FINGER_3], (long)arm_stage_target[LEFT_ARM_4]);
    /*
     * The clearance finger is already travelling toward its open target.  Once
     * it reaches the configured overlap point, the active arm may safely
     * start.  Do not turn that permitted overlap back into a strict settle
     * requirement by waiting for the clearance finger again in this stage.
     */
    const uint8_t active_arm_wait_mask = cmd.left_right == RIGHT ?
        (EMM42_WAIT_F1 | EMM42_WAIT_A2) :
        (EMM42_WAIT_F3 | EMM42_WAIT_A4);
    if (emm42_move_motion_target_with_profile_mask(arm_stage_target, final_pos,
                                                   emm42_effective_safe_speed(),
                                                   emm42_effective_safe_accel(),
                                                   active_arm_wait_mask) != 0) {
        emm42_hold_all_axes_current();
        ESP_LOGE(TAG, "Emm42 staged flip active arm failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    for (int i = 0; i < 4; i++) {
        error[i] = abs(arm_stage_target[i] - final_pos[i]);
    }

    const int32_t max_direct_finger_error = 2 * FINGER_FACTOR;
    if (error[RIGHT_FINGER_1] > max_direct_finger_error ||
        error[LEFT_FINGER_3] > max_direct_finger_error) {
        ESP_LOGW(TAG,
                 "[motion] Emm42 staged flip finger stall protect: err_f1=%ld err_f3=%ld",
                 (long)error[RIGHT_FINGER_1], (long)error[LEFT_FINGER_3]);
        emm42_hold_all_axes_current();
        return -1;
    }

    const int32_t max_arm_error = (int32_t)(EMM42_ENCODER_PER_DEG * 15.0f);
    if (error[RIGHT_ARM_2] > max_arm_error || error[LEFT_ARM_4] > max_arm_error) {
        ESP_LOGW(TAG,
                 "[motion] Emm42 staged flip arm stall protect: err_a2=%ld err_a4=%ld",
                 (long)error[RIGHT_ARM_2], (long)error[LEFT_ARM_4]);
        emm42_hold_all_axes_current();
        return -1;
    }
    return 0;
}

static int emm42_execute_flip_cmd_sync(motion_cmd cmd, int32_t error[4])
{
    int32_t final_target[4] = {0};
    int32_t stage_target[4] = {0};
    int32_t sync_target[4] = {0};
    int32_t final_pos[4] = {0};

    if (emm42_refine_before_sync_flip() != 0) {
        ESP_LOGE(TAG, "Emm42 sync flip aborted before refine: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (emm42_clamp_side_before_arm_back(cmd.left_right) != 0) {
        ESP_LOGE(TAG, "Emm42 sync flip aborted before clearance: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (emm42_get_motion_final_target(cmd, final_target) != 0) {
        ESP_LOGE(TAG, "Emm42 sync flip target build failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    emm42_get_current_motion_target(stage_target);
    if (cmd.left_right == RIGHT) {
        stage_target[LEFT_FINGER_3] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, 0, mc.arm_offset[LEFT]);
    } else {
        stage_target[RIGHT_FINGER_1] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, 0, mc.arm_offset[RIGHT]);
    }

    ESP_LOGW(TAG,
             "[motion] sync flip clearance cmd=0x%02X target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
             cmd.cmd,
             (long)stage_target[RIGHT_FINGER_1], (long)stage_target[RIGHT_ARM_2],
             (long)stage_target[LEFT_FINGER_3], (long)stage_target[LEFT_ARM_4]);
    uint8_t clearance_wait_mask = EMM42_WAIT_ARMS |
        (cmd.left_right == RIGHT ? EMM42_WAIT_F3 : EMM42_WAIT_F1);
    uint8_t clearance_open_mask = cmd.left_right == RIGHT ? EMM42_WAIT_F3 : EMM42_WAIT_F1;
    if (emm42_move_motion_target_fast_with_open_overlap(stage_target, final_pos,
                                                        clearance_wait_mask,
                                                        clearance_open_mask) != 0) {
        emm42_hold_all_axes_current();
        ESP_LOGE(TAG, "Emm42 sync flip clearance failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    for (int i = 0; i < 4; i++) {
        sync_target[i] = final_pos[i];
    }
    if (cmd.left_right == RIGHT) {
        int32_t active_delta = final_target[RIGHT_ARM_2] - final_pos[RIGHT_ARM_2];
        sync_target[RIGHT_ARM_2] = final_target[RIGHT_ARM_2];
        sync_target[RIGHT_FINGER_1] = final_target[RIGHT_FINGER_1];
        sync_target[LEFT_ARM_4] = final_pos[LEFT_ARM_4] - active_delta;
        sync_target[LEFT_FINGER_3] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, 0,
                                           sync_target[LEFT_ARM_4] - mc.arm_zero[LEFT]);
        ESP_LOGW(TAG,
                 "[motion] sync flip delta active=right delta=%ld free_delta=%ld",
                 (long)active_delta, (long)(sync_target[LEFT_ARM_4] - final_pos[LEFT_ARM_4]));
    } else {
        int32_t active_delta = final_target[LEFT_ARM_4] - final_pos[LEFT_ARM_4];
        sync_target[LEFT_ARM_4] = final_target[LEFT_ARM_4];
        sync_target[LEFT_FINGER_3] = final_target[LEFT_FINGER_3];
        sync_target[RIGHT_ARM_2] = final_pos[RIGHT_ARM_2] - active_delta;
        sync_target[RIGHT_FINGER_1] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, 0,
                                           sync_target[RIGHT_ARM_2] - mc.arm_zero[RIGHT]);
        ESP_LOGW(TAG,
                 "[motion] sync flip delta active=left delta=%ld free_delta=%ld",
                 (long)active_delta, (long)(sync_target[RIGHT_ARM_2] - final_pos[RIGHT_ARM_2]));
    }

    int free_side = (cmd.left_right == RIGHT) ? LEFT : RIGHT;
    if (!sync_flip_path_is_safe(final_pos[RIGHT_ARM_2], final_pos[LEFT_ARM_4],
                                sync_target[RIGHT_ARM_2], sync_target[LEFT_ARM_4],
                                free_side)) {
        ESP_LOGE(TAG,
                 "Emm42 sync flip rejected by path safety: active=%s free=%s start=(a2=%ld,a4=%ld) target=(a2=%ld,a4=%ld)",
                 cmd.left_right == RIGHT ? "right" : "left",
                 free_side == RIGHT ? "right" : "left",
                 (long)final_pos[RIGHT_ARM_2], (long)final_pos[LEFT_ARM_4],
                 (long)sync_target[RIGHT_ARM_2], (long)sync_target[LEFT_ARM_4]);
        return -1;
    }

    ESP_LOGW(TAG,
             "[motion] sync flip opposite-arm cmd=0x%02X target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
             cmd.cmd,
             (long)sync_target[RIGHT_FINGER_1], (long)sync_target[RIGHT_ARM_2],
             (long)sync_target[LEFT_FINGER_3], (long)sync_target[LEFT_ARM_4]);
    if (emm42_move_motion_target(sync_target, final_pos) != 0) {
        emm42_hold_all_axes_current();
        ESP_LOGE(TAG, "Emm42 sync flip opposite-arm failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    for (int i = 0; i < 4; i++) {
        error[i] = abs(sync_target[i] - final_pos[i]);
    }
    return 0;
}

static int emm42_execute_flip_cmd_sync_delayed(motion_cmd cmd, int32_t error[4])
{
    const int free_side = cmd.left_right;
    const int active_side = (free_side == RIGHT) ? LEFT : RIGHT;
    motion_cmd target_cmd = cmd;
    target_cmd.left_right = active_side;
    int32_t final_target[4] = {0};
    int32_t stage_target[4] = {0};
    int32_t sync_target[4] = {0};
    int32_t final_pos[4] = {0};

    if (emm42_refine_before_sync_flip() != 0) {
        ESP_LOGE(TAG, "Emm42 delayed sync flip aborted before refine: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (emm42_clamp_side_before_arm_back(active_side) != 0) {
        ESP_LOGE(TAG, "Emm42 delayed sync flip aborted before clearance: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (emm42_get_motion_final_target(target_cmd, final_target) != 0) {
        ESP_LOGE(TAG, "Emm42 delayed sync flip target build failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    emm42_get_current_motion_target(stage_target);
    if (free_side == RIGHT) {
        stage_target[RIGHT_FINGER_1] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, 0, mc.arm_offset[RIGHT]);
    } else {
        stage_target[LEFT_FINGER_3] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, 0, mc.arm_offset[LEFT]);
    }

    ESP_LOGW(TAG,
             "[motion] delayed sync flip clearance cmd=0x%02X free=%s active=%s target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
             cmd.cmd,
             free_side == RIGHT ? "right" : "left",
             active_side == RIGHT ? "right" : "left",
             (long)stage_target[RIGHT_FINGER_1], (long)stage_target[RIGHT_ARM_2],
             (long)stage_target[LEFT_FINGER_3], (long)stage_target[LEFT_ARM_4]);
    uint8_t clearance_wait_mask = EMM42_WAIT_ARMS |
        (free_side == RIGHT ? EMM42_WAIT_F1 : EMM42_WAIT_F3);
    uint8_t clearance_open_mask = free_side == RIGHT ? EMM42_WAIT_F1 : EMM42_WAIT_F3;
    if (emm42_move_motion_target_fast_with_open_overlap(stage_target, final_pos,
                                                        clearance_wait_mask,
                                                        clearance_open_mask) != 0) {
        emm42_hold_all_axes_current();
        ESP_LOGE(TAG, "Emm42 delayed sync flip clearance failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    for (int i = 0; i < 4; i++) {
        sync_target[i] = final_pos[i];
    }
    if (active_side == RIGHT) {
        int32_t active_delta = final_target[RIGHT_ARM_2] - final_pos[RIGHT_ARM_2];
        sync_target[RIGHT_ARM_2] = final_target[RIGHT_ARM_2];
        sync_target[RIGHT_FINGER_1] = final_target[RIGHT_FINGER_1];
        sync_target[LEFT_ARM_4] = (cmd.dir == DIR_180) ?
            calculate_arm_home_equivalent_target(final_pos[LEFT_ARM_4], mc.arm_zero[LEFT]) :
            final_pos[LEFT_ARM_4] - active_delta;
        sync_target[LEFT_FINGER_3] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, 0,
                                           sync_target[LEFT_ARM_4] - mc.arm_zero[LEFT]);
    } else {
        int32_t active_delta = final_target[LEFT_ARM_4] - final_pos[LEFT_ARM_4];
        sync_target[LEFT_ARM_4] = final_target[LEFT_ARM_4];
        sync_target[LEFT_FINGER_3] = final_target[LEFT_FINGER_3];
        sync_target[RIGHT_ARM_2] = (cmd.dir == DIR_180) ?
            calculate_arm_home_equivalent_target(final_pos[RIGHT_ARM_2], mc.arm_zero[RIGHT]) :
            final_pos[RIGHT_ARM_2] - active_delta;
        sync_target[RIGHT_FINGER_1] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, 0,
                                           sync_target[RIGHT_ARM_2] - mc.arm_zero[RIGHT]);
    }

    bool path_safe = false;
    if (cmd.dir == DIR_180) {
        int32_t free_offset = (free_side == RIGHT) ?
            final_pos[RIGHT_ARM_2] - mc.arm_zero[RIGHT] :
            final_pos[LEFT_ARM_4] - mc.arm_zero[LEFT];
        int32_t active_offset = (active_side == RIGHT) ?
            final_pos[RIGHT_ARM_2] - mc.arm_zero[RIGHT] :
            final_pos[LEFT_ARM_4] - mc.arm_zero[LEFT];
        path_safe = arm_offset_is_near_quarter_turn(free_offset) &&
                    arm_offset_is_near_home(active_offset);
        if (!path_safe) {
            ESP_LOGW(TAG,
                     "[motion] delayed sync flip 180 unsafe start free=%ld active=%ld",
                     (long)free_offset, (long)active_offset);
        }
    } else {
        path_safe = sync_flip_path_is_safe(final_pos[RIGHT_ARM_2], final_pos[LEFT_ARM_4],
                                           sync_target[RIGHT_ARM_2], sync_target[LEFT_ARM_4],
                                           free_side);
    }

    if (!path_safe) {
        ESP_LOGE(TAG,
                 "Emm42 delayed sync flip rejected by path safety: active=%s free=%s start=(a2=%ld,a4=%ld) target=(a2=%ld,a4=%ld)",
                 active_side == RIGHT ? "right" : "left",
                 free_side == RIGHT ? "right" : "left",
                 (long)final_pos[RIGHT_ARM_2], (long)final_pos[LEFT_ARM_4],
                 (long)sync_target[RIGHT_ARM_2], (long)sync_target[LEFT_ARM_4]);
        return -1;
    }

    const uint8_t free_mask = (free_side == RIGHT) ?
        (EMM42_WAIT_F1 | EMM42_WAIT_A2) :
        (EMM42_WAIT_F3 | EMM42_WAIT_A4);
    const uint8_t active_mask = (active_side == RIGHT) ?
        (EMM42_WAIT_F1 | EMM42_WAIT_A2) :
        (EMM42_WAIT_F3 | EMM42_WAIT_A4);
    const int32_t free_profile_speed = emm42_effective_fast_speed();
    const int32_t free_profile_accel = emm42_effective_fast_accel();
    const int32_t active_profile_speed = emm42_effective_safe_speed();
    const int32_t active_profile_accel = emm42_effective_safe_accel();

    ESP_LOGW(TAG,
             "[motion] delayed sync flip free-first cmd=0x%02X delay=%dms target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
             cmd.cmd, EMM42_SYNC_FLIP_ACTIVE_DELAY_MS,
             (long)sync_target[RIGHT_FINGER_1], (long)sync_target[RIGHT_ARM_2],
             (long)sync_target[LEFT_FINGER_3], (long)sync_target[LEFT_ARM_4]);
    if (emm42_start_motion_target_axes(sync_target, free_mask,
                                       free_profile_speed, free_profile_accel) != 0) {
        emm42_hold_all_axes_current();
        ESP_LOGE(TAG, "Emm42 delayed sync flip free start failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    vTaskDelay(pdMS_TO_TICKS(EMM42_SYNC_FLIP_ACTIVE_DELAY_MS));

    if (emm42_start_motion_target_axes(sync_target, active_mask,
                                       active_profile_speed, active_profile_accel) != 0) {
        emm42_hold_all_axes_current();
        ESP_LOGE(TAG, "Emm42 delayed sync flip active start failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (emm42_wait_motion_targets_mask(sync_target, 15000, final_pos, EMM42_WAIT_ALL) != 0) {
        int32_t relieved_pos[4] = {0};
        if (emm42_relieve_stall_load(sync_target, relieved_pos) == 0) {
            for (int i = 0; i < 4; i++) {
                final_pos[i] = relieved_pos[i];
            }
        }
        ESP_LOGE(TAG, "Emm42 delayed sync flip wait failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    mc.finger_offset[RIGHT] = final_pos[RIGHT_FINGER_1] - mc.finger_zero[RIGHT];
    mc.arm_offset[RIGHT] = final_pos[RIGHT_ARM_2] - mc.arm_zero[RIGHT];
    mc.finger_offset[LEFT] = final_pos[LEFT_FINGER_3] - mc.finger_zero[LEFT];
    mc.arm_offset[LEFT] = final_pos[LEFT_ARM_4] - mc.arm_zero[LEFT];

    for (int i = 0; i < 4; i++) {
        error[i] = abs(sync_target[i] - final_pos[i]);
    }
    return 0;
}

static int emm42_execute_motion_cmd_waypoints(motion_cmd cmd, int32_t error[4])
{
    int last_index = get_motion_table_last_index(cmd);
    if (last_index < 0) {
        ESP_LOGE(TAG, "Emm42 waypoint target build failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    int32_t final_target[4] = {0};
    int32_t final_pos[4] = {0};
    int step = max(1, last_index / 10);
    const int32_t base_finger_offset[2] = {mc.finger_offset[RIGHT], mc.finger_offset[LEFT]};
    const int32_t base_arm_offset[2] = {mc.arm_offset[RIGHT], mc.arm_offset[LEFT]};

    ESP_LOGW(TAG, "[motion] Emm42 waypoint cmd=0x%02X last_index=%d step=%d",
             cmd.cmd, last_index, step);

    if (cmd.type == TYPE_ARM_BACK) {
        int32_t preopen_target[4] = {
            mc.finger_zero[RIGHT] + mc.finger_offset[RIGHT],
            mc.arm_zero[RIGHT] + mc.arm_offset[RIGHT],
            mc.finger_zero[LEFT] + mc.finger_offset[LEFT],
            mc.arm_zero[LEFT] + mc.arm_offset[LEFT],
        };
        if (cmd.left_right == RIGHT) {
            preopen_target[RIGHT_FINGER_1] = mc.finger_zero[RIGHT] +
                finger_motor_offset_from_width(RIGHT, 0, mc.arm_offset[RIGHT]);
        } else {
            preopen_target[LEFT_FINGER_3] = mc.finger_zero[LEFT] +
                finger_motor_offset_from_width(LEFT, 0, mc.arm_offset[LEFT]);
        }
        ESP_LOGW(TAG,
                 "[motion] ARM_BACK pre-open to gh zero width target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
                 (long)preopen_target[RIGHT_FINGER_1], (long)preopen_target[RIGHT_ARM_2],
                 (long)preopen_target[LEFT_FINGER_3], (long)preopen_target[LEFT_ARM_4]);
        uint8_t preopen_wait_mask = EMM42_WAIT_ARMS |
            (cmd.left_right == RIGHT ? EMM42_WAIT_F1 : EMM42_WAIT_F3);
        uint8_t preopen_open_mask = cmd.left_right == RIGHT ? EMM42_WAIT_F1 : EMM42_WAIT_F3;
        if (emm42_move_motion_target_fast_with_open_overlap(preopen_target, final_pos,
                                                            preopen_wait_mask,
                                                            preopen_open_mask) != 0) {
            emm42_hold_all_axes_current();
            ESP_LOGE(TAG, "Emm42 arm-back pre-open failed: cmd=0x%02X", cmd.cmd);
            return -1;
        }
        vTaskDelay(pdMS_TO_TICKS(mcfg.motion_stage_delay_ms));
    }

    for (int idx = 0; idx <= last_index; idx += step) {
        int32_t target_pos[4] = {0};
        mc.finger_offset[RIGHT] = base_finger_offset[RIGHT];
        mc.finger_offset[LEFT] = base_finger_offset[LEFT];
        mc.arm_offset[RIGHT] = base_arm_offset[RIGHT];
        mc.arm_offset[LEFT] = base_arm_offset[LEFT];
        if (emm42_get_motion_target_at_index(cmd, idx, target_pos) != 0) {
            ESP_LOGE(TAG, "Emm42 waypoint target failed: cmd=0x%02X idx=%d", cmd.cmd, idx);
            return -1;
        }
        if (idx == 0 ||
            idx == last_index ||
            idx + step > last_index ||
            idx == step ||
            idx % (step * 3) == 0) {
            ESP_LOGW(TAG,
                     "[motion] waypoint idx=%d target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
                     idx,
                     (long)target_pos[RIGHT_FINGER_1], (long)target_pos[RIGHT_ARM_2],
                     (long)target_pos[LEFT_FINGER_3], (long)target_pos[LEFT_ARM_4]);
        }
        if (emm42_move_motion_target(target_pos, final_pos) != 0) {
            emm42_hold_all_axes_current();
            ESP_LOGE(TAG, "Emm42 waypoint motion failed: cmd=0x%02X idx=%d", cmd.cmd, idx);
            return -1;
        }
    }

    if (last_index % step != 0) {
        mc.finger_offset[RIGHT] = base_finger_offset[RIGHT];
        mc.finger_offset[LEFT] = base_finger_offset[LEFT];
        mc.arm_offset[RIGHT] = base_arm_offset[RIGHT];
        mc.arm_offset[LEFT] = base_arm_offset[LEFT];
        if (emm42_get_motion_final_target(cmd, final_target) != 0) {
            return -1;
        }
        if (emm42_move_motion_target(final_target, final_pos) != 0) {
            emm42_hold_all_axes_current();
            ESP_LOGE(TAG, "Emm42 final waypoint motion failed: cmd=0x%02X", cmd.cmd);
            return -1;
        }
    } else {
        mc.finger_offset[RIGHT] = base_finger_offset[RIGHT];
        mc.finger_offset[LEFT] = base_finger_offset[LEFT];
        mc.arm_offset[RIGHT] = base_arm_offset[RIGHT];
        mc.arm_offset[LEFT] = base_arm_offset[LEFT];
        if (emm42_get_motion_final_target(cmd, final_target) != 0) {
            return -1;
        }
    }

    for (int i = 0; i < 4; i++) {
        error[i] = abs(final_target[i] - final_pos[i]);
    }
    return 0;
}

static int emm42_clamp_side_before_arm_back(int keep_side)
{
    gripper_init_params_if_needed();
    if (motion_grip_state_can_skip_keep_clamp(keep_side)) {
        ESP_LOGW(TAG, "[motion] keep-side clamp skipped by planned state side=%s",
                 keep_side == RIGHT ? "right" : "left");
        return 0;
    }

    const uint8_t node_id = (keep_side == RIGHT) ? 1 : 3;
    const int finger_idx = (keep_side == RIGHT) ? RIGHT_FINGER_1 : LEFT_FINGER_3;
    const int arm_idx = (keep_side == RIGHT) ? RIGHT_ARM_2 : LEFT_ARM_4;
    int32_t current_pos[4] = {0};
    if (motion_read_positions(current_pos) != 0) {
        ESP_LOGE(TAG, "Emm42 arm-back keep-side clamp read position failed: side=%s",
                 keep_side == RIGHT ? "right" : "left");
        motion_grip_state_invalidate();
        return -1;
    }

    int32_t arm_offset = current_pos[arm_idx] -
        (keep_side == RIGHT ? mc.arm_zero[RIGHT] : mc.arm_zero[LEFT]);
    int32_t target_pos = 0;
    if (keep_side == RIGHT) {
        target_pos = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT,
                                           g_gripper_params.clamp_offset_f1,
                                           arm_offset);
    } else {
        target_pos = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT,
                                           g_gripper_params.clamp_offset_f3,
                                           arm_offset);
    }

    ESP_LOGW(TAG,
             "[motion] ARM_BACK keep-side clamp side=%s node=%u current=%ld target=%ld arm_offset=%ld",
             keep_side == RIGHT ? "right" : "left",
             (unsigned)node_id, (long)current_pos[finger_idx],
             (long)target_pos, (long)arm_offset);

    if (emm42_set_enable_retry(node_id, true, 3) != 0 ||
        emm42_load_target_move(node_id, target_pos) != 0 ||
        emm42_sync_start() != 0) {
        ESP_LOGE(TAG, "Emm42 arm-back keep-side clamp failed: side=%s",
                 keep_side == RIGHT ? "right" : "left");
        motion_grip_state_invalidate();
        return -1;
    }

    int32_t final_finger_pos = current_pos[finger_idx];
    bool contact_detected = false;
    uint16_t final_current_ma = 0;
    int wait_ret = 0;
    if (mcfg.emm42_clamp_overlap_percent < 100) {
        wait_ret = emm42_wait_gripper_clamp_overlap(node_id, current_pos[finger_idx],
                                                    target_pos, 15000,
                                                    &final_finger_pos,
                                                    &final_current_ma);
        if (wait_ret == 0) {
            // The motor keeps moving to target while the next non-conflicting
            // arm action starts; keep software planning on the commanded clamp.
            final_finger_pos = target_pos;
        }
    } else {
        wait_ret = emm42_wait_gripper_clamp_settle(node_id, target_pos, 15000,
                                                   &final_finger_pos,
                                                   &contact_detected,
                                                   &final_current_ma);
    }
    if (wait_ret != 0) {
        emm42_hold_current_position(node_id, NULL);
        ESP_LOGE(TAG, "Emm42 arm-back keep-side clamp failed: side=%s wait_ret=%d current=%umA",
                 keep_side == RIGHT ? "right" : "left",
                 wait_ret, (unsigned)final_current_ma);
        motion_grip_state_invalidate();
        return -1;
    }

    if (keep_side == RIGHT) {
        mc.finger_offset[RIGHT] = final_finger_pos - mc.finger_zero[RIGHT];
        mc.arm_offset[RIGHT] = arm_offset;
    } else {
        mc.finger_offset[LEFT] = final_finger_pos - mc.finger_zero[LEFT];
        mc.arm_offset[LEFT] = arm_offset;
    }
    g_angles[finger_idx] = final_finger_pos;
    ESP_LOGW(TAG,
             "[motion] ARM_BACK keep-side clamp done side=%s final=%ld target=%ld contact=%d current=%umA",
             keep_side == RIGHT ? "right" : "left",
             (long)final_finger_pos, (long)target_pos,
             contact_detected ? 1 : 0, (unsigned)final_current_ma);
    motion_grip_state_mark_clamped(keep_side);
    return 0;
}

static int emm42_execute_arm_back_cmd(motion_cmd cmd, int32_t error[4])
{
    int32_t target_pos[4] = {
        mc.finger_zero[RIGHT] + mc.finger_offset[RIGHT],
        mc.arm_zero[RIGHT] + mc.arm_offset[RIGHT],
        mc.finger_zero[LEFT] + mc.finger_offset[LEFT],
        mc.arm_zero[LEFT] + mc.arm_offset[LEFT],
    };
    int32_t final_pos[4] = {0};
    const int keep_side = (cmd.left_right == RIGHT) ? LEFT : RIGHT;

    if (emm42_clamp_side_before_arm_back(keep_side) != 0) {
        ESP_LOGE(TAG, "Emm42 arm-back aborted before opening return side: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    vTaskDelay(pdMS_TO_TICKS(mcfg.motion_stage_delay_ms));
    emm42_get_current_motion_target(target_pos);

    if (cmd.left_right == RIGHT) {
        target_pos[RIGHT_FINGER_1] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, 0, mc.arm_offset[RIGHT]);
    } else {
        target_pos[LEFT_FINGER_3] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, 0, mc.arm_offset[LEFT]);
    }

    ESP_LOGW(TAG,
             "[motion] ARM_BACK pre-open to gh zero width target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
             (long)target_pos[RIGHT_FINGER_1], (long)target_pos[RIGHT_ARM_2],
             (long)target_pos[LEFT_FINGER_3], (long)target_pos[LEFT_ARM_4]);
    uint8_t preopen_wait_mask = EMM42_WAIT_ARMS |
        (cmd.left_right == RIGHT ? EMM42_WAIT_F1 : EMM42_WAIT_F3);
    uint8_t preopen_open_mask = cmd.left_right == RIGHT ? EMM42_WAIT_F1 : EMM42_WAIT_F3;
    if (emm42_move_motion_target_fast_with_open_overlap(target_pos, final_pos,
                                                        preopen_wait_mask,
                                                        preopen_open_mask) != 0) {
        emm42_hold_all_axes_current();
        ESP_LOGE(TAG, "Emm42 arm-back pre-open failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    vTaskDelay(pdMS_TO_TICKS(mcfg.motion_stage_delay_ms));

    for (int i = 0; i < 4; i++) {
        target_pos[i] = final_pos[i];
    }
    if (cmd.left_right == RIGHT) {
        target_pos[RIGHT_ARM_2] = calculate_arm_home_equivalent_target(final_pos[RIGHT_ARM_2],
                                                                       mc.arm_zero[RIGHT]);
        target_pos[RIGHT_FINGER_1] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, 0,
                                           target_pos[RIGHT_ARM_2] - mc.arm_zero[RIGHT]);
    } else {
        target_pos[LEFT_ARM_4] = calculate_arm_home_equivalent_target(final_pos[LEFT_ARM_4],
                                                                      mc.arm_zero[LEFT]);
        target_pos[LEFT_FINGER_3] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, 0,
                                           target_pos[LEFT_ARM_4] - mc.arm_zero[LEFT]);
    }

    ESP_LOGW(TAG,
             "[motion] ARM_BACK return to gh arm zero target=(f1=%ld,a2=%ld,f3=%ld,a4=%ld)",
             (long)target_pos[RIGHT_FINGER_1], (long)target_pos[RIGHT_ARM_2],
             (long)target_pos[LEFT_FINGER_3], (long)target_pos[LEFT_ARM_4]);
    if (emm42_move_motion_target_fast(target_pos, final_pos) != 0) {
        emm42_hold_all_axes_current();
        ESP_LOGE(TAG, "Emm42 arm-back return failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    for (int i = 0; i < 4; i++) {
        error[i] = abs(target_pos[i] - final_pos[i]);
    }
    return 0;
}

static int emm42_execute_motion_cmd_planned(motion_cmd cmd, int32_t error[4])
{
    if (cmd.type == TYPE_TWIST) {
        return emm42_execute_motion_cmd_direct(cmd, error);
    }
    if (cmd.type == TYPE_FLIP || cmd.type == TYPE_FLIP_ADJUST) {
        return emm42_execute_flip_cmd_staged(cmd, error);
    }
    if (cmd.type == TYPE_FLIP_SYNC) {
        return emm42_execute_flip_cmd_sync(cmd, error);
    }
    if (cmd.type == TYPE_FLIP_SYNC_DELAYED) {
        return emm42_execute_flip_cmd_sync_delayed(cmd, error);
    }
    if (cmd.type == TYPE_ARM_BACK) {
        return emm42_execute_arm_back_cmd(cmd, error);
    }
    return emm42_execute_motion_cmd_waypoints(cmd, error);
}
#endif

static int check_arm_finger_error(int32_t max_error[4], int32_t error[4]) 
{
    for(int i=0; i<4; i++){
        if(error[i] > max_error[i]){
            max_error[i] = error[i];
        }
    }
    const int32_t MAX_FINGER_ERROR = 10 * FINGER_FACTOR;      // 10mm
    const int32_t MAX_ARM_ERROR = EMM42_ENCODER_PER_DEG * 30.0f;  // 30°
    (void)MAX_FINGER_ERROR;
    (void)MAX_ARM_ERROR;
    if(error[0] > 4 * FINGER_FACTOR || error[2] > 4 * FINGER_FACTOR){
#if EMM42_TEST_ENABLED
        emm42_hold_all_axes_current();
#endif
        ESP_LOGE(TAG, "手指电机堵转，1号电机%ld，3号电机%ld", error[0], error[2]);
        return -1;
    }
    if(error[1] > EMM42_ENCODER_PER_DEG * 15.0f || error[3] > EMM42_ENCODER_PER_DEG * 15.0f){
#if EMM42_TEST_ENABLED
        emm42_hold_all_axes_current();
#endif
        ESP_LOGE(TAG, "手臂电机堵转，2号电机%ld，4号电机%ld", error[1], error[3]);
        return -1;
    }

    return 0;
}

static void print_max_error(int32_t max_error[4]){
    ESP_LOGI(TAG, "误差统计：右手指=%.1fmm, 右旋转臂=%.1f°, 左手指=%.1fmm, 左旋转臂=%.1f°", 
        max_error[0] / FINGER_FACTOR, 
        max_error[1] / EMM42_ENCODER_PER_DEG, 
        max_error[2] / FINGER_FACTOR, 
        max_error[3] / EMM42_ENCODER_PER_DEG
    );
}
/*
action示例
旋转一层：L*T R*T L-T L+T R-T R+T 
翻面：L1 R*F L0 R1 L*F R0 L1 R+F L0 L1 R-F L0 R1 L+F R0 R1 L-F R0 
翻面+调整对侧手臂：
L2 L+N L0 
R2 R+N L+F R0 
L2 L+N R+F L0 
R2 R+N L-F R0 
L2 L+N R-F L0 
L2 L+N R*F L0 
R2 R+N R0 
R2 R+N L*F R0
*/
static int translate_motions_str(const char *actions,
                                 motion_cmd cmd_list[MAX_TRANSLATED_MOTION_COMMANDS],
                                 int *estimate_time_cost, int *cmd_count){
    *estimate_time_cost = 0;
    *cmd_count = 0;
    // 定义动作映射表（按token数量从多到少排序）
    typedef struct {
        const char *words[4];// token
        int word_count;      // token长度
        motion_cmd cmd;      // 对应指令
        int *p_time_cost;    // 指令耗时 
    } action_map;
    static const action_map map[] = {
        // 4个token的动作
        {{"L2", "L+N", "R-F", "L0"}, 4, { .type = TYPE_FLIP_ADJUST, .left_right = RIGHT, .dir = DIR_N90 }, &mcfg.table_flip_adjust_90.len},
        {{"L2", "L+N", "R-SF", "L0"}, 4, { .type = TYPE_FLIP_SYNC, .left_right = RIGHT, .dir = DIR_N90 }, &mcfg.table_flip_adjust_90.len},
        {{"L2", "L+N", "R-DSF", "L0"}, 4, { .type = TYPE_FLIP_SYNC_DELAYED, .left_right = RIGHT, .dir = DIR_N90 }, &mcfg.table_flip_adjust_90.len},
        {{"L2", "L+N", "R+F", "L0"}, 4, { .type = TYPE_FLIP_ADJUST, .left_right = RIGHT, .dir = DIR_90 }, &mcfg.table_flip_adjust_n90.len},
        {{"L2", "L+N", "R+SF", "L0"}, 4, { .type = TYPE_FLIP_SYNC, .left_right = RIGHT, .dir = DIR_90 }, &mcfg.table_flip_adjust_n90.len},
        {{"L2", "L+N", "R+DSF", "L0"}, 4, { .type = TYPE_FLIP_SYNC_DELAYED, .left_right = RIGHT, .dir = DIR_90 }, &mcfg.table_flip_adjust_n90.len},
        {{"L2", "L+N", "R*F", "L0"}, 4, { .type = TYPE_FLIP_ADJUST, .left_right = RIGHT, .dir = DIR_180 }, &mcfg.table_flip_adjust_180.len},
        {{"L2", "L+N", "R*SF", "L0"}, 4, { .type = TYPE_FLIP_SYNC, .left_right = RIGHT, .dir = DIR_180 }, &mcfg.table_flip_adjust_180.len},
        {{"L2", "L+N", "R*DSF", "L0"}, 4, { .type = TYPE_FLIP_SYNC_DELAYED, .left_right = RIGHT, .dir = DIR_180 }, &mcfg.table_flip_adjust_180.len},
        {{"R2", "R+N", "L-F", "R0"}, 4, { .type = TYPE_FLIP_ADJUST, .left_right = LEFT, .dir = DIR_N90 }, &mcfg.table_flip_adjust_90.len},
        {{"R2", "R+N", "L-SF", "R0"}, 4, { .type = TYPE_FLIP_SYNC, .left_right = LEFT, .dir = DIR_N90 }, &mcfg.table_flip_adjust_90.len},
        {{"R2", "R+N", "L-DSF", "R0"}, 4, { .type = TYPE_FLIP_SYNC_DELAYED, .left_right = LEFT, .dir = DIR_N90 }, &mcfg.table_flip_adjust_90.len},
        {{"R2", "R+N", "L+F", "R0"}, 4, { .type = TYPE_FLIP_ADJUST, .left_right = LEFT, .dir = DIR_90 }, &mcfg.table_flip_adjust_n90.len},
        {{"R2", "R+N", "L+SF", "R0"}, 4, { .type = TYPE_FLIP_SYNC, .left_right = LEFT, .dir = DIR_90 }, &mcfg.table_flip_adjust_n90.len},
        {{"R2", "R+N", "L+DSF", "R0"}, 4, { .type = TYPE_FLIP_SYNC_DELAYED, .left_right = LEFT, .dir = DIR_90 }, &mcfg.table_flip_adjust_n90.len},
        {{"R2", "R+N", "L*F", "R0"}, 4, { .type = TYPE_FLIP_ADJUST, .left_right = LEFT, .dir = DIR_180 }, &mcfg.table_flip_adjust_180.len},
        {{"R2", "R+N", "L*SF", "R0"}, 4, { .type = TYPE_FLIP_SYNC, .left_right = LEFT, .dir = DIR_180 }, &mcfg.table_flip_adjust_180.len},
        {{"R2", "R+N", "L*DSF", "R0"}, 4, { .type = TYPE_FLIP_SYNC_DELAYED, .left_right = LEFT, .dir = DIR_180 }, &mcfg.table_flip_adjust_180.len},
        // 3个token的动作
        {{"L2", "L+N", "L0"}, 3, { .type = TYPE_ARM_BACK, .left_right = LEFT }, &mcfg.table_no_load.len},
        {{"R2", "R+N", "R0"}, 3, { .type = TYPE_ARM_BACK, .left_right = RIGHT }, &mcfg.table_no_load.len},
        {{"L1", "R+F", "L0"}, 3, { .type = TYPE_FLIP, .left_right = RIGHT, .dir = DIR_90 }, &mcfg.table_flip_90.len},
        {{"L1", "R-F", "L0"}, 3, { .type = TYPE_FLIP, .left_right = RIGHT, .dir = DIR_N90 }, &mcfg.table_flip_90.len},
        {{"L1", "R*F", "L0"}, 3, { .type = TYPE_FLIP, .left_right = RIGHT, .dir = DIR_180 }, &mcfg.table_flip_180.len},
        {{"R1", "L+F", "R0"}, 3, { .type = TYPE_FLIP, .left_right = LEFT, .dir = DIR_90 }, &mcfg.table_flip_90.len},
        {{"R1", "L-F", "R0"}, 3, { .type = TYPE_FLIP, .left_right = LEFT, .dir = DIR_N90 }, &mcfg.table_flip_90.len},
        {{"R1", "L*F", "R0"}, 3, { .type = TYPE_FLIP, .left_right = LEFT, .dir = DIR_180 }, &mcfg.table_flip_180.len},
        // 1个token的动作
        {{"R-T"}, 1, { .type = TYPE_TWIST, .left_right = RIGHT, .dir = DIR_N90 }, &mcfg.table_twist_90.len},
        {{"R+T"}, 1, { .type = TYPE_TWIST, .left_right = RIGHT, .dir = DIR_90 }, &mcfg.table_twist_90.len},
        {{"R*T"}, 1, { .type = TYPE_TWIST, .left_right = RIGHT, .dir = DIR_180 }, &mcfg.table_twist_180.len},
        {{"L-T"}, 1, { .type = TYPE_TWIST, .left_right = LEFT, .dir = DIR_N90 }, &mcfg.table_twist_90.len},
        {{"L+T"}, 1, { .type = TYPE_TWIST, .left_right = LEFT, .dir = DIR_90 }, &mcfg.table_twist_90.len},
        {{"L*T"}, 1, { .type = TYPE_TWIST, .left_right = LEFT, .dir = DIR_180 }, &mcfg.table_twist_180.len}
    };
    const int map_size = sizeof(map) / sizeof(map[0]);

    // 直接处理输入字符串（避免内存复制）
    const char *p = actions;
    while (*p != '\0' && *cmd_count < MAX_TRANSLATED_MOTION_COMMANDS) {
        // 跳过空格
        while (*p == ' ' || *p == '\t' || *p == '\n') p++;
        if (*p == '\0') break;

        // 记录当前token起始位置
        const char *start = p;
        
        // 找到当前token结束位置
        while (*p != ' ' && *p != '\t' && *p != '\n' && *p != '\0') p++;
        int token_len = p - start;

        // 尝试匹配各种长度的动作模式
        int matched = 0;
        for (int i = 0; i < map_size; i++) {
            const action_map *m = &map[i];
            
            // 检查剩余长度是否足够
            const char *check_ptr = start;
            int match_ok = 1;
            
            // 检查当前token是否匹配模式中的第一个token
            int first_token_len = strlen(m->words[0]);
            if (token_len != first_token_len || 
                memcmp(start, m->words[0], token_len) != 0) {
                continue;
            }
            
            // 检查后续token是否匹配
            for (int j = 1; j < m->word_count; j++) {
                // 移动到下一个token
                while (*check_ptr != '\0' && !(*check_ptr == ' ' || *check_ptr == '\t' || *check_ptr == '\n')) {
                    check_ptr++;
                }
                while (*check_ptr == ' ' || *check_ptr == '\t' || *check_ptr == '\n') check_ptr++;
                
                // 检查是否结束
                if (*check_ptr == '\0') {
                    match_ok = 0;
                    break;
                }
                
                // 获取下一个token
                const char *next_start = check_ptr;
                while (*check_ptr != ' ' && *check_ptr != '\t' && *check_ptr != '\n' && *check_ptr != '\0') check_ptr++;
                int next_token_len = check_ptr - next_start;
                
                // 比较token
                int cmp_len = strlen(m->words[j]);
                if (next_token_len != cmp_len || 
                    memcmp(next_start, m->words[j], next_token_len) != 0) {
                    match_ok = 0;
                    break;
                }
            }
            
            // 如果匹配成功
            if (match_ok) {
                cmd_list[(*cmd_count)++] = m->cmd;
                *estimate_time_cost += *(m->p_time_cost);
                if (m->word_count > 1) {
                    p = check_ptr;  // 对于多token动作，更新指针到最后一个token之后
                }
                matched = 1;
                break;
            }
        }
        
        // 如果没有匹配任何模式
        if (!matched) {
            // 提取当前token用于错误信息
            char token_buf[32];
            int copy_len = token_len < 31 ? token_len : 31;
            memcpy(token_buf, start, copy_len);
            token_buf[copy_len] = '\0';
            
            ESP_LOGI(TAG, "未知动作: %s", token_buf);
            return -1;
        }
    }
    if (*p != '\0') {
        ESP_LOGE(TAG, "motion command count exceeds %d", MAX_TRANSLATED_MOTION_COMMANDS);
        return -1;
    }
    return 0;
}
int get_time_motions_str(const char *actions){
    int cmd_count, estimate_time_cost;
    motion_cmd cmd_list[MAX_TRANSLATED_MOTION_COMMANDS];
    if(translate_motions_str(actions, cmd_list, &estimate_time_cost, &cmd_count) != 0){
        return -1;
    }else{
        // ESP_LOGI(TAG, "%s -> %d", actions, estimate_time_cost);
        return (int)roundf(estimate_time_cost * 0.2f);
    }
}

int motion_run_direct_sequence(const char *actions)
{
#if EMM42_TEST_ENABLED
    int64_t start_time = esp_timer_get_time();
    if (!mc.init) {
        ESP_LOGE(TAG, "need cmd_zero before direct motions");
        return -1;
    }
    motion_cmd cmd_list[MAX_TRANSLATED_MOTION_COMMANDS];
    int cmd_count = 0;
    int estimate_time_cost = 0;
    if (translate_motions_str(actions, cmd_list, &estimate_time_cost, &cmd_count) != 0) {
        ESP_LOGE(TAG, "failed to parse direct motion sequence");
        return -1;
    }

    int32_t error[4] = {0};
    int32_t max_error[4] = {0};
    for (int i = 0; i < cmd_count; i++) {
        if (emm42_abort_if_requested("direct motion sequence")) {
            return -1;
        }
        if (cmd_list[i].type != TYPE_TWIST) {
            ESP_LOGE(TAG, "direct motions only support T actions, cmd=0x%02X", cmd_list[i].cmd);
            return -1;
        }
        memset(error, 0, sizeof(error));
        if (emm42_execute_motion_cmd_direct(cmd_list[i], error) != 0) {
            return -1;
        }
        if (check_arm_finger_error(max_error, error) != 0) {
            return -1;
        }
    }
    print_max_error(max_error);
    ESP_LOGI(TAG, "direct motions elapsed %.3fs",
             (esp_timer_get_time() - start_time) / 1000000.0f);
    return 0;
#else
    return motions(actions);
#endif
}

int motions(const char *actions) 
{
#if EMM42_TEST_ENABLED
    int64_t start_time = esp_timer_get_time();
    if (!mc.init) {
        ESP_LOGE(TAG, "need cmd_zero before motions");
        return -1;
    }
    motion_cmd cmd_list[MAX_TRANSLATED_MOTION_COMMANDS];
    int cmd_count = 0;
    int estimate_time_cost = 0;
    if (translate_motions_str(actions, cmd_list, &estimate_time_cost, &cmd_count) != 0) {
        ESP_LOGE(TAG, "failed to parse motion sequence");
        return -1;
    }

    motion_grip_state_reset(true);
    int32_t error[4] = {0};
    int32_t max_error[4] = {0};
    for (int i = 0; i < cmd_count; i++) {
        if (emm42_abort_if_requested("planned motion sequence")) {
            motion_grip_state_invalidate();
            return -1;
        }
        if (i > 0 && cmd_list[i].type == TYPE_TWIST) {
            int clamp_side = -1;
            const char *prev_action = NULL;
            if (cmd_list[i - 1].type == TYPE_ARM_BACK) {
                clamp_side = cmd_list[i - 1].left_right;
                prev_action = "ARM_BACK";
            } else if (cmd_list[i - 1].type == TYPE_FLIP_SYNC_DELAYED) {
                clamp_side = cmd_list[i - 1].left_right;
                prev_action = "FLIP_DSYNC";
            } else if (cmd_list[i - 1].type == TYPE_FLIP ||
                       cmd_list[i - 1].type == TYPE_FLIP_ADJUST ||
                       cmd_list[i - 1].type == TYPE_FLIP_SYNC) {
                clamp_side = (cmd_list[i - 1].left_right == RIGHT) ? LEFT : RIGHT;
                prev_action = (cmd_list[i - 1].type == TYPE_FLIP) ? "FLIP" :
                    ((cmd_list[i - 1].type == TYPE_FLIP_SYNC) ? "FLIP_SYNC" : "FLIP_ADJUST");
            }

            if (clamp_side >= 0) {
                ESP_LOGW(TAG,
                         "[motion] %s re-clamp side=%s before twist cmd=0x%02X",
                         prev_action,
                         clamp_side == RIGHT ? "right" : "left",
                         cmd_list[i].cmd);
            }
            if (clamp_side >= 0 && emm42_clamp_side_before_arm_back(clamp_side) != 0) {
                ESP_LOGE(TAG,
                         "Emm42 re-clamp after %s failed before twist: cmd=0x%02X",
                         prev_action,
                         cmd_list[i].cmd);
                motion_grip_state_invalidate();
                return -1;
            }
        }
        memset(error, 0, sizeof(error));
        if (emm42_execute_motion_cmd_planned(cmd_list[i], error) != 0) {
            motion_grip_state_invalidate();
            return -1;
        }
        motion_grip_state_update_after_cmd(cmd_list[i]);
        if (check_arm_finger_error(max_error, error) != 0) {
            motion_grip_state_invalidate();
            return -1;
        }
    }
    print_max_error(max_error);
    ESP_LOGI(TAG, "motions() Emm42 elapsed %.3fs",
             (esp_timer_get_time() - start_time) / 1000000.0f);
    return 0;
#else
    int64_t start_time = esp_timer_get_time();
    if (!mc.init) {
        ESP_LOGE(TAG, "需要先调用cmd_zero");
        return -1;
    }
    motion_cmd cmd_list[MAX_TRANSLATED_MOTION_COMMANDS];
    int cmd_count, estimate_time_cost;
    int time_in_second = 1;
    if(translate_motions_str(actions, cmd_list, &estimate_time_cost, &cmd_count) != 0){
        ESP_LOGE(TAG, "解析动作序列失败");
    }
    // ESP_LOGI(TAG, "预估耗时%.3fs", estimate_time_cost / 5000.0f);
    // for(int i=0; i<cmd_count; i++){
    //     ESP_LOGI(TAG, "index=%d: type=%d, lr=%d, dir=%d", i, cmd_list[i].type, cmd_list[i].left_right, cmd_list[i].dir);
    // }
    // 块大小
    const int BLOCK_SIZE = 256;
    // 四个电机的位置控制（严格同步）
    int32_t data[4][BLOCK_SIZE];
    // 电流控制
    uint8_t finger_1_current[BLOCK_SIZE];
    uint8_t finger_3_current[BLOCK_SIZE];
    // 运动控制表索引
    int table_idx = 0;
    // 数据库索引
    int idx = 0;
    // 标记是否为第一个数据块
    bool first_block = true;  

    int32_t pos_offset[4] = {0};
    int32_t error[4] = {0};
    int32_t max_error[4] = {0};

    for(int i=0; i<cmd_count; ){
        motion_cmd cmd = cmd_list[i];
        int status = get_pos_from_table(pos_offset, &finger_1_current[idx], &finger_3_current[idx], table_idx, cmd);
        if(status < 0){
            ESP_LOGE(TAG, "未知的运动控制指令0x%x", cmd.cmd);
            return -1;
        }
        data[RIGHT_FINGER_1][idx] = mc.finger_zero[RIGHT] + pos_offset[RIGHT_FINGER_1];
        data[RIGHT_ARM_2][idx] = mc.arm_zero[RIGHT]    + pos_offset[RIGHT_ARM_2];
        data[LEFT_FINGER_3][idx] = mc.finger_zero[LEFT] + pos_offset[LEFT_FINGER_3];
        data[LEFT_ARM_4][idx] = mc.arm_zero[LEFT]    + pos_offset[LEFT_ARM_4];
        idx++;

        // 缓冲区满时发送数据
        if (idx >= BLOCK_SIZE) {
            if(send_data_four_block(data, BLOCK_SIZE, &first_block, 
                                    mcfg.max_current, finger_1_current, finger_3_current,
                                    error) != 0){
                return -1;
            }
            if(check_arm_finger_error(max_error, error) != 0){
                return -1;
            }
            idx = 0;
        }
        // 每隔秒汇报一次当前阶段的最大误差
        if(esp_timer_get_time() - start_time > time_in_second * 1000000){
            time_in_second++;
            print_max_error(max_error);
            memset(max_error, 0, sizeof(max_error));
        }
        // 如果是最后一个数据点，加载下一组数据
        if(status == 1){
            // 更新全局偏移量数据
            mc.finger_offset[RIGHT] = pos_offset[RIGHT_FINGER_1];
            mc.arm_offset[RIGHT]    = pos_offset[RIGHT_ARM_2];
            mc.finger_offset[LEFT]  = pos_offset[LEFT_FINGER_3];
            mc.arm_offset[LEFT]     = pos_offset[LEFT_ARM_4];
            table_idx = 0;
            // 加载下一组数据
            i ++;
        }else{
            table_idx++;
        }
    }

    // 处理剩余数据
    if (idx > 0) {
        if(send_data_four_block(data, idx, &first_block, mcfg.max_current,
                                finger_1_current, finger_3_current, error) != 0){
            return -1;
        }
        if(check_arm_finger_error(max_error, error) != 0){
            return -1;
        }
    }
    // 等待自然停止
    for(int i=1; i<=4; i++){
        int result = wait_for_fifo_space_or_block(i, -1, NULL, &error[i-1], false);
        if(result != WAIT_MOTION_FINISH){
            return -1;
        }
    }
    if(check_arm_finger_error(max_error, error) != 0){
        return -1;
    }
    print_max_error(max_error);
    ESP_LOGI(TAG, "motions()实际耗时%.3fs", (esp_timer_get_time() - start_time) / 1000000.0f);
    return 0;
#endif
}

void print_pos(void)
{
    for (int i = 1; i <= 4; i++) {
        int32_t pos;
        cmd_get_pos(i, &pos);
        // 即使没有打印信息，也会更新g_angles[4]
        // ESP_LOGI(TAG, "电机 %d 位置: %ld", i, pos);
    }
}

int motion_read_positions(int32_t pos[4])
{
    if (pos == NULL) {
        return -1;
    }
    for (int i = 1; i <= 4; i++) {
        if (cmd_get_pos(i, &pos[i - 1]) != 0) {
            return -1;
        }
    }
    return 0;
}

void motion_log_positions(void)
{
    int32_t pos[4] = {0};
    if (motion_read_positions(pos) != 0) {
        ESP_LOGE(TAG, "failed to read current motor positions");
        return;
    }
    ESP_LOGI(TAG, "[gpos] f1=%ld a2=%ld f3=%ld a4=%ld",
             (long)pos[0], (long)pos[1], (long)pos[2], (long)pos[3]);
}

// 检查通信稳定性
int motion_self_test(void) 
{
    int avg_voltage = 0, avg_temperature = 0;
    int error_count = 0;
    for(int count=0; count<16; count++){
        for (int i = 1; i <= 4; i++) {
            StatResponse resp;
            if (cmd_stat(i, &resp) == 0) {
                avg_voltage += resp.voltage;
                avg_temperature += resp.temperature;
            }else{
                error_count ++;
                ESP_LOGE(TAG, "%d号电机通信不稳定", i);
            }
        }
        // 出现不稳定的情况不要立即退出，4个电机都检查一遍再退出
        if(error_count != 0){
            break;
        }
    }
    if(error_count != 0){
        return -1;
    }else{
        avg_voltage /= 64;
        avg_temperature /= 64;
        ESP_LOGI(TAG, "完成电机通信自检，平均电压%.3fV, 平均温度%d℃", avg_voltage/1000.0f, avg_temperature);

        return 0;
    }
}

// 复位全部电机
int motion_reset_all(void)
{
    int error_count = 0;
    for (int i = 1; i <= 4; i++) {
        if(cmd_reset(i) != 0){
            error_count ++;
            ESP_LOGE(TAG, "复位%d号电机控制板失败，控制板不支持这一功能", i);
        }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    for (int i = 1; i <= 4; i++) {
        StatResponse resp;
        
        if (cmd_stat(i, &resp) == 0) {
            if(resp.cmd_count != 1){
                error_count ++;
                ESP_LOGE(TAG, "复位%d号电机控制板失败，指令计数没有清零", i);
            }
        }else{
            error_count ++;
            ESP_LOGE(TAG, "复位%d号电机控制板失败，复位后控制板连接中断", i);
        }
    }
    if(error_count == 0){
        ESP_LOGI(TAG, "复位全部电机控制板成功");
    }
    for (int i = 0; i < 4; i++) {
        g_emm42_enabled[i] = false;
    }
    return error_count;
}

const gripper_status_t *gripper_get_status(void)
{
    return &g_gripper_status;
}

const gripper_debug_params_t *gripper_get_debug_params(void)
{
    gripper_init_params_if_needed();
    return &g_gripper_params;
}

void gripper_request_stop(void)
{
    atomic_store(&g_gripper_stop_requested, true);
}

void motion_stop_current_monitor(void)
{
    atomic_store(&g_current_monitor_active, false);
}

int motion_start_current_monitor(int interval_ms)
{
#if EMM42_TEST_ENABLED
    if (interval_ms <= 0) {
        interval_ms = 100;
    }
    if (atomic_exchange(&g_current_monitor_active, true)) {
        ESP_LOGW(TAG, "[current] monitor already running");
        return 0;
    }
    BaseType_t ret = xTaskCreate(emm42_current_monitor_task,
                                 "emm42_current_monitor",
                                 4096,
                                 (void *)(intptr_t)interval_ms,
                                 4,
                                 NULL);
    if (ret != pdPASS) {
        atomic_store(&g_current_monitor_active, false);
        ESP_LOGE(TAG, "[current] failed to create monitor task");
        return -1;
    }
    return 0;
#else
    (void)interval_ms;
    return -1;
#endif
}

void gripper_clear_stop_request(void)
{
    atomic_store(&g_gripper_stop_requested, false);
}

bool gripper_stop_requested(void)
{
    return atomic_load(&g_gripper_stop_requested);
}

int gripper_set_debug_param(const char *name, float value)
{
    gripper_init_params_if_needed();
    if (name == NULL) {
        return -1;
    }
    if (strcmp(name, "finger_init") == 0) {
        g_gripper_params.finger_init = (int)lroundf(value);
        return 0;
    }
    if (strcmp(name, "finger_clamp") == 0) {
        int target = (int)lroundf(value);
        g_gripper_params.finger_clamp = target;
        g_gripper_params.clamp_offset_f1 = target;
        g_gripper_params.clamp_offset_f3 = target;
        mcfg.finger_clamp = target;
        mcfg.clamp_offset_f1 = target;
        mcfg.clamp_offset_f3 = target;
        return 0;
    }
    if (strcmp(name, "clamp_mm") == 0) {
        int target = FINGER_DIST2ENC(value);
        g_gripper_params.finger_clamp = target;
        g_gripper_params.clamp_offset_f1 = target;
        g_gripper_params.clamp_offset_f3 = target;
        mcfg.finger_clamp = target;
        mcfg.clamp_offset_f1 = target;
        mcfg.clamp_offset_f3 = target;
        return 0;
    }
    if (strcmp(name, "clamp_f1") == 0) {
        int target = (int)lroundf(value);
        g_gripper_params.clamp_offset_f1 = target;
        mcfg.clamp_offset_f1 = target;
        return 0;
    }
    if (strcmp(name, "clamp_f3") == 0) {
        int target = (int)lroundf(value);
        g_gripper_params.clamp_offset_f3 = target;
        mcfg.clamp_offset_f3 = target;
        return 0;
    }
    if (strcmp(name, "prepare_f1") == 0) {
        int target = (int)lroundf(value);
        g_gripper_params.prepare_offset_f1 = target;
        mcfg.prepare_offset_f1 = target;
        return 0;
    }
    if (strcmp(name, "prepare_f3") == 0) {
        int target = (int)lroundf(value);
        g_gripper_params.prepare_offset_f3 = target;
        mcfg.prepare_offset_f3 = target;
        return 0;
    }
    if (strcmp(name, "clamp_detect_error_mm") == 0) {
        if (value < 0.0f) {
            return -1;
        }
        g_gripper_params.clamp_detect_error_mm = value;
        return 0;
    }
    if (strcmp(name, "clamp_contact_max_mm") == 0) {
        if (value < 0.0f) {
            return -1;
        }
        g_gripper_params.clamp_contact_max_mm = value;
        mcfg.clamp_contact_max_mm = (int)lroundf(value);
        return 0;
    }
    if (strcmp(name, "clamp_current_min_ma") == 0 ||
        strcmp(name, "clamp_min_ma") == 0) {
        g_gripper_params.clamp_current_min_ma = max(0, (int)lroundf(value));
        g_gripper_params.clamp_current_min_f1_ma = g_gripper_params.clamp_current_min_ma;
        g_gripper_params.clamp_current_min_f3_ma = g_gripper_params.clamp_current_min_ma;
        mcfg.clamp_current_min_ma = g_gripper_params.clamp_current_min_ma;
        mcfg.clamp_current_min_f1_ma = g_gripper_params.clamp_current_min_f1_ma;
        mcfg.clamp_current_min_f3_ma = g_gripper_params.clamp_current_min_f3_ma;
        return 0;
    }
    if (strcmp(name, "clamp_current_max_ma") == 0 ||
        strcmp(name, "clamp_max_ma") == 0) {
        g_gripper_params.clamp_current_max_ma = max(0, (int)lroundf(value));
        g_gripper_params.clamp_current_max_f1_ma = g_gripper_params.clamp_current_max_ma;
        g_gripper_params.clamp_current_max_f3_ma = g_gripper_params.clamp_current_max_ma;
        mcfg.clamp_current_max_ma = g_gripper_params.clamp_current_max_ma;
        mcfg.clamp_current_max_f1_ma = g_gripper_params.clamp_current_max_f1_ma;
        mcfg.clamp_current_max_f3_ma = g_gripper_params.clamp_current_max_f3_ma;
        return 0;
    }
    if (strcmp(name, "clamp_min_f1_ma") == 0 ||
        strcmp(name, "clamp_current_min_f1_ma") == 0) {
        g_gripper_params.clamp_current_min_f1_ma = max(0, (int)lroundf(value));
        mcfg.clamp_current_min_f1_ma = g_gripper_params.clamp_current_min_f1_ma;
        return 0;
    }
    if (strcmp(name, "clamp_min_f3_ma") == 0 ||
        strcmp(name, "clamp_current_min_f3_ma") == 0) {
        g_gripper_params.clamp_current_min_f3_ma = max(0, (int)lroundf(value));
        mcfg.clamp_current_min_f3_ma = g_gripper_params.clamp_current_min_f3_ma;
        return 0;
    }
    if (strcmp(name, "clamp_max_f1_ma") == 0 ||
        strcmp(name, "clamp_current_max_f1_ma") == 0) {
        g_gripper_params.clamp_current_max_f1_ma = max(0, (int)lroundf(value));
        mcfg.clamp_current_max_f1_ma = g_gripper_params.clamp_current_max_f1_ma;
        return 0;
    }
    if (strcmp(name, "clamp_max_f3_ma") == 0 ||
        strcmp(name, "clamp_current_max_f3_ma") == 0) {
        g_gripper_params.clamp_current_max_f3_ma = max(0, (int)lroundf(value));
        mcfg.clamp_current_max_f3_ma = g_gripper_params.clamp_current_max_f3_ma;
        return 0;
    }
    if (strcmp(name, "stall_current_ma") == 0 ||
        strcmp(name, "stall_ma") == 0) {
        g_gripper_params.stall_current_ma = max(0, (int)lroundf(value));
        mcfg.stall_current_ma = g_gripper_params.stall_current_ma;
        return 0;
    }
    if (strcmp(name, "settle_ms") == 0) {
        g_gripper_params.settle_ms = max(0, (int)lroundf(value));
        return 0;
    }
    if (strcmp(name, "release_verify_window") == 0) {
        if (value < 0.0f) {
            return -1;
        }
        g_gripper_params.release_verify_window = value;
        return 0;
    }
    if (strcmp(name, "clamp_verify_window") == 0) {
        if (value < 0.0f) {
            return -1;
        }
        g_gripper_params.clamp_verify_window = value;
        return 0;
    }
    if (strcmp(name, "repeat_delay_ms") == 0) {
        g_gripper_params.repeat_delay_ms = max(0, (int)lroundf(value));
        return 0;
    }
    return -1;
}

void gripper_dump_debug_state(void)
{
    const gripper_debug_params_t *params = gripper_get_debug_params();
    const gripper_status_t *status = gripper_get_status();
    ESP_LOGI(TAG,
             "[gripper] params finger_init=%d finger_clamp=%d release_f1=%d release_f3=%d prepare_f1=%d prepare_f3=%d clamp_f1=%d clamp_f3=%d clamp_detect_error_mm=%.3f clamp_contact_max_mm=%.3f clamp_min=(f1=%d,f3=%d) clamp_max=(f1=%d,f3=%d) stall_current_ma=%d settle_ms=%d release_verify_window=%.3f clamp_verify_window=%.3f repeat_delay_ms=%d stop=%d",
             params->finger_init,
             params->finger_clamp,
             params->release_offset_f1,
             params->release_offset_f3,
             params->prepare_offset_f1,
             params->prepare_offset_f3,
             params->clamp_offset_f1,
             params->clamp_offset_f3,
             params->clamp_detect_error_mm,
             params->clamp_contact_max_mm,
             gripper_clamp_min_current_for_node(1),
             gripper_clamp_min_current_for_node(3),
             gripper_clamp_max_current_for_node(1),
             gripper_clamp_max_current_for_node(3),
             params->stall_current_ma,
             params->settle_ms,
             params->release_verify_window,
             params->clamp_verify_window,
             params->repeat_delay_ms,
             gripper_stop_requested());
    ESP_LOGI(TAG,
             "[gripper] coupling right=%d/%d left=%d/%d",
             mcfg.arm_finger_coupling_right_num,
             mcfg.arm_finger_coupling_right_den,
             mcfg.arm_finger_coupling_left_num,
             mcfg.arm_finger_coupling_left_den);
    gripper_log_status(status);
}

int gripper_capture_current_release_position(void)
{
    gripper_clear_stop_request();
    return gripper_capture_current_target(true);
}

int gripper_capture_current_clamp_position(void)
{
    gripper_clear_stop_request();
    return gripper_capture_current_target(false);
}

int gripper_cycle_once(void)
{
    if (gripper_stop_requested()) {
        gripper_reset_status();
        g_gripper_status.action = GRIPPER_ACTION_CYCLE;
        g_gripper_status.result = GRIPPER_RESULT_FAIL_MOTION_OR_TIMEOUT;
        g_gripper_status.fail_reason = GRIPPER_FAIL_STOP_REQUESTED;
        gripper_log_status(&g_gripper_status);
        return -1;
    }
    if (two_finger_init() != 0) {
        return -1;
    }
    if (gripper_stop_requested()) {
        return -1;
    }
    if (two_finger_clamp() != 0) {
        return -1;
    }
    if (gripper_stop_requested()) {
        return -1;
    }
    return two_finger_init();
}

int gripper_repeat(int count, bool stop_on_fail)
{
    gripper_init_params_if_needed();
    if (count <= 0) {
        return -1;
    }

    float max_error_mm = 0.0f;
    float max_asymmetry_mm = 0.0f;
    int first_fail_cycle = 0;
    int success_count = 0;
    float start_home_width_mm = gripper_current_width_mm();

    for (int i = 1; i <= count; i++) {
        if (gripper_stop_requested()) {
            gripper_reset_status();
            g_gripper_status.action = GRIPPER_ACTION_CYCLE;
            g_gripper_status.result = GRIPPER_RESULT_FAIL_MOTION_OR_TIMEOUT;
            g_gripper_status.fail_reason = GRIPPER_FAIL_STOP_REQUESTED;
            g_gripper_status.cycle_index = i;
            g_gripper_status.cycle_total = count;
            g_gripper_status.success_count = success_count;
            g_gripper_status.first_fail_cycle = first_fail_cycle;
            g_gripper_status.max_error_mm = max_error_mm;
            g_gripper_status.max_asymmetry_mm = max_asymmetry_mm;
            gripper_log_status(&g_gripper_status);
            return -1;
        }

        int ret = gripper_cycle_once();
        g_gripper_status.action = GRIPPER_ACTION_CYCLE;
        g_gripper_status.cycle_index = i;
        g_gripper_status.cycle_total = count;
        max_error_mm = fmaxf(max_error_mm, g_gripper_status.max_error_side_mm);
        max_asymmetry_mm = fmaxf(max_asymmetry_mm, g_gripper_status.asymmetry_mm);

        if (ret == 0) {
            success_count++;
        } else if (first_fail_cycle == 0) {
            first_fail_cycle = i;
        }

        g_gripper_status.success_count = success_count;
        g_gripper_status.first_fail_cycle = first_fail_cycle;
        g_gripper_status.max_error_mm = max_error_mm;
        g_gripper_status.max_asymmetry_mm = max_asymmetry_mm;

        if (ret != 0 && stop_on_fail) {
            break;
        }
        if (g_gripper_params.repeat_delay_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(g_gripper_params.repeat_delay_ms));
        }
    }

    if (g_gripper_home_reference_valid) {
        g_gripper_status.drift_mm = fabsf(gripper_current_width_mm() - start_home_width_mm);
    }
    ESP_LOGI(TAG,
             "[gripper] cycle_summary total=%d success=%d first_fail=%d max_error=%.3fmm max_asym=%.3fmm drift=%.3fmm",
             count,
             success_count,
             first_fail_cycle,
             max_error_mm,
             max_asymmetry_mm,
             g_gripper_status.drift_mm);
    return first_fail_cycle == 0 ? 0 : -1;
}
