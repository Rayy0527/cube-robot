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
#include "nvs.h"
#include "motion.h"
#include "pin_def.h"
#include "scurve.h"

static const char *TAG = "motion";

#define ZDT_X_DRIVER_ENABLED 1
#define ZDT_X_BAUD_RATE 115200
#define ZDT_X_ACK 0x6B
#define ZDT_X_READ_LINEAR_ENCODER 0x31
#define ZDT_X_READ_HOME_STATUS 0x3B
#define ZDT_X_READ_POS 0x36
#define ZDT_X_READ_STATUS 0x3A
#define ZDT_X_READ_PHASE_CURRENT 0x27
#define ZDT_X_READ_MOTOR_TYPE 0x1A
#define ZDT_X_SET_SINGLE_TURN_ZERO 0x93
#define ZDT_X_MODIFY_HOME_PARAMS 0x4C
#define ZDT_X_ENABLE 0xF3
#define ZDT_X_SYNC 0xFF
#define ZDT_X_TRAPEZOID_CURRENT_LIMITED_POSITION 0xCD
#define ZDT_X_IMMEDIATE_STOP 0xFE
#define ZDT_X_DEFAULT_CD_ACCEL_RPM_PER_S 10
#define ZDT_X_DEFAULT_CD_DECEL_RPM_PER_S 10
#define ZDT_X_DEFAULT_CD_MAX_SPEED_DECI_RPM 200
#define ZDT_X_DEFAULT_CD_CURRENT_LIMIT_MA 400
#define ZDT_X_DEFAULT_FINGER_CLAMP_CURRENT_LIMIT_MA 400
#define ZDT_X_DEFAULT_FINGER_RELEASE_CURRENT_LIMIT_MA 550
#define ZDT_X_DEFAULT_OPEN_OVERLAP_PERCENT 70
#define ZDT_X_DEFAULT_CLAMP_OVERLAP_PERCENT 100
#define ZDT_X_DEFAULT_ARM_STALL_WINDOW_MS 300
#define ZDT_X_DEFAULT_FINGER_CONTACT_WINDOW_MS 450
#define ZDT_X_DEFAULT_MIN_PROGRESS_COUNTS 240
#define ZDT_X_DEFAULT_MOTION_TIMEOUT_MS 5000
#define ZDT_X_BUS_GAP_MS 12
#define ZDT_X_READ_TIMEOUT_MS 250
#define ZDT_X_MOVE_TIMEOUT_MS 500
#define ZDT_X_GRIPPER_SYNC_TRIGGER_RETRY_COUNT 3
#define ZDT_X_GRIPPER_SYNC_PRELOAD_SETTLE_MS 40
#define ZDT_X_GRIPPER_SYNC_START_VERIFY_DELAY_MS 100
#define ZDT_X_GRIPPER_SYNC_START_MIN_MOTION_COUNTS 320
#define ZDT_X_SPIN_STOP_MIN_DELTA 300
#define ZDT_X_SPIN_STOP_CONFIRM_COUNT 3
#define ZDT_X_SPIN_JOG_COUNTS ZDT_X_ENCODER_PER_REV
#define ZDT_X_SPIN_ARM_DRIFT_LIMIT 320
#define ZDT_X_CLAMP_DETECT_ERROR_MM 3.0f
#define ZDT_X_CLAMP_CONTACT_MAX_ERROR_MM 12.0f
#define ZDT_X_CLAMP_CONTACT_GRACE_US 80000
#define GRIPPER_PREPARE_OPEN_COUNTS 20000
#define GRIPPER_DEBUG_RELEASE_EXTRA_MM 2.0f
#define GRIPPER_DEBUG_CLAMP_EXTRA_MM 2.0f
#define MOTION_CFG_RUNTIME_PATH "/spiffs/motion.cfg"
#define MOTION_CFG_TMP_PATH "/spiffs/motion.cfg.tmp"
#define MAX_TRANSLATED_MOTION_COMMANDS 512

#define ZDT_X_ENCODER_PER_REV 655360
#define SOURCE_TABLE_ENCODER_PER_REV 32768
#define SOURCE_TABLE_ENCODER_PER_90_DEG (SOURCE_TABLE_ENCODER_PER_REV / 4)
#define SOURCE_TABLE_ENCODER_PER_180_DEG (SOURCE_TABLE_ENCODER_PER_REV / 2)
#define ZDT_X_ENCODER_PER_90_DEG (ZDT_X_ENCODER_PER_REV / 4)
#define ZDT_X_ENCODER_PER_180_DEG (ZDT_X_ENCODER_PER_REV / 2)
#define ZDT_X_ENCODER_PER_DEG (ZDT_X_ENCODER_PER_REV / 360.0f)
#define ZDT_X_AUTO_HOME_TRAVEL_COUNTS ZDT_X_ENCODER_PER_REV
#define ZDT_X_AUTO_HOME_SPEED_DECI_RPM 200
#define ZDT_X_AUTO_HOME_ACCEL_RPM_PER_S 50
#define ZDT_X_AUTO_HOME_DECEL_RPM_PER_S 50
#define ZDT_X_AUTO_HOME_CURRENT_LIMIT_MA 300
// 60ms stationary evidence plus one 20ms polling interval stays below 0.1s.
#define ZDT_X_AUTO_HOME_CONTACT_WINDOW_MS 60
#define ZDT_X_AUTO_HOME_START_GUARD_MS 60
#define ZDT_X_AUTO_HOME_TIMEOUT_MS 15000
#define ZDT_X_AUTO_HOME_TARGET_MARGIN_COUNTS 2048
#define ZDT_X_ARM_HOME_SPEED_RPM 5
#define ZDT_X_ARM_HOME_TIMEOUT_MS 15000
#define ZDT_X_ARM_HOME_POLL_MS 50
#define ZDT_X_ARM_HOME_VERIFY_TOLERANCE_RAW 512
#define ZDT_X_ARM_HOME_VERIFY_STABLE_RAW 64
#define ZDT_X_ARM_HOME_NVS_NAMESPACE "arm_home"
#define ZDT_X_ARM_HOME_NVS_VALID "valid"
#define ZDT_X_ARM_HOME_NVS_RIGHT "a1_raw"
#define ZDT_X_ARM_HOME_NVS_LEFT "a3_raw"
#define GRIPPER_SMALL_GEAR_TEETH 28
#define GRIPPER_BIG_GEAR_TEETH 58
#define GRIPPER_ARM_COUPLING_NUM (-29)
#define GRIPPER_ARM_COUPLING_DEN 14
#define GRIPPER_CLAMP_ENCODER_SIGN (-1)
#define GRIPPER_PHASE_LIMIT_TOLERANCE_COUNTS 2560
#define ZDT_X_SYNC_START_GRACE_MS 300
#define ZDT_X_SYNC_STOP_STABLE_MS 120
#define ZDT_X_SYNC_STOP_CONFIRM_COUNT 3
#define ZDT_X_RELEASE_START_RETRY_COUNT 1
#define ZDT_X_RELEASE_START_RETRY_WINDOW_MS 120
#define ZDT_X_RELEASE_RETRY_HOLD_MS 1200
#define ZDT_X_RELEASE_CURRENT_LOG_INTERVAL_MS 200
#define ZDT_X_COUPLED_PAIR_RETRY_COUNT 1
#define ZDT_X_COUPLED_PHASE_RESTORE_PROGRESS_GAP_PERMILLE 200
#define ZDT_X_COUPLED_OPEN_ARM_LEAD_COUNTS (ZDT_X_ENCODER_PER_REV / 360)
#define ZDT_X_WAIT_COUPLED_RETRY (-2)
#define ZDT_X_DEFAULT_SETTLE_POS_ERROR 240
#define ZDT_X_DEFAULT_STABLE_DELTA 120
#define ZDT_X_DEFAULT_NEAR_TARGET_ERROR 1280
#define ZDT_X_DEFAULT_SETTLE_CONFIRM_COUNT 2
#define ZDT_X_STALL_POLL_MS 20
#define ZDT_X_STALL_RELIEF_COUNTS 5120
#define ZDT_X_STALL_RELIEF_WAIT_MS 260
#define ZDT_X_CLAMP_CREEP_PROGRESS_MULTIPLIER 8
#define ZDT_X_CLAMP_CREEP_MIN_CURRENT_PERCENT 70
#define ZDT_X_FINAL_CORRECT_MAX_ERROR 20000
#define ZDT_X_FINAL_CORRECT_ACCEPT_ERROR 2560
#define ZDT_X_FINAL_CORRECT_MAX_ATTEMPTS 2
#define ZDT_X_FINAL_CORRECT_SPEED_DECI_RPM 150
#define ZDT_X_FINAL_CORRECT_ACCEL_RPM_PER_S 40
#define ZDT_X_FINAL_CORRECT_DECEL_RPM_PER_S 40
#define ZDT_X_FINAL_CORRECT_RETRY_WINDOW_MS 200
#define ZDT_X_FINAL_CORRECT_WAIT_MS 1500
#define ZDT_X_FINAL_CORRECT_NO_PROGRESS_WAIT_MS 600
#define ZDT_X_WAIT_A1 0x01
#define ZDT_X_WAIT_F2 0x02
#define ZDT_X_WAIT_A3 0x04
#define ZDT_X_WAIT_F4 0x08
#define ZDT_X_WAIT_ARMS (ZDT_X_WAIT_A1 | ZDT_X_WAIT_A3)
#define ZDT_X_WAIT_ALL (ZDT_X_WAIT_A1 | ZDT_X_WAIT_F2 | ZDT_X_WAIT_A3 | ZDT_X_WAIT_F4)
#define ZDT_X_SYNC_FLIP_ACTIVE_DELAY_MS 80

#define ZDT_X_POSITION_MODE_RELATIVE_CURRENT 0x02
#define ZDT_X_DRIVER_CONFIG_SIZE 37
#define ZDT_X_CONFIG_CTRL_MODE_INDEX 5
#define ZDT_X_CONFIG_SERIAL_PORT_INDEX 7
#define ZDT_X_CONFIG_BAUD_INDEX 22
#define ZDT_X_CONFIG_CHECKSUM_INDEX 24
#define ZDT_X_CONFIG_RESPONSE_INDEX 25
#define ZDT_X_CONFIG_POSITION_SCALE_INDEX 26
/* With S_PosTDP enabled, X-firmware communication position commands use
 * 0.01-degree units: 90.00 degrees is sent as angle_raw=9000. */
#define ZDT_X_CD_POSITION_UNITS_PER_DEGREE 100
#define ZDT_X_NODE3_TRAPEZOID_TEST_COUNTS ZDT_X_ENCODER_PER_REV
#define ZDT_X_NODE3_TRAPEZOID_TIMEOUT_MS 9000
#define ZDT_X_NODE3_TRAPEZOID_SAMPLE_MS 200

enum {
    RIGHT_ARM_1 = 0,
    RIGHT_FINGER_2 = 1,
    LEFT_ARM_3 = 2,
    LEFT_FINGER_4 = 3,
};

#define RIGHT 0
#define LEFT 1

#define RIGHT_ARM_NODE_ID MOTION_NODE_RIGHT_ARM
#define RIGHT_FINGER_NODE_ID MOTION_NODE_RIGHT_FINGER
#define LEFT_ARM_NODE_ID MOTION_NODE_LEFT_ARM
#define LEFT_FINGER_NODE_ID MOTION_NODE_LEFT_FINGER

static int gripper_save_target_encoder_to_motion_cfg(const char *key, int32_t value);
static void gripper_invalidate_cached_params(void);
#if ZDT_X_DRIVER_ENABLED
static int zdt_x_hold_all_axes_current(void);
#endif

// ----------------------------------- 配置文件解析 -----------------------------------
// 转速单位转换 RPM -> 编码器计数/控制周期
static const float RPM_TO_SPEED = SOURCE_TABLE_ENCODER_PER_REV / 5000.0f / 60.0f;
// Approximate display/error conversion retained for diagnostics only. All
// commanded finger positions use encoder offsets from motion.cfg, not mm.
static const float FINGER_DIAGNOSTIC_COUNTS_PER_MM =
    (ZDT_X_ENCODER_PER_REV / 4.0f) / (2.0f * 31.416f);

static int32_t zdt_x_release_target_window_counts(int32_t accepted_error)
{
    const int32_t two_mm =
        (int32_t)lroundf(2.0f * FINGER_DIAGNOSTIC_COUNTS_PER_MM);
    return accepted_error > two_mm ? accepted_error : two_mm;
}

static bool zdt_x_release_can_complete(int32_t start_pos, int32_t target_pos,
                                       int32_t position, int32_t accepted_error,
                                       int32_t *moved_out,
                                       int32_t *required_departure_out)
{
    const int32_t target_window =
        zdt_x_release_target_window_counts(accepted_error);
    const int32_t total_travel = abs(target_pos - start_pos);
    const int32_t moved = abs(position - start_pos);
    const int32_t departure_floor =
        GRIPPER_PREPARE_OPEN_COUNTS > ZDT_X_GRIPPER_SYNC_START_MIN_MOTION_COUNTS ?
            GRIPPER_PREPARE_OPEN_COUNTS :
            ZDT_X_GRIPPER_SYNC_START_MIN_MOTION_COUNTS;
    const int32_t required_departure =
        total_travel < departure_floor ? total_travel : departure_floor;

    if (moved_out != NULL) {
        *moved_out = moved;
    }
    if (required_departure_out != NULL) {
        *required_departure_out = required_departure;
    }
    return abs(target_pos - position) <= target_window ||
           moved >= required_departure;
}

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
    // Additional arm path used by the 180-degree adjust table.
    int16_t *active_arm;
}motion_table_3;

typedef struct {
    // 位置参数（已转换为编码器值）
    int release_offset_f2;
    int release_offset_f4;
    int clamp_offset_f2;
    int clamp_offset_f4;
    int prepare_offset_f2;
    int prepare_offset_f4;
    int twist_arm_factor_num;
    int twist_arm_factor_den;
    int clamp_contact_max_mm;
    int32_t zdt_x_arm_cd_accel_rpm_per_s;
    int32_t zdt_x_arm_cd_decel_rpm_per_s;
    int32_t zdt_x_arm_cd_max_speed_deci_rpm;
    int32_t zdt_x_arm_cd_current_limit_ma;
    int32_t zdt_x_finger_cd_accel_rpm_per_s;
    int32_t zdt_x_finger_cd_decel_rpm_per_s;
    int32_t zdt_x_finger_cd_max_speed_deci_rpm;
    int32_t zdt_x_finger_clamp_current_limit_ma;
    int32_t zdt_x_finger_release_current_limit_ma;
    int32_t zdt_x_arm_stall_window_ms;
    int32_t zdt_x_finger_contact_window_ms;
    int32_t zdt_x_min_progress_counts;
    int32_t zdt_x_motion_timeout_ms;
    bool zdt_x_autonomous_motion;
    int32_t zdt_x_autonomous_settle_margin_ms;
    int32_t zdt_x_autonomous_action_overlap_percent;
    
    // 速度比例的倒数，数值越大运动越慢
    float speed_factor;
    int32_t motion_stage_delay_ms;
    int32_t zdt_x_open_overlap_percent;
    int32_t zdt_x_clamp_overlap_percent;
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

static int32_t zdt_x_effective_safe_speed(void)
{
    return (int32_t)max(1, max((int)mcfg.zdt_x_arm_cd_max_speed_deci_rpm,
                               (int)mcfg.zdt_x_finger_cd_max_speed_deci_rpm));
}

static int32_t zdt_x_effective_safe_accel(void)
{
    return (int32_t)max(1, max((int)mcfg.zdt_x_arm_cd_accel_rpm_per_s,
                               (int)mcfg.zdt_x_finger_cd_accel_rpm_per_s));
}

static int32_t zdt_x_effective_fast_speed(void)
{
    return zdt_x_effective_safe_speed();
}

static int32_t zdt_x_effective_fast_accel(void)
{
    return zdt_x_effective_safe_accel();
}

static bool zdt_x_node_uses_arm_profile(uint8_t node_id)
{
    return node_id == RIGHT_ARM_NODE_ID || node_id == LEFT_ARM_NODE_ID;
}

static int32_t zdt_x_axis_cd_speed(uint8_t node_id)
{
    return zdt_x_node_uses_arm_profile(node_id) ?
        mcfg.zdt_x_arm_cd_max_speed_deci_rpm :
        mcfg.zdt_x_finger_cd_max_speed_deci_rpm;
}

static int32_t zdt_x_axis_cd_accel(uint8_t node_id)
{
    return zdt_x_node_uses_arm_profile(node_id) ?
        mcfg.zdt_x_arm_cd_accel_rpm_per_s :
        mcfg.zdt_x_finger_cd_accel_rpm_per_s;
}

static int32_t zdt_x_axis_cd_decel(uint8_t node_id)
{
    return zdt_x_node_uses_arm_profile(node_id) ?
        mcfg.zdt_x_arm_cd_decel_rpm_per_s :
        mcfg.zdt_x_finger_cd_decel_rpm_per_s;
}

static int32_t zdt_x_axis_cd_current(uint8_t node_id, int32_t encoder_delta)
{
    if (zdt_x_node_uses_arm_profile(node_id)) {
        return mcfg.zdt_x_arm_cd_current_limit_ma;
    }
    const bool clamp_direction =
        (int64_t)GRIPPER_CLAMP_ENCODER_SIGN * encoder_delta > 0;
    return clamp_direction ?
        mcfg.zdt_x_finger_clamp_current_limit_ma :
        mcfg.zdt_x_finger_release_current_limit_ma;
}

static int32_t zdt_x_near_target_error_for_node(int node_id)
{
    if (node_id == RIGHT_FINGER_NODE_ID || node_id == LEFT_FINGER_NODE_ID) {
        return max(mcfg.arm_near_target_error,
                   (int)lroundf(FINGER_DIAGNOSTIC_COUNTS_PER_MM));
    }
    return mcfg.arm_near_target_error;
}

static int32_t zdt_x_finger_overlap_error_limit(void)
{
    return zdt_x_release_target_window_counts(
        zdt_x_near_target_error_for_node(RIGHT_FINGER_NODE_ID));
}

static bool zdt_x_reached_motion_overlap(int32_t start_pos, int32_t target_pos,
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

static bool zdt_x_reached_open_overlap(int32_t start_pos, int32_t target_pos, int32_t current_pos)
{
    return zdt_x_reached_motion_overlap(start_pos, target_pos, current_pos,
                                        mcfg.zdt_x_open_overlap_percent);
}

static bool zdt_x_reached_clamp_overlap(int32_t start_pos, int32_t target_pos, int32_t current_pos)
{
    return zdt_x_reached_motion_overlap(start_pos, target_pos, current_pos,
                                        mcfg.zdt_x_clamp_overlap_percent);
}

static int zdt_x_load_target_move_with_profile(uint8_t node_id, int32_t target_pos,
                                               int32_t speed, int32_t accel);
static int zdt_x_load_target_move_with_full_profile(uint8_t node_id, int32_t target_pos,
                                                    int32_t speed, int32_t accel,
                                                    int32_t decel);
static int zdt_x_sync_start(void);
static bool zdt_x_is_finger_node(uint8_t node_id);
static bool zdt_x_is_arm_node(uint8_t node_id);
static int zdt_x_send_cd(uint8_t node_id, int32_t encoder_delta, bool sync);
static int zdt_x_send_cd_with_profile(uint8_t node_id, int32_t encoder_delta, bool sync,
                                      int32_t max_speed_deci_rpm,
                                      int32_t accel_rpm_per_s,
                                      int32_t decel_rpm_per_s);
static int zdt_x_stop_now(uint8_t node_id);
static int zdt_x_verify_node_firmware(uint8_t node_id);
static bool zdt_x_finger_has_reached_target(uint8_t node_id, int32_t position, int32_t tolerance);
static int zdt_x_finish_finger_target(uint8_t node_id, int32_t position, int32_t *final_pos);
static int zdt_x_finish_finger_release(uint8_t node_id, int32_t position, int32_t *final_pos);
static int zdt_x_finish_finger_contact(uint8_t node_id, int32_t position, int32_t *final_pos);
int motion_read_positions(int32_t pos[4]);

static int32_t arm_finger_coupling_offset(int side, int32_t arm_offset)
{
    (void)side;
    return (int32_t)lroundf((float)arm_offset *
                           (float)GRIPPER_ARM_COUPLING_NUM /
                           (float)GRIPPER_ARM_COUPLING_DEN);
}

static int32_t finger_width_offset_from_motor(int side, int32_t finger_offset, int32_t arm_offset)
{
    return GRIPPER_CLAMP_ENCODER_SIGN *
           (finger_offset - arm_finger_coupling_offset(side, arm_offset));
}

static int32_t finger_motor_offset_from_width(int side, int32_t width_offset, int32_t arm_offset)
{
    return GRIPPER_CLAMP_ENCODER_SIGN * width_offset +
           arm_finger_coupling_offset(side, arm_offset);
}

static int32_t twist_arm_scaled_offset(int32_t table_offset)
{
    int den = mcfg.twist_arm_factor_den;
    if (den == 0) {
        den = 1;
    }
    return (int32_t)lroundf((float)table_offset * (float)mcfg.twist_arm_factor_num / (float)den);
}

static int32_t source_arm_table_to_zdt_x_offset(int32_t table_offset)
{
    return (int32_t)lroundf((float)table_offset *
                           (float)ZDT_X_ENCODER_PER_REV /
                           (float)SOURCE_TABLE_ENCODER_PER_REV);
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
    heap_caps_free(table->active_arm);
    table->active_arm = NULL;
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
    table->active_arm = load_table(table_size, file);
    if (!table->active_arm) {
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

static int smooth_motion_table(int16_t *data, int length, int16_t max_second_diff,
                               int max_iterations)
{
    if (length <= 2) {
        return 0;
    }

    for (int iteration = 0; iteration < max_iterations; iteration++) {
        bool changed = false;
        for (int i = 1; i < length - 1; i++) {
            int32_t second_diff = (int32_t)data[i + 1] - 2 * (int32_t)data[i] + data[i - 1];
            if (abs(second_diff) <= max_second_diff) {
                continue;
            }

            int16_t target = (int16_t)(((int32_t)data[i - 1] + data[i + 1] + 1) / 2);
            int16_t adjustment = target - data[i];
            data[i] += adjustment > 0 ? 1 : -1;
            changed = true;
            if (i > 1) {
                i -= 2;
            }
        }

        bool satisfied = true;
        for (int i = 0; i < length - 2; i++) {
            int32_t second_diff = (int32_t)data[i + 2] - 2 * (int32_t)data[i + 1] + data[i];
            if (abs(second_diff) > max_second_diff) {
                satisfied = false;
                break;
            }
        }
        if (satisfied) {
            return 0;
        }
        if (!changed) {
            break;
        }
    }
    return -1;
}

static int resample_motion_table(const int16_t *source, int source_length,
                                 int16_t *destination, int destination_length)
{
    if (source == NULL || destination == NULL || source_length <= 0 || destination_length <= 0) {
        return -1;
    }
    if (destination_length == 1) {
        destination[0] = source[0];
        return 0;
    }

    for (int i = 0; i < destination_length; i++) {
        float source_index = i * (source_length - 1.0f) / (destination_length - 1);
        int lower_index = (int)source_index;
        float fraction = source_index - lower_index;
        if (lower_index >= source_length - 1) {
            destination[i] = source[source_length - 1];
        } else {
            float interpolated = source[lower_index] +
                fraction * (source[lower_index + 1] - source[lower_index]);
            destination[i] = (int16_t)lroundf(interpolated);
        }
    }
    return smooth_motion_table(destination, destination_length, 3, 100);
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
    if(resample_motion_table(table->arm, table->len, new_data_arm, new_length) != 0){
        heap_caps_free(new_data_arm);
        heap_caps_free(new_data_finger);
        printf("缩放arm数据失败\n");
        return -1;
    }
    if(resample_motion_table(table->finger, table->len, new_data_finger, new_length) != 0){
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
    int16_t* new_data_active_arm = (int16_t*)heap_caps_malloc(new_length * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (!new_data_active_arm) {
        ESP_LOGE(TAG, "内存分配失败（SPIRAM）");
        return -1;
    }
    int16_t* new_data_finger = (int16_t*)heap_caps_malloc(new_length * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (!new_data_finger) {
        ESP_LOGE(TAG, "内存分配失败（SPIRAM）");
        return -1;
    }
    // 进行缩放
    if(resample_motion_table(table->arm, table->len, new_data_arm, new_length) != 0){
        heap_caps_free(new_data_arm);
        heap_caps_free(new_data_active_arm);
        heap_caps_free(new_data_finger);
        printf("缩放arm数据失败\n");
        return -1;
    }
    if(resample_motion_table(table->active_arm, table->len, new_data_active_arm, new_length) != 0){
        heap_caps_free(new_data_arm);
        heap_caps_free(new_data_active_arm);
        heap_caps_free(new_data_finger);
        printf("缩放arm数据失败\n");
        return -1;
    }
    if(resample_motion_table(table->finger, table->len, new_data_finger, new_length) != 0){
        heap_caps_free(new_data_arm);
        heap_caps_free(new_data_active_arm);
        heap_caps_free(new_data_finger);
        printf("缩放finger数据失败\n");
        return -1;
    }
    // 释放缩放前的数据，更换为新数据
    heap_caps_free(table->arm);
    table->arm = new_data_arm;
    heap_caps_free(table->active_arm);
    table->active_arm = new_data_active_arm;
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
       !(target == SOURCE_TABLE_ENCODER_PER_90_DEG ||
         target == SOURCE_TABLE_ENCODER_PER_180_DEG)){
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
        bool release_offset_f2;
        bool release_offset_f4;
        bool clamp_offset_f2;
        bool clamp_offset_f4;
        bool prepare_offset_f2;
        bool prepare_offset_f4;
        bool twist_arm_factor_num;
        bool twist_arm_factor_den;
        bool clamp_contact_max_mm;
        bool zdt_x_arm_cd_accel_rpm_per_s;
        bool zdt_x_arm_cd_decel_rpm_per_s;
        bool zdt_x_arm_cd_max_speed_deci_rpm;
        bool zdt_x_arm_cd_current_limit_ma;
        bool zdt_x_finger_cd_accel_rpm_per_s;
        bool zdt_x_finger_cd_decel_rpm_per_s;
        bool zdt_x_finger_cd_max_speed_deci_rpm;
        bool zdt_x_finger_clamp_current_limit_ma;
        bool zdt_x_finger_release_current_limit_ma;
        bool zdt_x_arm_stall_window_ms;
        bool zdt_x_finger_contact_window_ms;
        bool zdt_x_min_progress_counts;
        bool zdt_x_motion_timeout_ms;
        bool zdt_x_autonomous_motion;
        bool zdt_x_autonomous_settle_margin_ms;
        bool zdt_x_autonomous_action_overlap_percent;
        bool v_twist;
        bool a_twist;
        bool speed_factor;
        bool motion_stage_delay_ms;
        bool zdt_x_open_overlap_percent;
        bool zdt_x_clamp_overlap_percent;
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
            if (strcmp(key, "GRIPPER_RELEASE_OFFSET_F2") == 0) {
                mcfg.release_offset_f2 = (int32_t)strtol(value, NULL, 10);
                flags.release_offset_f2 = true;
            }
            else if (strcmp(key, "GRIPPER_RELEASE_OFFSET_F4") == 0) {
                mcfg.release_offset_f4 = (int32_t)strtol(value, NULL, 10);
                flags.release_offset_f4 = true;
            }
            else if (strcmp(key, "GRIPPER_CLAMP_OFFSET_F2") == 0) {
                mcfg.clamp_offset_f2 = (int32_t)strtol(value, NULL, 10);
                flags.clamp_offset_f2 = true;
            }
            else if (strcmp(key, "GRIPPER_CLAMP_OFFSET_F4") == 0) {
                mcfg.clamp_offset_f4 = (int32_t)strtol(value, NULL, 10);
                flags.clamp_offset_f4 = true;
            }
            else if (strcmp(key, "GRIPPER_PREPARE_OFFSET_F2") == 0) {
                mcfg.prepare_offset_f2 = (int32_t)strtol(value, NULL, 10);
                flags.prepare_offset_f2 = true;
            }
            else if (strcmp(key, "GRIPPER_PREPARE_OFFSET_F4") == 0) {
                mcfg.prepare_offset_f4 = (int32_t)strtol(value, NULL, 10);
                flags.prepare_offset_f4 = true;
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
            else if (strcmp(key, "ZDT_X_ARM_CD_ACCEL_RPM_PER_S") == 0) {
                mcfg.zdt_x_arm_cd_accel_rpm_per_s = min(65535, max(1, atoi(value)));
                flags.zdt_x_arm_cd_accel_rpm_per_s = true;
            }
            else if (strcmp(key, "ZDT_X_ARM_CD_DECEL_RPM_PER_S") == 0) {
                mcfg.zdt_x_arm_cd_decel_rpm_per_s = min(65535, max(1, atoi(value)));
                flags.zdt_x_arm_cd_decel_rpm_per_s = true;
            }
            else if (strcmp(key, "ZDT_X_ARM_CD_MAX_SPEED_DECI_RPM") == 0) {
                mcfg.zdt_x_arm_cd_max_speed_deci_rpm = min(65535, max(1, atoi(value)));
                flags.zdt_x_arm_cd_max_speed_deci_rpm = true;
            }
            else if (strcmp(key, "ZDT_X_ARM_CD_CURRENT_LIMIT_MA") == 0) {
                mcfg.zdt_x_arm_cd_current_limit_ma = min(5000, max(1, atoi(value)));
                flags.zdt_x_arm_cd_current_limit_ma = true;
            }
            else if (strcmp(key, "ZDT_X_FINGER_CD_ACCEL_RPM_PER_S") == 0) {
                mcfg.zdt_x_finger_cd_accel_rpm_per_s = min(65535, max(1, atoi(value)));
                flags.zdt_x_finger_cd_accel_rpm_per_s = true;
            }
            else if (strcmp(key, "ZDT_X_FINGER_CD_DECEL_RPM_PER_S") == 0) {
                mcfg.zdt_x_finger_cd_decel_rpm_per_s = min(65535, max(1, atoi(value)));
                flags.zdt_x_finger_cd_decel_rpm_per_s = true;
            }
            else if (strcmp(key, "ZDT_X_FINGER_CD_MAX_SPEED_DECI_RPM") == 0) {
                mcfg.zdt_x_finger_cd_max_speed_deci_rpm = min(65535, max(1, atoi(value)));
                flags.zdt_x_finger_cd_max_speed_deci_rpm = true;
            }
            else if (strcmp(key, "ZDT_X_FINGER_CLAMP_CURRENT_LIMIT_MA") == 0) {
                mcfg.zdt_x_finger_clamp_current_limit_ma = min(5000, max(1, atoi(value)));
                flags.zdt_x_finger_clamp_current_limit_ma = true;
            }
            else if (strcmp(key, "ZDT_X_FINGER_RELEASE_CURRENT_LIMIT_MA") == 0) {
                mcfg.zdt_x_finger_release_current_limit_ma = min(5000, max(1, atoi(value)));
                flags.zdt_x_finger_release_current_limit_ma = true;
            }
            else if (strcmp(key, "ZDT_X_FINGER_CD_CURRENT_LIMIT_MA") == 0) {
                const int32_t legacy_current = min(5000, max(1, atoi(value)));
                if (!flags.zdt_x_finger_clamp_current_limit_ma) {
                    mcfg.zdt_x_finger_clamp_current_limit_ma = legacy_current;
                    flags.zdt_x_finger_clamp_current_limit_ma = true;
                }
                if (!flags.zdt_x_finger_release_current_limit_ma) {
                    mcfg.zdt_x_finger_release_current_limit_ma = legacy_current;
                    flags.zdt_x_finger_release_current_limit_ma = true;
                }
            }
            else if (strcmp(key, "ZDT_X_ARM_STALL_WINDOW_MS") == 0) {
                mcfg.zdt_x_arm_stall_window_ms = max(100, atoi(value));
                flags.zdt_x_arm_stall_window_ms = true;
            }
            else if (strcmp(key, "ZDT_X_FINGER_CONTACT_WINDOW_MS") == 0) {
                mcfg.zdt_x_finger_contact_window_ms = max(100, atoi(value));
                flags.zdt_x_finger_contact_window_ms = true;
            }
            else if (strcmp(key, "ZDT_X_MIN_PROGRESS_COUNTS") == 0) {
                mcfg.zdt_x_min_progress_counts = max(1, atoi(value));
                flags.zdt_x_min_progress_counts = true;
            }
            else if (strcmp(key, "ZDT_X_MOTION_TIMEOUT_MS") == 0) {
                mcfg.zdt_x_motion_timeout_ms = max(1000, atoi(value));
                flags.zdt_x_motion_timeout_ms = true;
            }
            else if (strcmp(key, "ZDT_X_AUTONOMOUS_MOTION") == 0) {
                mcfg.zdt_x_autonomous_motion = atoi(value) != 0;
                flags.zdt_x_autonomous_motion = true;
            }
            else if (strcmp(key, "ZDT_X_AUTONOMOUS_SETTLE_MARGIN_MS") == 0) {
                mcfg.zdt_x_autonomous_settle_margin_ms = max(0, atoi(value));
                flags.zdt_x_autonomous_settle_margin_ms = true;
            }
            else if (strcmp(key, "ZDT_X_AUTONOMOUS_ACTION_OVERLAP_PERCENT") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.zdt_x_autonomous_action_overlap_percent =
                    (int32_t)min(300, max(1, (int)parsed));
                flags.zdt_x_autonomous_action_overlap_percent = true;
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
            else if (strcmp(key, "ZDT_X_OPEN_OVERLAP_PERCENT") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.zdt_x_open_overlap_percent = (int32_t)min(100, max(1, (int)parsed));
                flags.zdt_x_open_overlap_percent = true;
            }
            else if (strcmp(key, "ZDT_X_CLAMP_OVERLAP_PERCENT") == 0) {
                long parsed = strtol(value, NULL, 10);
                mcfg.zdt_x_clamp_overlap_percent = (int32_t)min(100, max(1, (int)parsed));
                flags.zdt_x_clamp_overlap_percent = true;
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
    
    CHECK_FLAG(flags.release_offset_f2, "GRIPPER_RELEASE_OFFSET_F2");
    CHECK_FLAG(flags.release_offset_f4, "GRIPPER_RELEASE_OFFSET_F4");
    CHECK_FLAG(flags.clamp_offset_f2, "GRIPPER_CLAMP_OFFSET_F2");
    CHECK_FLAG(flags.clamp_offset_f4, "GRIPPER_CLAMP_OFFSET_F4");
    CHECK_FLAG(flags.prepare_offset_f2, "GRIPPER_PREPARE_OFFSET_F2");
    CHECK_FLAG(flags.prepare_offset_f4, "GRIPPER_PREPARE_OFFSET_F4");
    CHECK_FLAG(flags.speed_factor, "SPEED_FACTOR");
    CHECK_FLAG(flags.motion_stage_delay_ms, "MOTION_STAGE_DELAY_MS");
    CHECK_FLAG(flags.zdt_x_arm_cd_accel_rpm_per_s, "ZDT_X_ARM_CD_ACCEL_RPM_PER_S");
    CHECK_FLAG(flags.zdt_x_arm_cd_decel_rpm_per_s, "ZDT_X_ARM_CD_DECEL_RPM_PER_S");
    CHECK_FLAG(flags.zdt_x_arm_cd_max_speed_deci_rpm, "ZDT_X_ARM_CD_MAX_SPEED_DECI_RPM");
    CHECK_FLAG(flags.zdt_x_arm_cd_current_limit_ma, "ZDT_X_ARM_CD_CURRENT_LIMIT_MA");
    CHECK_FLAG(flags.zdt_x_finger_cd_accel_rpm_per_s, "ZDT_X_FINGER_CD_ACCEL_RPM_PER_S");
    CHECK_FLAG(flags.zdt_x_finger_cd_decel_rpm_per_s, "ZDT_X_FINGER_CD_DECEL_RPM_PER_S");
    CHECK_FLAG(flags.zdt_x_finger_cd_max_speed_deci_rpm, "ZDT_X_FINGER_CD_MAX_SPEED_DECI_RPM");
    CHECK_FLAG(flags.zdt_x_finger_clamp_current_limit_ma, "ZDT_X_FINGER_CLAMP_CURRENT_LIMIT_MA");
    CHECK_FLAG(flags.zdt_x_finger_release_current_limit_ma, "ZDT_X_FINGER_RELEASE_CURRENT_LIMIT_MA");
    CHECK_FLAG(flags.v_twist, "V_TWIST");
    CHECK_FLAG(flags.a_twist, "A_TWIST");
    CHECK_FLAG(flags.j_twist, "J_TWIST");
    CHECK_FLAG(mcfg.table_no_load.arm, "TABLE_NO_LOAD");
    CHECK_FLAG(mcfg.table_flip_90.arm, "TABLE_FLIP_90");
    CHECK_FLAG(mcfg.table_flip_180.arm, "TABLE_FLIP_180");
    CHECK_FLAG(mcfg.table_flip_adjust_90.arm, "TABLE_FLIP_ADJUST_90");
    CHECK_FLAG(mcfg.table_flip_adjust_n90.arm, "TABLE_FLIP_ADJUST_N90");
    CHECK_FLAG(mcfg.table_flip_adjust_180.active_arm, "TABLE_FLIP_ADJUST_180");

    #undef CHECK_FLAG

    if (!flags.twist_arm_factor_num) {
        mcfg.twist_arm_factor_num = 1;
    }
    if (!flags.twist_arm_factor_den || mcfg.twist_arm_factor_den == 0) {
        mcfg.twist_arm_factor_den = 1;
    }
    if (!flags.clamp_contact_max_mm || mcfg.clamp_contact_max_mm <= 0) {
        mcfg.clamp_contact_max_mm = (int)lroundf(ZDT_X_CLAMP_CONTACT_MAX_ERROR_MM);
    }
    if (!flags.zdt_x_arm_cd_accel_rpm_per_s) mcfg.zdt_x_arm_cd_accel_rpm_per_s = ZDT_X_DEFAULT_CD_ACCEL_RPM_PER_S;
    if (!flags.zdt_x_arm_cd_decel_rpm_per_s) mcfg.zdt_x_arm_cd_decel_rpm_per_s = ZDT_X_DEFAULT_CD_DECEL_RPM_PER_S;
    if (!flags.zdt_x_arm_cd_max_speed_deci_rpm) mcfg.zdt_x_arm_cd_max_speed_deci_rpm = ZDT_X_DEFAULT_CD_MAX_SPEED_DECI_RPM;
    if (!flags.zdt_x_arm_cd_current_limit_ma) mcfg.zdt_x_arm_cd_current_limit_ma = ZDT_X_DEFAULT_CD_CURRENT_LIMIT_MA;
    if (!flags.zdt_x_finger_cd_accel_rpm_per_s) mcfg.zdt_x_finger_cd_accel_rpm_per_s = ZDT_X_DEFAULT_CD_ACCEL_RPM_PER_S;
    if (!flags.zdt_x_finger_cd_decel_rpm_per_s) mcfg.zdt_x_finger_cd_decel_rpm_per_s = ZDT_X_DEFAULT_CD_DECEL_RPM_PER_S;
    if (!flags.zdt_x_finger_cd_max_speed_deci_rpm) mcfg.zdt_x_finger_cd_max_speed_deci_rpm = ZDT_X_DEFAULT_CD_MAX_SPEED_DECI_RPM;
    if (!flags.zdt_x_finger_clamp_current_limit_ma) {
        mcfg.zdt_x_finger_clamp_current_limit_ma = ZDT_X_DEFAULT_FINGER_CLAMP_CURRENT_LIMIT_MA;
    }
    if (!flags.zdt_x_finger_release_current_limit_ma) {
        mcfg.zdt_x_finger_release_current_limit_ma = ZDT_X_DEFAULT_FINGER_RELEASE_CURRENT_LIMIT_MA;
    }
    if (!flags.zdt_x_arm_stall_window_ms) {
        mcfg.zdt_x_arm_stall_window_ms = ZDT_X_DEFAULT_ARM_STALL_WINDOW_MS;
    }
    if (!flags.zdt_x_finger_contact_window_ms) {
        mcfg.zdt_x_finger_contact_window_ms = ZDT_X_DEFAULT_FINGER_CONTACT_WINDOW_MS;
    }
    if (!flags.zdt_x_min_progress_counts) {
        mcfg.zdt_x_min_progress_counts = ZDT_X_DEFAULT_MIN_PROGRESS_COUNTS;
    }
    if (!flags.zdt_x_motion_timeout_ms) {
        mcfg.zdt_x_motion_timeout_ms = ZDT_X_DEFAULT_MOTION_TIMEOUT_MS;
    }
    if (!flags.zdt_x_autonomous_motion) {
        mcfg.zdt_x_autonomous_motion = false;
    }
    if (!flags.zdt_x_autonomous_settle_margin_ms) {
        mcfg.zdt_x_autonomous_settle_margin_ms = 200;
    }
    if (!flags.zdt_x_autonomous_action_overlap_percent) {
        /* 100 preserves the predicted autonomous timing of older configs. */
        mcfg.zdt_x_autonomous_action_overlap_percent = 100;
    }
    if (!flags.zdt_x_open_overlap_percent ||
        mcfg.zdt_x_open_overlap_percent <= 0 ||
        mcfg.zdt_x_open_overlap_percent > 100) {
        mcfg.zdt_x_open_overlap_percent = ZDT_X_DEFAULT_OPEN_OVERLAP_PERCENT;
    }
    if (!flags.zdt_x_clamp_overlap_percent ||
        mcfg.zdt_x_clamp_overlap_percent <= 0 ||
        mcfg.zdt_x_clamp_overlap_percent > 100) {
        mcfg.zdt_x_clamp_overlap_percent = ZDT_X_DEFAULT_CLAMP_OVERLAP_PERCENT;
    }
    if (!flags.arm_settle_pos_error || mcfg.arm_settle_pos_error <= 0) {
        mcfg.arm_settle_pos_error = ZDT_X_DEFAULT_SETTLE_POS_ERROR;
    }
    if (!flags.arm_stable_delta || mcfg.arm_stable_delta < 0) {
        mcfg.arm_stable_delta = ZDT_X_DEFAULT_STABLE_DELTA;
    }
    if (!flags.arm_near_target_error || mcfg.arm_near_target_error <= 0) {
        mcfg.arm_near_target_error = ZDT_X_DEFAULT_NEAR_TARGET_ERROR;
    }
    if (!flags.arm_settle_confirm_count || mcfg.arm_settle_confirm_count <= 0) {
        mcfg.arm_settle_confirm_count = ZDT_X_DEFAULT_SETTLE_CONFIRM_COUNT;
    }

    ESP_LOGI(TAG,
             "ZDT X arm CD (ID1/3): accel=%ldRPM/s decel=%ldRPM/s max=%.1fRPM current=%ldmA; "
             "finger CD (ID2/4): accel=%ldRPM/s decel=%ldRPM/s max=%.1fRPM current clamp=%ldmA release=%ldmA; "
             "stall arm=%ldms contact finger=%ldms progress=%ld counts timeout=%ldms",
             (long)mcfg.zdt_x_arm_cd_accel_rpm_per_s,
             (long)mcfg.zdt_x_arm_cd_decel_rpm_per_s,
             mcfg.zdt_x_arm_cd_max_speed_deci_rpm / 10.0f,
             (long)mcfg.zdt_x_arm_cd_current_limit_ma,
             (long)mcfg.zdt_x_finger_cd_accel_rpm_per_s,
             (long)mcfg.zdt_x_finger_cd_decel_rpm_per_s,
             mcfg.zdt_x_finger_cd_max_speed_deci_rpm / 10.0f,
             (long)mcfg.zdt_x_finger_clamp_current_limit_ma,
             (long)mcfg.zdt_x_finger_release_current_limit_ma,
             (long)mcfg.zdt_x_arm_stall_window_ms,
             (long)mcfg.zdt_x_finger_contact_window_ms,
             (long)mcfg.zdt_x_min_progress_counts,
             (long)mcfg.zdt_x_motion_timeout_ms);
    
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
    if(calc_twist_table(a, j, v, SOURCE_TABLE_ENCODER_PER_90_DEG,
        &mcfg.table_twist_90.arm, &mcfg.table_twist_90.len) != 0){
            ESP_LOGI(TAG, "计算90度twist轨迹表失败");
        return -1;
    }
    if(calc_twist_table(a, j, v, SOURCE_TABLE_ENCODER_PER_180_DEG,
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
             GRIPPER_ARM_COUPLING_NUM, GRIPPER_ARM_COUPLING_DEN,
             GRIPPER_ARM_COUPLING_NUM, GRIPPER_ARM_COUPLING_DEN);
    ESP_LOGI(TAG,
             "gripper gears=%d:%d measured stroke=(f2=%ld,f4=%ld)counts",
             GRIPPER_SMALL_GEAR_TEETH, GRIPPER_BIG_GEAR_TEETH,
             (long)mcfg.clamp_offset_f2, (long)mcfg.clamp_offset_f4);
    ESP_LOGI(TAG, "twist arm factor=%d/%d",
             mcfg.twist_arm_factor_num, mcfg.twist_arm_factor_den);
    ESP_LOGI(TAG, "twist table profile speed=%ld accel=%ld",
             (long)mcfg.twist_direct_speed, (long)mcfg.twist_direct_accel);
    ESP_LOGI(TAG, "ZDT X open overlap percent=%ld clamp overlap percent=%ld",
             (long)mcfg.zdt_x_open_overlap_percent,
             (long)mcfg.zdt_x_clamp_overlap_percent);
    ESP_LOGI(TAG, "ZDT X settle pos_error=%ld stable_delta=%ld near_target=%ld confirm=%ld",
             (long)mcfg.arm_settle_pos_error, (long)mcfg.arm_stable_delta,
             (long)mcfg.arm_near_target_error, (long)mcfg.arm_settle_confirm_count);
    ESP_LOGW(TAG, "ZDT X autonomous motion=%s action_overlap=%ld%% settle_margin=%ldms",
             mcfg.zdt_x_autonomous_motion ? "enabled" : "disabled",
             (long)mcfg.zdt_x_autonomous_action_overlap_percent,
             (long)mcfg.zdt_x_autonomous_settle_margin_ms);

    gripper_invalidate_cached_params();
    return 0;
}

// ----------------------------------- 485通信逻辑 -----------------------------------
// 运动控制结构体
typedef struct {
    bool init;// = true表示已经初始化
    int32_t finger_zero[2];   // [RIGHT]: node 2, [LEFT]: node 4
    int32_t arm_zero[2];      // [RIGHT]: node 1, [LEFT]: node 3
    int32_t finger_offset[2];
    int32_t arm_offset[2];
} MotionCtrl;

// 运动控制结构体，存储电机零点和当前位置信息
MotionCtrl mc = {0};

// 当前电机角度，用于web界面显示
int32_t g_angles[4] = {0};
static gripper_debug_params_t g_gripper_params = {0};
static gripper_status_t g_gripper_status = {0};
static atomic_bool g_gripper_stop_requested = ATOMIC_VAR_INIT(false);
static atomic_bool g_zdt_x_spin_active = ATOMIC_VAR_INIT(false);
static atomic_bool g_current_monitor_active = ATOMIC_VAR_INIT(false);
static SemaphoreHandle_t g_zdt_x_bus_mutex = NULL;
static bool g_gripper_params_ready = false;

static void gripper_invalidate_cached_params(void)
{
    g_gripper_params_ready = false;
}

static int32_t g_gripper_home_reference[4] = {0};
static bool g_gripper_home_reference_valid = false;

static bool gripper_phase_target_is_safe(int side, int32_t current_phase,
                                         int32_t target_phase, const char *context)
{
    const int32_t min_phase = -GRIPPER_PHASE_LIMIT_TOLERANCE_COUNTS;
    const int32_t configured_stroke = side == RIGHT ?
        mcfg.clamp_offset_f2 : mcfg.clamp_offset_f4;
    const int32_t max_phase = configured_stroke +
                              GRIPPER_PHASE_LIMIT_TOLERANCE_COUNTS;
    if (target_phase >= min_phase && target_phase <= max_phase) {
        return true;
    }

    /*
     * Contact and arm/finger coupling can leave a clamped finger slightly
     * outside the nominal phase window. Holding that phase, or moving it back
     * toward the window, is safe; only reject a command that increases the
     * existing excursion.
     */
    const bool recovering_from_low = current_phase < min_phase &&
                                     target_phase >= current_phase;
    const bool recovering_from_high = current_phase > max_phase &&
                                      target_phase <= current_phase;
    if (recovering_from_low || recovering_from_high) {
        ESP_LOGW(TAG,
                 "[motion] allow held/recovering gripper phase side=%s current=%ld target=%ld accepted=[%ld,%ld] context=%s",
                 side == RIGHT ? "right" : "left",
                 (long)current_phase, (long)target_phase,
                 (long)min_phase, (long)max_phase,
                 context != NULL ? context : "unknown");
        return true;
    }

    ESP_LOGE(TAG,
             "[motion] reject unsafe gripper phase side=%s current=%ld target=%ld accepted=[%ld,%ld] context=%s",
             side == RIGHT ? "right" : "left",
             (long)current_phase, (long)target_phase,
             (long)min_phase, (long)max_phase,
             context != NULL ? context : "unknown");
    return false;
}

static bool gripper_phase_is_safe(int side, int32_t phase, const char *context)
{
    const int32_t min_phase = -GRIPPER_PHASE_LIMIT_TOLERANCE_COUNTS;
    const int32_t configured_stroke = side == RIGHT ?
        mcfg.clamp_offset_f2 : mcfg.clamp_offset_f4;
    const int32_t max_phase = configured_stroke +
                              GRIPPER_PHASE_LIMIT_TOLERANCE_COUNTS;
    if (phase >= min_phase && phase <= max_phase) {
        return true;
    }
    ESP_LOGE(TAG,
             "[motion] reject unsafe gripper phase side=%s phase=%ld accepted=[%ld,%ld] context=%s",
             side == RIGHT ? "right" : "left", (long)phase,
             (long)min_phase, (long)max_phase,
             context != NULL ? context : "unknown");
    return false;
}

static bool zdt_x_motion_target_gripper_phases_are_safe(const int32_t target_pos[4],
                                                         const char *context)
{
    if (!mc.init || target_pos == NULL) {
        return true;
    }

    const int32_t right_arm_offset = target_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
    const int32_t left_arm_offset = target_pos[LEFT_ARM_3] - mc.arm_zero[LEFT];
    const int32_t right_phase = finger_width_offset_from_motor(
        RIGHT, target_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT], right_arm_offset);
    const int32_t left_phase = finger_width_offset_from_motor(
        LEFT, target_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT], left_arm_offset);
    const int32_t current_right_phase = finger_width_offset_from_motor(
        RIGHT, mc.finger_offset[RIGHT], mc.arm_offset[RIGHT]);
    const int32_t current_left_phase = finger_width_offset_from_motor(
        LEFT, mc.finger_offset[LEFT], mc.arm_offset[LEFT]);

    return gripper_phase_target_is_safe(RIGHT, current_right_phase,
                                        right_phase, context) &&
           gripper_phase_target_is_safe(LEFT, current_left_phase,
                                        left_phase, context);
}

#if ZDT_X_DRIVER_ENABLED
static bool zdt_x_abort_if_requested(const char *context)
{
    if (!atomic_load(&g_gripper_stop_requested)) {
        return false;
    }
    ESP_LOGW(TAG, "[motion] stop requested during %s; hold all axes",
             context != NULL ? context : "motion");
    zdt_x_hold_all_axes_current();
    return true;
}
#endif

int32_t *get_g_angle(void){
    return g_angles;
}

// 通信接口配置
#define RS485_TX_BUF_SIZE 129
#define RS485_RX_BUF_SIZE 129
#define RS485_BAUD_RATE   (ZDT_X_DRIVER_ENABLED ? ZDT_X_BAUD_RATE : 1000000)
#define RS485_UART_PORT   2  // UART0默认是调试串口，UART1和UART2可用
#define RS485_READ_TICS   (50 / portTICK_PERIOD_MS)
// Timeout threshold for UART = number of symbols (~10 tics) with unchanged state on receive pin
#define RS485_READ_TOUT   (3) // 3.5T * 8 = 28 ticks, TOUT=3 -> ~24..33 ticks

void init_rs485(void)
{
    const int uart_num = RS485_UART_PORT;
    if (g_zdt_x_bus_mutex == NULL) {
        g_zdt_x_bus_mutex = xSemaphoreCreateMutex();
        if (g_zdt_x_bus_mutex == NULL) {
            ESP_LOGE(TAG, "failed to create ZDT_X bus mutex");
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
    ESP_LOGW(TAG,
             "ZDT X transport: baud=%d checksum=0x%02X Response=Receive S_PosTDP=Enable; runtime profile is loaded from motion.cfg.",
             ZDT_X_BAUD_RATE, ZDT_X_ACK);
}

// ZDT X fixed-checksum RS485 transport.
#if ZDT_X_DRIVER_ENABLED
static int32_t g_zdt_x_target_pos[4] = {0};
static bool g_zdt_x_target_valid[4] = {false};
static bool g_zdt_x_enabled[4] = {false};
/* Finger CD moves keep local targets so contact can be detected by position progress. */
static int32_t g_zdt_x_finger_target_pos[4] = {0};
static bool g_zdt_x_finger_forward[4] = {false};
static bool g_zdt_x_finger_active[4] = {false};
static bool g_zdt_x_finger_contact[4] = {false};
static uint32_t g_zdt_x_finger_release_accept_count[4] = {0};
static bool g_zdt_x_firmware_checked[4] = {false};
static bool g_motion_grip_state_valid = false;
static bool g_motion_side_clamped[2] = {false, false};
static int64_t g_zdt_x_last_bus_use_us = 0;

static bool zdt_x_autonomous_motion_enabled(void)
{
    return mcfg.zdt_x_autonomous_motion;
}

static int32_t zdt_x_expected_position(uint8_t node_id)
{
    const int idx = node_id - 1;
    if (idx >= 0 && idx < 4 && g_zdt_x_target_valid[idx]) {
        return g_zdt_x_target_pos[idx];
    }

    switch (node_id) {
        case RIGHT_ARM_NODE_ID:
            return mc.arm_zero[RIGHT] + mc.arm_offset[RIGHT];
        case RIGHT_FINGER_NODE_ID:
            return mc.finger_zero[RIGHT] + mc.finger_offset[RIGHT];
        case LEFT_ARM_NODE_ID:
            return mc.arm_zero[LEFT] + mc.arm_offset[LEFT];
        case LEFT_FINGER_NODE_ID:
            return mc.finger_zero[LEFT] + mc.finger_offset[LEFT];
        default:
            return 0;
    }
}

static int zdt_x_read_exact(uint8_t *buffer, size_t expected_len, int timeout_ms)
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

static int zdt_x_txrx(const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_len, int timeout_ms)
{
    if (g_zdt_x_bus_mutex != NULL) {
        if (xSemaphoreTake(g_zdt_x_bus_mutex, pdMS_TO_TICKS(timeout_ms + 200)) != pdTRUE) {
            ESP_LOGE(TAG, "ZDT X bus mutex timeout");
            return -1;
        }
    }

    int64_t now = esp_timer_get_time();
    int64_t bus_ready_us = g_zdt_x_last_bus_use_us + (int64_t)ZDT_X_BUS_GAP_MS * 1000;
    if (now < bus_ready_us) {
        vTaskDelay(pdMS_TO_TICKS((int)((bus_ready_us - now + 999) / 1000)));
    }

    uart_flush(RS485_UART_PORT);
    int written = uart_write_bytes(RS485_UART_PORT, tx, tx_len);
    if (written != (int)tx_len) {
        ESP_LOGE(TAG, "ZDT X write failed, expect=%d actual=%d", (int)tx_len, written);
        if (g_zdt_x_bus_mutex != NULL) {
            xSemaphoreGive(g_zdt_x_bus_mutex);
        }
        return -1;
    }
    uart_wait_tx_done(RS485_UART_PORT, pdMS_TO_TICKS(100));
    if (rx_len == 0) {
        g_zdt_x_last_bus_use_us = esp_timer_get_time();
        if (g_zdt_x_bus_mutex != NULL) {
            xSemaphoreGive(g_zdt_x_bus_mutex);
        }
        return 0;
    }
    int result = zdt_x_read_exact(rx, rx_len, timeout_ms);
    g_zdt_x_last_bus_use_us = esp_timer_get_time();
    if (g_zdt_x_bus_mutex != NULL) {
        xSemaphoreGive(g_zdt_x_bus_mutex);
    }
    return result;
}

static int zdt_x_read_status_flag(uint8_t node_id, uint8_t *status_flag)
{
    const uint8_t cmd[3] = {node_id, ZDT_X_READ_STATUS, ZDT_X_ACK};
    uint8_t resp[4];
    if (zdt_x_txrx(cmd, sizeof(cmd), resp, sizeof(resp), ZDT_X_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "ZDT X node %d read status timeout", node_id);
        return -1;
    }
    if (resp[0] != node_id || resp[1] != ZDT_X_READ_STATUS || resp[3] != ZDT_X_ACK) {
        ESP_LOGE(TAG, "ZDT X node %d status response invalid: %02X %02X %02X %02X",
                 node_id, resp[0], resp[1], resp[2], resp[3]);
        return -1;
    }
    *status_flag = resp[2];
    return 0;
}

static int zdt_x_read_position(uint8_t node_id, int32_t *position)
{
    const uint8_t cmd[3] = {node_id, ZDT_X_READ_POS, ZDT_X_ACK};
    uint8_t resp[8];
    if (zdt_x_txrx(cmd, sizeof(cmd), resp, sizeof(resp), ZDT_X_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "ZDT X node %d read position timeout", node_id);
        return -1;
    }
    if (resp[0] != node_id || resp[1] != ZDT_X_READ_POS || resp[7] != ZDT_X_ACK) {
        ESP_LOGE(TAG, "ZDT X node %d position response invalid", node_id);
        return -1;
    }
    int64_t x_centi_degrees = (int64_t)((uint32_t)resp[3] << 24 |
                                        (uint32_t)resp[4] << 16 |
                                        (uint32_t)resp[5] << 8 |
                                        (uint32_t)resp[6]);
    if (resp[2] != 0) {
        x_centi_degrees = -x_centi_degrees;
    }
    /* S_PosTDP=Enable returns 0.01-degree position units. Keep the robot in a
     * matching signed 655360-count-per-revolution coordinate system. */
    int64_t internal_counts = (x_centi_degrees * ZDT_X_ENCODER_PER_REV) / 36000;
    if (internal_counts > INT32_MAX || internal_counts < INT32_MIN) {
        ESP_LOGE(TAG, "ZDT X node %u position overflows internal coordinates: %lld centi-deg",
                 (unsigned)node_id, (long long)x_centi_degrees);
        return -1;
    }
    *position = (int32_t)internal_counts;
    return 0;
}

static int zdt_x_read_option_flags(uint8_t node_id, uint16_t *option_flags)
{
    const uint8_t cmd[3] = {node_id, ZDT_X_READ_MOTOR_TYPE, ZDT_X_ACK};
    uint8_t resp[5] = {0};
    if (zdt_x_txrx(cmd, sizeof(cmd), resp, sizeof(resp), ZDT_X_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "ZDT X node %u firmware type read timeout", (unsigned)node_id);
        return -1;
    }
    if (resp[0] != node_id || resp[1] != ZDT_X_READ_MOTOR_TYPE || resp[4] != ZDT_X_ACK) {
        ESP_LOGE(TAG,
                 "ZDT X node %u firmware type response invalid: %02X %02X %02X %02X %02X; "
                 "the firmware is responding, but this project requires Checksum=0x6B (not XOR/CRC-8/Modbus).",
                 (unsigned)node_id, resp[0], resp[1], resp[2], resp[3], resp[4]);
        return -1;
    }
    *option_flags = ((uint16_t)resp[2] << 8) | resp[3];
    return 0;
}

static int zdt_x_verify_node_firmware(uint8_t node_id)
{
    uint16_t option_flags = 0;
    if (zdt_x_read_option_flags(node_id, &option_flags) != 0) {
        return -1;
    }

    /* In the X42S 0x1A response, bit 1 must identify X firmware. */
    if ((option_flags & 0x02) != 0) {
        ESP_LOGE(TAG,
                 "Node %u does not report X firmware (0x1A flags=0x%04X); refusing CD commands.",
                 (unsigned)node_id, option_flags);
        return -1;
    }

    if ((option_flags & 0x04) == 0 || (option_flags & 0x80) == 0) {
        ESP_LOGE(TAG,
                 "Node %u X firmware configuration is unsafe for this build: flags=0x%04X "
                 "requires closed-loop and S_PosTDP=Enable.",
                 (unsigned)node_id, option_flags);
        return -1;
    }

    ESP_LOGI(TAG, "ZDT X node %u firmware verified (0x1A flags=0x%04X).",
             (unsigned)node_id, option_flags);
    return 0;
}

int zdt_x_log_node3_config(void)
{
    const uint8_t node_id = LEFT_ARM_NODE_ID;
    const uint8_t cmd[4] = {node_id, 0x42, 0x6C, ZDT_X_ACK};
    uint8_t resp[37] = {0};

    ESP_LOGW(TAG, "========== ZDT X NODE 3 CONFIG READ START ==========");
    ESP_LOGW(TAG, "Read only: this command never enables or moves a motor.");
    if (zdt_x_txrx(cmd, sizeof(cmd), resp, sizeof(resp), ZDT_X_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "ZDT X node 3 config read timeout");
        return -1;
    }

    ESP_LOG_BUFFER_HEX_LEVEL(TAG, resp, sizeof(resp), ESP_LOG_INFO);
    if (resp[0] != node_id || resp[1] != 0x42 || resp[2] != 0x25 || resp[3] != 0x18) {
        ESP_LOGE(TAG, "ZDT X node 3 config response header invalid: %02X %02X %02X %02X",
                 resp[0], resp[1], resp[2], resp[3]);
        return -1;
    }

    static const char *const checksum_names[] = {"0x6B", "XOR", "CRC-8", "Modbus", "DMX512"};
    static const char *const response_names[] = {"None", "Receive", "Reached", "Both", "Other"};
    const uint8_t checksum = resp[24];
    const uint8_t response = resp[25];
    const uint8_t s_pos_tdp = resp[26];

    ESP_LOGW(TAG,
             "ZDT X node 3 saved config: CtrlMode=%s, UartBaudCode=%u, Checksum=%u(%s), "
             "Response=%u(%s), S_PosTDP=%s, reply_checksum=0x%02X.",
             resp[5] == 0x01 ? "closed-loop" : "open-loop", (unsigned)resp[22],
             (unsigned)checksum, checksum < 5 ? checksum_names[checksum] : "invalid",
             (unsigned)response, response < 5 ? response_names[response] : "invalid",
             s_pos_tdp == 0x01 ? "Enable" : "Disable", resp[36]);

    if (checksum != 0x00 || response != 0x01 || s_pos_tdp != 0x01 || resp[5] != 0x01) {
        ESP_LOGE(TAG,
                 "ZDT X node 3 configuration is not ready: require CtrlMode=closed-loop, "
                 "Checksum=0x6B, Response=Receive, S_PosTDP=Enable.");
        return -1;
    }
    if (resp[36] != ZDT_X_ACK) {
        ESP_LOGE(TAG,
                 "ZDT X node 3 reports Checksum=0x6B but returned 0x%02X; power-cycle the motor, "
                 "then save Checksum=0x6B again before running motion tests.", resp[36]);
        return -1;
    }

    ESP_LOGW(TAG, "========== ZDT X NODE 3 CONFIG READ PASS ==========");
    return 0;
}

static int zdt_x_read_position_retry(uint8_t node_id, int32_t *position, int retries)
{
    for (int i = 0; i < retries; i++) {
        if (zdt_x_read_position(node_id, position) == 0) {
            return 0;
        }
        uart_flush(RS485_UART_PORT);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    ESP_LOGE(TAG, "ZDT X node %d read position failed after %d tries", node_id, retries);
    return -1;
}

static int zdt_x_read_phase_current(uint8_t node_id, uint16_t *current_ma)
{
    const uint8_t cmd[3] = {node_id, ZDT_X_READ_PHASE_CURRENT, ZDT_X_ACK};
    uint8_t resp[5];
    if (zdt_x_txrx(cmd, sizeof(cmd), resp, sizeof(resp), ZDT_X_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "ZDT X node %d read phase current timeout", node_id);
        return -1;
    }
    if (resp[0] != node_id || resp[1] != ZDT_X_READ_PHASE_CURRENT || resp[4] != ZDT_X_ACK) {
        ESP_LOGE(TAG, "ZDT X node %d phase current response invalid: %02X %02X %02X %02X %02X",
                 node_id, resp[0], resp[1], resp[2], resp[3], resp[4]);
        return -1;
    }
    *current_ma = ((uint16_t)resp[2] << 8) | resp[3];
    return 0;
}

static void zdt_x_current_monitor_task(void *arg)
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
            if (zdt_x_read_phase_current((uint8_t)node_id, &current) == 0) {
                current_ma[idx] = current;
            }
            if (zdt_x_read_position_retry((uint8_t)node_id, &node_pos, 2) == 0) {
                pos[idx] = node_pos;
                pos_ok[idx] = true;
            }
        }

        ESP_LOGI(TAG,
                 "[current] t=%lldms a1=%dmA f2=%dmA a3=%dmA f4=%dmA pos=(a1=%s%ld,f2=%s%ld,a3=%s%ld,f4=%s%ld)",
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

static int zdt_x_set_enable(uint8_t node_id, bool enable)
{
    if (node_id < 1 || node_id > 4) {
        return -1;
    }
    if (g_zdt_x_enabled[node_id - 1] == enable) {
        return 0;
    }
    const uint8_t cmd[6] = {
        node_id,
        ZDT_X_ENABLE,
        0xAB,
        enable ? 0x01 : 0x00,
        0x00,
        ZDT_X_ACK,
    };
    uint8_t resp[4];
    if (zdt_x_txrx(cmd, sizeof(cmd), resp, sizeof(resp), ZDT_X_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "ZDT X node %d %s timeout", node_id, enable ? "enable" : "disable");
        return -1;
    }
    if (resp[0] != node_id || resp[1] != ZDT_X_ENABLE || resp[2] != 0x02 || resp[3] != ZDT_X_ACK) {
        ESP_LOGE(TAG, "ZDT X node %d %s response invalid", node_id, enable ? "enable" : "disable");
        return -1;
    }
    g_zdt_x_enabled[node_id - 1] = enable;
    ESP_LOGI(TAG, "ZDT X node %d %s ok.", node_id, enable ? "enable" : "disable");
    return 0;
}

static int zdt_x_set_enable_retry(uint8_t node_id, bool enable, int retries)
{
    for (int i = 0; i < retries; i++) {
        if (zdt_x_set_enable(node_id, enable) == 0) {
            return 0;
        }
        uart_flush(RS485_UART_PORT);
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    ESP_LOGE(TAG, "ZDT X node %d %s failed after %d tries",
             node_id, enable ? "enable" : "disable", retries);
    return -1;
}

static int zdt_x_wait_gripper_clamp_settle(uint8_t node_id, int32_t target_pos,
                                           int timeout_ms, int32_t *final_pos,
                                           bool *contact_detected,
                                           uint16_t *final_current_ma)
{
    const int32_t settle_pos_error = mcfg.arm_settle_pos_error;
    const int32_t min_progress = max(1, (int)mcfg.zdt_x_min_progress_counts);
    const int contact_window_ms = mcfg.zdt_x_finger_contact_window_ms;
    const int effective_timeout_ms = timeout_ms > 0 ? timeout_ms : mcfg.zdt_x_motion_timeout_ms;

    int64_t now_us = esp_timer_get_time();
    int64_t deadline = now_us + (int64_t)effective_timeout_ms * 1000;
    int64_t last_progress_us = now_us;
    int32_t progress_anchor = 0;
    int32_t last_pos = 0;
    bool have_position = false;
    int64_t clamp_creep_window_us = now_us;
    int32_t clamp_creep_anchor = 0;
    bool clamp_motion = false;
    bool release_wait_logged = false;

    if (contact_detected != NULL) {
        *contact_detected = false;
    }
    if (final_current_ma != NULL) {
        *final_current_ma = 0;
    }

    while (esp_timer_get_time() < deadline) {
        if (zdt_x_abort_if_requested("gripper clamp settle")) {
            return -1;
        }
        int32_t pos = 0;
        if (zdt_x_read_position_retry(node_id, &pos, 3) != 0) {
            return -1;
        }
        if (final_pos != NULL) {
            *final_pos = pos;
        }

        now_us = esp_timer_get_time();
        const bool had_previous_sample = have_position;
        const int32_t sample_delta = had_previous_sample ?
            abs(pos - last_pos) : INT32_MAX;
        if (!have_position) {
            progress_anchor = pos;
            last_pos = pos;
            last_progress_us = now_us;
            clamp_creep_anchor = pos;
            clamp_creep_window_us = now_us;
            clamp_motion =
                (int64_t)GRIPPER_CLAMP_ENCODER_SIGN * (target_pos - pos) > 0;
            have_position = true;
        } else if (abs(pos - progress_anchor) >= min_progress) {
            progress_anchor = pos;
            last_progress_us = now_us;
        }

        int32_t target_error = abs(target_pos - pos);
        const int32_t accepted_error = zdt_x_near_target_error_for_node(node_id);
        const bool status_checked = target_error <= accepted_error ||
            (had_previous_sample && sample_delta < min_progress) ||
            now_us - last_progress_us >= (int64_t)contact_window_ms * 1000;
        uint8_t status = 0;
        if (status_checked && zdt_x_read_status_flag(node_id, &status) != 0) {
            return -1;
        }
        const bool stopped = status_checked && (status & 0x02) != 0;
        if (stopped && zdt_x_is_finger_node(node_id) &&
            zdt_x_finger_has_reached_target(node_id, pos, accepted_error)) {
            if (final_current_ma != NULL) {
                (void)zdt_x_read_phase_current(node_id, final_current_ma);
            }
            return zdt_x_finish_finger_target(node_id, pos, final_pos);
        }
        if (stopped && zdt_x_is_finger_node(node_id)) {
            if (!clamp_motion) {
                const int32_t release_window =
                    zdt_x_release_target_window_counts(accepted_error);
                if (target_error <= release_window) {
                    return zdt_x_finish_finger_release(node_id, pos, final_pos);
                }
                if (!release_wait_logged) {
                    ESP_LOGW(TAG,
                             "[gripper] release node=%u stopped before open target; keep CD release active pos=%ld target=%ld err=%ld window=%ld",
                             (unsigned)node_id, (long)pos, (long)target_pos,
                             (long)target_error, (long)release_window);
                    release_wait_logged = true;
                }
                last_pos = pos;
                vTaskDelay(pdMS_TO_TICKS(ZDT_X_STALL_POLL_MS));
                continue;
            }
            uint16_t diagnostic_current_ma = 0;
            (void)zdt_x_read_phase_current(node_id, &diagnostic_current_ma);
            if (final_current_ma != NULL) {
                *final_current_ma = diagnostic_current_ma;
            }
            if (contact_detected != NULL) {
                *contact_detected = true;
            }
            ESP_LOGW(TAG,
                     "[gripper] node=%u stopped under CD limit before target; accept action and keep CD active pos=%ld target=%ld current=%umA(diagnostic)",
                     (unsigned)node_id, (long)pos, (long)target_pos,
                     (unsigned)diagnostic_current_ma);
            return zdt_x_finish_finger_contact(node_id, pos, final_pos);
        }
        if (stopped && target_error <= settle_pos_error) {
            return 0;
        }

        if (now_us - last_progress_us >= (int64_t)contact_window_ms * 1000) {
            if (!clamp_motion) {
                const int32_t release_window =
                    zdt_x_release_target_window_counts(accepted_error);
                if (target_error <= release_window) {
                    return zdt_x_finish_finger_release(node_id, pos, final_pos);
                }
                if (!release_wait_logged) {
                    ESP_LOGW(TAG,
                             "[gripper] release node=%u has not departed toward open target; keep waiting pos=%ld target=%ld err=%ld window=%ld",
                             (unsigned)node_id, (long)pos, (long)target_pos,
                             (long)target_error, (long)release_window);
                    release_wait_logged = true;
                }
                last_pos = pos;
                vTaskDelay(pdMS_TO_TICKS(ZDT_X_STALL_POLL_MS));
                continue;
            }
            uint16_t diagnostic_current_ma = 0;
            (void)zdt_x_read_phase_current(node_id, &diagnostic_current_ma);
            if (final_current_ma != NULL) {
                *final_current_ma = diagnostic_current_ma;
            }
            if (contact_detected != NULL) {
                *contact_detected = true;
            }
            ESP_LOGW(TAG,
                     "[gripper] ZDT X CD contact node=%d pos=%ld target=%ld err=%ld progress<%ld counts for %dms current=%umA(diagnostic)",
                     node_id, (long)pos, (long)target_pos, (long)target_error,
                     (long)min_progress, contact_window_ms,
                     (unsigned)diagnostic_current_ma);
            return zdt_x_finish_finger_contact(node_id, pos, final_pos);
        }

        if (clamp_motion &&
            now_us - clamp_creep_window_us >= (int64_t)contact_window_ms * 1000) {
            const int32_t creep_progress = abs(pos - clamp_creep_anchor);
            const int64_t signed_clamp_progress =
                (int64_t)GRIPPER_CLAMP_ENCODER_SIGN * (pos - clamp_creep_anchor);
            const int32_t creep_progress_limit =
                ZDT_X_CLAMP_CREEP_PROGRESS_MULTIPLIER * min_progress;
            if (signed_clamp_progress >= -min_progress &&
                creep_progress <= creep_progress_limit) {
                uint16_t diagnostic_current_ma = 0;
                const uint16_t min_contact_current_ma = (uint16_t)max(
                    1,
                    (int)(mcfg.zdt_x_finger_clamp_current_limit_ma *
                          ZDT_X_CLAMP_CREEP_MIN_CURRENT_PERCENT / 100));
                if (zdt_x_read_phase_current(node_id, &diagnostic_current_ma) == 0 &&
                    diagnostic_current_ma >= min_contact_current_ma) {
                    if (final_current_ma != NULL) {
                        *final_current_ma = diagnostic_current_ma;
                    }
                    if (contact_detected != NULL) {
                        *contact_detected = true;
                    }
                    ESP_LOGW(TAG,
                             "[gripper] ZDT X clamp slow-creep contact node=%u pos=%ld target=%ld err=%ld progress=%ld/%ld counts for %dms current=%umA threshold=%umA",
                             (unsigned)node_id, (long)pos, (long)target_pos,
                             (long)target_error, (long)creep_progress,
                             (long)creep_progress_limit, contact_window_ms,
                             (unsigned)diagnostic_current_ma,
                             (unsigned)min_contact_current_ma);
                    return zdt_x_finish_finger_contact(node_id, pos, final_pos);
                }
            }
            clamp_creep_anchor = pos;
            clamp_creep_window_us = now_us;
        }

        last_pos = pos;
        vTaskDelay(pdMS_TO_TICKS(ZDT_X_STALL_POLL_MS));
    }

    ESP_LOGE(TAG, "ZDT X node %d CD clamp timeout after %dms: target=%ld last=%ld",
             node_id, effective_timeout_ms, (long)target_pos, (long)last_pos);
    if (final_pos != NULL && have_position) {
        *final_pos = last_pos;
    }
    return -1;
}

static int zdt_x_wait_gripper_clamp_overlap(uint8_t node_id, int32_t start_pos,
                                            int32_t target_pos, int timeout_ms,
                                            int32_t *final_pos,
                                            bool *contact_detected,
                                            uint16_t *final_current_ma)
{
    if (mcfg.zdt_x_clamp_overlap_percent >= 100) {
        return zdt_x_wait_gripper_clamp_settle(node_id, target_pos, timeout_ms,
                                               final_pos, contact_detected,
                                               final_current_ma);
    }

    int64_t now_us = esp_timer_get_time();
    int64_t deadline = now_us + (int64_t)timeout_ms * 1000;
    int64_t last_progress_us = now_us;
    int32_t progress_anchor = start_pos;
    const int32_t min_progress = max(1, (int)mcfg.zdt_x_min_progress_counts);
    const int32_t overlap_error_limit = zdt_x_finger_overlap_error_limit();
    int32_t last_pos = start_pos;
    bool overlap_deferred_logged = false;
    if (contact_detected != NULL) {
        *contact_detected = false;
    }
    while (esp_timer_get_time() < deadline) {
        if (zdt_x_abort_if_requested("gripper clamp overlap")) {
            return -1;
        }
        int32_t pos = 0;
        if (zdt_x_read_position_retry(node_id, &pos, 3) != 0) {
            return -1;
        }
        if (final_pos != NULL) {
            *final_pos = pos;
        }
        last_pos = pos;
        now_us = esp_timer_get_time();
        if (abs(pos - progress_anchor) >= min_progress) {
            progress_anchor = pos;
            last_progress_us = now_us;
        }

        const int32_t target_error = abs(target_pos - pos);
        if (zdt_x_reached_clamp_overlap(start_pos, target_pos, pos)) {
            if (target_error <= overlap_error_limit) {
                if (final_current_ma != NULL) {
                    (void)zdt_x_read_phase_current(node_id, final_current_ma);
                }
                ESP_LOGW(TAG,
                         "[motion] ZDT X clamp overlap accepted node=%d start=%ld pos=%ld target=%ld percent=%ld err=%ld limit=%ld",
                         node_id, (long)start_pos, (long)pos, (long)target_pos,
                         (long)mcfg.zdt_x_clamp_overlap_percent,
                         (long)target_error, (long)overlap_error_limit);
                return 0;
            }
            if (!overlap_deferred_logged) {
                ESP_LOGW(TAG,
                         "[motion] ZDT X clamp overlap reached but deferred node=%d pos=%ld target=%ld percent=%ld err=%ld limit=%ld; continue target/contact",
                         node_id, (long)pos, (long)target_pos,
                         (long)mcfg.zdt_x_clamp_overlap_percent,
                         (long)target_error, (long)overlap_error_limit);
                overlap_deferred_logged = true;
            }
        }

        if (target_error <= mcfg.arm_settle_pos_error) {
            return 0;
        }
        if (now_us - last_progress_us >=
            (int64_t)mcfg.zdt_x_finger_contact_window_ms * 1000) {
            if (final_current_ma != NULL) {
                (void)zdt_x_read_phase_current(node_id, final_current_ma);
            }
            ESP_LOGW(TAG,
                     "[motion] ZDT X CD contact before overlap node=%d pos=%ld target=%ld progress<%ld counts for %ldms",
                     node_id, (long)pos, (long)target_pos, (long)min_progress,
                     (long)mcfg.zdt_x_finger_contact_window_ms);
            if (contact_detected != NULL) {
                *contact_detected = true;
            }
            return zdt_x_finish_finger_contact(node_id, pos, final_pos);
        }
        vTaskDelay(pdMS_TO_TICKS(ZDT_X_STALL_POLL_MS));
    }

    if (final_pos != NULL) {
        *final_pos = last_pos;
    }
    ESP_LOGE(TAG, "ZDT X node %d clamp overlap timeout: target=%ld last=%ld",
             node_id, (long)target_pos, (long)last_pos);
    return -1;
}

static int zdt_x_stop_all_axes_immediate(void)
{
    bool ok = true;
    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        if (zdt_x_stop_now(node_id) != 0) {
            ok = false;
        }
    }
    g_zdt_x_finger_active[RIGHT_FINGER_2] = false;
    g_zdt_x_finger_contact[RIGHT_FINGER_2] = false;
    g_zdt_x_finger_active[LEFT_FINGER_4] = false;
    g_zdt_x_finger_contact[LEFT_FINGER_4] = false;
    ESP_LOGW(TAG, "[motion] immediate stop issued to all axes result=%s",
             ok ? "ok" : "partial_failure");
    return ok ? 0 : -1;
}

static int zdt_x_stop_axes_mask_immediate(uint8_t stop_mask)
{
    bool ok = true;
    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        const int idx = node_id - 1;
        if ((stop_mask & (1u << idx)) == 0) {
            continue;
        }
        if (zdt_x_stop_now(node_id) != 0) {
            ok = false;
        }
        if (zdt_x_is_finger_node(node_id)) {
            g_zdt_x_finger_active[idx] = false;
            g_zdt_x_finger_contact[idx] = false;
        }
    }
    ESP_LOGW(TAG, "[motion] immediate stop issued mask=0x%02X result=%s",
             (unsigned)stop_mask, ok ? "ok" : "partial_failure");
    return ok ? 0 : -1;
}

static bool zdt_x_motion_status_is_needed(int32_t target_error,
                                          int32_t accepted_error,
                                          bool have_previous_sample,
                                          int32_t sample_delta,
                                          int32_t min_progress,
                                          int64_t stable_us,
                                          int stall_window_ms,
                                          bool correction_active)
{
    return target_error <= accepted_error ||
           (have_previous_sample && sample_delta < min_progress) ||
           stable_us >= (int64_t)stall_window_ms * 1000 ||
           correction_active;
}

static int zdt_x_restart_single_finger_release(uint8_t node_id,
                                                int32_t position,
                                                int32_t target_pos,
                                                uint8_t attempt)
{
    const int idx = node_id - 1;
    ESP_LOGW(TAG,
             "ZDT X release node %u startup retry %u/%u pos=%ld target=%ld remaining=%ld; keep CD active for %dms",
             (unsigned)node_id, (unsigned)attempt,
             (unsigned)ZDT_X_RELEASE_START_RETRY_COUNT,
             (long)position, (long)target_pos,
             (long)(target_pos - position),
             ZDT_X_RELEASE_RETRY_HOLD_MS);
    if (zdt_x_send_cd_with_profile(node_id, target_pos - position, false,
                                   zdt_x_axis_cd_speed(node_id),
                                   zdt_x_axis_cd_accel(node_id),
                                   zdt_x_axis_cd_decel(node_id)) != 0) {
        return -1;
    }
    g_zdt_x_finger_target_pos[idx] = target_pos;
    g_zdt_x_finger_forward[idx] = target_pos > position;
    g_zdt_x_finger_active[idx] = true;
    g_zdt_x_finger_contact[idx] = false;
    g_zdt_x_target_pos[idx] = target_pos;
    g_zdt_x_target_valid[idx] = true;
    return 0;
}

static int zdt_x_release_observation_window_ms(uint8_t restart_attempts,
                                                int normal_window_ms)
{
    if (restart_attempts == 0) {
        return normal_window_ms;
    }
    return max(normal_window_ms, ZDT_X_RELEASE_RETRY_HOLD_MS);
}

static int zdt_x_wait_motion_targets_mask_ex(const int32_t target_pos[4],
                                             int timeout_ms,
                                             int32_t final_pos[4],
                                             uint8_t wait_mask,
                                             bool allow_finger_contact,
                                             bool strict_coupled_pair,
                                             const int32_t initial_pos[4])
{
    const int32_t settle_pos_error = mcfg.arm_settle_pos_error;
    const int32_t min_progress = max(1, (int)mcfg.zdt_x_min_progress_counts);
    const int effective_timeout_ms = timeout_ms > 0 ? timeout_ms : mcfg.zdt_x_motion_timeout_ms;

    int64_t start_us = esp_timer_get_time();
    int64_t deadline = start_us + (int64_t)effective_timeout_ms * 1000;
    int64_t last_progress_us[4] = {start_us, start_us, start_us, start_us};
    int32_t progress_anchor[4] = {0};
    bool have_progress_anchor[4] = {false};
    int32_t last_sample_pos[4] = {0};
    bool have_last_sample[4] = {false};
    int32_t motion_start_pos[4] = {0};
    bool have_motion_start[4] = {false};
    bool done[4] = {false};
    uint8_t final_correction_attempts[4] = {0};
    uint8_t stopped_confirmations[4] = {0};
    bool startup_grace_logged[4] = {false};
    bool release_wait_logged[4] = {false};
    uint8_t release_restart_attempts[4] = {0};
    int64_t release_last_command_us[4] = {
        start_us, start_us, start_us, start_us
    };
    int64_t release_last_current_log_us[4] = {0};
    for (int idx = 0; idx < 4; idx++) {
        if ((wait_mask & (1u << idx)) == 0) {
            done[idx] = true;
            final_pos[idx] = target_pos[idx];
            g_angles[idx] = target_pos[idx];
        } else if (initial_pos != NULL) {
            progress_anchor[idx] = initial_pos[idx];
            have_progress_anchor[idx] = true;
            last_sample_pos[idx] = initial_pos[idx];
            have_last_sample[idx] = true;
            motion_start_pos[idx] = initial_pos[idx];
            have_motion_start[idx] = true;
        }
    }

    while (esp_timer_get_time() < deadline) {
        if (zdt_x_abort_if_requested("motion target wait")) {
            return -1;
        }
        bool all_done = true;
        for (int node_id = 1; node_id <= 4; node_id++) {
            int idx = node_id - 1;
            if (done[idx]) {
                continue;
            }

            int32_t pos = 0;
            if (zdt_x_read_position_retry((uint8_t)node_id, &pos, 3) != 0) {
                return -1;
            }
            final_pos[idx] = pos;
            g_angles[idx] = pos;
            int64_t now_us = esp_timer_get_time();
            const bool had_previous_sample = have_last_sample[idx];
            const int32_t sample_delta = had_previous_sample ?
                abs(pos - last_sample_pos[idx]) : INT32_MAX;
            last_sample_pos[idx] = pos;
            have_last_sample[idx] = true;
            if (!have_motion_start[idx]) {
                motion_start_pos[idx] = pos;
                have_motion_start[idx] = true;
            }
            if (node_id == LEFT_FINGER_NODE_ID &&
                release_restart_attempts[idx] > 0 &&
                now_us - release_last_current_log_us[idx] >=
                    (int64_t)ZDT_X_RELEASE_CURRENT_LOG_INTERVAL_MS * 1000) {
                uint16_t release_current_ma = 0;
                if (zdt_x_read_phase_current((uint8_t)node_id,
                                             &release_current_ma) == 0) {
                    ESP_LOGI(TAG,
                             "[release-debug] node=4 retry=%u elapsed=%lldms pos=%ld moved=%ld err=%ld current=%umA",
                             (unsigned)release_restart_attempts[idx],
                             (long long)((now_us - release_last_command_us[idx]) / 1000),
                             (long)pos,
                             (long)abs(pos - motion_start_pos[idx]),
                             (long)abs(target_pos[idx] - pos),
                             (unsigned)release_current_ma);
                }
                release_last_current_log_us[idx] = now_us;
            }
            if (!have_progress_anchor[idx]) {
                progress_anchor[idx] = pos;
                last_progress_us[idx] = now_us;
                have_progress_anchor[idx] = true;
            } else if (abs(pos - progress_anchor[idx]) >= min_progress) {
                progress_anchor[idx] = pos;
                last_progress_us[idx] = now_us;
            }

            int32_t target_error = abs(target_pos[idx] - pos);
            const int32_t accepted_error = zdt_x_near_target_error_for_node(node_id);
            const int stall_window_ms = zdt_x_is_arm_node((uint8_t)node_id) ?
                mcfg.zdt_x_arm_stall_window_ms : mcfg.zdt_x_finger_contact_window_ms;
            uint8_t status = 0;
            const bool status_checked = zdt_x_motion_status_is_needed(
                target_error, accepted_error,
                had_previous_sample, sample_delta, min_progress,
                now_us - last_progress_us[idx], stall_window_ms,
                final_correction_attempts[idx] > 0);
            if (status_checked &&
                zdt_x_read_status_flag((uint8_t)node_id, &status) != 0) {
                return -1;
            }
            const bool stopped = status_checked && (status & 0x02) != 0;
            const bool guarded_start_axis =
                zdt_x_is_arm_node((uint8_t)node_id) ||
                (strict_coupled_pair && zdt_x_is_finger_node((uint8_t)node_id));
            if (status_checked && !stopped) {
                stopped_confirmations[idx] = 0;
            }
            if (stopped && zdt_x_is_finger_node((uint8_t)node_id) &&
                zdt_x_finger_has_reached_target((uint8_t)node_id, pos, accepted_error)) {
                if (zdt_x_finish_finger_target((uint8_t)node_id, pos, &final_pos[idx]) != 0) {
                    return -1;
                }
                done[idx] = true;
                continue;
            }
            if (stopped && target_error <= settle_pos_error) {
                done[idx] = true;
                continue;
            }
            if (stopped && zdt_x_is_finger_node((uint8_t)node_id)) {
                const bool release_motion = g_zdt_x_finger_active[idx] &&
                    g_zdt_x_finger_forward[idx];
                if (release_motion) {
                    int32_t moved = 0;
                    int32_t required_departure = 0;
                    if (zdt_x_release_can_complete(
                            motion_start_pos[idx], target_pos[idx], pos,
                            accepted_error, &moved, &required_departure)) {
                        if (zdt_x_finish_finger_release((uint8_t)node_id, pos,
                                                        &final_pos[idx]) != 0) {
                            return -1;
                        }
                        done[idx] = true;
                        continue;
                    }
                    const bool single_release_axis =
                        wait_mask == (uint8_t)(1u << idx);
                    const int64_t release_command_elapsed_us =
                        now_us - release_last_command_us[idx];
                    const int release_observation_window_ms =
                        zdt_x_release_observation_window_ms(
                            release_restart_attempts[idx],
                            ZDT_X_RELEASE_START_RETRY_WINDOW_MS);
                    if (single_release_axis &&
                        release_command_elapsed_us >=
                            (int64_t)release_observation_window_ms * 1000) {
                        if (release_restart_attempts[idx] >=
                            ZDT_X_RELEASE_START_RETRY_COUNT) {
                            ESP_LOGE(TAG,
                                     "ZDT X release node %d still stopped before safe departure after %u retries: pos=%ld target=%ld moved=%ld required=%ld",
                                     node_id,
                                     (unsigned)release_restart_attempts[idx],
                                     (long)pos, (long)target_pos[idx],
                                     (long)moved, (long)required_departure);
                            return -1;
                        }
                        release_restart_attempts[idx]++;
                        if (zdt_x_restart_single_finger_release(
                                (uint8_t)node_id, pos, target_pos[idx],
                                release_restart_attempts[idx]) != 0) {
                            return -1;
                        }
                        release_last_command_us[idx] = now_us;
                        progress_anchor[idx] = pos;
                        last_progress_us[idx] = now_us;
                        last_sample_pos[idx] = pos;
                        stopped_confirmations[idx] = 0;
                        release_wait_logged[idx] = false;
                        all_done = false;
                        continue;
                    }
                    if (!release_wait_logged[idx]) {
                        ESP_LOGW(TAG,
                                 "ZDT X release node %d stopped before open target; wait for departure/retry pos=%ld target=%ld err=%ld moved=%ld required=%ld",
                                 node_id, (long)pos, (long)target_pos[idx],
                                 (long)target_error, (long)moved,
                                 (long)required_departure);
                        release_wait_logged[idx] = true;
                    }
                    all_done = false;
                    continue;
                }
                if (!allow_finger_contact) {
                    const int64_t elapsed_us = now_us - start_us;
                    const int64_t stable_us = now_us - last_progress_us[idx];
                    if (guarded_start_axis &&
                        (elapsed_us < (int64_t)ZDT_X_SYNC_START_GRACE_MS * 1000 ||
                         stable_us < (int64_t)ZDT_X_SYNC_STOP_STABLE_MS * 1000)) {
                        stopped_confirmations[idx] = 0;
                        if (!startup_grace_logged[idx]) {
                            ESP_LOGW(TAG,
                                     "ZDT X coupled finger node %d reports stopped during "
                                     "startup confirmation; keep monitoring pos=%ld target=%ld "
                                     "err=%ld elapsed=%lldms stable=%lldms",
                                     node_id, (long)pos, (long)target_pos[idx],
                                     (long)target_error,
                                     (long long)(elapsed_us / 1000),
                                     (long long)(stable_us / 1000));
                            startup_grace_logged[idx] = true;
                        }
                        all_done = false;
                        continue;
                    }
                    stopped_confirmations[idx]++;
                    if (stopped_confirmations[idx] < ZDT_X_SYNC_STOP_CONFIRM_COUNT) {
                        all_done = false;
                        continue;
                    }
                    ESP_LOGE(TAG,
                             "ZDT X finger node %d confirmed stopped before strict synchronized "
                             "target: pos=%ld target=%ld err=%ld confirms=%u",
                             node_id, (long)pos, (long)target_pos[idx],
                             (long)target_error, (unsigned)stopped_confirmations[idx]);
                    return strict_coupled_pair ? ZDT_X_WAIT_COUPLED_RETRY : -1;
                }
                uint16_t diagnostic_current_ma = 0;
                (void)zdt_x_read_phase_current((uint8_t)node_id, &diagnostic_current_ma);
                ESP_LOGW(TAG,
                         "ZDT X finger node %d stopped under CD limit; accept synchronized action pos=%ld target=%ld err=%ld current=%umA(diagnostic)",
                         node_id, (long)pos, (long)target_pos[idx], (long)target_error,
                         (unsigned)diagnostic_current_ma);
                if (zdt_x_finish_finger_contact((uint8_t)node_id, pos,
                                                &final_pos[idx]) != 0) {
                    return -1;
                }
                done[idx] = true;
                continue;
            }
            if (stopped && zdt_x_is_arm_node((uint8_t)node_id) &&
                final_correction_attempts[idx] > 0 &&
                target_error <= ZDT_X_FINAL_CORRECT_ACCEPT_ERROR) {
                // A completed low-speed correction can stop slightly outside the
                // normal settle window. Preserve the measured arm position.
                ESP_LOGW(TAG,
                         "ZDT X node %d accepted after correction: pos=%ld target=%ld err=%ld (limit=%d)",
                         node_id, (long)pos, (long)target_pos[idx],
                         (long)target_error, ZDT_X_FINAL_CORRECT_ACCEPT_ERROR);
                if (zdt_x_stop_now((uint8_t)node_id) != 0 ||
                    zdt_x_read_position_retry((uint8_t)node_id, &final_pos[idx], 3) != 0) {
                    return -1;
                }
                g_angles[idx] = final_pos[idx];
                done[idx] = true;
                continue;
            }
            if (target_error <= accepted_error &&
                now_us - last_progress_us[idx] >= (int64_t)stall_window_ms * 1000) {
                ESP_LOGW(TAG,
                         "ZDT X node %d stable near synchronized target accepted: pos=%ld target=%ld err=%ld window=%dms",
                         node_id, (long)pos, (long)target_pos[idx],
                         (long)target_error, stall_window_ms);
                if (zdt_x_is_finger_node((uint8_t)node_id)) {
                    if (zdt_x_finish_finger_target((uint8_t)node_id, pos,
                                                   &final_pos[idx]) != 0) {
                        return -1;
                    }
                } else {
                    // An arm accepted inside the near-target window must not
                    // keep an older CD command running into the next stage.
                    if (zdt_x_stop_now((uint8_t)node_id) != 0 ||
                        zdt_x_read_position_retry((uint8_t)node_id,
                                                  &final_pos[idx], 3) != 0) {
                        return -1;
                    }
                    g_angles[idx] = final_pos[idx];
                }
                done[idx] = true;
                continue;
            }

            all_done = false;
            int32_t stall_pos_error = zdt_x_near_target_error_for_node(node_id);
            int no_progress_window_ms = final_correction_attempts[idx] > 0 ?
                min(stall_window_ms, ZDT_X_FINAL_CORRECT_RETRY_WINDOW_MS) :
                stall_window_ms;
            if (strict_coupled_pair) {
                no_progress_window_ms = max(
                    no_progress_window_ms, (int)mcfg.zdt_x_arm_stall_window_ms);
            }
            const bool single_finger_release =
                zdt_x_is_finger_node((uint8_t)node_id) &&
                g_zdt_x_finger_active[idx] &&
                g_zdt_x_finger_forward[idx] &&
                wait_mask == (uint8_t)(1u << idx);
            if (single_finger_release) {
                no_progress_window_ms = zdt_x_release_observation_window_ms(
                    release_restart_attempts[idx], no_progress_window_ms);
            }
            if (stopped && target_error > stall_pos_error) {
                const int64_t elapsed_us = now_us - start_us;
                const int64_t stable_us = now_us - last_progress_us[idx];
                if (guarded_start_axis &&
                    (elapsed_us < (int64_t)ZDT_X_SYNC_START_GRACE_MS * 1000 ||
                     stable_us < (int64_t)ZDT_X_SYNC_STOP_STABLE_MS * 1000)) {
                    stopped_confirmations[idx] = 0;
                    if (!startup_grace_logged[idx]) {
                        ESP_LOGW(TAG,
                                 "ZDT X arm node %d reports stopped during startup confirmation; "
                                 "keep monitoring pos=%ld target=%ld err=%ld elapsed=%lldms "
                                 "stable=%lldms",
                                 node_id, (long)pos, (long)target_pos[idx],
                                 (long)target_error,
                                 (long long)(elapsed_us / 1000),
                                 (long long)(stable_us / 1000));
                        startup_grace_logged[idx] = true;
                    }
                    continue;
                }
                stopped_confirmations[idx]++;
                if (guarded_start_axis &&
                    stopped_confirmations[idx] < ZDT_X_SYNC_STOP_CONFIRM_COUNT) {
                    continue;
                }
                if (strict_coupled_pair) {
                    ESP_LOGE(TAG,
                             "ZDT X coupled arm node %d confirmed stopped before target: "
                             "pos=%ld target=%ld err=%ld confirms=%u",
                             node_id, (long)pos, (long)target_pos[idx],
                             (long)target_error, (unsigned)stopped_confirmations[idx]);
                    return ZDT_X_WAIT_COUPLED_RETRY;
                }
                if (zdt_x_is_arm_node((uint8_t)node_id) &&
                    final_correction_attempts[idx] < ZDT_X_FINAL_CORRECT_MAX_ATTEMPTS &&
                    target_error <= ZDT_X_FINAL_CORRECT_MAX_ERROR) {
                    const int32_t correction_speed = min(
                        zdt_x_axis_cd_speed((uint8_t)node_id),
                        ZDT_X_FINAL_CORRECT_SPEED_DECI_RPM);
                    const int32_t correction_accel = min(
                        zdt_x_axis_cd_accel((uint8_t)node_id),
                        ZDT_X_FINAL_CORRECT_ACCEL_RPM_PER_S);
                    ESP_LOGW(TAG,
                             "ZDT X node %d stopped before target: pos=%ld target=%ld err=%ld; correction attempt %u/%u at %.1fRPM accel=%ldRPM/s decel=%dRPM/s",
                             node_id, (long)pos, (long)target_pos[idx],
                             (long)target_error,
                             (unsigned)(final_correction_attempts[idx] + 1),
                             (unsigned)ZDT_X_FINAL_CORRECT_MAX_ATTEMPTS,
                             correction_speed / 10.0f,
                             (long)correction_accel,
                             ZDT_X_FINAL_CORRECT_DECEL_RPM_PER_S);
                    if (zdt_x_send_cd_with_profile((uint8_t)node_id,
                                                   target_pos[idx] - pos, false,
                                                   correction_speed,
                                                   correction_accel,
                                                   ZDT_X_FINAL_CORRECT_DECEL_RPM_PER_S) != 0) {
                        return -1;
                    }
                    final_correction_attempts[idx]++;
                    progress_anchor[idx] = pos;
                    last_progress_us[idx] = now_us;
                    int64_t correction_deadline = now_us + (int64_t)ZDT_X_FINAL_CORRECT_WAIT_MS * 1000;
                    if (deadline < correction_deadline) {
                        deadline = correction_deadline;
                    }
                    continue;
                }
                ESP_LOGE(TAG,
                         "ZDT X node %d stopped before synchronized target: pos=%ld target=%ld err=%ld",
                         node_id, (long)pos, (long)target_pos[idx], (long)target_error);
                return -1;
            }
            if (target_error > stall_pos_error &&
                now_us - last_progress_us[idx] >=
                    (int64_t)no_progress_window_ms * 1000) {
                if (strict_coupled_pair) {
                    ESP_LOGE(TAG,
                             "ZDT X coupled node %d has no progress: pos=%ld target=%ld "
                             "err=%ld window=%dms; retry pair",
                             node_id, (long)pos, (long)target_pos[idx],
                             (long)target_error, stall_window_ms);
                    return ZDT_X_WAIT_COUPLED_RETRY;
                }
                if (zdt_x_is_finger_node((uint8_t)node_id)) {
                    const bool release_motion = g_zdt_x_finger_active[idx] &&
                        g_zdt_x_finger_forward[idx];
                    if (release_motion) {
                        int32_t moved = 0;
                        int32_t required_departure = 0;
                        if (zdt_x_release_can_complete(
                                motion_start_pos[idx], target_pos[idx], pos,
                                accepted_error, &moved, &required_departure)) {
                            if (zdt_x_finish_finger_release((uint8_t)node_id, pos,
                                                            &final_pos[idx]) != 0) {
                                return -1;
                            }
                            done[idx] = true;
                            continue;
                        }
                        const bool single_release_axis =
                            wait_mask == (uint8_t)(1u << idx);
                        if (single_release_axis) {
                            if (release_restart_attempts[idx] >=
                                ZDT_X_RELEASE_START_RETRY_COUNT) {
                                ESP_LOGE(TAG,
                                         "ZDT X release node %d has no progress before safe departure after %u retries: pos=%ld target=%ld moved=%ld required=%ld",
                                         node_id,
                                         (unsigned)release_restart_attempts[idx],
                                         (long)pos, (long)target_pos[idx],
                                         (long)moved, (long)required_departure);
                                return -1;
                            }
                            release_restart_attempts[idx]++;
                            if (zdt_x_restart_single_finger_release(
                                    (uint8_t)node_id, pos, target_pos[idx],
                                    release_restart_attempts[idx]) != 0) {
                                return -1;
                            }
                            release_last_command_us[idx] = now_us;
                            progress_anchor[idx] = pos;
                            last_progress_us[idx] = now_us;
                            last_sample_pos[idx] = pos;
                            stopped_confirmations[idx] = 0;
                            release_wait_logged[idx] = false;
                            continue;
                        }
                        if (!release_wait_logged[idx]) {
                            ESP_LOGW(TAG,
                                     "ZDT X release node %d has no progress before open target; keep CD active pos=%ld target=%ld err=%ld moved=%ld required=%ld",
                                     node_id, (long)pos, (long)target_pos[idx],
                                     (long)target_error, (long)moved,
                                     (long)required_departure);
                            release_wait_logged[idx] = true;
                        }
                        continue;
                    }
                    if (!allow_finger_contact) {
                        ESP_LOGE(TAG,
                                 "ZDT X finger node %d has no progress before strict synchronized target: "
                                 "pos=%ld target=%ld err=%ld",
                                 node_id, (long)pos, (long)target_pos[idx],
                                 (long)target_error);
                        return -1;
                    }
                    if (zdt_x_finish_finger_contact((uint8_t)node_id, pos,
                                                    &final_pos[idx]) != 0) {
                        return -1;
                    }
                    done[idx] = true;
                    continue;
                }
                if (final_correction_attempts[idx] < ZDT_X_FINAL_CORRECT_MAX_ATTEMPTS &&
                    target_error <= ZDT_X_FINAL_CORRECT_MAX_ERROR) {
                    ESP_LOGW(TAG,
                             "ZDT X node %d no progress near target: pos=%ld target=%ld err=%ld; stop stale command and retry at %.1fRPM",
                             node_id, (long)pos, (long)target_pos[idx],
                             (long)target_error,
                             ZDT_X_FINAL_CORRECT_SPEED_DECI_RPM / 10.0f);
                    if (zdt_x_stop_now((uint8_t)node_id) != 0 ||
                        zdt_x_send_cd_with_profile((uint8_t)node_id,
                                                   target_pos[idx] - pos, false,
                                                   ZDT_X_FINAL_CORRECT_SPEED_DECI_RPM,
                                                   ZDT_X_FINAL_CORRECT_ACCEL_RPM_PER_S,
                                                   ZDT_X_FINAL_CORRECT_DECEL_RPM_PER_S) != 0) {
                        return -1;
                    }
                    final_correction_attempts[idx]++;
                    progress_anchor[idx] = pos;
                    last_progress_us[idx] = now_us;
                    int64_t correction_deadline = now_us +
                        (int64_t)ZDT_X_FINAL_CORRECT_NO_PROGRESS_WAIT_MS * 1000;
                    if (deadline < correction_deadline) {
                        deadline = correction_deadline;
                    }
                    continue;
                }
                ESP_LOGE(TAG,
                         "ZDT X node %d synchronized motion has no progress: pos=%ld target=%ld err=%ld progress<%ld counts for %dms",
                         node_id, (long)pos, (long)target_pos[idx], (long)target_error,
                         (long)min_progress, no_progress_window_ms);
                return -1;
            }
        }

        if (all_done || (done[0] && done[1] && done[2] && done[3])) {
            return 0;
        }
        vTaskDelay(pdMS_TO_TICKS(ZDT_X_STALL_POLL_MS));
    }

    ESP_LOGE(TAG,
             "ZDT X synchronized motion timeout after %dms: target=(%ld,%ld,%ld,%ld) last=(%ld,%ld,%ld,%ld)",
             effective_timeout_ms,
             (long)target_pos[0], (long)target_pos[1], (long)target_pos[2], (long)target_pos[3],
             (long)final_pos[0], (long)final_pos[1], (long)final_pos[2], (long)final_pos[3]);
    return -1;
}

static int zdt_x_wait_motion_targets_open_overlap(const int32_t target_pos[4],
                                                  const int32_t start_pos[4],
                                                  int timeout_ms, int32_t final_pos[4],
                                                  uint8_t wait_mask, uint8_t open_overlap_mask)
{
    const int32_t settle_pos_error = mcfg.arm_settle_pos_error;
    const int32_t min_progress = max(1, (int)mcfg.zdt_x_min_progress_counts);
    const int effective_timeout_ms = timeout_ms > 0 ? timeout_ms : mcfg.zdt_x_motion_timeout_ms;

    int64_t start_us = esp_timer_get_time();
    int64_t deadline = start_us + (int64_t)effective_timeout_ms * 1000;
    int64_t last_progress_us[4] = {start_us, start_us, start_us, start_us};
    int32_t progress_anchor[4] = {0};
    bool have_position[4] = {false};
    int32_t last_sample_pos[4] = {0};
    bool have_last_sample[4] = {false};
    bool done[4] = {false};
    uint8_t final_correction_attempts[4] = {0};
    bool release_wait_logged[4] = {false};
    bool overlap_deferred_logged[4] = {false};
    for (int idx = 0; idx < 4; idx++) {
        if ((wait_mask & (1u << idx)) == 0) {
            done[idx] = true;
            final_pos[idx] = target_pos[idx];
            g_angles[idx] = target_pos[idx];
        } else {
            last_sample_pos[idx] = start_pos[idx];
            have_last_sample[idx] = true;
        }
    }

    while (esp_timer_get_time() < deadline) {
        if (zdt_x_abort_if_requested("motion overlap wait")) {
            return -1;
        }
        bool all_done = true;
        for (int node_id = 1; node_id <= 4; node_id++) {
            int idx = node_id - 1;
            if (done[idx]) {
                continue;
            }

            int32_t pos = 0;
            if (zdt_x_read_position_retry((uint8_t)node_id, &pos, 3) != 0) {
                return -1;
            }
            final_pos[idx] = pos;
            g_angles[idx] = pos;
            int64_t now_us = esp_timer_get_time();
            const bool had_previous_sample = have_last_sample[idx];
            const int32_t sample_delta = had_previous_sample ?
                abs(pos - last_sample_pos[idx]) : INT32_MAX;
            last_sample_pos[idx] = pos;
            have_last_sample[idx] = true;
            if (!have_position[idx]) {
                progress_anchor[idx] = pos;
                last_progress_us[idx] = now_us;
                have_position[idx] = true;
            } else if (abs(pos - progress_anchor[idx]) >= min_progress) {
                progress_anchor[idx] = pos;
                last_progress_us[idx] = now_us;
            }

            int32_t target_error = abs(target_pos[idx] - pos);
            const int32_t accepted_error = zdt_x_near_target_error_for_node(node_id);
            const int stall_window_ms = zdt_x_is_arm_node((uint8_t)node_id) ?
                mcfg.zdt_x_arm_stall_window_ms : mcfg.zdt_x_finger_contact_window_ms;
            uint8_t status = 0;
            const bool status_checked = zdt_x_motion_status_is_needed(
                target_error, accepted_error,
                had_previous_sample, sample_delta, min_progress,
                now_us - last_progress_us[idx], stall_window_ms,
                final_correction_attempts[idx] > 0);
            if (status_checked &&
                zdt_x_read_status_flag((uint8_t)node_id, &status) != 0) {
                return -1;
            }
            const bool stopped = status_checked && (status & 0x02) != 0;
            if (stopped && zdt_x_is_finger_node((uint8_t)node_id) &&
                zdt_x_finger_has_reached_target((uint8_t)node_id, pos, accepted_error)) {
                if (zdt_x_finish_finger_target((uint8_t)node_id, pos, &final_pos[idx]) != 0) {
                    return -1;
                }
                done[idx] = true;
                continue;
            }
            if (mcfg.zdt_x_open_overlap_percent < 100 &&
                (open_overlap_mask & (1u << idx)) != 0 &&
                zdt_x_reached_open_overlap(start_pos[idx], target_pos[idx], pos)) {
                const int32_t overlap_error_limit =
                    zdt_x_finger_overlap_error_limit();
                if (target_error <= overlap_error_limit) {
                    final_pos[idx] = target_pos[idx];
                    g_angles[idx] = pos;
                    done[idx] = true;
                    ESP_LOGW(TAG,
                             "ZDT X node %d open overlap accepted: start=%ld pos=%ld target=%ld percent=%ld err=%ld limit=%ld",
                             node_id, (long)start_pos[idx], (long)pos,
                             (long)target_pos[idx],
                             (long)mcfg.zdt_x_open_overlap_percent,
                             (long)target_error, (long)overlap_error_limit);
                    continue;
                }
                if (!overlap_deferred_logged[idx]) {
                    ESP_LOGW(TAG,
                             "ZDT X node %d open overlap reached but deferred: pos=%ld target=%ld percent=%ld err=%ld limit=%ld; continue toward open target",
                             node_id, (long)pos, (long)target_pos[idx],
                             (long)mcfg.zdt_x_open_overlap_percent,
                             (long)target_error, (long)overlap_error_limit);
                    overlap_deferred_logged[idx] = true;
                }
            }
            if (stopped && zdt_x_is_finger_node((uint8_t)node_id)) {
                const bool release_motion = g_zdt_x_finger_active[idx] &&
                    g_zdt_x_finger_forward[idx];
                if (release_motion) {
                    int32_t moved = 0;
                    int32_t required_departure = 0;
                    if (zdt_x_release_can_complete(
                            start_pos[idx], target_pos[idx], pos,
                            accepted_error, &moved, &required_departure)) {
                        if (zdt_x_finish_finger_release((uint8_t)node_id, pos,
                                                        &final_pos[idx]) != 0) {
                            return -1;
                        }
                        done[idx] = true;
                        continue;
                    }
                    if (!release_wait_logged[idx]) {
                        ESP_LOGW(TAG,
                                 "ZDT X overlap release node %d stopped before open target; keep CD active pos=%ld target=%ld err=%ld moved=%ld required=%ld",
                                 node_id, (long)pos, (long)target_pos[idx],
                                 (long)target_error, (long)moved,
                                 (long)required_departure);
                        release_wait_logged[idx] = true;
                    }
                    all_done = false;
                    continue;
                }
                uint16_t diagnostic_current_ma = 0;
                (void)zdt_x_read_phase_current((uint8_t)node_id, &diagnostic_current_ma);
                ESP_LOGW(TAG,
                         "ZDT X finger node %d stopped under CD limit; accept overlap action pos=%ld target=%ld err=%ld current=%umA(diagnostic)",
                         node_id, (long)pos, (long)target_pos[idx], (long)target_error,
                         (unsigned)diagnostic_current_ma);
                if (zdt_x_finish_finger_contact((uint8_t)node_id, pos,
                                                &final_pos[idx]) != 0) {
                    return -1;
                }
                done[idx] = true;
                continue;
            }
            if (stopped && target_error <= settle_pos_error) {
                done[idx] = true;
                continue;
            }
            if (stopped && zdt_x_is_arm_node((uint8_t)node_id) &&
                final_correction_attempts[idx] > 0 &&
                target_error <= ZDT_X_FINAL_CORRECT_ACCEPT_ERROR) {
                // Keep overlap planning aligned to the actual position after
                // the one permitted slow correction.
                ESP_LOGW(TAG,
                         "ZDT X node %d accepted after overlap correction: pos=%ld target=%ld err=%ld (limit=%d)",
                         node_id, (long)pos, (long)target_pos[idx],
                         (long)target_error, ZDT_X_FINAL_CORRECT_ACCEPT_ERROR);
                if (zdt_x_stop_now((uint8_t)node_id) != 0 ||
                    zdt_x_read_position_retry((uint8_t)node_id, &final_pos[idx], 3) != 0) {
                    return -1;
                }
                g_angles[idx] = final_pos[idx];
                done[idx] = true;
                continue;
            }
            if (target_error <= accepted_error &&
                now_us - last_progress_us[idx] >= (int64_t)stall_window_ms * 1000) {
                ESP_LOGW(TAG,
                         "ZDT X node %d stable near overlap target accepted: pos=%ld target=%ld err=%ld window=%dms",
                         node_id, (long)pos, (long)target_pos[idx],
                         (long)target_error, stall_window_ms);
                if (zdt_x_is_finger_node((uint8_t)node_id)) {
                    if (zdt_x_finish_finger_target((uint8_t)node_id, pos,
                                                   &final_pos[idx]) != 0) {
                        return -1;
                    }
                } else {
                    if (zdt_x_stop_now((uint8_t)node_id) != 0 ||
                        zdt_x_read_position_retry((uint8_t)node_id,
                                                  &final_pos[idx], 3) != 0) {
                        return -1;
                    }
                    g_angles[idx] = final_pos[idx];
                }
                done[idx] = true;
                continue;
            }

            all_done = false;
            int32_t stall_pos_error = zdt_x_near_target_error_for_node(node_id);
            const int no_progress_window_ms = final_correction_attempts[idx] > 0 ?
                min(stall_window_ms, ZDT_X_FINAL_CORRECT_RETRY_WINDOW_MS) :
                stall_window_ms;
            if (stopped && target_error > stall_pos_error) {
                if (zdt_x_is_arm_node((uint8_t)node_id) &&
                    final_correction_attempts[idx] < ZDT_X_FINAL_CORRECT_MAX_ATTEMPTS &&
                    target_error <= ZDT_X_FINAL_CORRECT_MAX_ERROR) {
                    const int32_t correction_speed = min(
                        zdt_x_axis_cd_speed((uint8_t)node_id),
                        ZDT_X_FINAL_CORRECT_SPEED_DECI_RPM);
                    const int32_t correction_accel = min(
                        zdt_x_axis_cd_accel((uint8_t)node_id),
                        ZDT_X_FINAL_CORRECT_ACCEL_RPM_PER_S);
                    ESP_LOGW(TAG,
                             "ZDT X node %d stopped before overlap target: pos=%ld target=%ld err=%ld; correction attempt %u/%u at %.1fRPM accel=%ldRPM/s decel=%dRPM/s",
                             node_id, (long)pos, (long)target_pos[idx],
                             (long)target_error,
                             (unsigned)(final_correction_attempts[idx] + 1),
                             (unsigned)ZDT_X_FINAL_CORRECT_MAX_ATTEMPTS,
                             correction_speed / 10.0f,
                             (long)correction_accel,
                             ZDT_X_FINAL_CORRECT_DECEL_RPM_PER_S);
                    if (zdt_x_send_cd_with_profile((uint8_t)node_id,
                                                   target_pos[idx] - pos, false,
                                                   correction_speed,
                                                   correction_accel,
                                                   ZDT_X_FINAL_CORRECT_DECEL_RPM_PER_S) != 0) {
                        return -1;
                    }
                    final_correction_attempts[idx]++;
                    progress_anchor[idx] = pos;
                    last_progress_us[idx] = now_us;
                    int64_t correction_deadline = now_us + (int64_t)ZDT_X_FINAL_CORRECT_WAIT_MS * 1000;
                    if (deadline < correction_deadline) {
                        deadline = correction_deadline;
                    }
                    continue;
                }
                ESP_LOGE(TAG,
                         "ZDT X node %d stopped before overlap target: pos=%ld target=%ld err=%ld",
                         node_id, (long)pos, (long)target_pos[idx], (long)target_error);
                return -1;
            }
            if (target_error > stall_pos_error &&
                now_us - last_progress_us[idx] >=
                    (int64_t)no_progress_window_ms * 1000) {
                if (zdt_x_is_finger_node((uint8_t)node_id)) {
                    const bool release_motion = g_zdt_x_finger_active[idx] &&
                        g_zdt_x_finger_forward[idx];
                    if (release_motion) {
                        int32_t moved = 0;
                        int32_t required_departure = 0;
                        if (zdt_x_release_can_complete(
                                start_pos[idx], target_pos[idx], pos,
                                accepted_error, &moved, &required_departure)) {
                            if (zdt_x_finish_finger_release((uint8_t)node_id, pos,
                                                            &final_pos[idx]) != 0) {
                                return -1;
                            }
                            done[idx] = true;
                            continue;
                        }
                        if (!release_wait_logged[idx]) {
                            ESP_LOGW(TAG,
                                     "ZDT X overlap release node %d has no progress before open target; keep CD active pos=%ld target=%ld err=%ld moved=%ld required=%ld",
                                     node_id, (long)pos, (long)target_pos[idx],
                                     (long)target_error, (long)moved,
                                     (long)required_departure);
                            release_wait_logged[idx] = true;
                        }
                        continue;
                    }
                    if (zdt_x_finish_finger_contact((uint8_t)node_id, pos,
                                                    &final_pos[idx]) != 0) {
                        return -1;
                    }
                    done[idx] = true;
                    continue;
                }
                if (final_correction_attempts[idx] < ZDT_X_FINAL_CORRECT_MAX_ATTEMPTS &&
                    target_error <= ZDT_X_FINAL_CORRECT_MAX_ERROR) {
                    ESP_LOGW(TAG,
                             "ZDT X node %d overlap no progress near target: pos=%ld target=%ld err=%ld; stop stale command and retry at %.1fRPM",
                             node_id, (long)pos, (long)target_pos[idx],
                             (long)target_error,
                             ZDT_X_FINAL_CORRECT_SPEED_DECI_RPM / 10.0f);
                    if (zdt_x_stop_now((uint8_t)node_id) != 0 ||
                        zdt_x_send_cd_with_profile((uint8_t)node_id,
                                                   target_pos[idx] - pos, false,
                                                   ZDT_X_FINAL_CORRECT_SPEED_DECI_RPM,
                                                   ZDT_X_FINAL_CORRECT_ACCEL_RPM_PER_S,
                                                   ZDT_X_FINAL_CORRECT_DECEL_RPM_PER_S) != 0) {
                        return -1;
                    }
                    final_correction_attempts[idx]++;
                    progress_anchor[idx] = pos;
                    last_progress_us[idx] = now_us;
                    int64_t correction_deadline = now_us +
                        (int64_t)ZDT_X_FINAL_CORRECT_NO_PROGRESS_WAIT_MS * 1000;
                    if (deadline < correction_deadline) {
                        deadline = correction_deadline;
                    }
                    continue;
                }
                ESP_LOGE(TAG,
                         "ZDT X node %d overlap motion has no progress: pos=%ld target=%ld err=%ld progress<%ld counts for %dms",
                         node_id, (long)pos, (long)target_pos[idx], (long)target_error,
                         (long)min_progress, no_progress_window_ms);
                return -1;
            }
        }

        if (all_done || (done[0] && done[1] && done[2] && done[3])) {
            return 0;
        }
        vTaskDelay(pdMS_TO_TICKS(ZDT_X_STALL_POLL_MS));
    }

    ESP_LOGE(TAG,
             "ZDT X overlap motion timeout after %dms: target=(%ld,%ld,%ld,%ld) last=(%ld,%ld,%ld,%ld)",
             effective_timeout_ms,
             (long)target_pos[0], (long)target_pos[1], (long)target_pos[2], (long)target_pos[3],
             (long)final_pos[0], (long)final_pos[1], (long)final_pos[2], (long)final_pos[3]);
    return -1;
}

static int zdt_x_sync_start(void)
{
    const uint8_t cmd[4] = {0x00, ZDT_X_SYNC, 0x66, ZDT_X_ACK};
    if (zdt_x_txrx(cmd, sizeof(cmd), NULL, 0, ZDT_X_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "ZDT X sync trigger write failed");
        return -1;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    uart_flush(RS485_UART_PORT);
    return 0;
}

static bool zdt_x_is_finger_node(uint8_t node_id)
{
    return node_id == RIGHT_FINGER_NODE_ID || node_id == LEFT_FINGER_NODE_ID;
}

static bool zdt_x_is_arm_node(uint8_t node_id)
{
    return node_id == RIGHT_ARM_NODE_ID || node_id == LEFT_ARM_NODE_ID;
}

static int zdt_x_expect_ack(uint8_t node_id, uint8_t code, const uint8_t response[4], const char *name)
{
    if (response[0] == node_id && response[1] == code && response[2] == 0x02 && response[3] == ZDT_X_ACK) {
        return 0;
    }
    ESP_LOGE(TAG,
             "ZDT X node %u %s ACK invalid: %02X %02X %02X %02X",
             (unsigned)node_id, name, response[0], response[1], response[2], response[3]);
    return -1;
}

static int zdt_x_read_driver_config(uint8_t node_id,
                                    uint8_t config[ZDT_X_DRIVER_CONFIG_SIZE])
{
    const uint8_t cmd[4] = {node_id, 0x42, 0x6C, ZDT_X_ACK};
    if (zdt_x_txrx(cmd, sizeof(cmd), config, ZDT_X_DRIVER_CONFIG_SIZE,
                   ZDT_X_READ_TIMEOUT_MS) != 0 ||
        config[0] != node_id || config[1] != 0x42 ||
        config[2] != 0x25 || config[3] != 0x18 ||
        config[ZDT_X_DRIVER_CONFIG_SIZE - 1] != ZDT_X_ACK) {
        ESP_LOGE(TAG, "ZDT X node %u driver config read failed", (unsigned)node_id);
        return -1;
    }
    return 0;
}

static int zdt_x_confirm_motor_stopped(uint8_t node_id)
{
    const uint8_t cmd[3] = {node_id, 0x35, ZDT_X_ACK};
    for (int sample = 0; sample < 2; sample++) {
        uint8_t response[6] = {0};
        if (zdt_x_txrx(cmd, sizeof(cmd), response, sizeof(response),
                       ZDT_X_READ_TIMEOUT_MS) != 0 ||
            response[0] != node_id || response[1] != 0x35 ||
            response[5] != ZDT_X_ACK) {
            ESP_LOGE(TAG, "ZDT X node %u speed read failed before mode setup",
                     (unsigned)node_id);
            return -1;
        }
        const uint16_t speed = ((uint16_t)response[3] << 8) | response[4];
        if (speed != 0) {
            ESP_LOGE(TAG, "ZDT X node %u is moving; mode setup refused (speed_raw=%u)",
                     (unsigned)node_id, (unsigned)speed);
            return -1;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return 0;
}

int zdt_x_initialize_motor_modes(void)
{
    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        if (zdt_x_confirm_motor_stopped(node_id) != 0) {
            return -1;
        }
    }

    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        const uint8_t firmware_cmd[6] = {node_id, 0xD5, 0x69, 0x00, 0x00, ZDT_X_ACK};
        uint8_t response[4] = {0};
        if (zdt_x_txrx(firmware_cmd, sizeof(firmware_cmd), response,
                       sizeof(response), ZDT_X_READ_TIMEOUT_MS) != 0 ||
            zdt_x_expect_ack(node_id, 0xD5, response, "firmware mode") != 0) {
            ESP_LOGE(TAG, "ZDT X node %u X firmware setup failed", (unsigned)node_id);
            return -1;
        }

        bool x_firmware_ready = false;
        for (int attempt = 0; attempt < 5; attempt++) {
            uint16_t option_flags = 0;
            if (zdt_x_read_option_flags(node_id, &option_flags) == 0 &&
                (option_flags & 0x02) == 0) {
                x_firmware_ready = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        if (!x_firmware_ready) {
            ESP_LOGE(TAG, "ZDT X node %u did not enter X firmware", (unsigned)node_id);
            return -1;
        }

        uint8_t config[ZDT_X_DRIVER_CONFIG_SIZE] = {0};
        if (zdt_x_read_driver_config(node_id, config) != 0) {
            return -1;
        }
        if (config[ZDT_X_CONFIG_SERIAL_PORT_INDEX] != 0x02 ||
            config[ZDT_X_CONFIG_BAUD_INDEX] != 0x05 ||
            config[ZDT_X_CONFIG_CHECKSUM_INDEX] != 0x00) {
            ESP_LOGE(TAG,
                     "ZDT X node %u requires UART, 115200 baud and 0x6B checksum before mode setup",
                     (unsigned)node_id);
            return -1;
        }

        uint8_t setup_cmd[ZDT_X_DRIVER_CONFIG_SIZE];
        memcpy(setup_cmd, config, sizeof(setup_cmd));
        setup_cmd[1] = 0x48;
        setup_cmd[2] = 0xD1;
        setup_cmd[3] = 0x00;
        setup_cmd[ZDT_X_CONFIG_CTRL_MODE_INDEX] = 0x01;
        setup_cmd[12] = 0x00;
        setup_cmd[13] = 0x00;
        setup_cmd[ZDT_X_CONFIG_RESPONSE_INDEX] = 0x01;
        setup_cmd[ZDT_X_CONFIG_POSITION_SCALE_INDEX] = 0x01;
        memset(response, 0, sizeof(response));
        if (zdt_x_txrx(setup_cmd, sizeof(setup_cmd), response,
                       sizeof(response), ZDT_X_READ_TIMEOUT_MS) != 0 ||
            zdt_x_expect_ack(node_id, 0x48, response, "driver config") != 0 ||
            zdt_x_read_driver_config(node_id, config) != 0) {
            ESP_LOGE(TAG, "ZDT X node %u driver mode setup failed", (unsigned)node_id);
            return -1;
        }

        if (config[ZDT_X_CONFIG_CTRL_MODE_INDEX] != 0x01 ||
            config[ZDT_X_CONFIG_SERIAL_PORT_INDEX] != 0x02 ||
            config[ZDT_X_CONFIG_BAUD_INDEX] != 0x05 ||
            config[ZDT_X_CONFIG_CHECKSUM_INDEX] != 0x00 ||
            config[ZDT_X_CONFIG_RESPONSE_INDEX] != 0x01 ||
            config[ZDT_X_CONFIG_POSITION_SCALE_INDEX] != 0x01 ||
            zdt_x_verify_node_firmware(node_id) != 0) {
            ESP_LOGE(TAG, "ZDT X node %u mode setup verification failed", (unsigned)node_id);
            return -1;
        }
        g_zdt_x_firmware_checked[node_id - 1] = true;
        ESP_LOGI(TAG, "ZDT X node %u mode setup passed", (unsigned)node_id);
    }
    return 0;
}

static uint32_t zdt_x_encoder_delta_to_position_units(int32_t encoder_delta)
{
    const int64_t signed_delta = encoder_delta;
    const uint64_t magnitude = signed_delta < 0 ? (uint64_t)-signed_delta : (uint64_t)signed_delta;
    uint64_t angle = (magnitude * 360ULL * ZDT_X_CD_POSITION_UNITS_PER_DEGREE +
                      ZDT_X_ENCODER_PER_REV / 2) /
                     ZDT_X_ENCODER_PER_REV;
    if (angle == 0) {
        return 1;
    }
    return angle > UINT32_MAX ? UINT32_MAX : (uint32_t)angle;
}

static int zdt_x_send_cd_with_profile_current(uint8_t node_id, int32_t encoder_delta, bool sync,
                                              int32_t max_speed_deci_rpm,
                                              int32_t accel_rpm_per_s,
                                              int32_t decel_rpm_per_s,
                                              int32_t current_limit_ma)
{
    const uint32_t angle_position_units = zdt_x_encoder_delta_to_position_units(encoder_delta);
    const uint16_t max_speed = (uint16_t)min(
        min(65535, max(1, (int)max_speed_deci_rpm)),
        max(1, (int)zdt_x_axis_cd_speed(node_id)));
    const uint16_t accel = (uint16_t)min(
        min(65535, max(1, (int)accel_rpm_per_s)),
        max(1, (int)zdt_x_axis_cd_accel(node_id)));
    const uint16_t decel = (uint16_t)min(
        min(65535, max(1, (int)decel_rpm_per_s)),
        max(1, (int)zdt_x_axis_cd_decel(node_id)));
    const uint16_t current_limit = (uint16_t)min(5000, max(1, (int)current_limit_ma));
    const uint8_t cmd[18] = {
        node_id,
        ZDT_X_TRAPEZOID_CURRENT_LIMITED_POSITION,
        encoder_delta >= 0 ? 0x00 : 0x01,
        (uint8_t)(accel >> 8),
        (uint8_t)(accel & 0xFF),
        (uint8_t)(decel >> 8),
        (uint8_t)(decel & 0xFF),
        (uint8_t)(max_speed >> 8),
        (uint8_t)(max_speed & 0xFF),
        (uint8_t)(angle_position_units >> 24),
        (uint8_t)(angle_position_units >> 16),
        (uint8_t)(angle_position_units >> 8),
        (uint8_t)angle_position_units,
        ZDT_X_POSITION_MODE_RELATIVE_CURRENT,
        sync ? 0x01 : 0x00,
        (uint8_t)(current_limit >> 8),
        (uint8_t)(current_limit & 0xFF),
        ZDT_X_ACK,
    };
    ESP_LOGI(TAG,
             "ZDT X CD tx: node=%u axis=%s accel=%uRPM/s decel=%uRPM/s speed_raw=%u(%.1fRPM) "
             "angle_raw=%lu(%.1fdeg) mode=%u sync=%u current=%umA.",
             (unsigned)node_id, zdt_x_node_uses_arm_profile(node_id) ? "arm" : "finger",
             (unsigned)accel, (unsigned)decel, (unsigned)max_speed, max_speed / 10.0f,
             (unsigned long)angle_position_units,
             angle_position_units / (float)ZDT_X_CD_POSITION_UNITS_PER_DEGREE,
             (unsigned)ZDT_X_POSITION_MODE_RELATIVE_CURRENT, sync ? 1U : 0U,
             (unsigned)current_limit);
    uint8_t response[4] = {0};
    if (zdt_x_txrx(cmd, sizeof(cmd), response, sizeof(response), ZDT_X_MOVE_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "ZDT X node %u CD timeout", (unsigned)node_id);
        return -1;
    }
    return zdt_x_expect_ack(node_id, ZDT_X_TRAPEZOID_CURRENT_LIMITED_POSITION, response, "CD");
}

static int zdt_x_send_cd_with_profile(uint8_t node_id, int32_t encoder_delta, bool sync,
                                      int32_t max_speed_deci_rpm,
                                      int32_t accel_rpm_per_s,
                                      int32_t decel_rpm_per_s)
{
    return zdt_x_send_cd_with_profile_current(node_id, encoder_delta, sync,
                                              max_speed_deci_rpm,
                                              accel_rpm_per_s,
                                              decel_rpm_per_s,
                                              zdt_x_axis_cd_current(node_id,
                                                                    encoder_delta));
}

static int zdt_x_send_cd(uint8_t node_id, int32_t encoder_delta, bool sync)
{
    return zdt_x_send_cd_with_profile(node_id, encoder_delta, sync,
                                      zdt_x_axis_cd_speed(node_id),
                                      zdt_x_axis_cd_accel(node_id),
                                      zdt_x_axis_cd_decel(node_id));
}

static int zdt_x_stop_now(uint8_t node_id)
{
    const uint8_t cmd[5] = {node_id, ZDT_X_IMMEDIATE_STOP, 0x98, 0x00, ZDT_X_ACK};
    uint8_t response[4] = {0};
    if (zdt_x_txrx(cmd, sizeof(cmd), response, sizeof(response), ZDT_X_MOVE_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "ZDT X node %u FE stop timeout", (unsigned)node_id);
        return -1;
    }
    return zdt_x_expect_ack(node_id, ZDT_X_IMMEDIATE_STOP, response, "FE");
}

static int zdt_x_read_linear_encoder(uint8_t node_id, uint16_t *encoder)
{
    const uint8_t cmd[3] = {node_id, ZDT_X_READ_LINEAR_ENCODER, ZDT_X_ACK};
    uint8_t response[5] = {0};
    if (encoder == NULL ||
        zdt_x_txrx(cmd, sizeof(cmd), response, sizeof(response), ZDT_X_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "ZDT X node %u linear encoder read timeout", (unsigned)node_id);
        return -1;
    }
    if (response[0] != node_id || response[1] != ZDT_X_READ_LINEAR_ENCODER ||
        response[4] != ZDT_X_ACK) {
        ESP_LOGE(TAG, "ZDT X node %u linear encoder response invalid", (unsigned)node_id);
        return -1;
    }
    *encoder = ((uint16_t)response[2] << 8) | response[3];
    return 0;
}

static int zdt_x_read_home_status(uint8_t node_id, uint8_t *status)
{
    const uint8_t cmd[3] = {node_id, ZDT_X_READ_HOME_STATUS, ZDT_X_ACK};
    uint8_t response[4] = {0};
    if (status == NULL ||
        zdt_x_txrx(cmd, sizeof(cmd), response, sizeof(response), ZDT_X_READ_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "ZDT X node %u home status read timeout", (unsigned)node_id);
        return -1;
    }
    if (response[0] != node_id || response[1] != ZDT_X_READ_HOME_STATUS ||
        response[3] != ZDT_X_ACK) {
        ESP_LOGE(TAG, "ZDT X node %u home status response invalid", (unsigned)node_id);
        return -1;
    }
    *status = response[2];
    return 0;
}

static int zdt_x_configure_arm_home(uint8_t node_id)
{
    const uint32_t timeout_ms = ZDT_X_ARM_HOME_TIMEOUT_MS;
    const uint8_t cmd[20] = {
        node_id,
        ZDT_X_MODIFY_HOME_PARAMS,
        0xAE,
        0x01,  // Persist this calibration-time configuration.
        0x00,  // Nearest single-turn zero.
        0x00,  // CW; ignored by nearest mode.
        0x00, ZDT_X_ARM_HOME_SPEED_RPM,
        (uint8_t)(timeout_ms >> 24),
        (uint8_t)(timeout_ms >> 16),
        (uint8_t)(timeout_ms >> 8),
        (uint8_t)timeout_ms,
        0x01, 0x2C,  // Sensorless defaults retained but unused by mode 0.
        0x03, 0x20,
        0x00, 0x3C,
        0x00,  // Never move before the ESP32 safety state machine is ready.
        ZDT_X_ACK,
    };
    uint8_t response[4] = {0};
    if (zdt_x_txrx(cmd, sizeof(cmd), response, sizeof(response), ZDT_X_MOVE_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "ZDT X node %u home parameter write timeout", (unsigned)node_id);
        return -1;
    }
    return zdt_x_expect_ack(node_id, ZDT_X_MODIFY_HOME_PARAMS, response, "home params");
}

static int zdt_x_set_single_turn_zero(uint8_t node_id)
{
    const uint8_t cmd[5] = {
        node_id, ZDT_X_SET_SINGLE_TURN_ZERO, 0x88, 0x01, ZDT_X_ACK,
    };
    uint8_t response[4] = {0};
    if (zdt_x_txrx(cmd, sizeof(cmd), response, sizeof(response), ZDT_X_MOVE_TIMEOUT_MS) != 0) {
        ESP_LOGE(TAG, "ZDT X node %u single-turn zero save timeout", (unsigned)node_id);
        return -1;
    }
    return zdt_x_expect_ack(node_id, ZDT_X_SET_SINGLE_TURN_ZERO, response,
                            "single-turn zero");
}

static int zdt_x_arm_zero_load(uint16_t *right_raw, uint16_t *left_raw)
{
    nvs_handle_t handle;
    uint8_t valid = 0;
    if (right_raw == NULL || left_raw == NULL ||
        nvs_open(ZDT_X_ARM_HOME_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return -1;
    }
    esp_err_t err = nvs_get_u8(handle, ZDT_X_ARM_HOME_NVS_VALID, &valid);
    if (err == ESP_OK) {
        err = nvs_get_u16(handle, ZDT_X_ARM_HOME_NVS_RIGHT, right_raw);
    }
    if (err == ESP_OK) {
        err = nvs_get_u16(handle, ZDT_X_ARM_HOME_NVS_LEFT, left_raw);
    }
    nvs_close(handle);
    return err == ESP_OK && valid == 1 ? 0 : -1;
}

static int zdt_x_arm_zero_save(uint16_t right_raw, uint16_t left_raw)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(ZDT_X_ARM_HOME_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to open arm home NVS: %d", (int)err);
        return -1;
    }
    err = nvs_set_u16(handle, ZDT_X_ARM_HOME_NVS_RIGHT, right_raw);
    if (err == ESP_OK) {
        err = nvs_set_u16(handle, ZDT_X_ARM_HOME_NVS_LEFT, left_raw);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(handle, ZDT_X_ARM_HOME_NVS_VALID, 1);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "failed to persist arm home calibration: %d", (int)err);
        return -1;
    }
    return 0;
}

static int zdt_x_linear_encoder_error(uint16_t actual, uint16_t target)
{
    int error = abs((int)actual - (int)target);
    return min(error, 65536 - error);
}

static int32_t zdt_x_signed_linear_encoder_delta(uint16_t target, uint16_t current)
{
    int32_t delta = (int32_t)target - (int32_t)current;
    if (delta > INT16_MAX) {
        delta -= 65536;
    } else if (delta < INT16_MIN) {
        delta += 65536;
    }
    return delta;
}

static int32_t zdt_x_linear_encoder_delta_to_position_counts(int32_t raw_delta)
{
    return (int32_t)((int64_t)raw_delta * ZDT_X_ENCODER_PER_REV / 65536);
}

static uint16_t zdt_x_select_nearest_parallel_raw(uint16_t saved_raw,
                                                 uint16_t current_raw,
                                                 int32_t *selected_delta_raw,
                                                 bool *selected_180)
{
    const uint16_t raw_0 = saved_raw;
    const uint16_t raw_180 = (uint16_t)(saved_raw + 32768U);
    const int32_t delta_0 =
        zdt_x_signed_linear_encoder_delta(raw_0, current_raw);
    const int32_t delta_180 =
        zdt_x_signed_linear_encoder_delta(raw_180, current_raw);
    const bool use_180 = abs(delta_180) < abs(delta_0);

    if (selected_delta_raw != NULL) {
        *selected_delta_raw = use_180 ? delta_180 : delta_0;
    }
    if (selected_180 != NULL) {
        *selected_180 = use_180;
    }
    return use_180 ? raw_180 : raw_0;
}

static int zdt_x_verify_arm_software_home(uint8_t node_id, uint16_t target_raw)
{
    uint8_t motor_status = 0;
    uint16_t raw = 0;
    uint16_t confirm_raw = 0;
    if (zdt_x_read_status_flag(node_id, &motor_status) != 0 ||
        zdt_x_read_linear_encoder(node_id, &raw) != 0) {
        return -1;
    }

    vTaskDelay(pdMS_TO_TICKS(ZDT_X_ARM_HOME_POLL_MS));
    if (zdt_x_read_status_flag(node_id, &motor_status) != 0 ||
        zdt_x_read_linear_encoder(node_id, &confirm_raw) != 0 ||
        (motor_status & 0x02) == 0 ||
        zdt_x_linear_encoder_error(confirm_raw, target_raw) >
            ZDT_X_ARM_HOME_VERIFY_TOLERANCE_RAW ||
        zdt_x_linear_encoder_error(confirm_raw, raw) >
            ZDT_X_ARM_HOME_VERIFY_STABLE_RAW) {
        ESP_LOGE(TAG,
                 "ZDT X arm node=%u software home verify failed: raw=%u "
                 "confirm=%u target=%u err=%d stable=%d status=0x%02X",
                 (unsigned)node_id, (unsigned)raw, (unsigned)confirm_raw,
                 (unsigned)target_raw,
                 zdt_x_linear_encoder_error(confirm_raw, target_raw),
                 zdt_x_linear_encoder_error(confirm_raw, raw),
                 motor_status);
        return -1;
    }

    ESP_LOGI(TAG,
             "ZDT X arm node=%u software parallel home verified raw=%u "
             "target=%u err=%d",
             (unsigned)node_id, (unsigned)confirm_raw,
             (unsigned)target_raw,
             zdt_x_linear_encoder_error(confirm_raw, target_raw));
    return 0;
}

static bool zdt_x_finger_has_reached_target(uint8_t node_id, int32_t position, int32_t tolerance)
{
    const int idx = node_id - 1;
    return !zdt_x_is_finger_node(node_id) || !g_zdt_x_finger_active[idx] ?
        abs(g_zdt_x_target_pos[idx] - position) <= tolerance :
        abs(g_zdt_x_finger_target_pos[idx] - position) <= tolerance;
}

static int zdt_x_finish_finger_target(uint8_t node_id, int32_t position, int32_t *final_pos)
{
    const int idx = node_id - 1;
    /* CD stops itself at the requested position. No software FE stop is needed. */
    g_zdt_x_finger_active[idx] = false;
    g_zdt_x_finger_contact[idx] = false;
    if (final_pos != NULL) {
        *final_pos = position;
    }
    return 0;
}

static int zdt_x_finish_finger_release(uint8_t node_id, int32_t position,
                                       int32_t *final_pos)
{
    const int idx = node_id - 1;
    int32_t measured_pos = position;
    if (zdt_x_stop_now(node_id) != 0) {
        return -1;
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    if (zdt_x_read_position_retry(node_id, &measured_pos, 3) != 0) {
        return -1;
    }

    g_zdt_x_finger_active[idx] = false;
    g_zdt_x_finger_contact[idx] = false;
    g_zdt_x_finger_release_accept_count[idx]++;
    g_zdt_x_finger_target_pos[idx] = measured_pos;
    g_zdt_x_target_pos[idx] = measured_pos;
    g_zdt_x_target_valid[idx] = true;
    g_angles[idx] = measured_pos;
    if (node_id == RIGHT_FINGER_NODE_ID) {
        mc.finger_offset[RIGHT] = measured_pos - mc.finger_zero[RIGHT];
    } else {
        mc.finger_offset[LEFT] = measured_pos - mc.finger_zero[LEFT];
    }
    if (final_pos != NULL) {
        *final_pos = measured_pos;
    }
    ESP_LOGW(TAG,
             "ZDT X release clearance accepted node=%u; FE stopped at pos=%ld",
             (unsigned)node_id, (long)measured_pos);
    return 0;
}

static int zdt_x_finish_finger_contact(uint8_t node_id, int32_t position, int32_t *final_pos)
{
    const int idx = node_id - 1;
    g_zdt_x_finger_contact[idx] = true;
    /* Planning must continue from the physical contact point even though the
     * active CD command deliberately keeps aiming farther into the cube. */
    g_zdt_x_target_pos[idx] = position;
    g_zdt_x_target_valid[idx] = true;
    /* CD already limits the winding current. A finger contacting the cube or
     * a mechanical limit is a completed action, not a protection fault. Keep
     * the target active so the firmware can continue/hold at the configured
     * current limit; a later command replaces it. */
    if (final_pos != NULL) {
        *final_pos = position;
    }
    ESP_LOGW(TAG,
             "ZDT X CD limited contact accepted node=%u pos=%ld direction=%s; no FE stop, continue action",
             (unsigned)node_id, (long)position,
             g_zdt_x_finger_forward[idx] ? "release" : "clamp");
    return 0;
}

static int zdt_x_stop_clearance_release(uint8_t finger_mask, int32_t final_pos[4])
{
    uint8_t node_id = 0;
    if (finger_mask == ZDT_X_WAIT_F2) {
        node_id = RIGHT_FINGER_NODE_ID;
    } else if (finger_mask == ZDT_X_WAIT_F4) {
        node_id = LEFT_FINGER_NODE_ID;
    } else {
        ESP_LOGE(TAG, "clearance release received invalid finger mask=0x%02X",
                 (unsigned)finger_mask);
        return -1;
    }

    const int idx = node_id - 1;
    if (!g_zdt_x_finger_active[idx]) {
        return 0;
    }
    if (!g_zdt_x_finger_forward[idx]) {
        ESP_LOGE(TAG,
                 "clearance release node=%u is holding a clamp command; refusing FE stop",
                 (unsigned)node_id);
        return -1;
    }

    if (zdt_x_stop_now(node_id) != 0) {
        return -1;
    }
    vTaskDelay(pdMS_TO_TICKS(20));

    int32_t position = 0;
    if (zdt_x_read_position_retry(node_id, &position, 3) != 0) {
        return -1;
    }
    g_zdt_x_finger_active[idx] = false;
    g_zdt_x_finger_contact[idx] = false;
    g_zdt_x_target_pos[idx] = position;
    g_zdt_x_target_valid[idx] = true;
    g_angles[idx] = position;
    final_pos[idx] = position;
    if (node_id == RIGHT_FINGER_NODE_ID) {
        mc.finger_offset[RIGHT] = position - mc.finger_zero[RIGHT];
    } else {
        mc.finger_offset[LEFT] = position - mc.finger_zero[LEFT];
    }
    ESP_LOGW(TAG,
             "[motion] clearance release node=%u reached open limit; "
             "FE stopped and refreshed pos=%ld",
             (unsigned)node_id, (long)position);
    return 0;
}

static bool zdt_x_finger_is_holding_clamp(uint8_t node_id)
{
    if (!zdt_x_is_finger_node(node_id)) {
        return false;
    }
    const int idx = node_id - 1;
    return g_zdt_x_finger_active[idx] &&
           g_zdt_x_finger_contact[idx] &&
           !g_zdt_x_finger_forward[idx];
}

static bool zdt_x_finger_has_accepted_contact(uint8_t node_id)
{
    if (!zdt_x_is_finger_node(node_id)) {
        return false;
    }
    const int idx = node_id - 1;
    return g_zdt_x_finger_active[idx] &&
           g_zdt_x_finger_contact[idx];
}

static int zdt_x_gripper_sync_start_checked(void)
{
    /* Broadcast acknowledgements are not deterministic on a shared RS485 bus.
     * With Response=Receive, validate the per-node CD ACKs before this
     * trigger, then verify movement using sequential position readback. */
    return zdt_x_sync_start();
}

static int zdt_x_load_target_move_with_full_profile(uint8_t node_id, int32_t target_pos,
                                                    int32_t speed, int32_t accel,
                                                    int32_t decel)
{
    const int node_index = node_id - 1;
    if (node_index < 0 || node_index >= 4) {
        ESP_LOGE(TAG, "ZDT X target move received invalid node id=%u", (unsigned)node_id);
        return -1;
    }
    if (!zdt_x_autonomous_motion_enabled() && !g_zdt_x_firmware_checked[node_index]) {
        if (zdt_x_verify_node_firmware(node_id) != 0) {
            return -1;
        }
        g_zdt_x_firmware_checked[node_index] = true;
    }
    int32_t current_pos = 0;
    if (zdt_x_autonomous_motion_enabled()) {
        current_pos = zdt_x_expected_position(node_id);
    } else if (zdt_x_read_position_retry(node_id, &current_pos, 5) != 0) {
        ESP_LOGE(TAG, "ZDT X node %d target move failed: current position unreadable", node_id);
        return -1;
    }

    int32_t delta = target_pos - current_pos;
    if (abs(delta) <= 2) {
        if (zdt_x_is_finger_node(node_id)) {
            g_zdt_x_finger_active[node_id - 1] = false;
            g_zdt_x_finger_contact[node_id - 1] = false;
        }
        g_zdt_x_target_pos[node_id - 1] = target_pos;
        g_zdt_x_target_valid[node_id - 1] = true;
        return 0;
    }

    for (int attempt = 1; attempt <= 3; attempt++) {
        int command_result = -1;
        command_result = zdt_x_send_cd_with_profile(node_id, delta, true,
                                                    speed, accel, decel);
        if (command_result == 0 && zdt_x_is_finger_node(node_id)) {
            const int idx = node_id - 1;
            g_zdt_x_finger_target_pos[idx] = target_pos;
            g_zdt_x_finger_forward[idx] = delta > 0;
            g_zdt_x_finger_active[idx] = true;
            g_zdt_x_finger_contact[idx] = false;
        }
        if (command_result == 0) {
            g_zdt_x_target_pos[node_id - 1] = target_pos;
            g_zdt_x_target_valid[node_id - 1] = true;
            return 0;
        }
        ESP_LOGW(TAG,
                 "ZDT X node %d target move retry %d/3 failed: current=%ld target=%ld delta=%ld",
                 node_id, attempt, (long)current_pos, (long)target_pos, (long)delta);
        uart_flush(RS485_UART_PORT);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    ESP_LOGE(TAG, "ZDT X node %d target move failed after retries: current=%ld target=%ld delta=%ld",
             node_id, (long)current_pos, (long)target_pos, (long)delta);
    return -1;
}

static int zdt_x_load_target_move_with_profile(uint8_t node_id, int32_t target_pos,
                                               int32_t speed, int32_t accel)
{
    return zdt_x_load_target_move_with_full_profile(
        node_id, target_pos, speed, accel, zdt_x_axis_cd_decel(node_id));
}

static int zdt_x_load_target_move(uint8_t node_id, int32_t target_pos)
{
    return zdt_x_load_target_move_with_profile(node_id, target_pos,
                                               zdt_x_effective_safe_speed(),
                                               zdt_x_effective_safe_accel());
}

static int zdt_x_verify_gripper_sync_axes_started(const int32_t start_pos[4],
                                                  const int32_t target_pos[4],
                                                  uint8_t axis_mask,
                                                  int32_t speed,
                                                  int32_t accel)
{
    int32_t observed_pos[4] = {0};
    uint8_t retry_mask = 0;

    vTaskDelay(pdMS_TO_TICKS(ZDT_X_GRIPPER_SYNC_START_VERIFY_DELAY_MS));
    for (int node_id = 1; node_id <= 4; node_id++) {
        const int idx = node_id - 1;
        if ((axis_mask & (1u << idx)) == 0) {
            continue;
        }
        if (zdt_x_read_position_retry((uint8_t)node_id, &observed_pos[idx], 3) != 0) {
            return -1;
        }

        const int32_t target_error = abs(target_pos[idx] - observed_pos[idx]);
        const int32_t moved = abs(observed_pos[idx] - start_pos[idx]);
        if (target_error <= zdt_x_near_target_error_for_node(node_id) ||
            moved >= ZDT_X_GRIPPER_SYNC_START_MIN_MOTION_COUNTS) {
            continue;
        }

        retry_mask |= (uint8_t)(1u << idx);
    }

    if (retry_mask == 0) {
        return 0;
    }

    ESP_LOGW(TAG,
             "ZDT X synchronized start missed axes mask=0x%02X; retry missed axes once",
             retry_mask);
    int32_t retry_start[4] = {0};
    memcpy(retry_start, observed_pos, sizeof(retry_start));
    for (int node_id = 1; node_id <= 4; node_id++) {
        const int idx = node_id - 1;
        if ((retry_mask & (1u << idx)) == 0) {
            continue;
        }
        if (zdt_x_load_target_move_with_profile((uint8_t)node_id, target_pos[idx],
                                                speed, accel) != 0 ||
            zdt_x_sync_start() != 0) {
            return -1;
        }
        g_zdt_x_target_pos[idx] = target_pos[idx];
        g_zdt_x_target_valid[idx] = true;
    }

    vTaskDelay(pdMS_TO_TICKS(ZDT_X_GRIPPER_SYNC_START_VERIFY_DELAY_MS));
    for (int node_id = 1; node_id <= 4; node_id++) {
        const int idx = node_id - 1;
        if ((retry_mask & (1u << idx)) == 0) {
            continue;
        }
        int32_t pos = 0;
        if (zdt_x_read_position_retry((uint8_t)node_id, &pos, 3) != 0) {
            return -1;
        }
        const int32_t target_error = abs(target_pos[idx] - pos);
        const int32_t moved = abs(pos - retry_start[idx]);
        if (target_error > zdt_x_near_target_error_for_node(node_id) &&
            moved < ZDT_X_GRIPPER_SYNC_START_MIN_MOTION_COUNTS) {
            if (zdt_x_is_finger_node((uint8_t)node_id)) {
                uint16_t diagnostic_current_ma = 0;
                (void)zdt_x_read_phase_current((uint8_t)node_id, &diagnostic_current_ma);
                ESP_LOGW(TAG,
                         "ZDT X finger node %d did not move after acknowledged CD start; accept current-limited contact pos=%ld target=%ld current=%umA(diagnostic)",
                         node_id, (long)pos, (long)target_pos[idx],
                         (unsigned)diagnostic_current_ma);
                if (zdt_x_finish_finger_contact((uint8_t)node_id, pos, NULL) != 0) {
                    return -1;
                }
                continue;
            }
            ESP_LOGE(TAG,
                     "ZDT X node %d still did not start after retry: start=%ld pos=%ld target=%ld",
                     node_id, (long)retry_start[idx], (long)pos,
                     (long)target_pos[idx]);
            return -1;
        }
    }
    return 0;
}

static int32_t zdt_x_scaled_profile_value(int32_t base_value, int32_t delta,
                                           int32_t reference_delta, int32_t max_value)
{
    if (delta <= 2 || reference_delta <= 0) {
        return max(1, base_value);
    }
    int64_t scaled = (int64_t)base_value * delta / reference_delta;
    return (int32_t)min(max_value, max(1, (int)scaled));
}

typedef struct {
    int32_t reference_delta;
    int32_t reference_speed;
    int32_t reference_accel;
    int32_t reference_decel;
} zdt_x_sync_profile_t;

static int32_t zdt_x_axis_limit_in_reference_units(int32_t axis_limit,
                                                   int32_t axis_delta,
                                                   int32_t reference_delta)
{
    if (axis_delta <= 0 || reference_delta <= 0) {
        return 1;
    }
    const int64_t reference_limit =
        (int64_t)max(1, (int)axis_limit) * reference_delta / axis_delta;
    if (reference_limit < 1) {
        return 1;
    }
    if (reference_limit > 65535) {
        return 65535;
    }
    return (int32_t)reference_limit;
}

static int zdt_x_build_synchronized_profile(const int32_t delta[4],
                                            uint8_t effective_load_mask,
                                            int32_t requested_speed,
                                            int32_t requested_accel,
                                            zdt_x_sync_profile_t *profile)
{
    if (delta == NULL || profile == NULL || effective_load_mask == 0) {
        return -1;
    }

    int32_t reference_delta = 0;
    for (int idx = 0; idx < 4; idx++) {
        if ((effective_load_mask & (1u << idx)) != 0) {
            reference_delta = max(reference_delta, delta[idx]);
        }
    }
    if (reference_delta <= 2) {
        return -1;
    }

    int32_t reference_speed = min(65535, max(1, (int)requested_speed));
    int32_t reference_accel = min(65535, max(1, (int)requested_accel));
    int32_t reference_decel = 65535;
    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        const int idx = node_id - 1;
        if ((effective_load_mask & (1u << idx)) == 0 || delta[idx] <= 2) {
            continue;
        }
        reference_speed = min(
            reference_speed,
            zdt_x_axis_limit_in_reference_units(
                zdt_x_axis_cd_speed(node_id), delta[idx], reference_delta));
        reference_accel = min(
            reference_accel,
            zdt_x_axis_limit_in_reference_units(
                zdt_x_axis_cd_accel(node_id), delta[idx], reference_delta));
        reference_decel = min(
            reference_decel,
            zdt_x_axis_limit_in_reference_units(
                zdt_x_axis_cd_decel(node_id), delta[idx], reference_delta));
    }

    profile->reference_delta = reference_delta;
    profile->reference_speed = max(1, (int)reference_speed);
    profile->reference_accel = max(1, (int)reference_accel);
    profile->reference_decel = max(1, (int)reference_decel);
    return 0;
}

static int zdt_x_load_synchronized_targets(const int32_t target_pos[4], uint8_t load_mask,
                                           int32_t base_speed, int32_t base_accel,
                                           const int32_t known_start_pos[4],
                                           int32_t start_pos_out[4],
                                           uint8_t *effective_load_mask_out)
{
    int32_t start_pos[4] = {0};
    if (known_start_pos != NULL) {
        memcpy(start_pos, known_start_pos, sizeof(start_pos));
    } else if (zdt_x_autonomous_motion_enabled()) {
        for (uint8_t node_id = 1; node_id <= 4; node_id++) {
            start_pos[node_id - 1] = zdt_x_expected_position(node_id);
        }
    } else if (motion_read_positions(start_pos) != 0) {
        return -1;
    }
    if (start_pos_out != NULL) {
        memcpy(start_pos_out, start_pos, sizeof(start_pos));
    }

    int32_t delta[4] = {0};
    uint8_t effective_load_mask = load_mask;
    int32_t reference_delta = 0;
    for (int i = 0; i < 4; i++) {
        if ((load_mask & (1u << i)) == 0) {
            continue;
        }
        delta[i] = abs(target_pos[i] - start_pos[i]);
        const uint8_t node_id = (uint8_t)(i + 1);
        if (delta[i] <= 2 ||
            (zdt_x_is_arm_node(node_id) && delta[i] <= mcfg.arm_settle_pos_error)) {
            effective_load_mask &= (uint8_t)~(1u << i);
            ESP_LOGI(TAG,
                     "ZDT X sync skip node=%u delta=%ld within settle threshold",
                     (unsigned)node_id, (long)delta[i]);
            continue;
        }
        reference_delta = max(reference_delta, delta[i]);
    }
    if (effective_load_mask_out != NULL) {
        *effective_load_mask_out = effective_load_mask;
    }
    if (effective_load_mask == 0) {
        return 0;
    }
    zdt_x_sync_profile_t sync_profile = {0};
    if (zdt_x_build_synchronized_profile(delta, effective_load_mask,
                                         base_speed, base_accel,
                                         &sync_profile) != 0) {
        ESP_LOGE(TAG, "ZDT X synchronized profile build failed mask=0x%02X",
                 (unsigned)effective_load_mask);
        return -1;
    }
    reference_delta = sync_profile.reference_delta;
    ESP_LOGI(TAG,
             "ZDT X sync profile ref_delta=%ld speed=%.1fRPM accel=%ldRPM/s "
             "decel=%ldRPM/s mask=0x%02X",
             (long)reference_delta,
             sync_profile.reference_speed / 10.0f,
             (long)sync_profile.reference_accel,
             (long)sync_profile.reference_decel,
             (unsigned)effective_load_mask);

    /* Every axis uses CD. Preload sequentially so each RS485 ACK is unambiguous. */
    static const uint8_t preload_order[] = {RIGHT_ARM_NODE_ID, RIGHT_FINGER_NODE_ID,
                                            LEFT_ARM_NODE_ID, LEFT_FINGER_NODE_ID};
    for (size_t order = 0; order < sizeof(preload_order); order++) {
        const int node_id = preload_order[order];
        int idx = node_id - 1;
        if ((effective_load_mask & (1u << idx)) == 0) {
            continue;
        }
        const int32_t axis_speed = zdt_x_scaled_profile_value(
            sync_profile.reference_speed, delta[idx], reference_delta,
            zdt_x_axis_cd_speed((uint8_t)node_id));
        const int32_t axis_accel = zdt_x_scaled_profile_value(
            sync_profile.reference_accel, delta[idx], reference_delta,
            zdt_x_axis_cd_accel((uint8_t)node_id));
        const int32_t axis_decel = zdt_x_scaled_profile_value(
            sync_profile.reference_decel, delta[idx], reference_delta,
            zdt_x_axis_cd_decel((uint8_t)node_id));
        ESP_LOGI(TAG,
                 "ZDT X sync axis node=%d delta=%ld speed=%.1fRPM "
                 "accel=%ldRPM/s decel=%ldRPM/s",
                 node_id, (long)delta[idx], axis_speed / 10.0f,
                 (long)axis_accel, (long)axis_decel);
        if (zdt_x_load_target_move_with_full_profile(
                (uint8_t)node_id, target_pos[idx],
                axis_speed, axis_accel, axis_decel) != 0) {
            return -1;
        }
    }
    return 0;
}

static int zdt_x_wait_autonomous_profile(const int32_t start_pos[4],
                                         const int32_t target_pos[4],
                                         uint8_t wait_mask,
                                         int32_t base_speed,
                                         int32_t base_accel)
{
    int32_t delta[4] = {0};
    for (int idx = 0; idx < 4; idx++) {
        if ((wait_mask & (1u << idx)) != 0) {
            delta[idx] = abs(target_pos[idx] - start_pos[idx]);
        }
    }
    zdt_x_sync_profile_t sync_profile = {0};
    if (zdt_x_build_synchronized_profile(delta, wait_mask,
                                         base_speed, base_accel,
                                         &sync_profile) != 0) {
        ESP_LOGE(TAG,
                 "[motion] autonomous synchronized profile build failed mask=0x%02X",
                 (unsigned)wait_mask);
        return -1;
    }
    const int32_t reference_delta = sync_profile.reference_delta;

    float longest_seconds = 0.0f;
    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        const int idx = node_id - 1;
        if ((wait_mask & (1u << idx)) == 0) {
            continue;
        }
        const int32_t axis_delta = delta[idx];
        if (axis_delta <= 2) {
            continue;
        }

        const int32_t speed_raw = zdt_x_scaled_profile_value(
            sync_profile.reference_speed, axis_delta, reference_delta,
            zdt_x_axis_cd_speed(node_id));
        const int32_t accel_raw = zdt_x_scaled_profile_value(
            sync_profile.reference_accel, axis_delta, reference_delta,
            zdt_x_axis_cd_accel(node_id));
        const int32_t decel_raw = zdt_x_scaled_profile_value(
            sync_profile.reference_decel, axis_delta, reference_delta,
            zdt_x_axis_cd_decel(node_id));

        const float distance_rev = (float)axis_delta / (float)ZDT_X_ENCODER_PER_REV;
        const float speed_rev_s = speed_raw / 600.0f;
        const float accel_rev_s2 = accel_raw / 60.0f;
        const float decel_rev_s2 = decel_raw / 60.0f;
        if (distance_rev <= 0.0f || speed_rev_s <= 0.0f ||
            accel_rev_s2 <= 0.0f || decel_rev_s2 <= 0.0f) {
            continue;
        }

        const float ramp_distance = 0.5f * speed_rev_s * speed_rev_s / accel_rev_s2 +
                                    0.5f * speed_rev_s * speed_rev_s / decel_rev_s2;
        float duration = 0.0f;
        if (distance_rev >= ramp_distance) {
            duration = speed_rev_s / accel_rev_s2 +
                       (distance_rev - ramp_distance) / speed_rev_s +
                       speed_rev_s / decel_rev_s2;
        } else {
            const float peak_speed = sqrtf(2.0f * distance_rev /
                                           (1.0f / accel_rev_s2 + 1.0f / decel_rev_s2));
            duration = peak_speed / accel_rev_s2 + peak_speed / decel_rev_s2;
        }
        longest_seconds = max(longest_seconds, duration);
    }

    const int32_t full_profile_ms = max(1, (int32_t)lroundf(longest_seconds * 1000.0f));
    const int32_t schedule_percent = mcfg.zdt_x_autonomous_action_overlap_percent;
    int32_t wait_ms = max(1, (full_profile_ms * schedule_percent + 99) / 100);

    /* At or above the predicted duration, preserve a small settle margin.
     * Values above 100 intentionally compensate for real load and friction. */
    if (schedule_percent >= 100) {
        wait_ms += mcfg.zdt_x_autonomous_settle_margin_ms;
    }
    ESP_LOGI(TAG,
             "[motion] autonomous wait=%ldms schedule=%ld%% full=%ldms feedback=off mask=0x%02X",
             (long)wait_ms, (long)schedule_percent, (long)full_profile_ms,
             (unsigned)wait_mask);
    vTaskDelay(pdMS_TO_TICKS(wait_ms));
    return 0;
}

static int zdt_x_hold_current_position(uint8_t node_id, int32_t *held_pos)
{
    int32_t current_pos = 0;
    if (zdt_x_read_position_retry(node_id, &current_pos, 5) != 0) {
        ESP_LOGE(TAG, "ZDT X node %d hold failed: position unreadable", node_id);
        return -1;
    }
    /* A finger whose CD target is blocked by the cube keeps its configured
     * current limit; stopping it here would release the cube before the next
     * arm segment. */
    const int idx = node_id - 1;
    const bool keep_clamp_load = zdt_x_finger_is_holding_clamp(node_id);
    if (keep_clamp_load) {
        ESP_LOGI(TAG, "ZDT X node %u keeps active current-limited CD clamp at pos=%ld",
                 (unsigned)node_id, (long)current_pos);
        g_angles[idx] = current_pos;
        if (held_pos != NULL) {
            *held_pos = current_pos;
        }
        return 0;
    }

    /* X firmware has no zero-distance position preload. FE stops the active
     * CD command immediately and preserves the sampled pose as
     * the software reference for the next commanded segment. */
    if (zdt_x_stop_now(node_id) != 0) {
        ESP_LOGE(TAG, "ZDT X node %d hold failed: FE stop rejected", node_id);
        return -1;
    }
    if (zdt_x_is_finger_node(node_id)) {
        g_zdt_x_finger_active[idx] = false;
    }
    g_angles[idx] = current_pos;
    if (held_pos != NULL) {
        *held_pos = current_pos;
    }
    return 0;
}

static int zdt_x_relieve_stall_load(const int32_t target_pos[4], int32_t relieved_pos[4])
{
    int32_t current_pos[4] = {0};
    int32_t relief_target[4] = {0};
    bool preserve_clamp_load[4] = {false, false, false, false};
    bool ok = true;

    for (int node_id = 1; node_id <= 4; node_id++) {
        int idx = node_id - 1;
        if (zdt_x_read_position_retry((uint8_t)node_id, &current_pos[idx], 5) != 0) {
            ok = false;
            relief_target[idx] = 0;
            continue;
        }

        /* A finger already holding the cube under CD current limit is not a
         * stalled axis to back off. Replacing its target here would command
         * the opening direction and release the cube while recovering a
         * different axis. */
        if (zdt_x_finger_is_holding_clamp((uint8_t)node_id)) {
            preserve_clamp_load[idx] = true;
            relief_target[idx] = current_pos[idx];
            ESP_LOGW(TAG,
                     "[motion] ZDT X stall relief preserves node=%d active CD clamp at pos=%ld",
                     node_id, (long)current_pos[idx]);
            continue;
        }

        int32_t error = target_pos[idx] - current_pos[idx];
        if (abs(error) > mcfg.arm_near_target_error) {
            int32_t away = (error > 0) ? -ZDT_X_STALL_RELIEF_COUNTS : ZDT_X_STALL_RELIEF_COUNTS;
            relief_target[idx] = current_pos[idx] + away;
        } else {
            relief_target[idx] = current_pos[idx];
        }
    }

    for (int node_id = 1; node_id <= 4; node_id++) {
        int idx = node_id - 1;
        if (preserve_clamp_load[idx]) {
            continue;
        }
        if (zdt_x_set_enable_retry((uint8_t)node_id, true, 3) != 0 ||
            zdt_x_load_target_move((uint8_t)node_id, relief_target[idx]) != 0) {
            ok = false;
        }
    }

    if (zdt_x_sync_start() == 0) {
        vTaskDelay(pdMS_TO_TICKS(ZDT_X_STALL_RELIEF_WAIT_MS));
    } else {
        ok = false;
    }

    for (int node_id = 1; node_id <= 4; node_id++) {
        int idx = node_id - 1;
        if (zdt_x_hold_current_position((uint8_t)node_id, &relieved_pos[idx]) != 0) {
            relieved_pos[idx] = current_pos[idx];
            ok = false;
        }
    }

    ESP_LOGW(TAG,
             "[motion] ZDT X stall relief target=(a1=%ld,f2=%ld,a3=%ld,f4=%ld) relieved=(a1=%ld,f2=%ld,a3=%ld,f4=%ld)",
             (long)relief_target[0], (long)relief_target[1],
             (long)relief_target[2], (long)relief_target[3],
             (long)relieved_pos[0], (long)relieved_pos[1],
             (long)relieved_pos[2], (long)relieved_pos[3]);

    if (ok) {
        mc.finger_offset[RIGHT] = relieved_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT];
        mc.arm_offset[RIGHT]    = relieved_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
        mc.finger_offset[LEFT]  = relieved_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT];
        mc.arm_offset[LEFT]     = relieved_pos[LEFT_ARM_3] - mc.arm_zero[LEFT];
    }
    return ok ? 0 : -1;
}

int zdt_x_test_id_scan(void)
{
    ESP_LOGW(TAG, "========== ZDT_X STEP 01 ID SCAN START ==========");
    ESP_LOGW(TAG, "Expected wiring: RS485 A/B connected, common GND recommended, node ids=1,2,3,4.");
    ESP_LOGW(TAG, "This step only reads status and position. Motors are not enabled.");

    int online = 0;
    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        uint8_t status = 0;
        int32_t position = 0;
        if (zdt_x_read_status_flag(node_id, &status) == 0 &&
            zdt_x_read_position(node_id, &position) == 0) {
            online++;
            g_angles[node_id - 1] = position;
            ESP_LOGI(TAG, "ZDT X node %d online: status=0x%02X pos=%ld",
                     node_id, status, (long)position);
        } else {
            ESP_LOGW(TAG, "ZDT X node %d offline or unreadable.", node_id);
        }
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    ESP_LOGW(TAG, "ZDT X step 01 scan result: %d/4 nodes online.", online);
    if (online == 4) {
        ESP_LOGW(TAG, "========== ZDT_X STEP 01 ID SCAN PASS ==========");
        return 0;
    }
    ESP_LOGE(TAG, "========== ZDT_X STEP 01 ID SCAN FAIL ==========");
    return -1;
}

int zdt_x_test_comm_health(void)
{
    ESP_LOGW(TAG, "========== ZDT_X STEP 02 COMM HEALTH START ==========");
    ESP_LOGW(TAG, "This step reads status and position for nodes 1..4 for 100 rounds.");

    const int rounds = 100;
    for (int round = 0; round < rounds; round++) {
        for (uint8_t node_id = 1; node_id <= 4; node_id++) {
            uint8_t status = 0;
            int32_t position = 0;
            if (zdt_x_read_status_flag(node_id, &status) != 0 ||
                zdt_x_read_position(node_id, &position) != 0) {
                ESP_LOGE(TAG, "ZDT X comm health failed: round=%d node=%d", round, node_id);
                ESP_LOGE(TAG, "========== ZDT_X STEP 02 COMM HEALTH FAIL ==========");
                return -1;
            }
            g_angles[node_id - 1] = position;
            if (round == 0 || round == rounds - 1 || round % 10 == 0) {
                ESP_LOGI(TAG, "ZDT X health round=%d node=%d status=0x%02X pos=%ld",
                         round, node_id, status, (long)position);
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }

    ESP_LOGW(TAG, "========== ZDT_X STEP 02 COMM HEALTH PASS ==========");
    return 0;
}

int zdt_x_test_enable_disable(void)
{
    ESP_LOGW(TAG, "========== ZDT_X STEP 03 ENABLE DISABLE START ==========");
    ESP_LOGW(TAG, "This step enables and disables nodes 1..4. No movement command is sent.");

    if (zdt_x_test_comm_health() != 0) {
        ESP_LOGE(TAG, "ZDT X enable test stopped because communication health failed.");
        return -1;
    }

    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        if (zdt_x_set_enable_retry(node_id, true, 3) != 0) {
            ESP_LOGE(TAG, "========== ZDT_X STEP 03 ENABLE DISABLE FAIL ==========");
            return -1;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    vTaskDelay(pdMS_TO_TICKS(500));
    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        if (zdt_x_set_enable_retry(node_id, false, 3) != 0) {
            ESP_LOGE(TAG, "========== ZDT_X STEP 03 ENABLE DISABLE FAIL ==========");
            return -1;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    ESP_LOGW(TAG, "========== ZDT_X STEP 03 ENABLE DISABLE PASS ==========");
    return 0;
}

void zdt_x_test_disable_all(void)
{
    for (uint8_t node_id = 1; node_id <= 4; node_id++) {
        zdt_x_set_enable_retry(node_id, false, 3);
        vTaskDelay(pdMS_TO_TICKS(150));
    }
}

static int zdt_x_wait_node3_trapezoid_target(int32_t target_pos, int32_t *final_pos)
{
    const uint8_t node_id = LEFT_ARM_NODE_ID;
    const int64_t started_us = esp_timer_get_time();
    int64_t previous_us = started_us;
    int32_t previous_pos = 0;
    if (zdt_x_read_position_retry(node_id, &previous_pos, 3) != 0) {
        return -1;
    }

    while ((esp_timer_get_time() - started_us) / 1000 < ZDT_X_NODE3_TRAPEZOID_TIMEOUT_MS) {
        if (gripper_stop_requested()) {
            ESP_LOGW(TAG, "ZDT X node 3 CD test interrupted by gstop");
            return -1;
        }
        vTaskDelay(pdMS_TO_TICKS(ZDT_X_NODE3_TRAPEZOID_SAMPLE_MS));

        int32_t position = 0;
        uint8_t status = 0;
        if (zdt_x_read_status_flag(node_id, &status) != 0 ||
            zdt_x_read_position_retry(node_id, &position, 3) != 0) {
            ESP_LOGE(TAG, "ZDT X node 3 CD test readback failed");
            return -1;
        }

        const int64_t now_us = esp_timer_get_time();
        const int64_t interval_us = now_us - previous_us;
        const float estimated_rpm = interval_us > 0
            ? ((float)(position - previous_pos) * 60.0f * 1000000.0f /
               ((float)ZDT_X_ENCODER_PER_REV * (float)interval_us))
            : 0.0f;
        const int32_t error = target_pos - position;
        ESP_LOGI(TAG,
                 "ZDT X node 3 CD trace: elapsed=%ldms pos=%ld target=%ld err=%ld speed=%.2fRPM status=0x%02X",
                 (long)((now_us - started_us) / 1000), (long)position, (long)target_pos,
                 (long)error, estimated_rpm, status);

        if (abs(error) <= ZDT_X_DEFAULT_SETTLE_POS_ERROR) {
            if (final_pos != NULL) {
                *final_pos = position;
            }
            return 0;
        }

        previous_us = now_us;
        previous_pos = position;
    }

    ESP_LOGE(TAG, "ZDT X node 3 CD test timeout waiting for target=%ld", (long)target_pos);
    return -1;
}

int zdt_x_test_node3_trapezoid(void)
{
    const uint8_t node_id = LEFT_ARM_NODE_ID;
    int32_t start_pos = 0;
    int32_t forward_pos = 0;
    int result = -1;

    ESP_LOGW(TAG, "========== ZDT X NODE 3 CD TRAPEZOID TEST START ==========");
    ESP_LOGW(TAG,
             "Node 3 only. CD profile: accel=%ldRPM/s decel=%ldRPM/s max_speed=%.1fRPM current=%ldmA.",
             (long)mcfg.zdt_x_arm_cd_accel_rpm_per_s,
             (long)mcfg.zdt_x_arm_cd_decel_rpm_per_s,
             mcfg.zdt_x_arm_cd_max_speed_deci_rpm / 10.0f,
             (long)mcfg.zdt_x_arm_cd_current_limit_ma);
    ESP_LOGW(TAG,
             "Motion: +360deg, hold 400ms, then return to the recorded start position. Other nodes are untouched.");
    gripper_clear_stop_request();

    if (zdt_x_verify_node_firmware(node_id) != 0 ||
        zdt_x_set_enable_retry(node_id, true, 3) != 0 ||
        zdt_x_read_position_retry(node_id, &start_pos, 5) != 0) {
        ESP_LOGE(TAG, "ZDT X node 3 CD test preflight failed");
        goto cleanup;
    }

    const int32_t forward_target = start_pos + ZDT_X_NODE3_TRAPEZOID_TEST_COUNTS;
    ESP_LOGW(TAG, "ZDT X node 3 CD forward: start=%ld target=%ld delta=+360.0deg",
             (long)start_pos, (long)forward_target);
    if (zdt_x_send_cd(node_id, ZDT_X_NODE3_TRAPEZOID_TEST_COUNTS, false) != 0 ||
        zdt_x_wait_node3_trapezoid_target(forward_target, &forward_pos) != 0) {
        ESP_LOGE(TAG, "ZDT X node 3 CD forward phase failed");
        goto cleanup;
    }

    ESP_LOGW(TAG, "ZDT X node 3 CD forward complete at pos=%ld; holding 400ms.",
             (long)forward_pos);
    vTaskDelay(pdMS_TO_TICKS(400));

    const int32_t return_delta = start_pos - forward_pos;
    ESP_LOGW(TAG, "ZDT X node 3 CD return: current=%ld target=%ld delta=%ld (%.1fdeg)",
             (long)forward_pos, (long)start_pos, (long)return_delta,
             return_delta * 360.0f / ZDT_X_ENCODER_PER_REV);
    if (zdt_x_send_cd(node_id, return_delta, false) != 0 ||
        zdt_x_wait_node3_trapezoid_target(start_pos, NULL) != 0) {
        ESP_LOGE(TAG, "ZDT X node 3 CD return phase failed");
        goto cleanup;
    }

    result = 0;
    ESP_LOGW(TAG, "========== ZDT X NODE 3 CD TRAPEZOID TEST PASS ==========");

cleanup:
    if (result != 0) {
        ESP_LOGE(TAG, "========== ZDT X NODE 3 CD TRAPEZOID TEST FAIL ==========");
        zdt_x_stop_now(node_id);
    }
    if (zdt_x_set_enable_retry(node_id, false, 3) != 0) {
        ESP_LOGE(TAG, "ZDT X node 3 CD test failed to disable motor");
        result = -1;
    }
    return result;
}

int zdt_x_test_finger_spin(int node_id, bool physical_cw)
{
    if (node_id != RIGHT_FINGER_NODE_ID && node_id != LEFT_FINGER_NODE_ID) {
        ESP_LOGE(TAG, "ZDT X finger spin only supports node 2 or 4");
        return -1;
    }

    const uint8_t finger_node_id = (uint8_t)node_id;
    const uint8_t arm_node_id = node_id == RIGHT_FINGER_NODE_ID ?
        RIGHT_ARM_NODE_ID : LEFT_ARM_NODE_ID;
    // The installed finger motors run opposite to the protocol direction label.
    const bool protocol_cw = !physical_cw;

    atomic_store(&g_zdt_x_spin_active, true);
    gripper_clear_stop_request();
    if (zdt_x_set_enable_retry(arm_node_id, true, 3) != 0 ||
        zdt_x_set_enable_retry(finger_node_id, true, 3) != 0) {
        atomic_store(&g_zdt_x_spin_active, false);
        return -1;
    }

    int32_t arm_hold_pos = 0;
    if (zdt_x_hold_current_position(arm_node_id, &arm_hold_pos) != 0) {
        ESP_LOGE(TAG, "ZDT X finger spin cannot hold paired arm node=%u", arm_node_id);
        atomic_store(&g_zdt_x_spin_active, false);
        return -1;
    }

    ESP_LOGW(TAG, "========== ZDT_X MANUAL FINGER CD JOG START ==========");
    ESP_LOGW(TAG,
             "Finger CD jog node=%d physical=%s protocol=%s paired_arm=%u hold=%ld counts=%d speed=%.1fRPM accel=%ldRPM/s, send gstop to stop early.",
             node_id, physical_cw ? "CW" : "CCW", protocol_cw ? "CW" : "CCW",
             arm_node_id, (long)arm_hold_pos, ZDT_X_SPIN_JOG_COUNTS,
             mcfg.zdt_x_finger_cd_max_speed_deci_rpm / 10.0f,
             (long)mcfg.zdt_x_finger_cd_accel_rpm_per_s);

    int loop_count = 0;
    int weak_delta_count = 0;
    bool stopped_by_protection = false;
    bool stopped_by_request = false;
    bool frozen_at_current = false;
    int32_t frozen_pos = 0;
    int32_t frozen_arm_pos = arm_hold_pos;
    int32_t last_pos = 0;
    if (zdt_x_read_position_retry(finger_node_id, &last_pos, 5) != 0) {
        zdt_x_hold_current_position(arm_node_id, NULL);
        atomic_store(&g_zdt_x_spin_active, false);
        return -1;
    }
    const int32_t jog_delta = protocol_cw ? ZDT_X_SPIN_JOG_COUNTS : -ZDT_X_SPIN_JOG_COUNTS;
    if (zdt_x_send_cd(finger_node_id, jog_delta, false) != 0) {
        ESP_LOGE(TAG, "ZDT X finger CD jog node=%d start failed", node_id);
        zdt_x_hold_current_position(arm_node_id, NULL);
        atomic_store(&g_zdt_x_spin_active, false);
        return -1;
    }
    while (!gripper_stop_requested()) {
        loop_count++;
        vTaskDelay(pdMS_TO_TICKS(40));

        if (loop_count > 3000) {
            ESP_LOGE(TAG, "ZDT X finger CD jog node=%d timed out", node_id);
            zdt_x_hold_current_position(finger_node_id, NULL);
            zdt_x_hold_current_position(arm_node_id, NULL);
            atomic_store(&g_zdt_x_spin_active, false);
            return -1;
        }

        int32_t pos = 0;
        int32_t arm_pos = 0;
        if (zdt_x_read_position_retry(finger_node_id, &pos, 5) != 0 ||
            zdt_x_read_position_retry(arm_node_id, &arm_pos, 5) != 0) {
            ESP_LOGE(TAG, "ZDT X finger CD jog node=%d readback failed at loop=%d", node_id, loop_count);
            zdt_x_hold_current_position(finger_node_id, NULL);
            zdt_x_hold_current_position(arm_node_id, NULL);
            atomic_store(&g_zdt_x_spin_active, false);
            return -1;
        }
        g_angles[node_id - 1] = pos;
        g_angles[arm_node_id - 1] = arm_pos;

        int32_t delta = pos - last_pos;
        bool direction_ok = protocol_cw ? (delta > 0) : (delta < 0);
        int32_t abs_delta = abs(delta);
        if (!direction_ok || abs_delta < ZDT_X_SPIN_STOP_MIN_DELTA) {
            weak_delta_count++;
        } else {
            weak_delta_count = 0;
        }
        last_pos = pos;

        uint16_t current_ma = 0;
        bool have_current = zdt_x_read_phase_current(finger_node_id, &current_ma) == 0;
        int32_t arm_drift = abs(arm_pos - arm_hold_pos);

        if ((loop_count % 10) == 0 || weak_delta_count > 0) {
            ESP_LOGI(TAG,
                     "ZDT X finger CD jog node=%d loop=%d pos=%ld delta=%ld arm=%ld drift=%ld current=%umA(diagnostic) weak=%d/%d",
                     node_id, loop_count, (long)pos, (long)delta,
                     (long)arm_pos, (long)arm_drift,
                     have_current ? (unsigned)current_ma : 0U,
                     weak_delta_count, ZDT_X_SPIN_STOP_CONFIRM_COUNT);
        }

        if (arm_drift > ZDT_X_SPIN_ARM_DRIFT_LIMIT) {
            ESP_LOGE(TAG,
                     "ZDT X finger CD jog protection: paired arm moved node=%u start=%ld pos=%ld drift=%ld limit=%d",
                     arm_node_id, (long)arm_hold_pos, (long)arm_pos,
                     (long)arm_drift, ZDT_X_SPIN_ARM_DRIFT_LIMIT);
            gripper_request_stop();
            stopped_by_protection = true;
            break;
        }
        if (weak_delta_count >= ZDT_X_SPIN_STOP_CONFIRM_COUNT) {
            ESP_LOGW(TAG,
                     "ZDT X finger CD jog node=%d auto stop: delta dropped to %ld for %d loops, target reached or contact detected.",
                     node_id, (long)delta, weak_delta_count);
            gripper_request_stop();
            stopped_by_protection = true;
            break;
        }
    }

    if (gripper_stop_requested()) {
        stopped_by_request = true;
    }
    if (zdt_x_hold_current_position(finger_node_id, &frozen_pos) == 0) {
        frozen_at_current = true;
    } else {
        ESP_LOGE(TAG, "ZDT X finger CD jog node=%d failed to freeze at current position before exit", node_id);
    }
    if (zdt_x_hold_current_position(arm_node_id, &frozen_arm_pos) != 0) {
        ESP_LOGE(TAG, "ZDT X finger CD jog failed to freeze paired arm node=%u", arm_node_id);
    }
    atomic_store(&g_zdt_x_spin_active, false);
    if (stopped_by_protection) {
        ESP_LOGW(TAG,
                 "ZDT X finger CD jog node=%d stopped by protection, freeze_pos=%ld arm_node=%u arm_pos=%ld motors remain enabled.",
                 node_id, (long)frozen_pos, arm_node_id, (long)frozen_arm_pos);
    } else if (stopped_by_request) {
        ESP_LOGW(TAG,
                 "ZDT X finger CD jog node=%d stopped by gstop, freeze_pos=%ld arm_node=%u arm_pos=%ld motors remain enabled.",
                 node_id, (long)frozen_pos, arm_node_id, (long)frozen_arm_pos);
    } else {
        ESP_LOGW(TAG,
                 "ZDT X finger CD jog node=%d stopped normally, freeze_pos=%ld motor remains enabled.",
                 node_id, (long)frozen_pos);
    }
    if (!frozen_at_current) {
        ESP_LOGW(TAG, "ZDT X finger CD jog node=%d exited without confirmed freeze.", node_id);
    }
    ESP_LOGW(TAG, "========== ZDT_X MANUAL FINGER CD JOG STOP ==========");
    return 0;
}

bool zdt_x_test_spin_active(void)
{
    return atomic_load(&g_zdt_x_spin_active);
}
#endif

static int cmd_enable(int node_id)
{
    return zdt_x_set_enable_retry((uint8_t)node_id, true, 3);
}

static int cmd_disable(int node_id)
{
    return zdt_x_set_enable_retry((uint8_t)node_id, false, 3);
}

static int zdt_x_clear_target_state(int node_id)
{
    if (node_id < 1 || node_id > 4) {
        return -1;
    }
    if (zdt_x_is_finger_node((uint8_t)node_id) && g_zdt_x_finger_active[node_id - 1]) {
        if (zdt_x_stop_now((uint8_t)node_id) != 0) {
            return -1;
        }
        g_zdt_x_finger_active[node_id - 1] = false;
    }
    g_zdt_x_target_valid[node_id - 1] = false;
    return 0;
}

static int cmd_get_pos(int node_id, int32_t *pos)
{
    if (node_id < 1 || node_id > 4 || pos == NULL) {
        return -1;
    }
    if (zdt_x_read_position_retry((uint8_t)node_id, pos, 3) != 0) {
        return -1;
    }
    g_angles[node_id - 1] = *pos;
    return 0;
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
        case GRIPPER_FAIL_STOP_REQUESTED: return "stop_requested";
        default: return "none";
    }
}

static void gripper_reset_status(void)
{
    memset(&g_gripper_status, 0, sizeof(g_gripper_status));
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
    g_gripper_params.release_offset_f2 = mcfg.release_offset_f2;
    g_gripper_params.release_offset_f4 = mcfg.release_offset_f4;
    g_gripper_params.clamp_offset_f2 = mcfg.clamp_offset_f2;
    g_gripper_params.clamp_offset_f4 = mcfg.clamp_offset_f4;
    g_gripper_params.prepare_offset_f2 = mcfg.prepare_offset_f2;
    g_gripper_params.prepare_offset_f4 = mcfg.prepare_offset_f4;
    g_gripper_params.clamp_detect_error_mm = ZDT_X_CLAMP_DETECT_ERROR_MM;
    g_gripper_params.clamp_contact_max_mm = mcfg.clamp_contact_max_mm > 0 ?
        (float)mcfg.clamp_contact_max_mm : ZDT_X_CLAMP_CONTACT_MAX_ERROR_MM;
    /* Retain current values in diagnostics only. X firmware CD commands
     * already enforce the configured current limit. */
    g_gripper_params.settle_ms = 10;
    g_gripper_params.release_verify_window = 1.0f;
    g_gripper_params.clamp_verify_window = 1.0f;
    g_gripper_params.repeat_delay_ms = 120;
    g_gripper_params_ready = true;
}

static float gripper_enc_to_mm(int32_t value)
{
    return (float)value / FINGER_DIAGNOSTIC_COUNTS_PER_MM;
}

static float gripper_offset_to_width_mm(int32_t offset)
{
    return 52.0f + gripper_enc_to_mm(offset);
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

    const int32_t right_arm_offset = pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
    const int32_t left_arm_offset = pos[LEFT_ARM_3] - mc.arm_zero[LEFT];
    const int32_t measured_offset_f2 = finger_width_offset_from_motor(
        RIGHT, pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT], right_arm_offset);
    const int32_t measured_offset_f4 = finger_width_offset_from_motor(
        LEFT, pos[LEFT_FINGER_4] - mc.finger_zero[LEFT], left_arm_offset);
    const bool use_f2_as_master = abs(measured_offset_f2) >= abs(measured_offset_f4);
    const int32_t mirrored_target_offset = use_f2_as_master ? measured_offset_f2 : measured_offset_f4;
    if (!gripper_phase_is_safe(RIGHT, mirrored_target_offset, "capture gripper target")) {
        return -1;
    }
    const float width_mm = gripper_offset_to_width_mm(mirrored_target_offset);
    gripper_init_params_if_needed();
    if (capture_release) {
        g_gripper_params.release_offset_f2 = mirrored_target_offset;
        g_gripper_params.release_offset_f4 = mirrored_target_offset;
        mcfg.release_offset_f2 = mirrored_target_offset;
        mcfg.release_offset_f4 = mirrored_target_offset;
        gripper_capture_home_reference(pos, true);
        ESP_LOGW(TAG,
                 "[gripper] captured release target: measured_f2=%ld measured_f4=%ld mirrored=%ld source=%s width=%.3fmm a1=%ld f2=%ld a3=%ld f4=%ld",
                 (long)measured_offset_f2, (long)measured_offset_f4, (long)mirrored_target_offset,
                 use_f2_as_master ? "f2" : "f4", width_mm,
                 (long)pos[0], (long)pos[1], (long)pos[2], (long)pos[3]);
    } else {
        g_gripper_params.clamp_offset_f2 = mirrored_target_offset;
        g_gripper_params.clamp_offset_f4 = mirrored_target_offset;
        mcfg.clamp_offset_f2 = mirrored_target_offset;
        mcfg.clamp_offset_f4 = mirrored_target_offset;
        ESP_LOGW(TAG,
                 "[gripper] captured clamp target: measured_f2=%ld measured_f4=%ld mirrored=%ld source=%s width=%.3fmm a1=%ld f2=%ld a3=%ld f4=%ld",
                 (long)measured_offset_f2, (long)measured_offset_f4, (long)mirrored_target_offset,
                 use_f2_as_master ? "f2" : "f4", width_mm,
                 (long)pos[0], (long)pos[1], (long)pos[2], (long)pos[3]);
    }
    if ((capture_release &&
         (gripper_save_target_encoder_to_motion_cfg("GRIPPER_RELEASE_OFFSET_F2", mirrored_target_offset) != 0 ||
          gripper_save_target_encoder_to_motion_cfg("GRIPPER_RELEASE_OFFSET_F4", mirrored_target_offset) != 0)) ||
        (!capture_release &&
         (gripper_save_target_encoder_to_motion_cfg("GRIPPER_CLAMP_OFFSET_F2", mirrored_target_offset) != 0 ||
          gripper_save_target_encoder_to_motion_cfg("GRIPPER_CLAMP_OFFSET_F4", mirrored_target_offset) != 0))) {
        ESP_LOGE(TAG, "[gripper] failed to persist exact %s offsets",
                 capture_release ? "release" : "clamp");
        return -1;
    }
    ESP_LOGW(TAG,
             "[gripper] persisted %s offsets F2=%ld F4=%ld to motion.cfg",
             capture_release ? "release" : "clamp",
             (long)mirrored_target_offset, (long)mirrored_target_offset);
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
             "[gripper] start=(a1=%ld,f2=%ld,a3=%ld,f4=%ld) target=(f2=%ld,f4=%ld) end=(a1=%ld,f2=%ld,a3=%ld,f4=%ld)",
             (long)status->start_pos[0], (long)status->start_pos[1],
             (long)status->start_pos[2], (long)status->start_pos[3],
             (long)status->target_pos[0], (long)status->target_pos[1],
             (long)status->end_pos[0], (long)status->end_pos[1],
             (long)status->end_pos[2], (long)status->end_pos[3]);
    ESP_LOGI(TAG,
             "[gripper] error right_f2=%.3fmm left_f4=%.3fmm min=%.3fmm max=%.3fmm asym=%.3fmm drift=%.3fmm success=%d first_fail=%d max_error=%.3fmm max_asym=%.3fmm",
             status->right_error_mm,
             status->left_error_mm,
             status->min_error_mm,
             status->max_error_side_mm,
             status->asymmetry_mm,
             status->drift_mm,
             status->success_count,
             status->first_fail_cycle,
             status->max_error_mm,
             status->max_asymmetry_mm);
    ESP_LOGI(TAG,
             "[gripper] current f2=%dmA f4=%dmA max=%dmA",
             status->current_f2_ma,
             status->current_f4_ma,
             status->max_current_ma);
}

static void gripper_restore_or_hold_offsets(const int32_t original_finger_offset[2],
                                            const int32_t original_arm_offset[2])
{
#if ZDT_X_DRIVER_ENABLED
    if (zdt_x_hold_all_axes_current() == 0) {
        return;
    }
#endif
    mc.finger_offset[0] = original_finger_offset[0];
    mc.finger_offset[1] = original_finger_offset[1];
    mc.arm_offset[0] = original_arm_offset[0];
    mc.arm_offset[1] = original_arm_offset[1];
}

static int gripper_move_and_verify(gripper_action_t action,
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
    int32_t right_width_offset = 0;
    int32_t left_width_offset = 0;
    if (action == GRIPPER_ACTION_RELEASE) {
        right_width_offset = g_gripper_params.release_offset_f2;
        left_width_offset = g_gripper_params.release_offset_f4;
    } else if (action == GRIPPER_ACTION_PREPARE) {
        right_width_offset = g_gripper_params.prepare_offset_f2;
        left_width_offset = g_gripper_params.prepare_offset_f4;
    } else if (action == GRIPPER_ACTION_CLAMP) {
        right_width_offset = g_gripper_params.clamp_offset_f2;
        left_width_offset = g_gripper_params.clamp_offset_f4;
    } else {
        g_gripper_status.result = fail_result;
        g_gripper_status.fail_reason = GRIPPER_FAIL_NOT_IDLE;
        gripper_log_status(&g_gripper_status);
        return -1;
    }
    if (!gripper_phase_is_safe(RIGHT, right_width_offset, "gripper action") ||
        !gripper_phase_is_safe(LEFT, left_width_offset, "gripper action")) {
        g_gripper_status.result = fail_result;
        g_gripper_status.fail_reason = GRIPPER_FAIL_NOT_IDLE;
        gripper_log_status(&g_gripper_status);
        return -1;
    }
    const int32_t right_target_offset = finger_motor_offset_from_width(
        RIGHT, right_width_offset, mc.arm_offset[RIGHT]);
    const int32_t left_target_offset = finger_motor_offset_from_width(
        LEFT, left_width_offset, mc.arm_offset[LEFT]);
    const int32_t right_finger_target = mc.finger_zero[RIGHT] + right_target_offset;
    const int32_t left_finger_target = mc.finger_zero[LEFT] + left_target_offset;
    g_gripper_status.target_pos[0] = right_finger_target;
    g_gripper_status.target_pos[1] = left_finger_target;
    g_gripper_status.target_width_mm = gripper_offset_to_width_mm(
        (int32_t)lroundf(((float)right_width_offset + (float)left_width_offset) / 2.0f));

    const int64_t start_us = esp_timer_get_time();
    int32_t right_finger_now = mc.finger_zero[0] + mc.finger_offset[0];
    int32_t left_finger_now = mc.finger_zero[1] + mc.finger_offset[1];
    int32_t right_finger_real = 0;
    int32_t left_finger_real = 0;
    bool right_clamp_contact = false;
    bool left_clamp_contact = false;
    ESP_LOGW(TAG,
             "[gripper] ZDT X CD move action=%s accel=%ldRPM/s decel=%ldRPM/s max_speed=%.1fRPM limit=%ldmA current=(f2=%ld,f4=%ld) target=(f2=%ld,f4=%ld)",
             gripper_action_to_string(action),
             (long)mcfg.zdt_x_finger_cd_accel_rpm_per_s,
             (long)mcfg.zdt_x_finger_cd_decel_rpm_per_s,
             mcfg.zdt_x_finger_cd_max_speed_deci_rpm / 10.0f,
             (long)(action == GRIPPER_ACTION_CLAMP ?
                    mcfg.zdt_x_finger_clamp_current_limit_ma :
                    mcfg.zdt_x_finger_release_current_limit_ma),
             (long)right_finger_now, (long)left_finger_now,
             (long)right_finger_target, (long)left_finger_target);
    uint16_t right_clamp_current = 0;
    uint16_t left_clamp_current = 0;
    const int32_t move_speed = action == GRIPPER_ACTION_CLAMP ?
        zdt_x_effective_safe_speed() : zdt_x_effective_fast_speed();
    const int32_t move_accel = action == GRIPPER_ACTION_CLAMP ?
        zdt_x_effective_safe_accel() : zdt_x_effective_fast_accel();
    int32_t synchronized_target[4] = {
        g_gripper_status.start_pos[0],
        right_finger_target,
        g_gripper_status.start_pos[2],
        left_finger_target,
    };
    if (zdt_x_set_enable_retry(RIGHT_FINGER_NODE_ID, true, 3) != 0 ||
        zdt_x_set_enable_retry(LEFT_FINGER_NODE_ID, true, 3) != 0 ||
        zdt_x_load_target_move_with_profile(RIGHT_FINGER_NODE_ID, right_finger_target,
                                            move_speed, move_accel) != 0 ||
        zdt_x_load_target_move_with_profile(LEFT_FINGER_NODE_ID, left_finger_target,
                                            move_speed, move_accel) != 0) {
        gripper_restore_or_hold_offsets(original_finger_offset, original_arm_offset);
        g_gripper_status.result = fail_result;
        g_gripper_status.fail_reason = GRIPPER_FAIL_TIMEOUT;
        gripper_log_status(&g_gripper_status);
        return -1;
    }
    vTaskDelay(pdMS_TO_TICKS(ZDT_X_GRIPPER_SYNC_PRELOAD_SETTLE_MS));
    if (zdt_x_gripper_sync_start_checked() != 0 ||
        zdt_x_verify_gripper_sync_axes_started(g_gripper_status.start_pos,
                                              synchronized_target,
                                              ZDT_X_WAIT_F2 | ZDT_X_WAIT_F4,
                                              move_speed, move_accel) != 0) {
        gripper_restore_or_hold_offsets(original_finger_offset, original_arm_offset);
        g_gripper_status.result = fail_result;
        g_gripper_status.fail_reason = GRIPPER_FAIL_TIMEOUT;
        gripper_log_status(&g_gripper_status);
        return -1;
    }
    if (action == GRIPPER_ACTION_CLAMP) {
        int right_clamp_wait = zdt_x_wait_gripper_clamp_settle(RIGHT_FINGER_NODE_ID, right_finger_target, mcfg.zdt_x_motion_timeout_ms, &right_finger_real, &right_clamp_contact, &right_clamp_current);
        int left_clamp_wait = zdt_x_wait_gripper_clamp_settle(LEFT_FINGER_NODE_ID, left_finger_target, mcfg.zdt_x_motion_timeout_ms, &left_finger_real, &left_clamp_contact, &left_clamp_current);
        if (right_clamp_wait != 0 || left_clamp_wait != 0) {
            gripper_restore_or_hold_offsets(original_finger_offset, original_arm_offset);
            g_gripper_status.result = fail_result;
            g_gripper_status.fail_reason = GRIPPER_FAIL_TIMEOUT;
            g_gripper_status.current_f2_ma = right_clamp_current;
            g_gripper_status.current_f4_ma = left_clamp_current;
            g_gripper_status.max_current_ma = max((int)right_clamp_current, (int)left_clamp_current);
            gripper_log_status(&g_gripper_status);
            return -1;
        }
    } else {
        int right_wait = zdt_x_wait_gripper_clamp_settle(
            RIGHT_FINGER_NODE_ID, right_finger_target, mcfg.zdt_x_motion_timeout_ms,
            &right_finger_real, &right_clamp_contact, &right_clamp_current);
        int left_wait = zdt_x_wait_gripper_clamp_settle(
            LEFT_FINGER_NODE_ID, left_finger_target, mcfg.zdt_x_motion_timeout_ms,
            &left_finger_real, &left_clamp_contact, &left_clamp_current);
        if (right_wait != 0 || left_wait != 0) {
            gripper_restore_or_hold_offsets(original_finger_offset, original_arm_offset);
            g_gripper_status.result = fail_result;
            g_gripper_status.fail_reason = GRIPPER_FAIL_TIMEOUT;
            gripper_log_status(&g_gripper_status);
            return -1;
        }
    }
    if (action == GRIPPER_ACTION_CLAMP) {
        int32_t right_hold_pos = right_finger_real;
        int32_t left_hold_pos = left_finger_real;
        if (zdt_x_hold_current_position(RIGHT_FINGER_NODE_ID, &right_hold_pos) == 0) {
            right_finger_real = right_hold_pos;
        }
        if (zdt_x_hold_current_position(LEFT_FINGER_NODE_ID, &left_hold_pos) == 0) {
            left_finger_real = left_hold_pos;
        }
        g_gripper_status.current_f2_ma = right_clamp_current;
        g_gripper_status.current_f4_ma = left_clamp_current;
        g_gripper_status.max_current_ma = max((int)right_clamp_current, (int)left_clamp_current);
    } else {
        uint16_t right_current = 0;
        uint16_t left_current = 0;
        if (zdt_x_read_phase_current(RIGHT_FINGER_NODE_ID, &right_current) == 0) {
            g_gripper_status.current_f2_ma = right_current;
        }
        if (zdt_x_read_phase_current(LEFT_FINGER_NODE_ID, &left_current) == 0) {
            g_gripper_status.current_f4_ma = left_current;
        }
        g_gripper_status.max_current_ma = max(g_gripper_status.current_f2_ma,
                                              g_gripper_status.current_f4_ma);
    }


    if (g_gripper_params.settle_ms > 0) {
        vTaskDelay(pdMS_TO_TICKS(g_gripper_params.settle_ms));
    }

    g_angles[RIGHT_FINGER_2] = right_finger_real;
    g_angles[LEFT_FINGER_4] = left_finger_real;

    if (gripper_read_all_positions(g_gripper_status.end_pos) != 0) {
        gripper_restore_or_hold_offsets(original_finger_offset, original_arm_offset);
        g_gripper_status.result = fail_result;
        g_gripper_status.fail_reason = GRIPPER_FAIL_POS_READ_FAIL;
        gripper_log_status(&g_gripper_status);
        return -1;
    }

    mc.finger_offset[RIGHT] = g_gripper_status.end_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT];
    mc.finger_offset[LEFT] = g_gripper_status.end_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT];

    int32_t right_error = abs(right_finger_target - g_gripper_status.end_pos[RIGHT_FINGER_2]);
    int32_t left_error = abs(left_finger_target - g_gripper_status.end_pos[LEFT_FINGER_4]);
    g_gripper_status.right_error_mm = gripper_enc_to_mm(right_error);
    g_gripper_status.left_error_mm = gripper_enc_to_mm(left_error);
    g_gripper_status.min_error_mm = gripper_enc_to_mm(min(right_error, left_error));
    g_gripper_status.max_error_side_mm = gripper_enc_to_mm(max(right_error, left_error));
    g_gripper_status.asymmetry_mm = fabsf(g_gripper_status.right_error_mm - g_gripper_status.left_error_mm);
    g_gripper_status.end_width_mm = gripper_offset_to_width_mm(
        (finger_width_offset_from_motor(RIGHT,
             g_gripper_status.end_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT], mc.arm_offset[RIGHT]) +
         finger_width_offset_from_motor(LEFT,
             g_gripper_status.end_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT], mc.arm_offset[LEFT])) / 2);
    g_gripper_status.elapsed_ms = (esp_timer_get_time() - start_us) / 1000;

    if (g_gripper_home_reference_valid && action == GRIPPER_ACTION_RELEASE) {
        int32_t right_finger_drift = abs(g_gripper_status.end_pos[RIGHT_FINGER_2] -
                                    g_gripper_home_reference[RIGHT_FINGER_2]);
        int32_t left_finger_drift = abs(g_gripper_status.end_pos[LEFT_FINGER_4] -
                                    g_gripper_home_reference[LEFT_FINGER_4]);
        g_gripper_status.drift_mm = gripper_enc_to_mm(max(right_finger_drift, left_finger_drift));
    }

    if (require_clamp_detection) {
        /* The clamp target is intentionally beyond the cube contact point.
         * Reaching that target or becoming stationary under the CD current
         * limit both complete the clamp; residual position error is only a
         * diagnostic and must not release or reject a valid grip. */
        ESP_LOGW(TAG,
                 "[gripper] ZDT X clamp complete: right=%s err=%.3fmm left=%s err=%.3fmm current=(%d,%d)mA; position error ignored",
                 right_clamp_contact ? "contact" : "target",
                 g_gripper_status.right_error_mm,
                 left_clamp_contact ? "contact" : "target",
                 g_gripper_status.left_error_mm,
                 g_gripper_status.current_f2_ma,
                 g_gripper_status.current_f4_ma);
    } else {
        const bool right_done = right_clamp_contact ||
            g_gripper_status.right_error_mm <= g_gripper_params.release_verify_window;
        const bool left_done = left_clamp_contact ||
            g_gripper_status.left_error_mm <= g_gripper_params.release_verify_window;
        if (!right_done || !left_done) {
            g_gripper_status.result = fail_result;
            g_gripper_status.fail_reason = GRIPPER_FAIL_DRIFT_OUT_OF_WINDOW;
            gripper_log_status(&g_gripper_status);
            return -1;
        }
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
        calculate_arm_target(current_pos, arm_zero, ZDT_X_ENCODER_PER_REV),
        calculate_arm_target(current_pos, arm_zero + ZDT_X_ENCODER_PER_180_DEG, ZDT_X_ENCODER_PER_REV),
        calculate_arm_target(current_pos, arm_zero - ZDT_X_ENCODER_PER_180_DEG, ZDT_X_ENCODER_PER_REV),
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
    const int32_t tolerance = (int32_t)(ZDT_X_ENCODER_PER_DEG * 12.0f);
    int32_t normalized = arm_offset % ZDT_X_ENCODER_PER_REV;
    if (normalized > ZDT_X_ENCODER_PER_180_DEG) {
        normalized -= ZDT_X_ENCODER_PER_REV;
    } else if (normalized < -ZDT_X_ENCODER_PER_180_DEG) {
        normalized += ZDT_X_ENCODER_PER_REV;
    }
    return abs(abs(normalized) - ZDT_X_ENCODER_PER_90_DEG) <= tolerance;
}

static int32_t arm_offset_normalize_signed(int32_t arm_offset)
{
    int32_t normalized = arm_offset % ZDT_X_ENCODER_PER_REV;
    if (normalized > ZDT_X_ENCODER_PER_180_DEG) {
        normalized -= ZDT_X_ENCODER_PER_REV;
    } else if (normalized < -ZDT_X_ENCODER_PER_180_DEG) {
        normalized += ZDT_X_ENCODER_PER_REV;
    }
    return normalized;
}

static bool arm_offset_is_near_home(int32_t arm_offset)
{
    const int32_t tolerance = (int32_t)(ZDT_X_ENCODER_PER_DEG * 12.0f);
    int32_t normalized = arm_offset_normalize_signed(arm_offset);
    return abs(normalized) <= tolerance || abs(abs(normalized) - ZDT_X_ENCODER_PER_180_DEG) <= tolerance;
}

static bool arm_separation_is_safe_for_sync(int32_t right_arm_offset, int32_t left_arm_offset)
{
    const int32_t min_safe_separation = (int32_t)(ZDT_X_ENCODER_PER_DEG * 80.0f);
    const int32_t max_safe_separation = (int32_t)(ZDT_X_ENCODER_PER_DEG * 100.0f);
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

static int zdt_x_auto_home_fingers(int32_t home_pos[4],
                                   const char *profile_name,
                                   int32_t speed_deci_rpm,
                                   int32_t accel_rpm_per_s,
                                   int32_t decel_rpm_per_s)
{
    const uint8_t finger_nodes[2] = {
        RIGHT_FINGER_NODE_ID,
        LEFT_FINGER_NODE_ID,
    };
    int32_t start_pos[4] = {0};
    int32_t progress_anchor[2] = {0};
    int32_t final_finger_pos[2] = {0};
    int64_t last_progress_us[2] = {0};
    bool homed[2] = {false, false};
    int result = -1;

    if (home_pos == NULL) {
        return -1;
    }
    profile_name = profile_name != NULL ? profile_name : "unknown";
    speed_deci_rpm = max(1, (int)speed_deci_rpm);
    accel_rpm_per_s = max(1, (int)accel_rpm_per_s);
    decel_rpm_per_s = max(1, (int)decel_rpm_per_s);

    gripper_clear_stop_request();
    for (int side = 0; side < 2; side++) {
        const uint8_t node_id = finger_nodes[side];
        if (zdt_x_set_enable_retry(node_id, true, 3) != 0) {
            ESP_LOGE(TAG, "[auto-home] failed to enable finger node=%u",
                     (unsigned)node_id);
            goto cleanup;
        }
    }
    if (gripper_read_all_positions(start_pos) != 0) {
        ESP_LOGE(TAG, "[auto-home] failed to read initial motor positions");
        goto cleanup;
    }

    ESP_LOGW(TAG,
             "========== ZDT X GRIPPER AUTO HOME START ==========");
    ESP_LOGW(TAG,
             "[auto-home] profile=%s release both fingers at %.1fRPM accel=%ldRPM/s "
             "decel=%ldRPM/s current=%dmA travel=%d counts timeout=%dms",
             profile_name,
             speed_deci_rpm / 10.0f,
             (long)accel_rpm_per_s,
             (long)decel_rpm_per_s,
             ZDT_X_AUTO_HOME_CURRENT_LIMIT_MA,
             ZDT_X_AUTO_HOME_TRAVEL_COUNTS,
             ZDT_X_AUTO_HOME_TIMEOUT_MS);

    for (int side = 0; side < 2; side++) {
        const uint8_t node_id = finger_nodes[side];
        const int idx = node_id - 1;
        const int32_t target = start_pos[idx] + ZDT_X_AUTO_HOME_TRAVEL_COUNTS;
        g_zdt_x_finger_target_pos[idx] = target;
        g_zdt_x_finger_forward[idx] = true;
        g_zdt_x_finger_active[idx] = true;
        g_zdt_x_finger_contact[idx] = false;
        g_zdt_x_target_pos[idx] = target;
        g_zdt_x_target_valid[idx] = true;
        progress_anchor[side] = start_pos[idx];
        final_finger_pos[side] = start_pos[idx];

        if (zdt_x_send_cd_with_profile_current(
                node_id,
                ZDT_X_AUTO_HOME_TRAVEL_COUNTS,
                true,
                speed_deci_rpm,
                accel_rpm_per_s,
                decel_rpm_per_s,
                ZDT_X_AUTO_HOME_CURRENT_LIMIT_MA) != 0) {
            ESP_LOGE(TAG, "[auto-home] failed to preload finger node=%u",
                     (unsigned)node_id);
            goto cleanup;
        }
    }
    if (zdt_x_gripper_sync_start_checked() != 0) {
        ESP_LOGE(TAG, "[auto-home] synchronized finger start failed");
        goto cleanup;
    }

    vTaskDelay(pdMS_TO_TICKS(ZDT_X_AUTO_HOME_CONTACT_WINDOW_MS));
    for (int side = 0; side < 2; side++) {
        const uint8_t node_id = finger_nodes[side];
        const int idx = node_id - 1;
        int32_t observed_pos = 0;
        if (zdt_x_read_position_retry(node_id, &observed_pos, 3) != 0) {
            ESP_LOGE(TAG, "[auto-home] failed to verify finger node=%u start",
                     (unsigned)node_id);
            goto cleanup;
        }
        final_finger_pos[side] = observed_pos;
        if (abs(observed_pos - start_pos[idx]) <
            ZDT_X_GRIPPER_SYNC_START_MIN_MOTION_COUNTS) {
            if (zdt_x_hold_current_position(node_id,
                                            &final_finger_pos[side]) != 0) {
                ESP_LOGE(TAG,
                         "[auto-home] failed to hold finger node=%u already at limit",
                         (unsigned)node_id);
                goto cleanup;
            }
            homed[side] = true;
            ESP_LOGW(TAG,
                     "[auto-home] finger node=%u has no initial release motion; "
                     "accept current position as mechanical-open home=%ld",
                     (unsigned)node_id, (long)final_finger_pos[side]);
        }
    }

    const int64_t start_us = esp_timer_get_time();
    const int64_t deadline_us =
        start_us + (int64_t)ZDT_X_AUTO_HOME_TIMEOUT_MS * 1000;
    last_progress_us[RIGHT] = start_us;
    last_progress_us[LEFT] = start_us;

    while (esp_timer_get_time() < deadline_us) {
        if (zdt_x_abort_if_requested("gripper auto home")) {
            goto cleanup;
        }

        const int64_t now_us = esp_timer_get_time();
        for (int side = 0; side < 2; side++) {
            if (homed[side]) {
                continue;
            }

            const uint8_t node_id = finger_nodes[side];
            const int idx = node_id - 1;
            uint8_t status = 0;
            int32_t pos = 0;
            if (zdt_x_read_status_flag(node_id, &status) != 0 ||
                zdt_x_read_position_retry(node_id, &pos, 3) != 0) {
                ESP_LOGE(TAG, "[auto-home] finger node=%u feedback failed",
                         (unsigned)node_id);
                goto cleanup;
            }
            final_finger_pos[side] = pos;
            g_angles[idx] = pos;

            const int32_t moved = pos - start_pos[idx];
            if (moved < -mcfg.zdt_x_min_progress_counts) {
                ESP_LOGE(TAG,
                         "[auto-home] finger node=%u moved in clamp direction: start=%ld pos=%ld",
                         (unsigned)node_id, (long)start_pos[idx], (long)pos);
                goto cleanup;
            }
            if (moved >=
                ZDT_X_AUTO_HOME_TRAVEL_COUNTS - ZDT_X_AUTO_HOME_TARGET_MARGIN_COUNTS) {
                ESP_LOGE(TAG,
                         "[auto-home] finger node=%u reached search bound without detecting the mechanical limit",
                         (unsigned)node_id);
                goto cleanup;
            }
            if (abs(pos - progress_anchor[side]) >=
                max(1, (int)mcfg.zdt_x_min_progress_counts)) {
                progress_anchor[side] = pos;
                last_progress_us[side] = now_us;
            }

            const bool stopped = (status & 0x02) != 0;
            const bool no_progress =
                now_us - last_progress_us[side] >=
                (int64_t)ZDT_X_AUTO_HOME_CONTACT_WINDOW_MS * 1000;
            const bool guard_elapsed =
                now_us - start_us >=
                (int64_t)ZDT_X_AUTO_HOME_START_GUARD_MS * 1000;
            if (guard_elapsed && no_progress) {
                uint16_t current_ma = 0;
                const bool have_current =
                    zdt_x_read_phase_current(node_id, &current_ma) == 0;

                if (zdt_x_hold_current_position(node_id,
                                                &final_finger_pos[side]) != 0) {
                    ESP_LOGE(TAG,
                             "[auto-home] failed to stop finger node=%u at mechanical limit",
                             (unsigned)node_id);
                    goto cleanup;
                }
                homed[side] = true;
                ESP_LOGW(TAG,
                         "[auto-home] finger node=%u limit detected: start=%ld home=%ld travel=%ld current=%umA evidence=%s",
                         (unsigned)node_id,
                         (long)start_pos[idx],
                         (long)final_finger_pos[side],
                         (long)(final_finger_pos[side] - start_pos[idx]),
                         have_current ? (unsigned)current_ma : 0U,
                         stopped ? "no_progress_and_driver_stopped" :
                                   "no_progress_window");
            }
        }

        if (homed[RIGHT] && homed[LEFT]) {
            if (gripper_read_all_positions(home_pos) != 0) {
                ESP_LOGE(TAG, "[auto-home] final position read failed");
                goto cleanup;
            }
            result = 0;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(ZDT_X_STALL_POLL_MS));
    }

    if (result != 0) {
        ESP_LOGE(TAG,
                 "[auto-home] timeout: right=%s pos=%ld left=%s pos=%ld",
                 homed[RIGHT] ? "homed" : "searching",
                 (long)final_finger_pos[RIGHT],
                 homed[LEFT] ? "homed" : "searching",
                 (long)final_finger_pos[LEFT]);
    }

cleanup:
    for (int side = 0; side < 2; side++) {
        int32_t held_pos = 0;
        const uint8_t node_id = finger_nodes[side];
        if (!homed[side] &&
            zdt_x_hold_current_position(node_id, &held_pos) == 0) {
            final_finger_pos[side] = held_pos;
        }
        const int idx = node_id - 1;
        g_zdt_x_finger_active[idx] = false;
        g_zdt_x_finger_contact[idx] = false;
        g_zdt_x_target_pos[idx] = final_finger_pos[side];
        g_zdt_x_target_valid[idx] = true;
    }

    if (result == 0) {
        ESP_LOGW(TAG,
                 "========== ZDT X GRIPPER AUTO HOME PASS ==========");
    } else {
        ESP_LOGE(TAG,
                 "========== ZDT X GRIPPER AUTO HOME FAIL ==========");
    }
    return result;
}

int cmd_zero(void)
{
    int32_t pos[4] = {0};
    ESP_LOGW(TAG,
             "ZDT X gh: move both fingers to the mechanical-open limits, then record the new zero reference.");
    if (zdt_x_auto_home_fingers(pos,
                                "gh",
                                ZDT_X_AUTO_HOME_SPEED_DECI_RPM,
                                ZDT_X_AUTO_HOME_ACCEL_RPM_PER_S,
                                ZDT_X_AUTO_HOME_DECEL_RPM_PER_S) != 0) {
        ESP_LOGE(TAG,
                 "ZDT X gh failed: gripper mechanical-limit homing did not complete");
        return -1;
    }

    // The arm pose remains the current gh reference. The finger positions are
    // the measured mechanical-open limits found by the automatic homing pass.
    mc.arm_zero[RIGHT] = pos[RIGHT_ARM_1];
    mc.finger_zero[RIGHT] = pos[RIGHT_FINGER_2];
    mc.arm_zero[LEFT] = pos[LEFT_ARM_3];
    mc.finger_zero[LEFT] = pos[LEFT_FINGER_4];
    mc.finger_offset[0] = 0;
    mc.finger_offset[1] = 0;
    mc.arm_offset[0]    = 0;
    mc.arm_offset[1]    = 0;
    for (int i = 0; i < 4; i++) {
        g_zdt_x_target_pos[i] = pos[i];
        g_zdt_x_target_valid[i] = true;
        g_zdt_x_finger_active[i] = false;
        g_zdt_x_finger_contact[i] = false;
    }
    mc.init = true;
    gripper_init_params_if_needed();
    gripper_clear_stop_request();
    gripper_capture_home_reference(pos, true);

    ESP_LOGI(TAG, "ZDT X automatic gh done: arm1=%ld finger2=%ld arm3=%ld finger4=%ld stroke=(f2=%ld,f4=%ld)counts",
             (long)pos[0], (long)pos[1], (long)pos[2], (long)pos[3],
             (long)mcfg.clamp_offset_f2, (long)mcfg.clamp_offset_f4);
    return 0;

}

bool motion_arm_parallel_zero_is_saved(void)
{
    uint16_t right_raw = 0;
    uint16_t left_raw = 0;
    return zdt_x_arm_zero_load(&right_raw, &left_raw) == 0;
}

int motion_arm_save_parallel_zero(void)
{
    const uint8_t arm_nodes[2] = {RIGHT_ARM_NODE_ID, LEFT_ARM_NODE_ID};
    uint16_t raw[2] = {0};
    int32_t positions[4] = {0};

    ESP_LOGW(TAG, "========== ARM PARALLEL ZERO CALIBRATION START ==========");
    ESP_LOGW(TAG,
             "The current node 1/3 shaft angles will become the persistent parallel zero.");

    for (int side = 0; side < 2; side++) {
        const uint8_t node_id = arm_nodes[side];
        uint8_t motor_status = 0;
        uint8_t home_status = 0;
        if (zdt_x_read_status_flag(node_id, &motor_status) != 0 ||
            zdt_x_read_home_status(node_id, &home_status) != 0 ||
            zdt_x_read_linear_encoder(node_id, &raw[side]) != 0) {
            ESP_LOGE(TAG, "arm zero calibration cannot read node=%u", (unsigned)node_id);
            return -1;
        }
        if ((motor_status & 0x02) == 0) {
            ESP_LOGE(TAG,
                     "arm zero calibration refused: node=%u is not stopped status=0x%02X",
                     (unsigned)node_id, motor_status);
            return -1;
        }
        if ((home_status & 0x03) != 0x03) {
            ESP_LOGE(TAG,
                     "arm zero calibration refused: node=%u encoder/calibration not ready status=0x%02X",
                     (unsigned)node_id, home_status);
            return -1;
        }
    }

    for (int side = 0; side < 2; side++) {
        if (zdt_x_configure_arm_home(arm_nodes[side]) != 0) {
            ESP_LOGE(TAG, "arm zero calibration failed to configure node=%u",
                     (unsigned)arm_nodes[side]);
            return -1;
        }
    }
    for (int side = 0; side < 2; side++) {
        if (zdt_x_set_single_turn_zero(arm_nodes[side]) != 0) {
            ESP_LOGE(TAG,
                     "arm zero calibration partially failed while saving node=%u; rerun calibration",
                     (unsigned)arm_nodes[side]);
            return -1;
        }
    }
    if (zdt_x_arm_zero_save(raw[RIGHT], raw[LEFT]) != 0) {
        ESP_LOGE(TAG, "arm motor zero saved but ESP32 verification metadata failed");
        return -1;
    }
    if (gripper_read_all_positions(positions) != 0) {
        ESP_LOGE(TAG, "arm zero calibration final position read failed");
        return -1;
    }

    mc.arm_zero[RIGHT] = positions[RIGHT_ARM_1];
    mc.arm_zero[LEFT] = positions[LEFT_ARM_3];
    mc.arm_offset[RIGHT] = 0;
    mc.arm_offset[LEFT] = 0;
    g_zdt_x_target_pos[RIGHT_ARM_1] = positions[RIGHT_ARM_1];
    g_zdt_x_target_pos[LEFT_ARM_3] = positions[LEFT_ARM_3];
    g_zdt_x_target_valid[RIGHT_ARM_1] = true;
    g_zdt_x_target_valid[LEFT_ARM_3] = true;

    ESP_LOGW(TAG,
             "ARM PARALLEL ZERO SAVED: node1_raw=%u node3_raw=%u arm1=%ld arm3=%ld",
             (unsigned)raw[RIGHT], (unsigned)raw[LEFT],
             (long)positions[RIGHT_ARM_1], (long)positions[LEFT_ARM_3]);
    ESP_LOGW(TAG, "========== ARM PARALLEL ZERO CALIBRATION PASS ==========");
    return 0;
}

int motion_arm_home_parallel(void)
{
    const uint8_t arm_nodes[2] = {RIGHT_ARM_NODE_ID, LEFT_ARM_NODE_ID};
    const int arm_indices[2] = {RIGHT_ARM_1, LEFT_ARM_3};
    const int finger_indices[2] = {RIGHT_FINGER_2, LEFT_FINGER_4};
    uint16_t saved_raw[2] = {0};
    uint16_t selected_raw[2] = {0};
    int32_t start_pos[4] = {0};
    int32_t final_pos[4] = {0};
    int32_t arm_delta_counts[2] = {0};
    int32_t finger_delta_counts[2] = {0};
    const bool preserve_runtime_gripper_reference = mc.init;

    if (zdt_x_arm_zero_load(&saved_raw[RIGHT], &saved_raw[LEFT]) != 0) {
        ESP_LOGE(TAG,
                 "arm parallel home blocked: no calibration; align both arms and enter arm_zero_save in Monitor");
        return -1;
    }

    ESP_LOGW(TAG, "========== ARM PARALLEL HOME START ==========");
    gripper_clear_stop_request();
    for (int side = 0; side < 2; side++) {
        const uint8_t node_id = arm_nodes[side];
        uint8_t home_status = 0;
        if (zdt_x_read_home_status(node_id, &home_status) != 0 ||
            (home_status & 0x03) != 0x03) {
            ESP_LOGE(TAG, "arm parallel home node=%u encoder/calibration not ready status=0x%02X",
                     (unsigned)node_id, home_status);
            goto fail;
        }
    }

    if (gripper_read_all_positions(start_pos) != 0) {
        ESP_LOGE(TAG, "arm parallel home initial position read failed");
        goto fail;
    }

    for (int side = 0; side < 2; side++) {
        uint16_t current_raw = 0;
        int32_t delta_raw = 0;
        bool selected_180 = false;
        if (zdt_x_read_linear_encoder(arm_nodes[side], &current_raw) != 0) {
            ESP_LOGE(TAG, "arm parallel home cannot read node=%u absolute angle",
                     (unsigned)arm_nodes[side]);
            goto fail;
        }

        selected_raw[side] = zdt_x_select_nearest_parallel_raw(
            saved_raw[side], current_raw, &delta_raw, &selected_180);
        if (abs(delta_raw) <= ZDT_X_ARM_HOME_VERIFY_TOLERANCE_RAW) {
            delta_raw = 0;
        }
        arm_delta_counts[side] =
            zdt_x_linear_encoder_delta_to_position_counts(delta_raw);
        finger_delta_counts[side] =
            arm_finger_coupling_offset(side, arm_delta_counts[side]);

        ESP_LOGW(TAG,
                 "ARM PARALLEL HOME SELECT node=%u current_raw=%u saved_raw=%u "
                 "target=%s raw=%u delta_raw=%ld arm_delta=%ld "
                 "finger_compensation=%ld",
                 (unsigned)arm_nodes[side], (unsigned)current_raw,
                 (unsigned)saved_raw[side],
                 selected_180 ? "180deg" : "0deg",
                 (unsigned)selected_raw[side], (long)delta_raw,
                 (long)arm_delta_counts[side],
                 (long)finger_delta_counts[side]);
    }

    for (int side = 0; side < 2; side++) {
        int32_t pair_start_pos[4] = {0};
        int32_t pair_target_pos[4] = {0};
        int32_t pair_final_pos[4] = {0};
        uint8_t effective_load_mask = 0;
        const uint8_t pair_load_mask = side == RIGHT ?
            (ZDT_X_WAIT_A1 | ZDT_X_WAIT_F2) :
            (ZDT_X_WAIT_A3 | ZDT_X_WAIT_F4);
        const uint8_t arm_node_id = arm_nodes[side];
        const uint8_t finger_node_id = side == RIGHT ?
            RIGHT_FINGER_NODE_ID : LEFT_FINGER_NODE_ID;

        if (gripper_read_all_positions(pair_start_pos) != 0) {
            ESP_LOGE(TAG,
                     "arm parallel home side=%s current position read failed",
                     side == RIGHT ? "right" : "left");
            goto fail;
        }
        memcpy(pair_target_pos, pair_start_pos, sizeof(pair_target_pos));
        pair_target_pos[arm_indices[side]] += arm_delta_counts[side];
        pair_target_pos[finger_indices[side]] += finger_delta_counts[side];

        if (zdt_x_set_enable_retry(arm_node_id, true, 3) != 0 ||
            zdt_x_set_enable_retry(finger_node_id, true, 3) != 0) {
            ESP_LOGE(TAG,
                     "arm parallel home side=%s failed to enable pair nodes=%u/%u",
                     side == RIGHT ? "right" : "left",
                     (unsigned)arm_node_id, (unsigned)finger_node_id);
            goto fail;
        }
        if (zdt_x_load_synchronized_targets(
                pair_target_pos, pair_load_mask,
                zdt_x_effective_safe_speed(),
                zdt_x_effective_safe_accel(),
                pair_start_pos, NULL, &effective_load_mask) != 0) {
            ESP_LOGE(TAG,
                     "arm parallel home side=%s synchronized target load failed",
                     side == RIGHT ? "right" : "left");
            goto fail;
        }

        if (effective_load_mask == 0) {
            ESP_LOGI(TAG,
                     "arm parallel home side=%s already at selected equivalent zero",
                     side == RIGHT ? "right" : "left");
            continue;
        }
        if (zdt_x_sync_start() != 0) {
            ESP_LOGE(TAG,
                     "arm parallel home side=%s synchronized start failed",
                     side == RIGHT ? "right" : "left");
            goto fail;
        }
        if (zdt_x_wait_motion_targets_mask_ex(
                pair_target_pos, ZDT_X_ARM_HOME_TIMEOUT_MS,
                pair_final_pos, effective_load_mask,
                false, false, pair_start_pos) != 0) {
            ESP_LOGE(TAG,
                     "arm parallel home side=%s strict synchronized move failed",
                     side == RIGHT ? "right" : "left");
            goto fail;
        }
    }

    if (gripper_read_all_positions(final_pos) != 0) {
        ESP_LOGE(TAG, "arm parallel home final position read failed");
        goto fail;
    }
    for (int side = 0; side < 2; side++) {
        if (zdt_x_verify_arm_software_home(
                arm_nodes[side], selected_raw[side]) != 0) {
            goto fail;
        }
    }

    int32_t preserved_width_offset[2] = {0};
    if (preserve_runtime_gripper_reference) {
        preserved_width_offset[RIGHT] = finger_width_offset_from_motor(
            RIGHT,
            final_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT],
            final_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT]);
        preserved_width_offset[LEFT] = finger_width_offset_from_motor(
            LEFT,
            final_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT],
            final_pos[LEFT_ARM_3] - mc.arm_zero[LEFT]);
    }

    mc.arm_zero[RIGHT] = final_pos[RIGHT_ARM_1];
    mc.arm_zero[LEFT] = final_pos[LEFT_ARM_3];
    mc.arm_offset[RIGHT] = 0;
    mc.arm_offset[LEFT] = 0;
    if (preserve_runtime_gripper_reference) {
        mc.finger_zero[RIGHT] = final_pos[RIGHT_FINGER_2] -
            finger_motor_offset_from_width(
                RIGHT, preserved_width_offset[RIGHT], 0);
        mc.finger_zero[LEFT] = final_pos[LEFT_FINGER_4] -
            finger_motor_offset_from_width(
                LEFT, preserved_width_offset[LEFT], 0);
        mc.finger_offset[RIGHT] =
            final_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT];
        mc.finger_offset[LEFT] =
            final_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT];
    }
    for (int idx = 0; idx < 4; idx++) {
        g_angles[idx] = final_pos[idx];
        g_zdt_x_target_pos[idx] = final_pos[idx];
        g_zdt_x_target_valid[idx] = true;
    }

    ESP_LOGW(TAG,
             "ARM PARALLEL HOME PASS: arm1=%ld arm3=%ld target1_raw=%u "
             "target3_raw=%u preserved_gripper_reference=%d",
             (long)final_pos[RIGHT_ARM_1], (long)final_pos[LEFT_ARM_3],
             (unsigned)selected_raw[RIGHT], (unsigned)selected_raw[LEFT],
             preserve_runtime_gripper_reference ? 1 : 0);
    ESP_LOGW(TAG, "========== ARM PARALLEL HOME PASS ==========");
    return 0;

fail:
    zdt_x_hold_all_axes_current();
    ESP_LOGE(TAG, "========== ARM PARALLEL HOME FAIL ==========");
    return -1;
}

// ----------------------------------- 夹紧、松开魔方 -----------------------------------
// 移动两个手指
int two_finger_init(void) 
{
    int32_t home_pos[4] = {0};
    const int64_t start_us = esp_timer_get_time();

    gripper_init_params_if_needed();
    gripper_reset_status();
    g_gripper_status.action = GRIPPER_ACTION_RELEASE;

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

    ESP_LOGW(TAG,
             "ZDT X gr: release both fingers to their mechanical-open limits");
    if (zdt_x_auto_home_fingers(
            home_pos,
            "gr-motion-cfg",
            mcfg.zdt_x_finger_cd_max_speed_deci_rpm,
            mcfg.zdt_x_finger_cd_accel_rpm_per_s,
            mcfg.zdt_x_finger_cd_decel_rpm_per_s) != 0) {
        (void)gripper_read_all_positions(g_gripper_status.end_pos);
        g_gripper_status.elapsed_ms =
            (esp_timer_get_time() - start_us) / 1000;
        g_gripper_status.result = GRIPPER_RESULT_FAIL_MOTION_OR_TIMEOUT;
        g_gripper_status.fail_reason = gripper_stop_requested() ?
            GRIPPER_FAIL_STOP_REQUESTED : GRIPPER_FAIL_TIMEOUT;
        gripper_log_status(&g_gripper_status);
        return -1;
    }

    /*
     * The mechanical-open limit is zero gripper width. Preserve the saved arm
     * origins and remove the current arm/finger coupling from each new finger
     * origin, so gr remains valid even when the arms are not at parallel home.
     */
    mc.arm_offset[RIGHT] = home_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
    mc.arm_offset[LEFT] = home_pos[LEFT_ARM_3] - mc.arm_zero[LEFT];
    mc.finger_zero[RIGHT] = home_pos[RIGHT_FINGER_2] -
        finger_motor_offset_from_width(RIGHT, 0, mc.arm_offset[RIGHT]);
    mc.finger_zero[LEFT] = home_pos[LEFT_FINGER_4] -
        finger_motor_offset_from_width(LEFT, 0, mc.arm_offset[LEFT]);
    mc.finger_offset[RIGHT] =
        home_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT];
    mc.finger_offset[LEFT] =
        home_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT];

    for (int i = 0; i < 4; i++) {
        g_angles[i] = home_pos[i];
        g_zdt_x_target_pos[i] = home_pos[i];
        g_zdt_x_target_valid[i] = true;
    }
    gripper_capture_home_reference(home_pos, true);

    memcpy(g_gripper_status.end_pos, home_pos,
           sizeof(g_gripper_status.end_pos));
    g_gripper_status.target_pos[RIGHT] = home_pos[RIGHT_FINGER_2];
    g_gripper_status.target_pos[LEFT] = home_pos[LEFT_FINGER_4];
    g_gripper_status.target_width_mm = gripper_offset_to_width_mm(0);
    g_gripper_status.end_width_mm = gripper_offset_to_width_mm(0);
    g_gripper_status.elapsed_ms =
        (esp_timer_get_time() - start_us) / 1000;
    g_gripper_status.result = GRIPPER_RESULT_OK_RELEASE;
    g_gripper_status.fail_reason = GRIPPER_FAIL_NONE;
    gripper_log_status(&g_gripper_status);
    return 0;
}

int two_finger_prepare(void)
{
    gripper_init_params_if_needed();
    return gripper_move_and_verify(GRIPPER_ACTION_PREPARE,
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
#define DIR_N90   0
#define DIR_90    1
#define DIR_180   2

#define TYPE_ARM_BACK      0
#define TYPE_TWIST         1
#define TYPE_FLIP          2
#define TYPE_FLIP_ADJUST   3
#define TYPE_FLIP_SYNC     4
#define TYPE_FLIP_SYNC_DELAYED 5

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
static int get_pos_from_table(int32_t pos_offset[4], int i, motion_cmd cmd)
{
    int status = -1;
    if(cmd.type == TYPE_ARM_BACK){
        // 单侧手臂空转90°，手指避开魔方
        // .type = TYPE_ARM_BACK, .left_right = LEFT/RIGHT
        int len = mcfg.table_no_load.len;
        int32_t pos_arm = source_arm_table_to_zdt_x_offset(mcfg.table_no_load.arm[i]);
        // 从数组中取出相对开始位置的偏移量
        if(cmd.left_right == RIGHT){
            pos_offset[RIGHT_ARM_1]    = pos_arm    + mc.arm_offset[RIGHT];
            pos_offset[RIGHT_FINGER_2] = finger_motor_offset_from_width(
                RIGHT, 0, pos_offset[RIGHT_ARM_1]);
            pos_offset[LEFT_FINGER_4]  = mc.finger_offset[LEFT];
            pos_offset[LEFT_ARM_3]     = mc.arm_offset[LEFT];
        }else{
            pos_offset[RIGHT_FINGER_2] = mc.finger_offset[RIGHT];
            pos_offset[RIGHT_ARM_1]    = mc.arm_offset[RIGHT];
            pos_offset[LEFT_ARM_3]     = pos_arm    + mc.arm_offset[LEFT];
            pos_offset[LEFT_FINGER_4] = finger_motor_offset_from_width(
                LEFT, 0, pos_offset[LEFT_ARM_3]);
        }
        // 判断是否处于夹紧状态，如果是，减小电流
        status = i < len - 1 ? 0 : 1;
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
        pos = source_arm_table_to_zdt_x_offset(pos);
        pos = twist_arm_scaled_offset(pos);
        if(cmd.left_right == RIGHT){
            pos_offset[RIGHT_FINGER_2] = arm_finger_coupling_offset(RIGHT, pos) + mc.finger_offset[RIGHT];
            pos_offset[RIGHT_ARM_1]    = pos   + mc.arm_offset[RIGHT];
            pos_offset[LEFT_FINGER_4]  = mc.finger_offset[LEFT];
            pos_offset[LEFT_ARM_3]     = mc.arm_offset[LEFT];
        }else{
            pos_offset[RIGHT_FINGER_2] = mc.finger_offset[RIGHT];
            pos_offset[RIGHT_ARM_1]    = mc.arm_offset[RIGHT];
            pos_offset[LEFT_FINGER_4]  = arm_finger_coupling_offset(LEFT, pos) + mc.finger_offset[LEFT];
            pos_offset[LEFT_ARM_3]     = pos   + mc.arm_offset[LEFT];
        }
        // 整个过程中都是夹紧的状态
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
        arm = source_arm_table_to_zdt_x_offset(arm);
        if(cmd.left_right == RIGHT){
            pos_offset[RIGHT_FINGER_2] = arm_finger_coupling_offset(RIGHT, arm) + mc.finger_offset[RIGHT];
            pos_offset[RIGHT_ARM_1]    = arm    + mc.arm_offset[RIGHT];
            pos_offset[LEFT_ARM_3]     = mc.arm_offset[LEFT];
            pos_offset[LEFT_FINGER_4]  = finger_motor_offset_from_width(
                LEFT, 0, pos_offset[LEFT_ARM_3]);
        }else{
            pos_offset[RIGHT_ARM_1]    = mc.arm_offset[RIGHT];
            pos_offset[RIGHT_FINGER_2] = finger_motor_offset_from_width(
                RIGHT, 0, pos_offset[RIGHT_ARM_1]);
            pos_offset[LEFT_FINGER_4]  = arm_finger_coupling_offset(LEFT, arm) + mc.finger_offset[LEFT];
            pos_offset[LEFT_ARM_3]     = arm   + mc.arm_offset[LEFT];
        }
        // 判断是否处于夹紧状态，如果是，减小电流
        status = i < len - 1 ? 0 : 1;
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
            arm_flip = mcfg.table_flip_adjust_180.active_arm[i];
            arm_no_load = -mcfg.table_flip_adjust_180.arm[i];
            len = mcfg.table_flip_adjust_180.len;
            break;
        default:
            return -1;
        }
        arm_flip = source_arm_table_to_zdt_x_offset(arm_flip);
        arm_no_load = source_arm_table_to_zdt_x_offset(arm_no_load);
        if(cmd.left_right == RIGHT){
            pos_offset[RIGHT_FINGER_2] = arm_finger_coupling_offset(RIGHT, arm_flip) + mc.finger_offset[RIGHT];
            pos_offset[RIGHT_ARM_1]    = arm_flip    + mc.arm_offset[RIGHT];
            pos_offset[LEFT_ARM_3]     = arm_no_load + mc.arm_offset[LEFT];
            pos_offset[LEFT_FINGER_4]  = finger_motor_offset_from_width(
                LEFT, 0, pos_offset[LEFT_ARM_3]);
        }else{
            pos_offset[RIGHT_ARM_1]    = arm_no_load + mc.arm_offset[RIGHT];
            pos_offset[RIGHT_FINGER_2] = finger_motor_offset_from_width(
                RIGHT, 0, pos_offset[RIGHT_ARM_1]);
            pos_offset[LEFT_FINGER_4]  = arm_finger_coupling_offset(LEFT, arm_flip) + mc.finger_offset[LEFT];
            pos_offset[LEFT_ARM_3]     = arm_flip   + mc.arm_offset[LEFT];
        }
        // 判断是否处于夹紧状态，如果是，减小电流
        status = i < len - 1 ? 0 : 1;
    }
    
    return status;
}

#if ZDT_X_DRIVER_ENABLED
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

static int zdt_x_get_motion_final_target(motion_cmd cmd, int32_t target_pos[4])
{
    int last_index = get_motion_table_last_index(cmd);
    if (last_index < 0) {
        return -1;
    }

    int32_t pos_offset[4] = {0};
    int status = get_pos_from_table(pos_offset, last_index, cmd);
    if (status < 0) {
        return -1;
    }

    target_pos[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] + pos_offset[RIGHT_FINGER_2];
    target_pos[RIGHT_ARM_1]    = mc.arm_zero[RIGHT] + pos_offset[RIGHT_ARM_1];
    target_pos[LEFT_FINGER_4]  = mc.finger_zero[LEFT] + pos_offset[LEFT_FINGER_4];
    target_pos[LEFT_ARM_3]     = mc.arm_zero[LEFT] + pos_offset[LEFT_ARM_3];
    return 0;
}

static int zdt_x_get_motion_target_at_index(motion_cmd cmd, int index, int32_t target_pos[4])
{
    int32_t pos_offset[4] = {0};
    if (index < 0) {
        return -1;
    }

    int status = get_pos_from_table(pos_offset, index, cmd);
    if (status < 0) {
        return -1;
    }

    target_pos[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] + pos_offset[RIGHT_FINGER_2];
    target_pos[RIGHT_ARM_1]    = mc.arm_zero[RIGHT] + pos_offset[RIGHT_ARM_1];
    target_pos[LEFT_FINGER_4]  = mc.finger_zero[LEFT] + pos_offset[LEFT_FINGER_4];
    target_pos[LEFT_ARM_3]     = mc.arm_zero[LEFT] + pos_offset[LEFT_ARM_3];
    return 0;
}

static void zdt_x_get_current_motion_target(int32_t target_pos[4])
{
    target_pos[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] + mc.finger_offset[RIGHT];
    target_pos[RIGHT_ARM_1]    = mc.arm_zero[RIGHT] + mc.arm_offset[RIGHT];
    target_pos[LEFT_FINGER_4]  = mc.finger_zero[LEFT] + mc.finger_offset[LEFT];
    target_pos[LEFT_ARM_3]     = mc.arm_zero[LEFT] + mc.arm_offset[LEFT];
}

static int zdt_x_restore_coupled_phase_before_retry(
    const int32_t target_pos[4], const int32_t attempt_start_pos[4],
    uint8_t pair_mask, int32_t speed, int32_t accel)
{
    const bool right_pair = pair_mask == (ZDT_X_WAIT_A1 | ZDT_X_WAIT_F2);
    const bool left_pair = pair_mask == (ZDT_X_WAIT_A3 | ZDT_X_WAIT_F4);
    if (!right_pair && !left_pair) {
        ESP_LOGE(TAG, "[motion] coupled retry phase restore invalid mask=0x%02X",
                 (unsigned)pair_mask);
        return -1;
    }

    const int side = right_pair ? RIGHT : LEFT;
    const int arm_idx = right_pair ? RIGHT_ARM_1 : LEFT_ARM_3;
    const int finger_idx = right_pair ? RIGHT_FINGER_2 : LEFT_FINGER_4;
    const uint8_t finger_node = right_pair ?
        RIGHT_FINGER_NODE_ID : LEFT_FINGER_NODE_ID;
    const uint8_t finger_mask = (uint8_t)(1u << finger_idx);
    const int32_t arm_zero = mc.arm_zero[side];
    const int32_t finger_zero = mc.finger_zero[side];

    int32_t current_pos[4] = {0};
    if (motion_read_positions(current_pos) != 0) {
        ESP_LOGE(TAG, "[motion] coupled retry phase restore position read failed");
        return -1;
    }

    const int32_t desired_phase = finger_width_offset_from_motor(
        side, target_pos[finger_idx] - finger_zero,
        target_pos[arm_idx] - arm_zero);
    const int32_t current_phase = finger_width_offset_from_motor(
        side, current_pos[finger_idx] - finger_zero,
        current_pos[arm_idx] - arm_zero);
    const int32_t phase_error = abs(desired_phase - current_phase);
    // This check only gates the abnormal retry path. Allow mild arm drift while
    // the finger restores phase; normal coupled target checks stay unchanged.
    const int32_t phase_tolerance = max(
        mcfg.arm_settle_pos_error,
        (int32_t)lroundf(2.0f * FINGER_DIAGNOSTIC_COUNTS_PER_MM));

    const int64_t arm_total = llabs((int64_t)target_pos[arm_idx] -
                                    attempt_start_pos[arm_idx]);
    const int64_t finger_total = llabs((int64_t)target_pos[finger_idx] -
                                       attempt_start_pos[finger_idx]);
    const int arm_progress = arm_total > 0 ? (int)min(
        1000LL, llabs((int64_t)current_pos[arm_idx] -
                      attempt_start_pos[arm_idx]) * 1000LL / arm_total) : 1000;
    const int finger_progress = finger_total > 0 ? (int)min(
        1000LL, llabs((int64_t)current_pos[finger_idx] -
                      attempt_start_pos[finger_idx]) * 1000LL / finger_total) : 1000;
    const int progress_gap = abs(arm_progress - finger_progress);

    ESP_LOGW(TAG,
             "[motion] coupled retry phase check side=%s progress=(arm=%d.%d%%,finger=%d.%d%%) desired=%ld current=%ld err=%ld limit=%ld",
             side == RIGHT ? "right" : "left",
             arm_progress / 10, arm_progress % 10,
             finger_progress / 10, finger_progress % 10,
             (long)desired_phase, (long)current_phase,
             (long)phase_error, (long)phase_tolerance);

    if (phase_error <= phase_tolerance) {
        return 0;
    }
    if (progress_gap < ZDT_X_COUPLED_PHASE_RESTORE_PROGRESS_GAP_PERMILLE) {
        ESP_LOGW(TAG,
                 "[motion] coupled retry phase restore skipped side=%s progress_gap=%d.%d%% below %d.%d%%; retry pair directly",
                 side == RIGHT ? "right" : "left",
                 progress_gap / 10, progress_gap % 10,
                 ZDT_X_COUPLED_PHASE_RESTORE_PROGRESS_GAP_PERMILLE / 10,
                 ZDT_X_COUPLED_PHASE_RESTORE_PROGRESS_GAP_PERMILLE % 10);
        return 0;
    }
    if (!gripper_phase_is_safe(side, desired_phase,
                               "coupled retry phase restore")) {
        return -1;
    }

    int32_t restore_target[4] = {0};
    memcpy(restore_target, current_pos, sizeof(restore_target));
    restore_target[finger_idx] = finger_zero + finger_motor_offset_from_width(
        side, desired_phase, current_pos[arm_idx] - arm_zero);

    ESP_LOGW(TAG,
             "[motion] coupled retry restore side=%s finger_node=%u pos=%ld target=%ld arm=%ld",
             side == RIGHT ? "right" : "left", (unsigned)finger_node,
             (long)current_pos[finger_idx], (long)restore_target[finger_idx],
             (long)current_pos[arm_idx]);

    if (zdt_x_set_enable_retry(finger_node, true, 3) != 0) {
        return -1;
    }
    int32_t restore_start[4] = {0};
    uint8_t effective_restore_mask = 0;
    if (zdt_x_load_synchronized_targets(
            restore_target, finger_mask, speed, accel,
            current_pos, restore_start, &effective_restore_mask) != 0) {
        return -1;
    }
    if (effective_restore_mask != 0) {
        if (zdt_x_sync_start() != 0) {
            return -1;
        }
        int32_t restore_final[4] = {0};
        if (zdt_x_wait_motion_targets_mask_ex(
                restore_target, mcfg.zdt_x_motion_timeout_ms,
                restore_final, effective_restore_mask,
                false, false, restore_start) != 0) {
            ESP_LOGE(TAG, "[motion] coupled retry phase restore motion failed side=%s",
                     side == RIGHT ? "right" : "left");
            return -1;
        }
    }

    if (motion_read_positions(current_pos) != 0) {
        return -1;
    }
    const int32_t restored_phase = finger_width_offset_from_motor(
        side, current_pos[finger_idx] - finger_zero,
        current_pos[arm_idx] - arm_zero);
    const int32_t restored_error = abs(desired_phase - restored_phase);
    if (restored_error > phase_tolerance) {
        ESP_LOGE(TAG,
                 "[motion] coupled retry phase restore incomplete side=%s desired=%ld actual=%ld err=%ld limit=%ld",
                 side == RIGHT ? "right" : "left",
                 (long)desired_phase, (long)restored_phase,
                 (long)restored_error, (long)phase_tolerance);
        return -1;
    }
    ESP_LOGW(TAG,
             "[motion] coupled retry phase restored side=%s phase=%ld err=%ld",
             side == RIGHT ? "right" : "left",
             (long)restored_phase, (long)restored_error);
    return 0;
}

static int zdt_x_move_motion_target_with_profile_mask_policy(const int32_t target_pos[4],
                                                             int32_t final_pos[4],
                                                             int32_t speed,
                                                             int32_t accel,
                                                             uint8_t wait_mask,
                                                             bool allow_finger_contact,
                                                             bool strict_coupled_pair)
{
    if (!zdt_x_motion_target_gripper_phases_are_safe(target_pos, "motion target")) {
        return -1;
    }
    for (int node_id = 1; node_id <= 4; node_id++) {
        if (zdt_x_set_enable_retry((uint8_t)node_id, true, 3) != 0) {
            return -1;
        }
    }

    const int max_attempts = strict_coupled_pair ?
        ZDT_X_COUPLED_PAIR_RETRY_COUNT + 1 : 1;
    for (int attempt = 0; attempt < max_attempts; attempt++) {
        int32_t start_pos[4] = {0};
        uint8_t effective_wait_mask = 0;
        if (zdt_x_load_synchronized_targets(target_pos, wait_mask,
                                            speed, accel, NULL, start_pos,
                                            &effective_wait_mask) != 0) {
            return -1;
        }
        if (effective_wait_mask == 0) {
            memcpy(final_pos, start_pos, sizeof(start_pos));
            return 0;
        }
        if (zdt_x_sync_start() != 0) {
            return -1;
        }
        if (zdt_x_autonomous_motion_enabled()) {
            if (zdt_x_wait_autonomous_profile(start_pos, target_pos, effective_wait_mask,
                                              speed, accel) != 0) {
                return -1;
            }
            memcpy(final_pos, target_pos, sizeof(start_pos));
            for (int idx = 0; idx < 4; idx++) {
                g_angles[idx] = target_pos[idx];
            }
            mc.finger_offset[RIGHT] = target_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT];
            mc.arm_offset[RIGHT]    = target_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
            mc.finger_offset[LEFT]  = target_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT];
            mc.arm_offset[LEFT]     = target_pos[LEFT_ARM_3] - mc.arm_zero[LEFT];
            return 0;
        }

        const int wait_result = zdt_x_wait_motion_targets_mask_ex(
            target_pos, mcfg.zdt_x_motion_timeout_ms,
            final_pos, effective_wait_mask,
            allow_finger_contact, strict_coupled_pair, start_pos);
        if (wait_result == 0) {
            break;
        }
        if (gripper_stop_requested()) {
            zdt_x_hold_all_axes_current();
            return -1;
        }
        if (strict_coupled_pair && wait_result == ZDT_X_WAIT_COUPLED_RETRY &&
            attempt + 1 < max_attempts) {
            ESP_LOGW(TAG,
                     "[motion] coupled pair startup/progress retry %d/%d mask=0x%02X",
                     attempt + 1, ZDT_X_COUPLED_PAIR_RETRY_COUNT,
                     (unsigned)effective_wait_mask);
            if (zdt_x_stop_axes_mask_immediate(effective_wait_mask) != 0) {
                return -1;
            }
            vTaskDelay(pdMS_TO_TICKS(40));
            if (zdt_x_restore_coupled_phase_before_retry(
                    target_pos, start_pos, wait_mask, speed, accel) != 0) {
                zdt_x_hold_all_axes_current();
                ESP_LOGE(TAG, "[motion] coupled pair phase restore failed before retry");
                return -1;
            }
            continue;
        }
        if (!allow_finger_contact) {
            zdt_x_stop_axes_mask_immediate(effective_wait_mask);
            zdt_x_hold_all_axes_current();
            return -1;
        }
        int32_t relieved_pos[4] = {0};
        if (zdt_x_relieve_stall_load(target_pos, relieved_pos) == 0) {
            memcpy(final_pos, relieved_pos, sizeof(relieved_pos));
        }
        return -1;
    }

    // Refresh all axes so skipped near-target axes use measured positions.
    if (motion_read_positions(final_pos) != 0) {
        return -1;
    }

    mc.finger_offset[RIGHT] = final_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT];
    mc.arm_offset[RIGHT]    = final_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
    mc.finger_offset[LEFT]  = final_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT];
    mc.arm_offset[LEFT]     = final_pos[LEFT_ARM_3] - mc.arm_zero[LEFT];
    return 0;
}

static int zdt_x_move_motion_target_with_profile_mask_ex(const int32_t target_pos[4],
                                                         int32_t final_pos[4],
                                                         int32_t speed,
                                                         int32_t accel,
                                                         uint8_t wait_mask,
                                                         bool allow_finger_contact)
{
    return zdt_x_move_motion_target_with_profile_mask_policy(
        target_pos, final_pos, speed, accel, wait_mask,
        allow_finger_contact, false);
}

static int zdt_x_move_coupled_pair_with_profile(const int32_t target_pos[4],
                                                int32_t final_pos[4],
                                                int32_t speed,
                                                int32_t accel,
                                                uint8_t pair_mask)
{
    if (pair_mask != (ZDT_X_WAIT_A1 | ZDT_X_WAIT_F2) &&
        pair_mask != (ZDT_X_WAIT_A3 | ZDT_X_WAIT_F4)) {
        ESP_LOGE(TAG, "invalid coupled pair mask=0x%02X", (unsigned)pair_mask);
        return -1;
    }
    return zdt_x_move_motion_target_with_profile_mask_policy(
        target_pos, final_pos, speed, accel, pair_mask,
        false, true);
}

static int zdt_x_move_motion_target_with_profile_mask(const int32_t target_pos[4],
                                                      int32_t final_pos[4],
                                                      int32_t speed,
                                                      int32_t accel,
                                                      uint8_t wait_mask)
{
    return zdt_x_move_motion_target_with_profile_mask_ex(
        target_pos, final_pos, speed, accel, wait_mask, true);
}

static int zdt_x_move_motion_target_with_profile_mask_open_overlap(const int32_t target_pos[4],
                                                                   int32_t final_pos[4],
                                                                   int32_t speed, int32_t accel,
                                                                   uint8_t wait_mask,
                                                                   uint8_t open_overlap_mask)
{
    int32_t start_pos[4] = {0};
    uint8_t effective_wait_mask = 0;
    if (zdt_x_autonomous_motion_enabled()) {
        for (uint8_t node_id = 1; node_id <= 4; node_id++) {
            start_pos[node_id - 1] = zdt_x_expected_position(node_id);
        }
    } else if (motion_read_positions(start_pos) != 0) {
        return -1;
    }
    if (!zdt_x_motion_target_gripper_phases_are_safe(target_pos, "overlap motion target")) {
        return -1;
    }

    for (int node_id = 1; node_id <= 4; node_id++) {
        if (zdt_x_set_enable_retry((uint8_t)node_id, true, 3) != 0) {
            return -1;
        }
    }
    // Clearance stages only move the explicitly selected free finger. Loading
    // stale software targets for stationary arms can create tiny CD moves and
    // falsely trip the arm no-progress guard while the finger is opening.
    if (zdt_x_load_synchronized_targets(target_pos, wait_mask,
                                        speed, accel, start_pos, NULL,
                                        &effective_wait_mask) != 0) {
        return -1;
    }
    if (effective_wait_mask == 0) {
        memcpy(final_pos, start_pos, sizeof(start_pos));
        return 0;
    }
    if (zdt_x_sync_start() != 0) {
        return -1;
    }
    if (zdt_x_autonomous_motion_enabled()) {
        if (zdt_x_wait_autonomous_profile(start_pos, target_pos, effective_wait_mask,
                                          speed, accel) != 0) {
            return -1;
        }
        memcpy(final_pos, target_pos, sizeof(start_pos));
        for (int idx = 0; idx < 4; idx++) {
            g_angles[idx] = target_pos[idx];
        }
        mc.finger_offset[RIGHT] = target_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT];
        mc.arm_offset[RIGHT]    = target_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
        mc.finger_offset[LEFT]  = target_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT];
        mc.arm_offset[LEFT]     = target_pos[LEFT_ARM_3] - mc.arm_zero[LEFT];
        return 0;
    }
    if (zdt_x_wait_motion_targets_open_overlap(target_pos, start_pos, mcfg.zdt_x_motion_timeout_ms,
                                               final_pos, effective_wait_mask,
                                               open_overlap_mask & effective_wait_mask) != 0) {
        if (gripper_stop_requested()) {
            zdt_x_hold_all_axes_current();
            return -1;
        }
        int32_t relieved_pos[4] = {0};
        if (zdt_x_relieve_stall_load(target_pos, relieved_pos) == 0) {
            for (int i = 0; i < 4; i++) {
                final_pos[i] = relieved_pos[i];
            }
        }
        return -1;
    }

    // The overlap waiter only updates selected axes. Refresh every axis before
    // updating the software offsets so stationary axes retain their real pose.
    if (motion_read_positions(final_pos) != 0) {
        return -1;
    }

    mc.finger_offset[RIGHT] = final_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT];
    mc.arm_offset[RIGHT]    = final_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
    mc.finger_offset[LEFT]  = final_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT];
    mc.arm_offset[LEFT]     = final_pos[LEFT_ARM_3] - mc.arm_zero[LEFT];
    return 0;
}

static int zdt_x_move_motion_target_with_profile(const int32_t target_pos[4], int32_t final_pos[4],
                                                 int32_t speed, int32_t accel)
{
    return zdt_x_move_motion_target_with_profile_mask(target_pos, final_pos, speed, accel, ZDT_X_WAIT_ALL);
}

static int zdt_x_move_motion_target_fast_with_open_overlap(const int32_t target_pos[4],
                                                           int32_t final_pos[4],
                                                           uint8_t wait_mask,
                                                           uint8_t open_overlap_mask)
{
    return zdt_x_move_motion_target_with_profile_mask_open_overlap(target_pos, final_pos,
                                                                   zdt_x_effective_fast_speed(),
                                                                   zdt_x_effective_fast_accel(),
                                                                   wait_mask,
                                                                   open_overlap_mask);
}

static int zdt_x_move_motion_target(const int32_t target_pos[4], int32_t final_pos[4])
{
    return zdt_x_move_motion_target_with_profile(target_pos, final_pos,
                                                 zdt_x_effective_safe_speed(),
                                                 zdt_x_effective_safe_accel());
}

static int zdt_x_start_motion_target_axes(const int32_t target_pos[4], uint8_t load_mask,
                                          int32_t speed, int32_t accel,
                                          uint8_t *effective_load_mask_out)
{
    if (!zdt_x_motion_target_gripper_phases_are_safe(target_pos, "partial motion target")) {
        return -1;
    }
    for (int node_id = 1; node_id <= 4; node_id++) {
        if ((load_mask & (1u << (node_id - 1))) == 0) {
            continue;
        }
        if (zdt_x_set_enable_retry((uint8_t)node_id, true, 3) != 0) {
            return -1;
        }
    }
    uint8_t effective_load_mask = 0;
    if (zdt_x_load_synchronized_targets(target_pos, load_mask,
                                        speed, accel, NULL, NULL,
                                        &effective_load_mask) != 0) {
        return -1;
    }
    if (effective_load_mask_out != NULL) {
        *effective_load_mask_out = effective_load_mask;
    }
    if (effective_load_mask == 0) {
        return 0;
    }
    return zdt_x_sync_start();
}

static int zdt_x_refine_before_sync_flip(void)
{
    if (zdt_x_autonomous_motion_enabled()) {
        ESP_LOGI(TAG, "[motion] autonomous mode: skip sync-flip position refine");
        return 0;
    }
    const int32_t target_error_limit[4] = {
        (int32_t)(ZDT_X_ENCODER_PER_DEG * 0.35f),
        max(mcfg.arm_settle_pos_error,
            (int32_t)lroundf(FINGER_DIAGNOSTIC_COUNTS_PER_MM)),
        (int32_t)(ZDT_X_ENCODER_PER_DEG * 0.35f),
        max(mcfg.arm_settle_pos_error,
            (int32_t)lroundf(FINGER_DIAGNOSTIC_COUNTS_PER_MM)),
    };
    int32_t target_pos[4] = {0};
    int32_t current_pos[4] = {0};
    int32_t final_pos[4] = {0};
    bool needs_refine = false;

    zdt_x_get_current_motion_target(target_pos);
    if (motion_read_positions(current_pos) != 0) {
        ESP_LOGE(TAG, "ZDT X sync flip precheck failed: position read failed");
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
        mc.finger_offset[RIGHT] = current_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT];
        mc.arm_offset[RIGHT]    = current_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
        mc.finger_offset[LEFT]  = current_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT];
        mc.arm_offset[LEFT]     = current_pos[LEFT_ARM_3] - mc.arm_zero[LEFT];
        return 0;
    }

    ESP_LOGW(TAG,
             "[motion] sync flip pre-refine current=(f2=%ld,a1=%ld,f4=%ld,a3=%ld) target=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
             (long)current_pos[RIGHT_FINGER_2], (long)current_pos[RIGHT_ARM_1],
             (long)current_pos[LEFT_FINGER_4], (long)current_pos[LEFT_ARM_3],
             (long)target_pos[RIGHT_FINGER_2], (long)target_pos[RIGHT_ARM_1],
             (long)target_pos[LEFT_FINGER_4], (long)target_pos[LEFT_ARM_3]);

    if (zdt_x_move_motion_target_with_profile_mask_ex(
            target_pos, final_pos,
            ZDT_X_FINAL_CORRECT_SPEED_DECI_RPM,
            ZDT_X_FINAL_CORRECT_ACCEL_RPM_PER_S,
            ZDT_X_WAIT_ALL, true) != 0) {
        ESP_LOGE(TAG, "ZDT X sync flip pre-refine failed");
        return -1;
    }

    return 0;
}

static int zdt_x_hold_all_axes_current(void)
{
    int32_t held[4] = {0};
    bool ok[4] = {false, false, false, false};
    for (int node_id = 1; node_id <= 4; node_id++) {
        if (zdt_x_hold_current_position((uint8_t)node_id, &held[node_id - 1]) == 0) {
            ok[node_id - 1] = true;
        }
    }

    if ((ok[0] || ok[1] || ok[2] || ok[3]) && zdt_x_sync_start() != 0) {
        ESP_LOGE(TAG, "[motion] failed to trigger held-position targets");
        return -1;
    }

    if (ok[RIGHT_FINGER_2] && ok[RIGHT_ARM_1] && ok[LEFT_FINGER_4] && ok[LEFT_ARM_3]) {
        mc.finger_offset[RIGHT] = held[RIGHT_FINGER_2] - mc.finger_zero[RIGHT];
        mc.arm_offset[RIGHT]    = held[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
        mc.finger_offset[LEFT]  = held[LEFT_FINGER_4] - mc.finger_zero[LEFT];
        mc.arm_offset[LEFT]     = held[LEFT_ARM_3] - mc.arm_zero[LEFT];
    }

    ESP_LOGW(TAG,
             "[motion] ZDT X stall protect hold=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
             (long)held[RIGHT_FINGER_2], (long)held[RIGHT_ARM_1],
             (long)held[LEFT_FINGER_4], (long)held[LEFT_ARM_3]);
    return (ok[RIGHT_FINGER_2] && ok[RIGHT_ARM_1] && ok[LEFT_FINGER_4] && ok[LEFT_ARM_3]) ? 0 : -1;
}

static int zdt_x_refresh_motion_state_from_positions(const char *context)
{
    int32_t current_pos[4] = {0};
    if (motion_read_positions(current_pos) != 0) {
        ESP_LOGE(TAG, "[motion] failed to refresh physical motion state before %s",
                 context != NULL ? context : "motion");
        return -1;
    }

    mc.finger_offset[RIGHT] = current_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT];
    mc.arm_offset[RIGHT]    = current_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
    mc.finger_offset[LEFT]  = current_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT];
    mc.arm_offset[LEFT]     = current_pos[LEFT_ARM_3] - mc.arm_zero[LEFT];
    for (int i = 0; i < 4; i++) {
        g_angles[i] = current_pos[i];
    }

    const int32_t right_phase = finger_width_offset_from_motor(
        RIGHT, mc.finger_offset[RIGHT], mc.arm_offset[RIGHT]);
    const int32_t left_phase = finger_width_offset_from_motor(
        LEFT, mc.finger_offset[LEFT], mc.arm_offset[LEFT]);
    ESP_LOGI(TAG,
             "[motion] physical state refreshed before %s "
             "pos=(f2=%ld,a1=%ld,f4=%ld,a3=%ld) phase=(right=%ld,left=%ld)",
             context != NULL ? context : "motion",
             (long)current_pos[RIGHT_FINGER_2], (long)current_pos[RIGHT_ARM_1],
             (long)current_pos[LEFT_FINGER_4], (long)current_pos[LEFT_ARM_3],
             (long)right_phase, (long)left_phase);
    return 0;
}

static int zdt_x_execute_motion_cmd_direct(motion_cmd cmd, int32_t error[4])
{
    int32_t target_pos[4] = {0};
    int32_t final_pos[4] = {0};
    /*
     * A keep-side clamp may intentionally overlap with the following action.
     * Rebase the twist on measured positions before replacing that in-flight
     * clamp command, otherwise the target can preserve a future clamp phase.
     */
    if (zdt_x_refresh_motion_state_from_positions("direct motion") != 0) {
        return -1;
    }
    if (zdt_x_get_motion_final_target(cmd, target_pos) != 0) {
        ESP_LOGE(TAG, "ZDT X direct motion target build failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    uint8_t direct_wait_mask = ZDT_X_WAIT_ALL;
    if (zdt_x_finger_is_holding_clamp(RIGHT_FINGER_NODE_ID) &&
        abs(target_pos[RIGHT_FINGER_2] - g_angles[RIGHT_FINGER_2]) <= 2) {
        direct_wait_mask &= (uint8_t)~ZDT_X_WAIT_F2;
        ESP_LOGI(TAG,
                 "[motion] direct preserve right clamp node=2 at pos=%ld; skip stationary finger command",
                 (long)g_angles[RIGHT_FINGER_2]);
    }
    if (zdt_x_finger_is_holding_clamp(LEFT_FINGER_NODE_ID) &&
        abs(target_pos[LEFT_FINGER_4] - g_angles[LEFT_FINGER_4]) <= 2) {
        direct_wait_mask &= (uint8_t)~ZDT_X_WAIT_F4;
        ESP_LOGI(TAG,
                 "[motion] direct preserve left clamp node=4 at pos=%ld; skip stationary finger command",
                 (long)g_angles[LEFT_FINGER_4]);
    }

    const uint32_t right_release_count_before =
        g_zdt_x_finger_release_accept_count[RIGHT_FINGER_2];
    const uint32_t left_release_count_before =
        g_zdt_x_finger_release_accept_count[LEFT_FINGER_4];

    int32_t profile_speed = zdt_x_effective_safe_speed();
    int32_t profile_accel = zdt_x_effective_safe_accel();

    ESP_LOGW(TAG,
             "[motion] ZDT X direct cmd=0x%02X profile=(speed=%ld,accel=%ld) target=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
             cmd.cmd,
             (long)profile_speed, (long)profile_accel,
             (long)target_pos[RIGHT_FINGER_2], (long)target_pos[RIGHT_ARM_1],
             (long)target_pos[LEFT_FINGER_4], (long)target_pos[LEFT_ARM_3]);

    if (zdt_x_move_motion_target_with_profile_mask_ex(
            target_pos, final_pos, profile_speed, profile_accel,
            direct_wait_mask, true) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X direct motion failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    for (int i = 0; i < 4; i++) {
        error[i] = abs(target_pos[i] - final_pos[i]);
    }

    const int32_t max_direct_finger_error = 2 * FINGER_DIAGNOSTIC_COUNTS_PER_MM;
    const bool right_release_accepted =
        g_zdt_x_finger_release_accept_count[RIGHT_FINGER_2] !=
        right_release_count_before;
    const bool left_release_accepted =
        g_zdt_x_finger_release_accept_count[LEFT_FINGER_4] !=
        left_release_count_before;
    if (right_release_accepted && error[RIGHT_FINGER_2] > max_direct_finger_error) {
        ESP_LOGW(TAG,
                 "[motion] direct right release clearance accepted node=2 target_error=%ld; preserve measured position",
                 (long)error[RIGHT_FINGER_2]);
    }
    if (left_release_accepted && error[LEFT_FINGER_4] > max_direct_finger_error) {
        ESP_LOGW(TAG,
                 "[motion] direct left release clearance accepted node=4 target_error=%ld; preserve measured position",
                 (long)error[LEFT_FINGER_4]);
    }
    if ((error[RIGHT_FINGER_2] > max_direct_finger_error &&
         !zdt_x_finger_is_holding_clamp(RIGHT_FINGER_NODE_ID) &&
         !right_release_accepted) ||
        (error[LEFT_FINGER_4] > max_direct_finger_error &&
         !zdt_x_finger_is_holding_clamp(LEFT_FINGER_NODE_ID) &&
         !left_release_accepted)) {
        ESP_LOGW(TAG,
                 "[motion] ZDT X finger stall protect: err_f2=%ld err_f4=%ld",
                 (long)error[RIGHT_FINGER_2], (long)error[LEFT_FINGER_4]);
        zdt_x_hold_all_axes_current();
        return -1;
    }

    const int32_t max_arm_error = (int32_t)(ZDT_X_ENCODER_PER_DEG * 15.0f);
    if (error[RIGHT_ARM_1] > max_arm_error || error[LEFT_ARM_3] > max_arm_error) {
        ESP_LOGW(TAG,
                 "[motion] ZDT X arm stall protect: err_a1=%ld err_a3=%ld",
                 (long)error[RIGHT_ARM_1], (long)error[LEFT_ARM_3]);
        zdt_x_hold_all_axes_current();
        return -1;
    }
    return 0;
}

static int zdt_x_clamp_side_before_arm_back(int keep_side);

static int zdt_x_unload_open_limit_before_coupled_move(
    int side, int32_t final_arm_target, int32_t final_pos[4])
{
    const int arm_idx = side == RIGHT ? RIGHT_ARM_1 : LEFT_ARM_3;
    const uint8_t arm_wait_mask = side == RIGHT ? ZDT_X_WAIT_A1 : ZDT_X_WAIT_A3;
    int32_t lead_target[4] = {0};

    if (motion_read_positions(lead_target) != 0) {
        ESP_LOGE(TAG,
                 "ZDT X coupled open-limit unload cannot read side=%s positions",
                 side == RIGHT ? "right" : "left");
        return -1;
    }

    const int32_t start_arm_pos = lead_target[arm_idx];
    const int32_t remaining = final_arm_target - start_arm_pos;
    if (abs(remaining) <= mcfg.arm_settle_pos_error) {
        memcpy(final_pos, lead_target, sizeof(lead_target));
        return 0;
    }

    const int32_t lead_magnitude =
        min(abs(remaining), ZDT_X_COUPLED_OPEN_ARM_LEAD_COUNTS);
    lead_target[arm_idx] += remaining > 0 ? lead_magnitude : -lead_magnitude;

    ESP_LOGW(TAG,
             "[motion] coupled open-limit unload side=%s arm_node=%d "
             "lead=%ld remaining=%ld start=%ld target=%ld",
             side == RIGHT ? "right" : "left", arm_idx + 1,
             (long)(lead_target[arm_idx] - start_arm_pos), (long)remaining,
             (long)start_arm_pos,
             (long)lead_target[arm_idx]);

    /*
     * A finger sitting exactly on its mechanical-open limit can terminate its
     * next CD command before the coupled arm has moved far enough to unload the
     * stop. Move the arm by one degree first, then start the measured remaining
     * arm/finger pair. The small lead creates room without replacing the
     * coupled motion or weakening its progress checks.
     */
    return zdt_x_move_motion_target_with_profile_mask_ex(
        lead_target, final_pos,
        zdt_x_effective_safe_speed(), zdt_x_effective_safe_accel(),
        arm_wait_mask, false);
}

static int zdt_x_execute_flip_cmd_staged(motion_cmd cmd, int32_t error[4])
{
    int32_t final_target[4] = {0};
    int32_t stage_target[4] = {0};
    int32_t final_pos[4] = {0};

    if (zdt_x_clamp_side_before_arm_back(cmd.left_right) != 0) {
        ESP_LOGE(TAG, "ZDT X staged flip aborted before clearance: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (zdt_x_get_motion_final_target(cmd, final_target) != 0) {
        ESP_LOGE(TAG, "ZDT X staged flip target build failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    vTaskDelay(pdMS_TO_TICKS(mcfg.motion_stage_delay_ms));
    zdt_x_get_current_motion_target(stage_target);
    if (cmd.left_right == RIGHT) {
        stage_target[LEFT_FINGER_4] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, 0, mc.arm_offset[LEFT]);
    } else {
        stage_target[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, 0, mc.arm_offset[RIGHT]);
    }

    ESP_LOGW(TAG,
             "[motion] staged flip clearance cmd=0x%02X target=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
             cmd.cmd,
             (long)stage_target[RIGHT_FINGER_2], (long)stage_target[RIGHT_ARM_1],
             (long)stage_target[LEFT_FINGER_4], (long)stage_target[LEFT_ARM_3]);
    uint8_t clearance_open_mask = cmd.left_right == RIGHT ? ZDT_X_WAIT_F4 : ZDT_X_WAIT_F2;
    if (zdt_x_move_motion_target_with_profile_mask_ex(
            stage_target, final_pos,
            zdt_x_effective_fast_speed(), zdt_x_effective_fast_accel(),
            clearance_open_mask, true) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X staged flip clearance failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }
    if (zdt_x_stop_clearance_release(clearance_open_mask, final_pos) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X staged flip clearance stop failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    const int free_side = cmd.left_right == RIGHT ? LEFT : RIGHT;
    vTaskDelay(pdMS_TO_TICKS(mcfg.motion_stage_delay_ms));

    int32_t arm_stage_target[4] = {0};
    if (cmd.type == TYPE_FLIP_ADJUST) {
        zdt_x_get_current_motion_target(arm_stage_target);
        const int32_t open_phase = finger_width_offset_from_motor(
            free_side, mc.finger_offset[free_side], mc.arm_offset[free_side]);
        const int free_arm_idx =
            free_side == RIGHT ? RIGHT_ARM_1 : LEFT_ARM_3;
        if (zdt_x_unload_open_limit_before_coupled_move(
                free_side, final_target[free_arm_idx], final_pos) != 0) {
            zdt_x_hold_all_axes_current();
            ESP_LOGE(TAG,
                     "ZDT X staged flip coupled open-limit unload failed: cmd=0x%02X",
                     cmd.cmd);
            return -1;
        }
        zdt_x_get_current_motion_target(arm_stage_target);
        if (cmd.left_right == RIGHT) {
            arm_stage_target[LEFT_ARM_3] = final_target[LEFT_ARM_3];
            arm_stage_target[LEFT_FINGER_4] = mc.finger_zero[LEFT] +
                finger_motor_offset_from_width(
                    LEFT, open_phase,
                    arm_stage_target[LEFT_ARM_3] - mc.arm_zero[LEFT]);
        } else {
            arm_stage_target[RIGHT_ARM_1] = final_target[RIGHT_ARM_1];
            arm_stage_target[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] +
                finger_motor_offset_from_width(
                    RIGHT, open_phase,
                    arm_stage_target[RIGHT_ARM_1] - mc.arm_zero[RIGHT]);
        }

        ESP_LOGW(TAG,
                 "[motion] staged flip coupled free arm cmd=0x%02X "
                 "open_phase=%ld target=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
                 cmd.cmd,
                 (long)open_phase,
                 (long)arm_stage_target[RIGHT_FINGER_2], (long)arm_stage_target[RIGHT_ARM_1],
                 (long)arm_stage_target[LEFT_FINGER_4], (long)arm_stage_target[LEFT_ARM_3]);
        const uint8_t free_pair_wait_mask = free_side == RIGHT ?
            (ZDT_X_WAIT_F2 | ZDT_X_WAIT_A1) :
            (ZDT_X_WAIT_F4 | ZDT_X_WAIT_A3);
        if (zdt_x_move_coupled_pair_with_profile(
                arm_stage_target, final_pos,
                zdt_x_effective_fast_speed(),
                zdt_x_effective_fast_accel(),
                free_pair_wait_mask) != 0) {
            zdt_x_hold_all_axes_current();
            ESP_LOGE(TAG, "ZDT X staged flip coupled free arm failed: cmd=0x%02X", cmd.cmd);
            return -1;
        }

        vTaskDelay(pdMS_TO_TICKS(mcfg.motion_stage_delay_ms));
    }

    zdt_x_get_current_motion_target(arm_stage_target);
    if (cmd.left_right == RIGHT) {
        const int32_t held_phase = finger_width_offset_from_motor(
            RIGHT, mc.finger_offset[RIGHT], mc.arm_offset[RIGHT]);
        const int32_t final_arm_offset = final_target[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
        arm_stage_target[RIGHT_ARM_1] = final_target[RIGHT_ARM_1];
        arm_stage_target[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, held_phase, final_arm_offset);
        ESP_LOGI(TAG,
                 "[motion] staged flip preserve right gripper phase=%ld after clearance",
                 (long)held_phase);
    } else {
        const int32_t held_phase = finger_width_offset_from_motor(
            LEFT, mc.finger_offset[LEFT], mc.arm_offset[LEFT]);
        const int32_t final_arm_offset = final_target[LEFT_ARM_3] - mc.arm_zero[LEFT];
        arm_stage_target[LEFT_ARM_3] = final_target[LEFT_ARM_3];
        arm_stage_target[LEFT_FINGER_4] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, held_phase, final_arm_offset);
        ESP_LOGI(TAG,
                 "[motion] staged flip preserve left gripper phase=%ld after clearance",
                 (long)held_phase);
    }

    ESP_LOGW(TAG,
             "[motion] staged flip active arm cmd=0x%02X target=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
             cmd.cmd,
             (long)arm_stage_target[RIGHT_FINGER_2], (long)arm_stage_target[RIGHT_ARM_1],
             (long)arm_stage_target[LEFT_FINGER_4], (long)arm_stage_target[LEFT_ARM_3]);
    const uint8_t active_arm_wait_mask = cmd.left_right == RIGHT ?
        (ZDT_X_WAIT_F2 | ZDT_X_WAIT_A1) :
        (ZDT_X_WAIT_F4 | ZDT_X_WAIT_A3);
    const uint32_t right_release_count_before =
        g_zdt_x_finger_release_accept_count[RIGHT_FINGER_2];
    const uint32_t left_release_count_before =
        g_zdt_x_finger_release_accept_count[LEFT_FINGER_4];
    if (zdt_x_move_motion_target_with_profile_mask_ex(
            arm_stage_target, final_pos,
            zdt_x_effective_safe_speed(), zdt_x_effective_safe_accel(),
            active_arm_wait_mask, true) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X staged flip active arm failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    for (int i = 0; i < 4; i++) {
        error[i] = abs(arm_stage_target[i] - final_pos[i]);
    }

    const int32_t max_direct_finger_error = 2 * FINGER_DIAGNOSTIC_COUNTS_PER_MM;
    const bool right_active_contact =
        cmd.left_right == RIGHT &&
        zdt_x_finger_has_accepted_contact(RIGHT_FINGER_NODE_ID);
    const bool left_active_contact =
        cmd.left_right == LEFT &&
        zdt_x_finger_has_accepted_contact(LEFT_FINGER_NODE_ID);
    const bool right_release_accepted =
        g_zdt_x_finger_release_accept_count[RIGHT_FINGER_2] !=
        right_release_count_before;
    const bool left_release_accepted =
        g_zdt_x_finger_release_accept_count[LEFT_FINGER_4] !=
        left_release_count_before;
    if (right_active_contact && error[RIGHT_FINGER_2] > max_direct_finger_error) {
        ESP_LOGW(TAG,
                 "[motion] staged flip active-side contact accepted side=right "
                 "node=2 target_error=%ld; preserve current-limited clamp",
                 (long)error[RIGHT_FINGER_2]);
    }
    if (left_active_contact && error[LEFT_FINGER_4] > max_direct_finger_error) {
        ESP_LOGW(TAG,
                 "[motion] staged flip active-side contact accepted side=left "
                 "node=4 target_error=%ld; preserve current-limited clamp",
                 (long)error[LEFT_FINGER_4]);
    }
    if (right_release_accepted && error[RIGHT_FINGER_2] > max_direct_finger_error) {
        ESP_LOGW(TAG,
                 "[motion] staged flip right release clearance accepted node=2 target_error=%ld; preserve measured position",
                 (long)error[RIGHT_FINGER_2]);
    }
    if (left_release_accepted && error[LEFT_FINGER_4] > max_direct_finger_error) {
        ESP_LOGW(TAG,
                 "[motion] staged flip left release clearance accepted node=4 target_error=%ld; preserve measured position",
                 (long)error[LEFT_FINGER_4]);
    }
    if ((error[RIGHT_FINGER_2] > max_direct_finger_error &&
         !zdt_x_finger_is_holding_clamp(RIGHT_FINGER_NODE_ID) &&
         !right_active_contact &&
         !right_release_accepted) ||
        (error[LEFT_FINGER_4] > max_direct_finger_error &&
         !zdt_x_finger_is_holding_clamp(LEFT_FINGER_NODE_ID) &&
         !left_active_contact &&
         !left_release_accepted)) {
        ESP_LOGW(TAG,
                 "[motion] ZDT X staged flip finger stall protect: err_f2=%ld err_f4=%ld",
                 (long)error[RIGHT_FINGER_2], (long)error[LEFT_FINGER_4]);
        zdt_x_hold_all_axes_current();
        return -1;
    }

    const int32_t max_arm_error = (int32_t)(ZDT_X_ENCODER_PER_DEG * 15.0f);
    if (error[RIGHT_ARM_1] > max_arm_error || error[LEFT_ARM_3] > max_arm_error) {
        ESP_LOGW(TAG,
                 "[motion] ZDT X staged flip arm stall protect: err_a1=%ld err_a3=%ld",
                 (long)error[RIGHT_ARM_1], (long)error[LEFT_ARM_3]);
        zdt_x_hold_all_axes_current();
        return -1;
    }
    return 0;
}

static int zdt_x_execute_flip_cmd_sync(motion_cmd cmd, int32_t error[4])
{
    int32_t final_target[4] = {0};
    int32_t stage_target[4] = {0};
    int32_t sync_target[4] = {0};
    int32_t final_pos[4] = {0};

    if (zdt_x_refine_before_sync_flip() != 0) {
        ESP_LOGE(TAG, "ZDT X sync flip aborted before refine: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (zdt_x_clamp_side_before_arm_back(cmd.left_right) != 0) {
        ESP_LOGE(TAG, "ZDT X sync flip aborted before clearance: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (zdt_x_get_motion_final_target(cmd, final_target) != 0) {
        ESP_LOGE(TAG, "ZDT X sync flip target build failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    zdt_x_get_current_motion_target(stage_target);
    if (cmd.left_right == RIGHT) {
        stage_target[LEFT_FINGER_4] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, 0, mc.arm_offset[LEFT]);
    } else {
        stage_target[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, 0, mc.arm_offset[RIGHT]);
    }

    ESP_LOGW(TAG,
             "[motion] sync flip clearance cmd=0x%02X target=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
             cmd.cmd,
             (long)stage_target[RIGHT_FINGER_2], (long)stage_target[RIGHT_ARM_1],
             (long)stage_target[LEFT_FINGER_4], (long)stage_target[LEFT_ARM_3]);
    uint8_t clearance_open_mask = cmd.left_right == RIGHT ? ZDT_X_WAIT_F4 : ZDT_X_WAIT_F2;
    if (zdt_x_move_motion_target_with_profile_mask_ex(
            stage_target, final_pos,
            zdt_x_effective_fast_speed(), zdt_x_effective_fast_accel(),
            clearance_open_mask, true) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X sync flip clearance failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }
    if (zdt_x_stop_clearance_release(clearance_open_mask, final_pos) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X sync flip clearance stop failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    const int free_side = cmd.left_right == RIGHT ? LEFT : RIGHT;
    if (motion_read_positions(final_pos) != 0) {
        zdt_x_hold_all_axes_current();
        return -1;
    }

    for (int i = 0; i < 4; i++) {
        sync_target[i] = final_pos[i];
    }
    if (cmd.left_right == RIGHT) {
        int32_t active_delta = final_target[RIGHT_ARM_1] - final_pos[RIGHT_ARM_1];
        const int32_t active_phase = finger_width_offset_from_motor(
            RIGHT,
            final_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT],
            final_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT]);
        const int32_t free_phase = finger_width_offset_from_motor(
            LEFT,
            final_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT],
            final_pos[LEFT_ARM_3] - mc.arm_zero[LEFT]);
        const int32_t final_arm_offset = final_target[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
        sync_target[RIGHT_ARM_1] = final_target[RIGHT_ARM_1];
        sync_target[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, active_phase, final_arm_offset);
        sync_target[LEFT_ARM_3] = final_pos[LEFT_ARM_3] - active_delta;
        sync_target[LEFT_FINGER_4] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, free_phase,
                                           sync_target[LEFT_ARM_3] - mc.arm_zero[LEFT]);
        ESP_LOGW(TAG,
                 "[motion] sync flip coupled active=right delta=%ld free_delta=%ld "
                 "phase=(active=%ld,free=%ld)",
                 (long)active_delta,
                 (long)(sync_target[LEFT_ARM_3] - final_pos[LEFT_ARM_3]),
                 (long)active_phase, (long)free_phase);
    } else {
        int32_t active_delta = final_target[LEFT_ARM_3] - final_pos[LEFT_ARM_3];
        const int32_t active_phase = finger_width_offset_from_motor(
            LEFT,
            final_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT],
            final_pos[LEFT_ARM_3] - mc.arm_zero[LEFT]);
        const int32_t free_phase = finger_width_offset_from_motor(
            RIGHT,
            final_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT],
            final_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT]);
        const int32_t final_arm_offset = final_target[LEFT_ARM_3] - mc.arm_zero[LEFT];
        sync_target[LEFT_ARM_3] = final_target[LEFT_ARM_3];
        sync_target[LEFT_FINGER_4] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, active_phase, final_arm_offset);
        sync_target[RIGHT_ARM_1] = final_pos[RIGHT_ARM_1] - active_delta;
        sync_target[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, free_phase,
                                           sync_target[RIGHT_ARM_1] - mc.arm_zero[RIGHT]);
        ESP_LOGW(TAG,
                 "[motion] sync flip coupled active=left delta=%ld free_delta=%ld "
                 "phase=(active=%ld,free=%ld)",
                 (long)active_delta,
                 (long)(sync_target[RIGHT_ARM_1] - final_pos[RIGHT_ARM_1]),
                 (long)active_phase, (long)free_phase);
    }

    if (!sync_flip_path_is_safe(final_pos[RIGHT_ARM_1], final_pos[LEFT_ARM_3],
                                sync_target[RIGHT_ARM_1], sync_target[LEFT_ARM_3],
                                free_side)) {
        ESP_LOGE(TAG,
                 "ZDT X sync flip rejected by path safety: active=%s free=%s start=(a1=%ld,a3=%ld) target=(a1=%ld,a3=%ld)",
                 cmd.left_right == RIGHT ? "right" : "left",
                 free_side == RIGHT ? "right" : "left",
                  (long)final_pos[RIGHT_ARM_1], (long)final_pos[LEFT_ARM_3],
                  (long)sync_target[RIGHT_ARM_1], (long)sync_target[LEFT_ARM_3]);
        zdt_x_hold_all_axes_current();
        return -1;
    }

    ESP_LOGW(TAG,
             "[motion] sync flip opposite-arm cmd=0x%02X target=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
             cmd.cmd,
             (long)sync_target[RIGHT_FINGER_2], (long)sync_target[RIGHT_ARM_1],
             (long)sync_target[LEFT_FINGER_4], (long)sync_target[LEFT_ARM_3]);
    if (zdt_x_move_motion_target_with_profile_mask_ex(
            sync_target, final_pos,
            zdt_x_effective_safe_speed(),
            zdt_x_effective_safe_accel(),
            ZDT_X_WAIT_ALL, true) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X sync flip opposite-arm failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    for (int i = 0; i < 4; i++) {
        error[i] = abs(sync_target[i] - final_pos[i]);
    }
    return 0;
}

static int zdt_x_execute_flip_cmd_sync_delayed(motion_cmd cmd, int32_t error[4])
{
    const int free_side = cmd.left_right;
    const int active_side = (free_side == RIGHT) ? LEFT : RIGHT;
    motion_cmd target_cmd = cmd;
    target_cmd.left_right = active_side;
    int32_t final_target[4] = {0};
    int32_t stage_target[4] = {0};
    int32_t sync_target[4] = {0};
    int32_t final_pos[4] = {0};

    if (zdt_x_refine_before_sync_flip() != 0) {
        ESP_LOGE(TAG, "ZDT X delayed sync flip aborted before refine: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (zdt_x_clamp_side_before_arm_back(active_side) != 0) {
        ESP_LOGE(TAG, "ZDT X delayed sync flip aborted before clearance: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (zdt_x_get_motion_final_target(target_cmd, final_target) != 0) {
        ESP_LOGE(TAG, "ZDT X delayed sync flip target build failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    zdt_x_get_current_motion_target(stage_target);
    if (free_side == RIGHT) {
        stage_target[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, 0, mc.arm_offset[RIGHT]);
    } else {
        stage_target[LEFT_FINGER_4] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, 0, mc.arm_offset[LEFT]);
    }

    ESP_LOGW(TAG,
             "[motion] delayed sync flip clearance cmd=0x%02X free=%s active=%s target=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
             cmd.cmd,
             free_side == RIGHT ? "right" : "left",
             active_side == RIGHT ? "right" : "left",
             (long)stage_target[RIGHT_FINGER_2], (long)stage_target[RIGHT_ARM_1],
             (long)stage_target[LEFT_FINGER_4], (long)stage_target[LEFT_ARM_3]);
    uint8_t clearance_open_mask = free_side == RIGHT ? ZDT_X_WAIT_F2 : ZDT_X_WAIT_F4;
    if (zdt_x_move_motion_target_with_profile_mask_ex(
            stage_target, final_pos,
            zdt_x_effective_fast_speed(), zdt_x_effective_fast_accel(),
            clearance_open_mask, true) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X delayed sync flip clearance failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }
    if (zdt_x_stop_clearance_release(clearance_open_mask, final_pos) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X delayed sync flip clearance stop failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (motion_read_positions(final_pos) != 0) {
        zdt_x_hold_all_axes_current();
        return -1;
    }

    for (int i = 0; i < 4; i++) {
        sync_target[i] = final_pos[i];
    }
    if (active_side == RIGHT) {
        int32_t active_delta = final_target[RIGHT_ARM_1] - final_pos[RIGHT_ARM_1];
        const int32_t active_phase = finger_width_offset_from_motor(
            RIGHT,
            final_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT],
            final_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT]);
        const int32_t free_phase = finger_width_offset_from_motor(
            LEFT,
            final_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT],
            final_pos[LEFT_ARM_3] - mc.arm_zero[LEFT]);
        const int32_t final_arm_offset = final_target[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
        sync_target[RIGHT_ARM_1] = final_target[RIGHT_ARM_1];
        sync_target[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, active_phase, final_arm_offset);
        sync_target[LEFT_ARM_3] = (cmd.dir == DIR_180) ?
            calculate_arm_home_equivalent_target(final_pos[LEFT_ARM_3], mc.arm_zero[LEFT]) :
            final_pos[LEFT_ARM_3] - active_delta;
        sync_target[LEFT_FINGER_4] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, free_phase,
                                           sync_target[LEFT_ARM_3] - mc.arm_zero[LEFT]);
        ESP_LOGW(TAG,
                 "[motion] delayed sync flip coupled active=right "
                 "phase=(active=%ld,free=%ld)",
                 (long)active_phase, (long)free_phase);
    } else {
        int32_t active_delta = final_target[LEFT_ARM_3] - final_pos[LEFT_ARM_3];
        const int32_t active_phase = finger_width_offset_from_motor(
            LEFT,
            final_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT],
            final_pos[LEFT_ARM_3] - mc.arm_zero[LEFT]);
        const int32_t free_phase = finger_width_offset_from_motor(
            RIGHT,
            final_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT],
            final_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT]);
        const int32_t final_arm_offset = final_target[LEFT_ARM_3] - mc.arm_zero[LEFT];
        sync_target[LEFT_ARM_3] = final_target[LEFT_ARM_3];
        sync_target[LEFT_FINGER_4] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, active_phase, final_arm_offset);
        sync_target[RIGHT_ARM_1] = (cmd.dir == DIR_180) ?
            calculate_arm_home_equivalent_target(final_pos[RIGHT_ARM_1], mc.arm_zero[RIGHT]) :
            final_pos[RIGHT_ARM_1] - active_delta;
        sync_target[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, free_phase,
                                           sync_target[RIGHT_ARM_1] - mc.arm_zero[RIGHT]);
        ESP_LOGW(TAG,
                 "[motion] delayed sync flip coupled active=left "
                 "phase=(active=%ld,free=%ld)",
                 (long)active_phase, (long)free_phase);
    }

    bool path_safe = false;
    if (cmd.dir == DIR_180) {
        int32_t free_offset = (free_side == RIGHT) ?
            final_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT] :
            final_pos[LEFT_ARM_3] - mc.arm_zero[LEFT];
        int32_t active_offset = (active_side == RIGHT) ?
            final_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT] :
            final_pos[LEFT_ARM_3] - mc.arm_zero[LEFT];
        path_safe = arm_offset_is_near_quarter_turn(free_offset) &&
                    arm_offset_is_near_home(active_offset);
        if (!path_safe) {
            ESP_LOGW(TAG,
                     "[motion] delayed sync flip 180 unsafe start free=%ld active=%ld",
                     (long)free_offset, (long)active_offset);
        }
    } else {
        path_safe = sync_flip_path_is_safe(final_pos[RIGHT_ARM_1], final_pos[LEFT_ARM_3],
                                           sync_target[RIGHT_ARM_1], sync_target[LEFT_ARM_3],
                                           free_side);
    }

    if (!path_safe) {
        ESP_LOGE(TAG,
                 "ZDT X delayed sync flip rejected by path safety: active=%s free=%s start=(a1=%ld,a3=%ld) target=(a1=%ld,a3=%ld)",
                 active_side == RIGHT ? "right" : "left",
                 free_side == RIGHT ? "right" : "left",
                  (long)final_pos[RIGHT_ARM_1], (long)final_pos[LEFT_ARM_3],
                  (long)sync_target[RIGHT_ARM_1], (long)sync_target[LEFT_ARM_3]);
        zdt_x_hold_all_axes_current();
        return -1;
    }

    const uint8_t free_mask = (free_side == RIGHT) ?
        (ZDT_X_WAIT_F2 | ZDT_X_WAIT_A1) :
        (ZDT_X_WAIT_F4 | ZDT_X_WAIT_A3);
    const uint8_t active_mask = (active_side == RIGHT) ?
        (ZDT_X_WAIT_F2 | ZDT_X_WAIT_A1) :
        (ZDT_X_WAIT_F4 | ZDT_X_WAIT_A3);
    const int32_t free_profile_speed = zdt_x_effective_fast_speed();
    const int32_t free_profile_accel = zdt_x_effective_fast_accel();
    const int32_t active_profile_speed = zdt_x_effective_safe_speed();
    const int32_t active_profile_accel = zdt_x_effective_safe_accel();
    uint8_t free_effective_mask = 0;
    uint8_t active_effective_mask = 0;
    int32_t autonomous_start[4] = {0};
    if (zdt_x_autonomous_motion_enabled()) {
        zdt_x_get_current_motion_target(autonomous_start);
    }

    ESP_LOGW(TAG,
             "[motion] delayed sync flip free-first cmd=0x%02X delay=%dms target=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
             cmd.cmd, ZDT_X_SYNC_FLIP_ACTIVE_DELAY_MS,
             (long)sync_target[RIGHT_FINGER_2], (long)sync_target[RIGHT_ARM_1],
             (long)sync_target[LEFT_FINGER_4], (long)sync_target[LEFT_ARM_3]);
    if (zdt_x_start_motion_target_axes(sync_target, free_mask,
                                       free_profile_speed, free_profile_accel,
                                       &free_effective_mask) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X delayed sync flip free start failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    vTaskDelay(pdMS_TO_TICKS(ZDT_X_SYNC_FLIP_ACTIVE_DELAY_MS));

    if (zdt_x_start_motion_target_axes(sync_target, active_mask,
                                       active_profile_speed, active_profile_accel,
                                       &active_effective_mask) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X delayed sync flip active start failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    const uint8_t effective_wait_mask = free_effective_mask | active_effective_mask;
    if (zdt_x_autonomous_motion_enabled()) {
        if (effective_wait_mask != 0 &&
            zdt_x_wait_autonomous_profile(autonomous_start, sync_target,
                                           effective_wait_mask,
                                           active_profile_speed,
                                           active_profile_accel) != 0) {
            zdt_x_hold_all_axes_current();
            return -1;
        }
        memcpy(final_pos, sync_target, sizeof(final_pos));
        for (int idx = 0; idx < 4; idx++) {
            g_angles[idx] = sync_target[idx];
        }
    } else if (effective_wait_mask != 0 &&
               zdt_x_wait_motion_targets_mask_ex(
                   sync_target, mcfg.zdt_x_motion_timeout_ms,
                   final_pos, effective_wait_mask,
                   true, false, NULL) != 0) {
        zdt_x_stop_all_axes_immediate();
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X delayed sync flip wait failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (!zdt_x_autonomous_motion_enabled() && motion_read_positions(final_pos) != 0) {
        ESP_LOGE(TAG, "ZDT X delayed sync flip final position refresh failed: cmd=0x%02X", cmd.cmd);
        zdt_x_hold_all_axes_current();
        return -1;
    }
    mc.finger_offset[RIGHT] = final_pos[RIGHT_FINGER_2] - mc.finger_zero[RIGHT];
    mc.arm_offset[RIGHT] = final_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT];
    mc.finger_offset[LEFT] = final_pos[LEFT_FINGER_4] - mc.finger_zero[LEFT];
    mc.arm_offset[LEFT] = final_pos[LEFT_ARM_3] - mc.arm_zero[LEFT];

    for (int i = 0; i < 4; i++) {
        error[i] = abs(sync_target[i] - final_pos[i]);
    }
    return 0;
}

static int zdt_x_execute_motion_cmd_waypoints(motion_cmd cmd, int32_t error[4])
{
    int last_index = get_motion_table_last_index(cmd);
    if (last_index < 0) {
        ESP_LOGE(TAG, "ZDT X waypoint target build failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    int32_t final_target[4] = {0};
    int32_t final_pos[4] = {0};
    int step = max(1, last_index / 10);
    const int32_t base_finger_offset[2] = {mc.finger_offset[RIGHT], mc.finger_offset[LEFT]};
    const int32_t base_arm_offset[2] = {mc.arm_offset[RIGHT], mc.arm_offset[LEFT]};

    ESP_LOGW(TAG, "[motion] ZDT X waypoint cmd=0x%02X last_index=%d step=%d",
             cmd.cmd, last_index, step);

    if (cmd.type == TYPE_ARM_BACK) {
        int32_t preopen_target[4] = {
            mc.finger_zero[RIGHT] + mc.finger_offset[RIGHT],
            mc.arm_zero[RIGHT] + mc.arm_offset[RIGHT],
            mc.finger_zero[LEFT] + mc.finger_offset[LEFT],
            mc.arm_zero[LEFT] + mc.arm_offset[LEFT],
        };
        if (cmd.left_right == RIGHT) {
            preopen_target[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] +
                finger_motor_offset_from_width(RIGHT, 0, mc.arm_offset[RIGHT]);
        } else {
            preopen_target[LEFT_FINGER_4] = mc.finger_zero[LEFT] +
                finger_motor_offset_from_width(LEFT, 0, mc.arm_offset[LEFT]);
        }
        ESP_LOGW(TAG,
                 "[motion] ARM_BACK pre-open to gh zero width target=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
                 (long)preopen_target[RIGHT_FINGER_2], (long)preopen_target[RIGHT_ARM_1],
                 (long)preopen_target[LEFT_FINGER_4], (long)preopen_target[LEFT_ARM_3]);
        uint8_t preopen_open_mask = cmd.left_right == RIGHT ? ZDT_X_WAIT_F2 : ZDT_X_WAIT_F4;
        if (zdt_x_move_motion_target_fast_with_open_overlap(preopen_target, final_pos,
                                                            preopen_open_mask,
                                                            preopen_open_mask) != 0) {
            zdt_x_hold_all_axes_current();
            ESP_LOGE(TAG, "ZDT X arm-back pre-open failed: cmd=0x%02X", cmd.cmd);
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
        if (zdt_x_get_motion_target_at_index(cmd, idx, target_pos) != 0) {
            ESP_LOGE(TAG, "ZDT X waypoint target failed: cmd=0x%02X idx=%d", cmd.cmd, idx);
            return -1;
        }
        if (idx == 0 ||
            idx == last_index ||
            idx + step > last_index ||
            idx == step ||
            idx % (step * 3) == 0) {
            ESP_LOGW(TAG,
                     "[motion] waypoint idx=%d target=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
                     idx,
                     (long)target_pos[RIGHT_FINGER_2], (long)target_pos[RIGHT_ARM_1],
                     (long)target_pos[LEFT_FINGER_4], (long)target_pos[LEFT_ARM_3]);
        }
        if (zdt_x_move_motion_target(target_pos, final_pos) != 0) {
            zdt_x_hold_all_axes_current();
            ESP_LOGE(TAG, "ZDT X waypoint motion failed: cmd=0x%02X idx=%d", cmd.cmd, idx);
            return -1;
        }
    }

    if (last_index % step != 0) {
        mc.finger_offset[RIGHT] = base_finger_offset[RIGHT];
        mc.finger_offset[LEFT] = base_finger_offset[LEFT];
        mc.arm_offset[RIGHT] = base_arm_offset[RIGHT];
        mc.arm_offset[LEFT] = base_arm_offset[LEFT];
        if (zdt_x_get_motion_final_target(cmd, final_target) != 0) {
            return -1;
        }
        if (zdt_x_move_motion_target(final_target, final_pos) != 0) {
            zdt_x_hold_all_axes_current();
            ESP_LOGE(TAG, "ZDT X final waypoint motion failed: cmd=0x%02X", cmd.cmd);
            return -1;
        }
    } else {
        mc.finger_offset[RIGHT] = base_finger_offset[RIGHT];
        mc.finger_offset[LEFT] = base_finger_offset[LEFT];
        mc.arm_offset[RIGHT] = base_arm_offset[RIGHT];
        mc.arm_offset[LEFT] = base_arm_offset[LEFT];
        if (zdt_x_get_motion_final_target(cmd, final_target) != 0) {
            return -1;
        }
    }

    for (int i = 0; i < 4; i++) {
        error[i] = abs(final_target[i] - final_pos[i]);
    }
    return 0;
}

static int zdt_x_clamp_side_before_arm_back(int keep_side)
{
    gripper_init_params_if_needed();
    if (motion_grip_state_can_skip_keep_clamp(keep_side)) {
        ESP_LOGW(TAG, "[motion] keep-side clamp skipped by planned state side=%s",
                 keep_side == RIGHT ? "right" : "left");
        return 0;
    }

    const uint8_t node_id = (keep_side == RIGHT) ? RIGHT_FINGER_NODE_ID : LEFT_FINGER_NODE_ID;
    const int finger_idx = (keep_side == RIGHT) ? RIGHT_FINGER_2 : LEFT_FINGER_4;
    const int arm_idx = (keep_side == RIGHT) ? RIGHT_ARM_1 : LEFT_ARM_3;
    int32_t current_pos[4] = {0};
    if (motion_read_positions(current_pos) != 0) {
        ESP_LOGE(TAG, "ZDT X arm-back keep-side clamp read position failed: side=%s",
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
                                           g_gripper_params.clamp_offset_f2,
                                           arm_offset);
    } else {
        target_pos = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT,
                                           g_gripper_params.clamp_offset_f4,
                                           arm_offset);
    }

    ESP_LOGW(TAG,
             "[motion] ARM_BACK keep-side clamp side=%s node=%u current=%ld target=%ld arm_offset=%ld",
             keep_side == RIGHT ? "right" : "left",
             (unsigned)node_id, (long)current_pos[finger_idx],
             (long)target_pos, (long)arm_offset);

    if (zdt_x_set_enable_retry(node_id, true, 3) != 0 ||
        zdt_x_load_target_move(node_id, target_pos) != 0 ||
        zdt_x_sync_start() != 0) {
        ESP_LOGE(TAG, "ZDT X arm-back keep-side clamp failed: side=%s",
                 keep_side == RIGHT ? "right" : "left");
        motion_grip_state_invalidate();
        return -1;
    }

    int32_t final_finger_pos = current_pos[finger_idx];
    bool contact_detected = false;
    uint16_t final_current_ma = 0;
    int wait_ret = 0;
    if (mcfg.zdt_x_clamp_overlap_percent < 100) {
        wait_ret = zdt_x_wait_gripper_clamp_overlap(node_id, current_pos[finger_idx],
                                                    target_pos, mcfg.zdt_x_motion_timeout_ms,
                                                    &final_finger_pos,
                                                    &contact_detected,
                                                    &final_current_ma);
        if (wait_ret == 0 && !contact_detected) {
            // The motor keeps moving to target while the next non-conflicting
            // arm action starts; keep software planning on the commanded clamp.
            final_finger_pos = target_pos;
        }
    } else {
        wait_ret = zdt_x_wait_gripper_clamp_settle(node_id, target_pos, mcfg.zdt_x_motion_timeout_ms,
                                                   &final_finger_pos,
                                                   &contact_detected,
                                                   &final_current_ma);
    }
    if (wait_ret != 0) {
        zdt_x_hold_current_position(node_id, NULL);
        ESP_LOGE(TAG, "ZDT X arm-back keep-side clamp failed: side=%s wait_ret=%d current=%umA",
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

static int zdt_x_execute_arm_back_cmd(motion_cmd cmd, int32_t error[4])
{
    int32_t target_pos[4] = {
        mc.finger_zero[RIGHT] + mc.finger_offset[RIGHT],
        mc.arm_zero[RIGHT] + mc.arm_offset[RIGHT],
        mc.finger_zero[LEFT] + mc.finger_offset[LEFT],
        mc.arm_zero[LEFT] + mc.arm_offset[LEFT],
    };
    int32_t final_pos[4] = {0};
    const int keep_side = (cmd.left_right == RIGHT) ? LEFT : RIGHT;

    if (zdt_x_clamp_side_before_arm_back(keep_side) != 0) {
        ESP_LOGE(TAG, "ZDT X arm-back aborted before opening return side: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    vTaskDelay(pdMS_TO_TICKS(mcfg.motion_stage_delay_ms));
    zdt_x_get_current_motion_target(target_pos);

    if (cmd.left_right == RIGHT) {
        target_pos[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, 0, mc.arm_offset[RIGHT]);
    } else {
        target_pos[LEFT_FINGER_4] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, 0, mc.arm_offset[LEFT]);
    }

    ESP_LOGW(TAG,
             "[motion] ARM_BACK pre-open to gh zero width target=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
             (long)target_pos[RIGHT_FINGER_2], (long)target_pos[RIGHT_ARM_1],
             (long)target_pos[LEFT_FINGER_4], (long)target_pos[LEFT_ARM_3]);
    uint8_t preopen_open_mask = cmd.left_right == RIGHT ? ZDT_X_WAIT_F2 : ZDT_X_WAIT_F4;
    if (zdt_x_move_motion_target_with_profile_mask_ex(
            target_pos, final_pos,
            zdt_x_effective_fast_speed(), zdt_x_effective_fast_accel(),
            preopen_open_mask, true) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X arm-back pre-open failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }
    if (zdt_x_stop_clearance_release(preopen_open_mask, final_pos) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X arm-back pre-open stop failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    if (motion_read_positions(final_pos) != 0) {
        zdt_x_hold_all_axes_current();
        return -1;
    }

    vTaskDelay(pdMS_TO_TICKS(mcfg.motion_stage_delay_ms));

    for (int i = 0; i < 4; i++) {
        target_pos[i] = final_pos[i];
    }
    const int32_t open_phase = finger_width_offset_from_motor(
        cmd.left_right,
        final_pos[cmd.left_right == RIGHT ? RIGHT_FINGER_2 : LEFT_FINGER_4] -
            mc.finger_zero[cmd.left_right],
        final_pos[cmd.left_right == RIGHT ? RIGHT_ARM_1 : LEFT_ARM_3] -
            mc.arm_zero[cmd.left_right]);
    if (cmd.left_right == RIGHT) {
        target_pos[RIGHT_ARM_1] = calculate_arm_home_equivalent_target(final_pos[RIGHT_ARM_1],
                                                                       mc.arm_zero[RIGHT]);
        target_pos[RIGHT_FINGER_2] = mc.finger_zero[RIGHT] +
            finger_motor_offset_from_width(RIGHT, open_phase,
                                           target_pos[RIGHT_ARM_1] - mc.arm_zero[RIGHT]);
    } else {
        target_pos[LEFT_ARM_3] = calculate_arm_home_equivalent_target(final_pos[LEFT_ARM_3],
                                                                      mc.arm_zero[LEFT]);
        target_pos[LEFT_FINGER_4] = mc.finger_zero[LEFT] +
            finger_motor_offset_from_width(LEFT, open_phase,
                                           target_pos[LEFT_ARM_3] - mc.arm_zero[LEFT]);
    }

    ESP_LOGW(TAG,
             "[motion] ARM_BACK coupled return to gh arm zero open_phase=%ld "
             "target=(f2=%ld,a1=%ld,f4=%ld,a3=%ld)",
             (long)open_phase,
             (long)target_pos[RIGHT_FINGER_2], (long)target_pos[RIGHT_ARM_1],
             (long)target_pos[LEFT_FINGER_4], (long)target_pos[LEFT_ARM_3]);
    const uint8_t return_pair_mask = cmd.left_right == RIGHT ?
        (ZDT_X_WAIT_F2 | ZDT_X_WAIT_A1) :
        (ZDT_X_WAIT_F4 | ZDT_X_WAIT_A3);
    if (zdt_x_move_coupled_pair_with_profile(
            target_pos, final_pos,
            zdt_x_effective_fast_speed(),
            zdt_x_effective_fast_accel(),
            return_pair_mask) != 0) {
        zdt_x_hold_all_axes_current();
        ESP_LOGE(TAG, "ZDT X arm-back return failed: cmd=0x%02X", cmd.cmd);
        return -1;
    }

    for (int i = 0; i < 4; i++) {
        error[i] = abs(target_pos[i] - final_pos[i]);
    }
    return 0;
}

static int zdt_x_execute_motion_cmd_planned(motion_cmd cmd, int32_t error[4])
{
    if (cmd.type == TYPE_TWIST) {
        return zdt_x_execute_motion_cmd_direct(cmd, error);
    }
    if (cmd.type == TYPE_FLIP || cmd.type == TYPE_FLIP_ADJUST) {
        return zdt_x_execute_flip_cmd_staged(cmd, error);
    }
    if (cmd.type == TYPE_FLIP_SYNC) {
        return zdt_x_execute_flip_cmd_sync(cmd, error);
    }
    if (cmd.type == TYPE_FLIP_SYNC_DELAYED) {
        return zdt_x_execute_flip_cmd_sync_delayed(cmd, error);
    }
    if (cmd.type == TYPE_ARM_BACK) {
        return zdt_x_execute_arm_back_cmd(cmd, error);
    }
    return zdt_x_execute_motion_cmd_waypoints(cmd, error);
}
#endif

static int check_arm_finger_error(int32_t max_error[4], int32_t error[4]) 
{
    for(int i=0; i<4; i++){
        if(error[i] > max_error[i]){
            max_error[i] = error[i];
        }
    }
    /* Stage waiters already own all stop decisions: real target completion,
     * allowed CD-limited finger contact, one correction retry, no-progress,
     * communication failure, and timeout. Keep this aggregate result as a
     * diagnostic only so it cannot abort a stage a waiter already accepted. */
    ESP_LOGI(TAG,
             "[motion] completed-stage diagnostic err=(a1=%ld,f2=%ld,a3=%ld,f4=%ld) clamp=(right=%d,left=%d)",
             (long)error[RIGHT_ARM_1], (long)error[RIGHT_FINGER_2],
             (long)error[LEFT_ARM_3], (long)error[LEFT_FINGER_4],
             zdt_x_finger_is_holding_clamp(RIGHT_FINGER_NODE_ID),
             zdt_x_finger_is_holding_clamp(LEFT_FINGER_NODE_ID));
    return 0;
#if 0
    const int32_t MAX_FINGER_ERROR = 10 * FINGER_DIAGNOSTIC_COUNTS_PER_MM;
    const int32_t MAX_ARM_ERROR = ZDT_X_ENCODER_PER_DEG * 30.0f;  // 30°
    (void)MAX_FINGER_ERROR;
    (void)MAX_ARM_ERROR;
    const bool right_finger_error =
        error[RIGHT_FINGER_2] > 4 * FINGER_DIAGNOSTIC_COUNTS_PER_MM &&
        !zdt_x_finger_is_holding_clamp(RIGHT_FINGER_NODE_ID);
    const bool left_finger_error =
        error[LEFT_FINGER_4] > 4 * FINGER_DIAGNOSTIC_COUNTS_PER_MM &&
        !zdt_x_finger_is_holding_clamp(LEFT_FINGER_NODE_ID);
    if (right_finger_error || left_finger_error) {
#if ZDT_X_DRIVER_ENABLED
        zdt_x_hold_all_axes_current();
#endif
        ESP_LOGE(TAG, "手指未到目标且未检测到CD阻挡，2号电机%ld，4号电机%ld",
                 error[RIGHT_FINGER_2], error[LEFT_FINGER_4]);
        return -1;
    }
    if (zdt_x_finger_is_holding_clamp(RIGHT_FINGER_NODE_ID) ||
        zdt_x_finger_is_holding_clamp(LEFT_FINGER_NODE_ID)) {
        ESP_LOGW(TAG,
                 "CD阻挡完成：右手指=%s err=%ld，左手指=%s err=%ld",
                 zdt_x_finger_is_holding_clamp(RIGHT_FINGER_NODE_ID) ? "contact" : "target",
                 (long)error[RIGHT_FINGER_2],
                 zdt_x_finger_is_holding_clamp(LEFT_FINGER_NODE_ID) ? "contact" : "target",
                 (long)error[LEFT_FINGER_4]);
    }
    if(error[RIGHT_ARM_1] > ZDT_X_ENCODER_PER_DEG * 15.0f ||
       error[LEFT_ARM_3] > ZDT_X_ENCODER_PER_DEG * 15.0f){
#if ZDT_X_DRIVER_ENABLED
        zdt_x_hold_all_axes_current();
#endif
        ESP_LOGE(TAG, "手臂CD目标误差过大，1号电机%ld，3号电机%ld",
                 error[RIGHT_ARM_1], error[LEFT_ARM_3]);
        return -1;
    }

#endif
    return 0;
}

static void print_max_error(int32_t max_error[4]){
    ESP_LOGI(TAG, "误差统计：右旋转臂=%.1f°, 右手指=%.1fmm, 左旋转臂=%.1f°, 左手指=%.1fmm",
        max_error[RIGHT_ARM_1] / ZDT_X_ENCODER_PER_DEG,
        max_error[RIGHT_FINGER_2] / FINGER_DIAGNOSTIC_COUNTS_PER_MM,
        max_error[LEFT_ARM_3] / ZDT_X_ENCODER_PER_DEG,
        max_error[LEFT_FINGER_4] / FINGER_DIAGNOSTIC_COUNTS_PER_MM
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
        if (zdt_x_abort_if_requested("direct motion sequence")) {
            return -1;
        }
        if (cmd_list[i].type != TYPE_TWIST) {
            ESP_LOGE(TAG, "direct motions only support T actions, cmd=0x%02X", cmd_list[i].cmd);
            return -1;
        }
        memset(error, 0, sizeof(error));
        if (zdt_x_execute_motion_cmd_direct(cmd_list[i], error) != 0) {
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

}

int motions(const char *actions) 
{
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
        if (zdt_x_abort_if_requested("planned motion sequence")) {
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
            if (clamp_side >= 0 && zdt_x_clamp_side_before_arm_back(clamp_side) != 0) {
                ESP_LOGE(TAG,
                         "ZDT X re-clamp after %s failed before twist: cmd=0x%02X",
                         prev_action,
                         cmd_list[i].cmd);
                motion_grip_state_invalidate();
                return -1;
            }
        }
        memset(error, 0, sizeof(error));
        if (zdt_x_execute_motion_cmd_planned(cmd_list[i], error) != 0) {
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
    ESP_LOGI(TAG, "motions() ZDT X elapsed %.3fs",
             (esp_timer_get_time() - start_time) / 1000000.0f);
    return 0;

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
    ESP_LOGI(TAG, "[gpos] a1=%ld f2=%ld a3=%ld f4=%ld",
             (long)pos[0], (long)pos[1], (long)pos[2], (long)pos[3]);
}

// 检查通信稳定性
int motion_self_test(void) 
{
    int error_count = 0;
    for (int node_id = 1; node_id <= 4; node_id++) {
        if (zdt_x_verify_node_firmware((uint8_t)node_id) != 0) {
            ESP_LOGE(TAG, "ZDT X preflight failed on node %d", node_id);
            return -1;
        }
        g_zdt_x_firmware_checked[node_id - 1] = true;
    }

    for (int count = 0; count < 16; count++) {
        for (int i = 1; i <= 4; i++) {
            int32_t pos = 0;
            uint8_t status = 0;
            if (zdt_x_read_position_retry((uint8_t)i, &pos, 3) != 0 ||
                zdt_x_read_status_flag((uint8_t)i, &status) != 0) {
                error_count++;
                ESP_LOGE(TAG, "ZDT X node %d communication unstable", i);
            }
        }
        if (error_count != 0) {
            break;
        }
    }
    if (error_count != 0) {
        return -1;
    }
    ESP_LOGI(TAG, "ZDT X communication self-test passed: 64 position/status samples");
    return 0;
}

// 复位全部电机
int motion_reset_all(void)
{
    int error_count = 0;
    for (int i = 1; i <= 4; i++) {
        if (zdt_x_clear_target_state(i) != 0) {
            error_count++;
            ESP_LOGE(TAG, "failed to clear ZDT X node %d target state", i);
        }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    for (int i = 1; i <= 4; i++) {
        int32_t pos = 0;
        if (cmd_get_pos(i, &pos) != 0) {
            error_count++;
            ESP_LOGE(TAG, "ZDT X node %d is unreachable after target-state reset", i);
        }
    }
    if (error_count == 0) {
        ESP_LOGI(TAG, "cleared all ZDT X target states successfully");
    }
    for (int i = 0; i < 4; i++) {
        g_zdt_x_enabled[i] = false;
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
#if ZDT_X_DRIVER_ENABLED
    if (interval_ms <= 0) {
        interval_ms = 100;
    }
    if (atomic_exchange(&g_current_monitor_active, true)) {
        ESP_LOGW(TAG, "[current] monitor already running");
        return 0;
    }
    BaseType_t ret = xTaskCreate(zdt_x_current_monitor_task,
                                 "zdt_x_current_monitor",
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
    if (strcmp(name, "clamp_f2") == 0) {
        int target = (int)lroundf(value);
        g_gripper_params.clamp_offset_f2 = target;
        mcfg.clamp_offset_f2 = target;
        return 0;
    }
    if (strcmp(name, "clamp_f4") == 0) {
        int target = (int)lroundf(value);
        g_gripper_params.clamp_offset_f4 = target;
        mcfg.clamp_offset_f4 = target;
        return 0;
    }
    if (strcmp(name, "prepare_f2") == 0) {
        int target = (int)lroundf(value);
        g_gripper_params.prepare_offset_f2 = target;
        mcfg.prepare_offset_f2 = target;
        return 0;
    }
    if (strcmp(name, "prepare_f4") == 0) {
        int target = (int)lroundf(value);
        g_gripper_params.prepare_offset_f4 = target;
        mcfg.prepare_offset_f4 = target;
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
    if (strcmp(name, "arm_cd_accel") == 0) {
        mcfg.zdt_x_arm_cd_accel_rpm_per_s = min(65535, max(1, (int)lroundf(value)));
        return 0;
    }
    if (strcmp(name, "arm_cd_decel") == 0) {
        mcfg.zdt_x_arm_cd_decel_rpm_per_s = min(65535, max(1, (int)lroundf(value)));
        return 0;
    }
    if (strcmp(name, "arm_cd_speed") == 0) {
        mcfg.zdt_x_arm_cd_max_speed_deci_rpm = min(65535, max(1, (int)lroundf(value * 10.0f)));
        return 0;
    }
    if (strcmp(name, "arm_cd_current") == 0) {
        mcfg.zdt_x_arm_cd_current_limit_ma = min(5000, max(1, (int)lroundf(value)));
        return 0;
    }
    if (strcmp(name, "finger_cd_accel") == 0) {
        mcfg.zdt_x_finger_cd_accel_rpm_per_s = min(65535, max(1, (int)lroundf(value)));
        return 0;
    }
    if (strcmp(name, "finger_cd_decel") == 0) {
        mcfg.zdt_x_finger_cd_decel_rpm_per_s = min(65535, max(1, (int)lroundf(value)));
        return 0;
    }
    if (strcmp(name, "finger_cd_speed") == 0) {
        mcfg.zdt_x_finger_cd_max_speed_deci_rpm = min(65535, max(1, (int)lroundf(value * 10.0f)));
        return 0;
    }
    if (strcmp(name, "finger_clamp_current") == 0) {
        mcfg.zdt_x_finger_clamp_current_limit_ma = min(5000, max(1, (int)lroundf(value)));
        return 0;
    }
    if (strcmp(name, "finger_release_current") == 0) {
        mcfg.zdt_x_finger_release_current_limit_ma = min(5000, max(1, (int)lroundf(value)));
        return 0;
    }
    if (strcmp(name, "finger_cd_current") == 0) {
        const int32_t legacy_current = min(5000, max(1, (int)lroundf(value)));
        mcfg.zdt_x_finger_clamp_current_limit_ma = legacy_current;
        mcfg.zdt_x_finger_release_current_limit_ma = legacy_current;
        return 0;
    }
    if (strcmp(name, "arm_stall_ms") == 0) {
        mcfg.zdt_x_arm_stall_window_ms = max(100, (int)lroundf(value));
        return 0;
    }
    if (strcmp(name, "finger_contact_ms") == 0) {
        mcfg.zdt_x_finger_contact_window_ms = max(100, (int)lroundf(value));
        return 0;
    }
    if (strcmp(name, "min_progress") == 0) {
        mcfg.zdt_x_min_progress_counts = max(1, (int)lroundf(value));
        return 0;
    }
    if (strcmp(name, "motion_timeout_ms") == 0) {
        mcfg.zdt_x_motion_timeout_ms = max(1000, (int)lroundf(value));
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
             "[gripper] params release_f2=%d release_f4=%d prepare_f2=%d prepare_f4=%d clamp_f2=%d clamp_f4=%d clamp_detect_error_mm=%.3f clamp_contact_max_mm=%.3f settle_ms=%d release_verify_window=%.3f clamp_verify_window=%.3f repeat_delay_ms=%d stop=%d",
             params->release_offset_f2,
             params->release_offset_f4,
             params->prepare_offset_f2,
             params->prepare_offset_f4,
             params->clamp_offset_f2,
             params->clamp_offset_f4,
             params->clamp_detect_error_mm,
             params->clamp_contact_max_mm,
             params->settle_ms,
             params->release_verify_window,
             params->clamp_verify_window,
             params->repeat_delay_ms,
             gripper_stop_requested());
    ESP_LOGI(TAG,
             "[zdt-x] arm ID1/3 CD accel=%ld decel=%ld max=%.1fRPM current=%ldmA; finger ID2/4 CD accel=%ld decel=%ld max=%.1fRPM current clamp=%ldmA release=%ldmA",
             (long)mcfg.zdt_x_arm_cd_accel_rpm_per_s,
             (long)mcfg.zdt_x_arm_cd_decel_rpm_per_s,
             mcfg.zdt_x_arm_cd_max_speed_deci_rpm / 10.0f,
             (long)mcfg.zdt_x_arm_cd_current_limit_ma,
             (long)mcfg.zdt_x_finger_cd_accel_rpm_per_s,
             (long)mcfg.zdt_x_finger_cd_decel_rpm_per_s,
             mcfg.zdt_x_finger_cd_max_speed_deci_rpm / 10.0f,
             (long)mcfg.zdt_x_finger_clamp_current_limit_ma,
             (long)mcfg.zdt_x_finger_release_current_limit_ma);
    ESP_LOGI(TAG,
             "[zdt-x] arm_stall=%ldms finger_contact=%ldms min_progress=%ld timeout=%ldms",
             (long)mcfg.zdt_x_arm_stall_window_ms,
             (long)mcfg.zdt_x_finger_contact_window_ms,
             (long)mcfg.zdt_x_min_progress_counts,
             (long)mcfg.zdt_x_motion_timeout_ms);
    ESP_LOGI(TAG,
             "[zdt-x] autonomous_motion=%s action_schedule=%ld%% settle_margin=%ldms; ordinary action groups use planned targets and time-only settling",
             zdt_x_autonomous_motion_enabled() ? "enabled" : "disabled",
             (long)mcfg.zdt_x_autonomous_action_overlap_percent,
             (long)mcfg.zdt_x_autonomous_settle_margin_ms);
    ESP_LOGI(TAG,
             "[gripper] clamp_encoder_sign=%d coupling right=%d/%d left=%d/%d",
             GRIPPER_CLAMP_ENCODER_SIGN,
             GRIPPER_ARM_COUPLING_NUM,
             GRIPPER_ARM_COUPLING_DEN,
             GRIPPER_ARM_COUPLING_NUM,
             GRIPPER_ARM_COUPLING_DEN);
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
