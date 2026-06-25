#pragma once
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 初始化RS485通信接口
 * 
 * 配置UART参数（1M波特率，8数据位，无校验），设置半双工模式，
 * 启用内部上拉电阻，安装UART驱动并设置超时参数。
 */
void init_rs485(void);

/**
 * @brief 使能所有电机
 * 
 * 向电机ID 1-4发送使能指令(0x01)，开启电机闭环控制。
 * 成功时记录日志，失败时记录错误。
 */
void enable_all(void);

/**
 * @brief 禁用所有电机
 * 
 * 向电机ID 1-4发送禁用指令(0x00)，关闭电机闭环控制。
 * 成功时记录日志，失败时记录错误。
 */
void disable_all(void);

/**
 * @brief 打印电机当前位置
 * 
 * 查询并记录ID 1-4电机的实时编码器位置，
 * 通过串口日志输出位置数据。
 */
void print_pos(void);
int motion_read_positions(int32_t pos[4]);
void motion_log_positions(void);

/**
 * @brief 执行电机回零校准流程
 * 
 * 包含两阶段操作：
 * 1. 手指1+旋转臂2联合校准
 * 2. 手指3+旋转臂4联合校准
 * 校准后初始化运动控制结构体(mc)，设置各轴零点偏移量。
 * 
 * @return int 成功返回0，失败返回-1（含错误日志）
 */
int cmd_zero(void);

/**
 * @brief 执行魔方还原动作序列
 * 
 * 解析动作指令字符串（如"L0 R1 R*T"）并执行：
 * - L0/R0: 单侧手指初始化+夹紧
 * - L1/R1: 单侧手指翻转预备
 * - L2/R2: 空转90°（需后接+N指令）
 * - *T/+T/-T: 带手指联动的旋转动作（180°/90°/-90°）
 * - *F/+F/-F: 魔方翻转动作（180°/90°/-90°）
 * 
 * @param actions 动作指令字符串（空格分隔）
 * @return int 成功返回0，语法错误/执行失败返回-1（含错误日志）
 */
int motions(const char *actions);
int motion_run_direct_sequence(const char *actions);

/**
 * @brief 双指初始化位置
 * 
 * 将两侧手指同步移动到预设初始位置(FINGER_INIT)，
 * 用于放置魔方（间距≈56mm）。
 * 
 * @return int 成功返回0，失败返回-1
 */
int two_finger_init(void);
int two_finger_prepare(void);

/**
 * @brief 双指夹紧位置
 * 
 * 将两侧手指同步移动到预设夹紧位置(FINGER_CLAMP)，
 * 用于固定魔方（间距≈54mm）。
 * 
 * @return int 成功返回0，失败返回-1
 */
int two_finger_clamp(void);

/**
 * @brief 加载配置文件
 * @param path 文件路径
 * @return int 成功返回0，失败返回-1
 */
int load_motion_cfg(const char *path);

int motion_self_test(void);
int motion_reset_all(void);
int get_time_motions_str(const char *actions);
int32_t *get_g_angle(void);

typedef enum {
    GRIPPER_ACTION_NONE = 0,
    GRIPPER_ACTION_HOME,
    GRIPPER_ACTION_RELEASE,
    GRIPPER_ACTION_PREPARE,
    GRIPPER_ACTION_CLAMP,
    GRIPPER_ACTION_CYCLE,
} gripper_action_t;

typedef enum {
    GRIPPER_RESULT_NONE = 0,
    GRIPPER_RESULT_OK_RELEASE,
    GRIPPER_RESULT_OK_CLAMP_WITH_OBJECT,
    GRIPPER_RESULT_FAIL_EMPTY_CLAMP,
    GRIPPER_RESULT_FAIL_MOTION_OR_TIMEOUT,
} gripper_result_t;

typedef enum {
    GRIPPER_FAIL_NONE = 0,
    GRIPPER_FAIL_TIMEOUT,
    GRIPPER_FAIL_NOT_IDLE,
    GRIPPER_FAIL_POS_READ_FAIL,
    GRIPPER_FAIL_DELTA_TOO_SMALL,
    GRIPPER_FAIL_DRIFT_OUT_OF_WINDOW,
    GRIPPER_FAIL_EMPTY_CLAMP,
    GRIPPER_FAIL_ASYMMETRY_LEFT_RIGHT,
    GRIPPER_FAIL_STOP_REQUESTED,
    GRIPPER_FAIL_CURRENT_TOO_LOW,
    GRIPPER_FAIL_CURRENT_TOO_HIGH,
} gripper_fail_reason_t;

typedef struct {
    int finger_init;
    int finger_clamp;
    int release_offset_f1;
    int release_offset_f3;
    int clamp_offset_f1;
    int clamp_offset_f3;
    int prepare_offset_f1;
    int prepare_offset_f3;
    float clamp_detect_error_mm;
    float clamp_contact_max_mm;
    int clamp_current_min_ma;
    int clamp_current_max_ma;
    int clamp_current_min_f1_ma;
    int clamp_current_min_f3_ma;
    int clamp_current_max_f1_ma;
    int clamp_current_max_f3_ma;
    int stall_current_ma;
    int settle_ms;
    float release_verify_window;
    float clamp_verify_window;
    int repeat_delay_ms;
} gripper_debug_params_t;

typedef struct {
    gripper_action_t action;
    gripper_result_t result;
    gripper_fail_reason_t fail_reason;
    int cycle_index;
    int cycle_total;
    int success_count;
    int first_fail_cycle;
    float max_error_mm;
    float max_asymmetry_mm;
    float drift_mm;
    int64_t elapsed_ms;
    int32_t start_pos[4];
    int32_t target_pos[2];
    int32_t end_pos[4];
    float target_width_mm;
    float end_width_mm;
    float left_error_mm;
    float right_error_mm;
    float min_error_mm;
    float max_error_side_mm;
    float asymmetry_mm;
    int current_f1_ma;
    int current_f3_ma;
    int max_current_ma;
} gripper_status_t;

const gripper_status_t *gripper_get_status(void);
const gripper_debug_params_t *gripper_get_debug_params(void);
int gripper_set_debug_param(const char *name, float value);
void gripper_dump_debug_state(void);
int gripper_capture_current_release_position(void);
int gripper_capture_current_clamp_position(void);
void gripper_request_stop(void);
int motion_start_current_monitor(int interval_ms);
void motion_stop_current_monitor(void);
void gripper_clear_stop_request(void);
bool gripper_stop_requested(void);
int gripper_cycle_once(void);
int gripper_repeat(int count, bool stop_on_fail);

int emm42_test_id_scan(void);
int emm42_test_comm_health(void);
int emm42_test_enable_disable(void);
int emm42_test_single_axis_jog(int node_id, bool cw);
void emm42_test_disable_all(void);
int emm42_test_broadcast_sync(void);
int emm42_test_finger_release(void);
int emm42_test_finger_clamp(void);
int emm42_test_finger_spin(int node_id, bool cw);
bool emm42_test_spin_active(void);
