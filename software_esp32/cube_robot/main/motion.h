#pragma once

#include <stdbool.h>
#include <stdint.h>

// Fixed hardware mapping for the direct-drive mechanical version.
typedef enum {
    MOTION_NODE_RIGHT_ARM = 1,
    MOTION_NODE_RIGHT_FINGER = 2,
    MOTION_NODE_LEFT_ARM = 3,
    MOTION_NODE_LEFT_FINGER = 4,
} motion_node_id_t;

void init_rs485(void);
int zdt_x_initialize_motor_modes(void);
void enable_all(void);
void disable_all(void);
void print_pos(void);
int motion_read_positions(int32_t pos[4]);
void motion_log_positions(void);

// Automatically open both fingers to their mechanical limits and record gh.
int cmd_zero(void);

// Persist the current node 1/3 single-turn angles as the parallel arm zero.
int motion_arm_save_parallel_zero(void);
bool motion_arm_parallel_zero_is_saved(void);

// Return node 1/3 to the saved parallel zero and refresh the runtime arm origin.
int motion_arm_home_parallel(void);

int motions(const char *actions);
int motion_run_direct_sequence(const char *actions);

// Open both fingers to their mechanical limits and refresh the finger zero.
int two_finger_init(void);
int two_finger_prepare(void);
int two_finger_clamp(void);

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
    GRIPPER_FAIL_STOP_REQUESTED,
} gripper_fail_reason_t;

typedef struct {
    int release_offset_f2;
    int release_offset_f4;
    int clamp_offset_f2;
    int clamp_offset_f4;
    int prepare_offset_f2;
    int prepare_offset_f4;
    float clamp_detect_error_mm;
    float clamp_contact_max_mm;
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
    int32_t target_pos[2]; // F2, F4
    int32_t end_pos[4];
    float target_width_mm;
    float end_width_mm;
    float right_error_mm;
    float left_error_mm;
    float min_error_mm;
    float max_error_side_mm;
    float asymmetry_mm;
    int current_f2_ma;
    int current_f4_ma;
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

int zdt_x_test_id_scan(void);
int zdt_x_test_comm_health(void);
int zdt_x_test_enable_disable(void);
void zdt_x_test_disable_all(void);
int zdt_x_test_finger_spin(int node_id, bool cw);
bool zdt_x_test_spin_active(void);
int zdt_x_test_node3_trapezoid(void);
int zdt_x_log_node3_config(void);
