
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <math.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include "esp_mac.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "lwip/err.h"
#include "lwip/sys.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_attr.h"
#include "nvs_flash.h"
#include "sys/param.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "spi_flash_mmap.h"
#include "esp_http_server.h"
#include "esp_spiffs.h"
#include "driver/ledc.h"
#include "esp_camera.h"
#include "esp_timer.h"
#include "esp_jpeg_common.h"
#include "esp_jpeg_dec.h"
#include "esp_heap_caps.h"
#include "driver/usb_serial_jtag.h"


#include "color_detect.h"
#include "motion.h"
#include "pin_def.h"
#include "solve.h"
#include "optimizer.h"
#include "scramble.h"
#include "cfop_adapter.h"
#include "cfop_solver_core.h"

typedef enum {
    CMD_DISABLE_ALL,
    CMD_ENABLE_ALL,
    CMD_QUERY_ANGLES,
    CMD_CLAMP_CUBE,
    CMD_RELEASE_CUBE,
    CMD_GO_HOME,
    CMD_MOTIONS,
    CMD_MOTIONS_DIRECT,
    CMD_FLIP_TO_FACE_2,   // 翻转到第2个面
    CMD_FLIP_TO_FACE_3,   // 翻转到第3个面
    CMD_GRIPPER_HOME,
    CMD_ARM_ZERO_SAVE,
    CMD_ARM_HOME,
    CMD_GRIPPER_RELEASE,
    CMD_GRIPPER_PREPARE,
    CMD_GRIPPER_SAFE_PREPARE,
    CMD_GRIPPER_CLAMP,
    CMD_GRIPPER_CYCLE,
    CMD_GRIPPER_SET_PARAM,
    CMD_GRIPPER_STOP,
    CMD_SYSTEM_RESET,
    CMD_GRIPPER_SPIN,
    CMD_ZDT_X_NODE3_TRAPEZOID,
    CMD_ZDT_X_NODE3_CONFIG,
    CMD_TUTORIAL_START,
    CMD_TUTORIAL_PLAN_READY,
    CMD_TUTORIAL_NEXT_STAGE,
    CMD_TUTORIAL_CHECK_STAGE,
    CMD_TUTORIAL_CHECK_COMPLETE,
    CMD_TUTORIAL_RECOVER,
    CMD_TUTORIAL_RETRY_PREPARE,
    CMD_TUTORIAL_ABORT
} motion_cmd_t;

typedef struct {
    motion_cmd_t type;
    int arg_int;
    float arg_float;
    char arg_name[32];
} motion_cmd_msg_t;

typedef struct{
    size_t len;
    uint8_t *buf;
} jpeg_buf;

#define SCRAMBLE_SEQUENCE_LEN 128
#define MAIN_CFG_PATH "/spiffs/main.cfg"
#define MOTION_CFG_PATH "/spiffs/motion.cfg"
#define CAMERA_FLIP_SEQUANCE_1 "L1 R-F L0 R2 R+N L*F R0"
#define CAMERA_FLIP_SEQUANCE_2 "R1 L-F R0 L2 L+N R*F L0"
#define CAMERA_CAPTURE_STABLE_FRAMES 4
#define ZDT_X_SAFE_TEST_STEP 6
#define LOG_COLOR_WHITE "\033[37m"
#define LOG_COLOR_GREEN "\033[32m"
#define LOG_COLOR_RESET "\033[0m"
#define SOLVE_EXECUTION_MAX_STAGES 4
#define SOLVE_STAGE_PAUSE_MS 5000

typedef enum {
    CUBE_SOLVER_CFOP = 0,
    CUBE_SOLVER_MIN2PHASE = 1,
} cube_solver_mode_t;

typedef struct{
    int background_discard_frames;  // 上电后需要舍弃的帧
    int stabilization_frames;       // 需要的稳定帧数
    float stabilization_percent;    // 图像静止的像素百分比
    int thresh_diff;                // 像素变化阈值
    int sat_hue_threshold;          // 色块变化阈值
    int change_threshold;           // 变化色块数量阈值（放置魔方）
    int change_threshold_remove;    // 变化色块数量阈值（移除魔方）
    int led_brightness;             // 补光灯亮度
    int camera_ae_level;            // 自动曝光级别 (-5 ~ +5)
    int auto_cube_detect;           // =1开启魔方放置检测 =2开启自动还原
    int performance_test;           // =1上电后测试还原算法的性能
    Point color_detect_points[6];   // 魔方图像边界的坐标
    Point color_detect_quads[18][4];// 每个色块的边界坐标（不存储，在需要时计算）
    char scramble_sequence[SCRAMBLE_SEQUENCE_LEN]; // 固定打乱序列
    int hs_equal_level;             // 判断魔方色块采集是否稳定的依据
    char sta_ssid[32];           // STA模式SSID
    char sta_password[64];       // STA模式密码
    cube_solver_mode_t solver_mode;
}main_cfg;

typedef enum {
    CUBE_DETECT_MANUAL = 0,
    CUBE_DETECT_ONLY_CAPTURE_FACE = 1,
    CUBE_DETECT_AUTO = 2,
}auto_cube_detect_mode;

typedef enum{
    STATE_INIT,              // 初始状态，舍弃前10帧
    STATE_BACKGROUND,        // 采集背景颜色
    STATE_DETECTING,         // 检测魔方放置
    STATE_STABILIZING,       // 检测稳定性
    STATE_CAPTURE_FACE_1,    // 捕获第1个面
    STATE_FLIP_TO_FACE_2,    // 翻转到第2个面
    STATE_CAPTURE_FACE_2,    // 捕获第2个面
    STATE_FLIP_TO_FACE_3,    // 翻转到第3个面
    STATE_CAPTURE_FACE_3,    // 捕获第3个面
    STATE_SOLVE,             // 正在解魔方
    STATE_DETECTING_REMOVE   // 检测魔方移除
}camera_stat_t;

static QueueHandle_t motion_cmd_queue = NULL;// 运动控制队列句柄
static QueueHandle_t jpeg_queue = NULL; // 预览图像队列

static const char *TAG = "main";

static main_cfg cfg = {
    .solver_mode = CUBE_SOLVER_MIN2PHASE,
};
static EXT_RAM_BSS_ATTR cfop_solver_result_t g_cfop_camera_result;
static httpd_handle_t camera_httpd = NULL;  // 主服务器
static httpd_handle_t stream_httpd = NULL;  // 流服务器
static uint8_t g_color_data[54][3] = {0};   // [H, S, V] 存储颜色数据
static atomic_bool g_flip_completed = ATOMIC_VAR_INIT(false); // 完成魔方翻转的标志位
static atomic_bool g_motor_enable = ATOMIC_VAR_INIT(false);// 点击开启标志位
static atomic_bool g_motor_error = ATOMIC_VAR_INIT(false);// 电机错误标志位
static atomic_bool g_restore = ATOMIC_VAR_INIT(false); // 手动触发魔方还原
static atomic_bool g_capture_reset = ATOMIC_VAR_INIT(false);
static atomic_bool g_system_reset_requested = ATOMIC_VAR_INIT(false);
static atomic_bool g_cube_clamped = ATOMIC_VAR_INIT(false);
static atomic_bool g_auto_start_ready = ATOMIC_VAR_INIT(false);
static atomic_bool g_arm_home_ready = ATOMIC_VAR_INIT(false);
static atomic_bool g_gripper_home_ready = ATOMIC_VAR_INIT(false);
static atomic_int g_camera_state = ATOMIC_VAR_INIT(0);
static atomic_int g_time_cost_us = ATOMIC_VAR_INIT(0);
static char g_motion_sequence[MOTION_SEQUENCE_LEN] = {0}; // 运动控制字符串，1KB
static uint8_t g_usb_pending_after_host_switch[64] = {0};
static int g_usb_pending_after_host_switch_len = 0;
typedef struct{
    int camera_flip; // 翻面耗时
    int motion_sequence;// 还原耗时
    int other;// 其他耗时（计算+摄像头采集图像）
} estimate_time;
static estimate_time g_estimate_time={400, 5000, 300};

typedef struct {
    bool active;
    int stage_count;
    int total_motion_time_ms;
    char solver_name[16];
    char stage_name[SOLVE_EXECUTION_MAX_STAGES][16];
    int stage_time_ms[SOLVE_EXECUTION_MAX_STAGES];
    int pause_after_ms[SOLVE_EXECUTION_MAX_STAGES];
    char stage_motion[SOLVE_EXECUTION_MAX_STAGES][MOTION_SEQUENCE_LEN];
} solve_execution_plan_t;

static EXT_RAM_BSS_ATTR solve_execution_plan_t g_solve_execution_plan;

typedef enum {
    TUTORIAL_IDLE = 0,
    TUTORIAL_SCANNING,
    TUTORIAL_PLAN_READY,
    TUTORIAL_STAGE_RUNNING,
    TUTORIAL_STAGE_COMPLETE,
    TUTORIAL_STAGE_CHECKING,
    TUTORIAL_RECOVERING,
    TUTORIAL_RECOVERED,
    TUTORIAL_FINISHED,
    TUTORIAL_ERROR,
    TUTORIAL_ABORTED,
} tutorial_state_t;

typedef struct {
    uint32_t session_id;
    tutorial_state_t state;
    int current_stage;
    int completed_stages;
    int checking_stage;
    int pending_prepare_stage;
    int equivalent_scramble_moves;
    bool equivalent_scramble_verified;
    bool stage_verified[SOLVE_EXECUTION_MAX_STAGES];
    bool learner_checked[SOLVE_EXECUTION_MAX_STAGES];
    bool learner_passed[SOLVE_EXECUTION_MAX_STAGES];
    int estimated_time_ms[SOLVE_EXECUTION_MAX_STAGES];
    int actual_time_ms[SOLVE_EXECUTION_MAX_STAGES];
    char input_facelets[CFOP_FACELETS_LEN + 1];
    char target_facelets[CFOP_FACELETS_LEN + 1];
    char before_facelets[SOLVE_EXECUTION_MAX_STAGES][CFOP_FACELETS_LEN + 1];
    char after_facelets[SOLVE_EXECUTION_MAX_STAGES][CFOP_FACELETS_LEN + 1];
    char learner_facelets[SOLVE_EXECUTION_MAX_STAGES][CFOP_FACELETS_LEN + 1];
    char learner_check_message[SOLVE_EXECUTION_MAX_STAGES][128];
    char equivalent_scramble[SCRAMBLE_SEQUENCE_LEN];
    char white_green_pos[3];
    char error[96];
} tutorial_session_t;

static tutorial_session_t g_tutorial_session = {
    .state = TUTORIAL_IDLE,
    .checking_stage = -1,
    .pending_prepare_stage = -1,
};
static SemaphoreHandle_t g_tutorial_mutex = NULL;
static atomic_bool g_tutorial_requested = ATOMIC_VAR_INIT(false);
static atomic_bool g_tutorial_check_requested = ATOMIC_VAR_INIT(false);
static atomic_bool g_tutorial_recovery_requested = ATOMIC_VAR_INIT(false);

// 估算图像采集翻面时间
static int update_camera_flip_time(void){
    int time = get_time_motions_str(CAMERA_FLIP_SEQUANCE_1);
    if (time < 0 || time > 32768){
        ESP_LOGE(TAG, "计算执行时间失败：%s", CAMERA_FLIP_SEQUANCE_1);
        return -1;
    }
    g_estimate_time.camera_flip = (int16_t)time;
    return 0;
}

static char g_cube_str[55];
static char g_white_green_pos[3] = {0};

// PWM配置
#define LEDC_TIMER          LEDC_TIMER_0
#define LEDC_MODE           LEDC_LOW_SPEED_MODE
#define LEDC_CHANNEL        LEDC_CHANNEL_0
#define LEDC_DUTY_RES       LEDC_TIMER_10_BIT  // 10位分辨率，占空比范围0-1023
#define LEDC_FREQUENCY      40000               // PWM频率40kHz

#define EXAMPLE_ESP_WIFI_SSID      CONFIG_ESP_WIFI_SSID
#define EXAMPLE_ESP_WIFI_PASS      CONFIG_ESP_WIFI_PASSWORD
#define EXAMPLE_ESP_WIFI_CHANNEL   CONFIG_ESP_WIFI_CHANNEL
#define EXAMPLE_MAX_STA_CONN       CONFIG_ESP_MAX_STA_CONN

static inline int min_int(int a, int b) { return (a < b) ? a : b; }
static inline int max_int(int a, int b) { return (a > b) ? a : b; }

static bool queue_shell_motion_sequence(const char *sequence, motion_cmd_t type);
static void clear_solve_execution_plan(void);
static int run_scramble(char *sequence, const char *fixed_scramble,
                        const char white_green_pos[3]);

static bool enqueue_motion_cmd_msg(const motion_cmd_msg_t *msg)
{
    if (motion_cmd_queue == NULL || msg == NULL) {
        return false;
    }
    return xQueueSend(motion_cmd_queue, msg, 0) == pdPASS;
}

static bool enqueue_motion_cmd(motion_cmd_t type)
{
    motion_cmd_msg_t msg = {
        .type = type,
        .arg_int = 0,
        .arg_float = 0.0f,
        .arg_name = {0},
    };
    return enqueue_motion_cmd_msg(&msg);
}

static void print_gripper_shell_help(void)
{
    ESP_LOGI(TAG, "gripper shell commands:");
    ESP_LOGI(TAG, "  gh");
    ESP_LOGI(TAG, "  arm_zero_save  (save current node 1/3 angles as parallel zero)");
    ESP_LOGI(TAG, "  arm_home       (return arm nodes 1/3 to the saved parallel zero)");
    ESP_LOGI(TAG, "  gr");
    ESP_LOGI(TAG, "  gp");
    ESP_LOGI(TAG, "  gc");
    ESP_LOGI(TAG, "  gm <motions>");
    ESP_LOGI(TAG, "  gf <formula>");
    ESP_LOGI(TAG, "  gx <formula>");
    ESP_LOGI(TAG, "  cfop <formula>");
    ESP_LOGI(TAG, "  cfop formula <formula>");
    ESP_LOGI(TAG, "  cfop facelets <URFDLB facelets>");
    ESP_LOGI(TAG, "  cfop camera");
    ESP_LOGI(TAG, "  cfop self");
    ESP_LOGI(TAG, "  gt <r|l> <+|-|*>");
    ESP_LOGI(TAG, "  gi [interval_ms]");
    ESP_LOGI(TAG, "  gcur [interval_ms]");
    ESP_LOGI(TAG, "  gcycle N");
    ESP_LOGI(TAG, "  gpos");
    ESP_LOGI(TAG, "  1");
    ESP_LOGI(TAG, "  2");
    ESP_LOGI(TAG, "  gstat");
    ESP_LOGI(TAG, "  gset <name> <value>");
    ESP_LOGI(TAG, "  gdump");
    ESP_LOGI(TAG, "  gstop");
    ESP_LOGI(TAG, "  gspin <r|l> <cw|ccw>  (one 360deg CD jog; gstop stops early)");
    ESP_LOGI(TAG, "  x3trap  (X firmware CD trapezoid test: arm ID 3 +360deg then return)");
    ESP_LOGI(TAG, "  x3cfg   (read-only: print saved X firmware configuration for arm ID 3)");
    ESP_LOGI(TAG, "  gset arm_cd_accel|arm_cd_decel|arm_cd_speed|arm_cd_current <value>");
    ESP_LOGI(TAG, "  gset finger_cd_accel|finger_cd_decel|finger_cd_speed|finger_clamp_current|finger_release_current <value>");
    ESP_LOGI(TAG, "  gset arm_stall_ms|finger_contact_ms|min_progress|motion_timeout_ms <value>");
}

static const char *normalize_shell_motion_sequence(const char *sequence)
{
    if (sequence == NULL) {
        return NULL;
    }
    if (strcmp(sequence, "R1") == 0) {
        return "R1 L+F R0";
    }
    if (strcmp(sequence, "L1") == 0) {
        return "L1 R+F L0";
    }
    if (strcmp(sequence, "R2") == 0) {
        return "R2 R+N R0";
    }
    if (strcmp(sequence, "L2") == 0) {
        return "L2 L+N L0";
    }
    return sequence;
}

static char *alloc_motion_sequence_buffer(void)
{
    char *buffer = heap_caps_calloc(1, MOTION_SEQUENCE_LEN,
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buffer == NULL) {
        buffer = heap_caps_calloc(1, MOTION_SEQUENCE_LEN, MALLOC_CAP_8BIT);
    }
    return buffer;
}

static void *calloc_psram_preferred(size_t count, size_t size)
{
    void *buffer = heap_caps_calloc(count, size,
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buffer == NULL) {
        buffer = calloc(count, size);
    }
    return buffer;
}

static bool print_formula_motion_sequence(const char *formula)
{
    if (formula == NULL || formula[0] == '\0') {
        ESP_LOGE(TAG, "invalid formula, expected gf <formula>");
        return true;
    }

    char *motion_sequence = alloc_motion_sequence_buffer();
    if (motion_sequence == NULL) {
        ESP_LOGE(TAG, "formula conversion buffer allocation failed");
        return true;
    }

    int total_time = solution_to_motion("RU", formula, motion_sequence);
    if (total_time < 0) {
        ESP_LOGE(TAG, "formula conversion failed: %s", formula);
        free(motion_sequence);
        return true;
    }

    ESP_LOGI(TAG, "[formula] formula=%s", formula);
    ESP_LOGI(TAG, "[formula] motions=%s (%dms)", motion_sequence, total_time);
    free(motion_sequence);
    return true;
}

static bool queue_formula_motion_sequence(const char *formula)
{
    if (formula == NULL || formula[0] == '\0') {
        ESP_LOGE(TAG, "invalid formula, expected gx <formula>");
        return true;
    }

    char *motion_sequence = alloc_motion_sequence_buffer();
    if (motion_sequence == NULL) {
        ESP_LOGE(TAG, "formula conversion buffer allocation failed");
        return true;
    }

    int total_time = solution_to_motion("RU", formula, motion_sequence);
    if (total_time < 0 || motion_sequence[0] == '\0') {
        ESP_LOGE(TAG, "formula conversion failed: %s", formula);
        free(motion_sequence);
        return true;
    }

    ESP_LOGI(TAG, "[formula] execute formula=%s", formula);
    ESP_LOGI(TAG, "[formula] execute motions=%s (%dms)", motion_sequence, total_time);
    bool queued = queue_shell_motion_sequence(motion_sequence, CMD_MOTIONS);
    free(motion_sequence);
    return queued;
}

static const char *cfop_status_name(int status)
{
    switch (status) {
    case CFOP_OK:
        return "ok";
    case CFOP_ERR_ARG:
        return "arg";
    case CFOP_ERR_FACELETS:
        return "facelets";
    case CFOP_ERR_TOKEN:
        return "token";
    case CFOP_ERR_OUTPUT:
        return "output";
    case CFOP_ERR_UNSOLVED:
        return "unsolved";
    default:
        return "unknown";
    }
}

static const char *cfop_solver_status_name(int status)
{
    switch (status) {
    case CFOP_SOLVER_OK:
        return "ok";
    case CFOP_SOLVER_ERR_ARG:
        return "arg";
    case CFOP_SOLVER_ERR_FACELETS:
        return "facelets";
    case CFOP_SOLVER_ERR_TABLES:
        return "tables";
    case CFOP_SOLVER_ERR_VALIDATE:
        return "validate";
    case CFOP_SOLVER_ERR_CROSS:
        return "cross";
    case CFOP_SOLVER_ERR_F2L:
        return "f2l";
    case CFOP_SOLVER_ERR_OLL:
        return "oll";
    case CFOP_SOLVER_ERR_PLL:
        return "pll";
    case CFOP_SOLVER_ERR_ADAPT:
        return "adapt";
    default:
        return "unknown";
    }
}

static void log_cfop_stage_raw(const char *stage, const char *formula)
{
    ESP_LOGI(TAG, LOG_COLOR_WHITE "[cfop-camera] %s_raw=%s" LOG_COLOR_RESET,
             stage, (formula != NULL && formula[0] != '\0') ? formula : "");
}

static void log_cfop_stage_robot(const char *stage, const char *formula)
{
    ESP_LOGI(TAG, LOG_COLOR_GREEN "[cfop-camera] %s_robot=%s" LOG_COLOR_RESET,
             stage, (formula != NULL && formula[0] != '\0') ? formula : "");
}

static void log_cfop_formula_check(const cfop_formula_check_t *check)
{
    if (check == NULL) {
        return;
    }
    ESP_LOGI(TAG, "[cfop] status=%s(%d)", cfop_status_name(check->status), check->status);
    if (check->formula_valid) {
        ESP_LOGI(TAG, "[cfop] human_formula=%s", check->formula.human_formula);
        ESP_LOGI(TAG, "[cfop] robot_formula=%s", check->formula.robot_formula);
        ESP_LOGI(TAG, "[cfop] orientation_before=%s", check->formula.orientation_before);
        ESP_LOGI(TAG, "[cfop] orientation_after=%s", check->formula.orientation_after);
    }
    if (check->apply_valid) {
        ESP_LOGI(TAG, "[cfop] actual_facelets=%s", check->actual_facelets);
        ESP_LOGI(TAG, "[cfop] verified=%s", check->verified ? "true" : "false");
    }
}

static int cfop_log_face_offset(char face)
{
    switch (face) {
    case 'U':
        return 0;
    case 'R':
        return 9;
    case 'F':
        return 18;
    case 'D':
        return 27;
    case 'L':
        return 36;
    case 'B':
        return 45;
    default:
        return -1;
    }
}

static char cfop_log_face_from_index(int index)
{
    static const char face_order[6] = {'U', 'R', 'F', 'D', 'L', 'B'};
    if (index < 0 || index >= CFOP_FACELETS_LEN) {
        return '\0';
    }
    return face_order[index / 9];
}

static char cfop_log_opposite_face(char face)
{
    switch (face) {
    case 'U':
        return 'D';
    case 'D':
        return 'U';
    case 'R':
        return 'L';
    case 'L':
        return 'R';
    case 'F':
        return 'B';
    case 'B':
        return 'F';
    default:
        return '\0';
    }
}

static bool cfop_log_cubie_has_face(const uint8_t *indices, size_t count, char face)
{
    for (size_t i = 0; i < count; i++) {
        if (cfop_log_face_from_index(indices[i]) == face) {
            return true;
        }
    }
    return false;
}

static void cfop_log_make_center_solved_facelets(const char facelets[55], char solved[55])
{
    for (int face = 0; face < 6; face++) {
        int offset = face * 9;
        char center = facelets[offset + 4];
        for (int i = 0; i < 9; i++) {
            solved[offset + i] = center;
        }
    }
    solved[CFOP_FACELETS_LEN] = '\0';
}

static bool cfop_log_indices_match_target(const char state[55],
                                          const char target[55],
                                          const uint8_t *indices,
                                          size_t count)
{
    for (size_t i = 0; i < count; i++) {
        if (state[indices[i]] != target[indices[i]]) {
            return false;
        }
    }
    return true;
}

static bool cfop_log_cross_ok(const char state[55], const char target[55], char bottom_face)
{
    static const uint8_t edges[12][2] = {
        {7, 19},  {5, 10},  {1, 46},  {3, 37},
        {28, 25}, {32, 16}, {34, 52}, {30, 43},
        {23, 12}, {21, 41}, {48, 14}, {50, 39}
    };
    int matched = 0;
    for (int i = 0; i < 12; i++) {
        if (!cfop_log_cubie_has_face(edges[i], 2, bottom_face)) {
            continue;
        }
        if (!cfop_log_indices_match_target(state, target, edges[i], 2)) {
            return false;
        }
        matched++;
    }
    return matched == 4;
}

static bool cfop_log_f2l_ok(const char state[55], const char target[55], char top_face)
{
    static const uint8_t edges[12][2] = {
        {7, 19},  {5, 10},  {1, 46},  {3, 37},
        {28, 25}, {32, 16}, {34, 52}, {30, 43},
        {23, 12}, {21, 41}, {48, 14}, {50, 39}
    };
    static const uint8_t corners[8][3] = {
        {8, 20, 9}, {2, 11, 45}, {0, 47, 36}, {6, 38, 18},
        {29, 15, 26}, {27, 24, 44}, {33, 42, 53}, {35, 51, 17}
    };
    for (int i = 0; i < 12; i++) {
        if (cfop_log_cubie_has_face(edges[i], 2, top_face)) {
            continue;
        }
        if (!cfop_log_indices_match_target(state, target, edges[i], 2)) {
            return false;
        }
    }
    for (int i = 0; i < 8; i++) {
        if (cfop_log_cubie_has_face(corners[i], 3, top_face)) {
            continue;
        }
        if (!cfop_log_indices_match_target(state, target, corners[i], 3)) {
            return false;
        }
    }
    return true;
}

static bool cfop_log_oll_ok(const char state[55], char top_face)
{
    int offset = cfop_log_face_offset(top_face);
    if (offset < 0) {
        return false;
    }
    char top_color = state[offset + 4];
    for (int i = 0; i < 9; i++) {
        if (state[offset + i] != top_color) {
            return false;
        }
    }
    return true;
}

static bool cfop_log_solved_ok(const char state[55], const char target[55])
{
    return strncmp(state, target, CFOP_FACELETS_LEN) == 0;
}

static void cfop_log_restore_centers(const char reference[55], char facelets[55])
{
    static const int center_indices[6] = {4, 13, 22, 31, 40, 49};
    for (int i = 0; i < 6; i++) {
        facelets[center_indices[i]] = reference[center_indices[i]];
    }
}

static int cfop_log_apply_stage(const char *stage,
                                const char *formula,
                                char current[55],
                                char next[55])
{
    if (formula == NULL || formula[0] == '\0') {
        memcpy(next, current, CFOP_FACELETS_LEN + 1);
        ESP_LOGI(TAG, "[cfop-camera] verify_%s_apply=skipped_empty", stage);
        return CFOP_OK;
    }

    int ret = cfop_apply_robot_formula(current, formula, next);
    ESP_LOGI(TAG, "[cfop-camera] verify_%s_apply=%s(%d)",
             stage, cfop_status_name(ret), ret);
    if (ret != CFOP_OK) {
        memcpy(next, current, CFOP_FACELETS_LEN + 1);
    } else {
        cfop_log_restore_centers(current, next);
    }
    return ret;
}

static void log_cfop_camera_stage_verify(const char start_facelets[55],
                                         const char white_green_pos[3],
                                         const cfop_solver_result_t *result)
{
    if (start_facelets == NULL || white_green_pos == NULL || result == NULL) {
        return;
    }

    char bottom_face = white_green_pos[0];
    char top_face = cfop_log_opposite_face(bottom_face);
    if (cfop_log_face_offset(bottom_face) < 0 || cfop_log_face_offset(top_face) < 0) {
        ESP_LOGW(TAG, "[cfop-camera] verify_stage skipped: invalid bottom/top face");
        return;
    }

    static char target[55];
    static char current[55];
    static char next[55];
    cfop_log_make_center_solved_facelets(start_facelets, target);
    memcpy(current, start_facelets, CFOP_FACELETS_LEN + 1);

    ESP_LOGI(TAG, "[cfop-camera] verify_target_facelets=%s", target);
    ESP_LOGI(TAG, "[cfop-camera] verify_bottom_face=%c top_face=%c",
             bottom_face, top_face);

    int ret = cfop_log_apply_stage("Cross", result->cross_robot, current, next);
    ESP_LOGI(TAG, "[cfop-camera] after_Cross_facelets=%s", next);
    ESP_LOGI(TAG, "[cfop-camera] check_Cross=%s",
             (ret == CFOP_OK && cfop_log_cross_ok(next, target, bottom_face)) ? "true" : "false");
    memcpy(current, next, CFOP_FACELETS_LEN + 1);

    ret = cfop_log_apply_stage("F2L", result->f2l_robot, current, next);
    ESP_LOGI(TAG, "[cfop-camera] after_F2L_facelets=%s", next);
    ESP_LOGI(TAG, "[cfop-camera] check_F2L=%s",
             (ret == CFOP_OK && cfop_log_f2l_ok(next, target, top_face)) ? "true" : "false");
    memcpy(current, next, CFOP_FACELETS_LEN + 1);

    ret = cfop_log_apply_stage("OLL", result->oll_robot, current, next);
    ESP_LOGI(TAG, "[cfop-camera] after_OLL_facelets=%s", next);
    ESP_LOGI(TAG, "[cfop-camera] check_OLL=%s",
             (ret == CFOP_OK && cfop_log_oll_ok(next, top_face)) ? "true" : "false");
    memcpy(current, next, CFOP_FACELETS_LEN + 1);

    ret = cfop_log_apply_stage("PLL", result->pll_robot, current, next);
    ESP_LOGI(TAG, "[cfop-camera] after_PLL_facelets=%s", next);
    ESP_LOGI(TAG, "[cfop-camera] check_PLL_solved=%s",
             (ret == CFOP_OK && cfop_log_solved_ok(next, target)) ? "true" : "false");
}

static const char *tutorial_state_name(tutorial_state_t state)
{
    switch (state) {
        case TUTORIAL_IDLE: return "idle";
        case TUTORIAL_SCANNING: return "scanning";
        case TUTORIAL_PLAN_READY: return "plan_ready";
        case TUTORIAL_STAGE_RUNNING: return "stage_running";
        case TUTORIAL_STAGE_COMPLETE: return "stage_complete";
        case TUTORIAL_STAGE_CHECKING: return "stage_checking";
        case TUTORIAL_RECOVERING: return "recovering";
        case TUTORIAL_RECOVERED: return "recovered";
        case TUTORIAL_FINISHED: return "finished";
        case TUTORIAL_ERROR: return "error";
        case TUTORIAL_ABORTED: return "aborted";
        default: return "unknown";
    }
}

static const char *tutorial_stage_raw_formula(int stage)
{
    static const char *const formulas[SOLVE_EXECUTION_MAX_STAGES] = {
        g_cfop_camera_result.cross,
        g_cfop_camera_result.f2l,
        g_cfop_camera_result.oll,
        g_cfop_camera_result.pll,
    };
    return stage >= 0 && stage < SOLVE_EXECUTION_MAX_STAGES ? formulas[stage] : "";
}

static const char *tutorial_stage_name(int stage)
{
    static const char *const names[SOLVE_EXECUTION_MAX_STAGES] = {
        "Cross", "F2L", "OLL", "PLL"
    };
    return stage >= 0 && stage < SOLVE_EXECUTION_MAX_STAGES ? names[stage] : "CFOP";
}

static const char *tutorial_stage_robot_formula(int stage)
{
    static const char *const formulas[SOLVE_EXECUTION_MAX_STAGES] = {
        g_cfop_camera_result.cross_robot,
        g_cfop_camera_result.f2l_robot,
        g_cfop_camera_result.oll_robot,
        g_cfop_camera_result.pll_robot,
    };
    return stage >= 0 && stage < SOLVE_EXECUTION_MAX_STAGES ? formulas[stage] : "";
}

static bool tutorial_lock(TickType_t timeout)
{
    return g_tutorial_mutex != NULL && xSemaphoreTake(g_tutorial_mutex, timeout) == pdTRUE;
}

static void tutorial_unlock(void)
{
    xSemaphoreGive(g_tutorial_mutex);
}

static void reset_tutorial_runtime_state(void)
{
    if (!tutorial_lock(pdMS_TO_TICKS(500))) {
        ESP_LOGE(TAG, "[reset] failed to lock tutorial session");
        return;
    }
    uint32_t next_session_id = g_tutorial_session.session_id + 1;
    memset(&g_tutorial_session, 0, sizeof(g_tutorial_session));
    g_tutorial_session.session_id = next_session_id;
    g_tutorial_session.state = TUTORIAL_IDLE;
    g_tutorial_session.checking_stage = -1;
    g_tutorial_session.pending_prepare_stage = -1;
    tutorial_unlock();
}

static void reset_robot_runtime_state(void)
{
    if (motion_cmd_queue != NULL) {
        xQueueReset(motion_cmd_queue);
    }
    clear_solve_execution_plan();
    memset(&g_cfop_camera_result, 0, sizeof(g_cfop_camera_result));
    g_motion_sequence[0] = '\0';
    g_white_green_pos[0] = '\0';
    g_white_green_pos[1] = '\0';
    g_estimate_time.motion_sequence = 0;
    reset_tutorial_runtime_state();

    atomic_store(&g_restore, false);
    atomic_store(&g_tutorial_requested, false);
    atomic_store(&g_tutorial_check_requested, false);
    atomic_store(&g_tutorial_recovery_requested, false);
    atomic_store(&g_cube_clamped, false);
    atomic_store(&g_motor_enable, false);
    atomic_store(&g_motor_error, false);
    atomic_store(&g_flip_completed, true);
    atomic_store(&g_time_cost_us, 0);
    gripper_clear_stop_request();
    ESP_LOGW(TAG, "[reset] all runtime state cleared; motors remain at held positions");
}

static bool request_system_reset(void)
{
    ESP_LOGW(TAG, "[reset] global stop requested");
    atomic_store(&g_system_reset_requested, true);
    atomic_store(&g_capture_reset, true);
    atomic_store(&g_restore, false);
    atomic_store(&g_tutorial_requested, false);
    atomic_store(&g_tutorial_check_requested, false);
    atomic_store(&g_tutorial_recovery_requested, false);
    gripper_request_stop();
    motion_stop_current_monitor();

    if (motion_cmd_queue == NULL) {
        ESP_LOGE(TAG, "[reset] motion queue is unavailable");
        return false;
    }
    xQueueReset(motion_cmd_queue);
    if (!enqueue_motion_cmd(CMD_SYSTEM_RESET)) {
        ESP_LOGE(TAG, "[reset] failed to enqueue runtime reset");
        return false;
    }
    return true;
}

static bool tutorial_conjugate_formula_z2(const char *input,
                                          char output[SCRAMBLE_SEQUENCE_LEN])
{
    static const char face_map[26] = {
        ['B' - 'A'] = 'B',
        ['D' - 'A'] = 'U',
        ['F' - 'A'] = 'F',
        ['L' - 'A'] = 'R',
        ['R' - 'A'] = 'L',
        ['U' - 'A'] = 'D',
    };
    if (input == NULL || output == NULL) {
        return false;
    }

    size_t out = 0;
    for (const char *p = input; *p != '\0'; p++) {
        char value = *p;
        if (value >= 'A' && value <= 'Z' && face_map[value - 'A'] != '\0') {
            value = face_map[value - 'A'];
        }
        if (out + 1 >= SCRAMBLE_SEQUENCE_LEN) {
            output[0] = '\0';
            return false;
        }
        output[out++] = value;
    }
    output[out] = '\0';
    return true;
}

static bool tutorial_build_equivalent_scramble(const char normalized_facelets[55],
                                                char equivalent[SCRAMBLE_SEQUENCE_LEN],
                                                int *move_count)
{
    if (normalized_facelets == NULL || equivalent == NULL || move_count == NULL) {
        return false;
    }

    equivalent[0] = '\0';
    *move_count = 0;
    if (cfop_validate_facelets(normalized_facelets) != CFOP_OK) {
        ESP_LOGE(TAG, "[tutorial] equivalent scramble rejected: invalid normalized facelets");
        return false;
    }

    char solution[SCRAMBLE_SEQUENCE_LEN] = {0};
    Search *search = calloc_psram_preferred(1, sizeof(Search));
    if (search == NULL) {
        ESP_LOGE(TAG, "[tutorial] equivalent scramble failed: out of memory");
        return false;
    }
    int solution_length = SearchSolution(search, solution, normalized_facelets,
                                         22, 10000, 20);
    free(search);
    if (solution_length < 0) {
        ESP_LOGE(TAG, "[tutorial] equivalent scramble search failed: %d", solution_length);
        return false;
    }

    char white_down_formula[SCRAMBLE_SEQUENCE_LEN] = {0};
    if (solution_length > 0) {
        int reversed_moves = reverse_solution(solution, white_down_formula);
        if (reversed_moves < 0) {
            ESP_LOGE(TAG, "[tutorial] equivalent scramble inversion failed");
            return false;
        }
        *move_count = reversed_moves;
    }

    char actual[CFOP_FACELETS_LEN + 1];
    int apply_ret = cfop_apply_robot_formula(CFOP_SOLVED_FACELETS,
                                              white_down_formula, actual);
    if (apply_ret != CFOP_OK || strcmp(actual, normalized_facelets) != 0) {
        ESP_LOGE(TAG,
                 "[tutorial] equivalent scramble verification failed apply=%s(%d)",
                 cfop_status_name(apply_ret), apply_ret);
        *move_count = 0;
        return false;
    }

    // The CFOP state is white-down/green-front. Expose one replay formula in
    // the console's white-up/green-front frame by conjugating with z2.
    if (!tutorial_conjugate_formula_z2(white_down_formula, equivalent)) {
        ESP_LOGE(TAG, "[tutorial] white-up scramble conversion failed");
        *move_count = 0;
        return false;
    }

    // z2 is self-inverse. Convert the displayed formula back and verify it
    // reaches the recognized normalized state before exposing it to the UI.
    char round_trip[SCRAMBLE_SEQUENCE_LEN] = {0};
    if (!tutorial_conjugate_formula_z2(equivalent, round_trip)) {
        equivalent[0] = '\0';
        *move_count = 0;
        return false;
    }
    apply_ret = cfop_apply_robot_formula(CFOP_SOLVED_FACELETS, round_trip, actual);
    if (apply_ret != CFOP_OK || strcmp(actual, normalized_facelets) != 0) {
        ESP_LOGE(TAG,
                 "[tutorial] white-up scramble round-trip failed apply=%s(%d)",
                 cfop_status_name(apply_ret), apply_ret);
        equivalent[0] = '\0';
        *move_count = 0;
        return false;
    }

    ESP_LOGI(TAG,
             "[tutorial] equivalent_scramble=%s frame=white_up_green_front moves=%d verified=true",
             equivalent[0] != '\0' ? equivalent : "already_solved", *move_count);
    return true;
}

static void tutorial_set_error(const char *message, int pending_prepare_stage)
{
    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        ESP_LOGE(TAG, "[tutorial] failed to lock session while reporting error");
        return;
    }
    g_tutorial_session.state = TUTORIAL_ERROR;
    g_tutorial_session.pending_prepare_stage = pending_prepare_stage;
    snprintf(g_tutorial_session.error, sizeof(g_tutorial_session.error), "%s",
             message != NULL ? message : "unknown_error");
    tutorial_unlock();
    ESP_LOGE(TAG, "[tutorial] error=%s pending_prepare_stage=%d",
             message != NULL ? message : "unknown_error", pending_prepare_stage);
}

static bool tutorial_begin_scanning(void)
{
    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        return false;
    }
    uint32_t next_session_id = g_tutorial_session.session_id + 1;
    memset(&g_tutorial_session, 0, sizeof(g_tutorial_session));
    g_tutorial_session.session_id = next_session_id;
    g_tutorial_session.state = TUTORIAL_SCANNING;
    g_tutorial_session.checking_stage = -1;
    g_tutorial_session.pending_prepare_stage = -1;
    tutorial_unlock();
    return true;
}

static bool tutorial_prepare_plan(const char start_facelets[55],
                                  const char white_green_pos[3])
{
    if (start_facelets == NULL || white_green_pos == NULL) {
        return false;
    }

    char equivalent_scramble[SCRAMBLE_SEQUENCE_LEN] = {0};
    int equivalent_scramble_moves = 0;
    bool equivalent_scramble_verified = tutorial_build_equivalent_scramble(
        g_cfop_camera_result.normalized_facelets,
        equivalent_scramble,
        &equivalent_scramble_moves);

    char normalized_start[CFOP_FACELETS_LEN + 1] = {0};
    if (cfop_solver_normalize_camera_facelets(start_facelets, white_green_pos,
                                              normalized_start) != CFOP_SOLVER_OK) {
        ESP_LOGE(TAG, "[tutorial] failed to normalize initial comparison state");
        return false;
    }

    if (!tutorial_lock(pdMS_TO_TICKS(500))) {
        return false;
    }

    tutorial_session_t *session = &g_tutorial_session;
    memcpy(session->input_facelets, normalized_start, CFOP_FACELETS_LEN + 1);
    memcpy(session->white_green_pos, white_green_pos, sizeof(session->white_green_pos));
    memcpy(session->target_facelets, CFOP_SOLVED_FACELETS, CFOP_FACELETS_LEN + 1);
    session->current_stage = 0;
    session->completed_stages = 0;
    session->checking_stage = -1;
    session->pending_prepare_stage = -1;
    session->equivalent_scramble_moves = equivalent_scramble_moves;
    session->equivalent_scramble_verified = equivalent_scramble_verified;
    snprintf(session->equivalent_scramble, sizeof(session->equivalent_scramble),
             "%s", equivalent_scramble);
    session->error[0] = '\0';

    char target_robot[CFOP_FACELETS_LEN + 1];
    char current[CFOP_FACELETS_LEN + 1];
    char next[CFOP_FACELETS_LEN + 1];
    cfop_log_make_center_solved_facelets(start_facelets, target_robot);
    memcpy(current, start_facelets, sizeof(current));
    char bottom_face = white_green_pos[0];
    char top_face = cfop_log_opposite_face(bottom_face);
    bool all_verified = true;

    for (int stage = 0; stage < SOLVE_EXECUTION_MAX_STAGES; stage++) {
        session->estimated_time_ms[stage] =
            g_solve_execution_plan.stage_time_ms[stage];
        if (cfop_solver_normalize_camera_facelets(
                current, white_green_pos,
                session->before_facelets[stage]) != CFOP_SOLVER_OK) {
            ESP_LOGE(TAG, "[tutorial] failed to normalize %s before-state",
                     g_solve_execution_plan.stage_name[stage]);
            all_verified = false;
            break;
        }
        int ret = cfop_log_apply_stage(g_solve_execution_plan.stage_name[stage],
                                       tutorial_stage_robot_formula(stage), current, next);
        bool verified = false;
        if (ret == CFOP_OK) {
            if (stage == 0) {
                verified = cfop_log_cross_ok(next, target_robot, bottom_face);
            } else if (stage == 1) {
                verified = cfop_log_f2l_ok(next, target_robot, top_face);
            } else if (stage == 2) {
                verified = cfop_log_oll_ok(next, top_face);
            } else {
                verified = cfop_log_solved_ok(next, target_robot);
            }
        }
        session->stage_verified[stage] = verified;
        all_verified = all_verified && verified;
        if (cfop_solver_normalize_camera_facelets(
                next, white_green_pos,
                session->after_facelets[stage]) != CFOP_SOLVER_OK) {
            ESP_LOGE(TAG, "[tutorial] failed to normalize %s after-state",
                     g_solve_execution_plan.stage_name[stage]);
            all_verified = false;
            break;
        }
        memcpy(current, next, sizeof(current));
    }

    tutorial_unlock();
    if (!all_verified) {
        ESP_LOGE(TAG, "[tutorial] software verification rejected the CFOP plan");
    }
    return all_verified;
}

static bool safe_clamp_then_prepare(const char *reason, bool allow_empty_clamp)
{
    ESP_LOGI(TAG, "[gripper-safe] %s: gc before gp",
             reason != NULL ? reason : "prepare");
    int clamp_ret = two_finger_clamp();
    if (clamp_ret != 0) {
        const gripper_status_t *status = gripper_get_status();
        bool empty_clamp = status != NULL &&
                           status->result == GRIPPER_RESULT_FAIL_EMPTY_CLAMP;
        if (!allow_empty_clamp || !empty_clamp) {
            ESP_LOGE(TAG, "[gripper-safe] %s: gc failed; gp blocked",
                     reason != NULL ? reason : "prepare");
            return false;
        }
        ESP_LOGW(TAG, "[gripper-safe] %s: empty gc accepted before placement gp",
                 reason != NULL ? reason : "prepare");
    }
    atomic_store(&g_cube_clamped, true);
    if (two_finger_prepare() != 0) {
        ESP_LOGE(TAG, "[gripper-safe] %s: gp failed",
                 reason != NULL ? reason : "prepare");
        return false;
    }
    atomic_store(&g_cube_clamped, false);
    atomic_store(&g_motor_enable, false);
    return true;
}

static bool prepare_for_cube_placement(const char *reason)
{
    ESP_LOGI(TAG, "[gripper-place] %s: gp without gc",
             reason != NULL ? reason : "placement");
    if (two_finger_prepare() != 0) {
        ESP_LOGE(TAG, "[gripper-place] %s: gp failed",
                 reason != NULL ? reason : "placement");
        return false;
    }
    atomic_store(&g_cube_clamped, false);
    atomic_store(&g_motor_enable, false);
    return true;
}

static bool print_cfop_check(const char *formula)
{
    cfop_formula_check_t check;
    int ret = cfop_check_formula(formula, CFOP_SOLVED_FACELETS, NULL, &check);
    log_cfop_formula_check(&check);
    ESP_LOGI(TAG, "[cfop] formula_check_done ret=%d", ret);
    return true;
}

static bool print_cfop_facelets_check(const char *facelets)
{
    cfop_facelets_check_t check;
    int ret = cfop_check_facelets(facelets, &check);
    ESP_LOGI(TAG, "[cfop] facelets_status=%s(%d)", cfop_status_name(ret), ret);
    if (ret == CFOP_OK) {
        ESP_LOGI(TAG, "[cfop] robot_facelets=%s", check.robot_facelets);
        ESP_LOGI(TAG, "[cfop] solver_facelets=%s", check.solver_facelets);
    }
    return true;
}

static bool run_cfop_camera_test_from_facelets(const char facelets[55], const char white_green_pos[3])
{
    ESP_LOGI(TAG, "[cfop-camera] begin");
    ESP_LOGI(TAG, "[cfop-camera] recognized_facelets=%s", facelets);
    if (white_green_pos == NULL || white_green_pos[0] == '\0' || white_green_pos[1] == '\0') {
        ESP_LOGE(TAG, "[cfop-camera] stop: missing white/green center positions");
        return false;
    }
    ESP_LOGI(TAG, "[cfop-camera] white_center=%c green_center=%c target=D_white,F_green",
             white_green_pos[0], white_green_pos[1]);

    cfop_facelets_check_t facelets_check;
    int ret = cfop_check_facelets(facelets, &facelets_check);
    ESP_LOGI(TAG, "[cfop-camera] facelets_valid=%s status=%s(%d)",
             ret == CFOP_OK ? "true" : "false", cfop_status_name(ret), ret);
    if (ret != CFOP_OK) {
        ESP_LOGE(TAG, "[cfop-camera] stop: invalid camera facelets");
        return false;
    }
    ESP_LOGI(TAG, "[cfop-camera] robot_facelets=%s", facelets_check.robot_facelets);
    ESP_LOGI(TAG, "[cfop-camera] solver_facelets=%s", facelets_check.solver_facelets);

    ret = cfop_solver_solve_camera_facelets(facelets, white_green_pos, &g_cfop_camera_result);
    ESP_LOGI(TAG, "[cfop-camera] backend=d4m4s74_cfop status=%s(%d)",
             cfop_solver_status_name(ret), ret);
    ESP_LOGI(TAG, "[cfop-camera] normalization_map=%s", g_cfop_camera_result.normalization_map);
    ESP_LOGI(TAG, "[cfop-camera] normalized_facelets=%s", g_cfop_camera_result.normalized_facelets);
    ESP_LOGI(TAG, "[cfop-camera] normalized_centers U=%c R=%c F=%c D=%c L=%c B=%c",
             g_cfop_camera_result.normalized_facelets[4],
             g_cfop_camera_result.normalized_facelets[13],
             g_cfop_camera_result.normalized_facelets[22],
             g_cfop_camera_result.normalized_facelets[31],
             g_cfop_camera_result.normalized_facelets[40],
             g_cfop_camera_result.normalized_facelets[49]);
    ESP_LOGI(TAG, "[cfop-camera] solved_input=%s cfop_solved=%s",
             g_cfop_camera_result.solved_input ? "true" : "false",
             g_cfop_camera_result.cfop_solved ? "true" : "false");
    log_cfop_stage_raw("Cross", g_cfop_camera_result.cross);
    log_cfop_stage_robot("Cross", g_cfop_camera_result.cross_robot);
    log_cfop_stage_raw("F2L", g_cfop_camera_result.f2l);
    log_cfop_stage_robot("F2L", g_cfop_camera_result.f2l_robot);
    log_cfop_stage_raw("OLL", g_cfop_camera_result.oll);
    log_cfop_stage_robot("OLL", g_cfop_camera_result.oll_robot);
    log_cfop_stage_raw("PLL", g_cfop_camera_result.pll);
    log_cfop_stage_robot("PLL", g_cfop_camera_result.pll_robot);
    ESP_LOGI(TAG, LOG_COLOR_WHITE "[cfop-camera] full_formula_raw=%s" LOG_COLOR_RESET,
             g_cfop_camera_result.full_formula);
    ESP_LOGI(TAG, LOG_COLOR_GREEN "[cfop-camera] full_formula_robot=%s" LOG_COLOR_RESET,
             g_cfop_camera_result.full_formula_robot);
    if (ret == CFOP_SOLVER_OK) {
        log_cfop_camera_stage_verify(facelets, white_green_pos, &g_cfop_camera_result);
    }
    ESP_LOGI(TAG, "[cfop-camera] end ok=%s", ret == CFOP_SOLVER_OK ? "true" : "false");
    return ret == CFOP_SOLVER_OK;
}

static bool queue_shell_motion_sequence(const char *sequence, motion_cmd_t type)
{
    if (sequence == NULL) {
        return false;
    }
    size_t len = strlen(sequence);
    if (len == 0 || len >= MOTION_SEQUENCE_LEN) {
        ESP_LOGE(TAG, "invalid motion sequence length");
        return true;
    }
    strncpy(g_motion_sequence, sequence, len);
    g_motion_sequence[len] = '\0';
    g_estimate_time.motion_sequence = 0;

    motion_cmd_msg_t msg = {
        .type = type,
        .arg_int = 0,
        .arg_float = 0.0f,
        .arg_name = {0},
    };
    return enqueue_motion_cmd_msg(&msg);
}

static void stop_spin_before_capture(void)
{
    if (!zdt_x_test_spin_active()) {
        return;
    }
    gripper_request_stop();
    for (int i = 0; i < 50; i++) {
        if (!zdt_x_test_spin_active()) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static bool run_coupled_motion_sequence_from_shell(void)
{
    if (g_motion_sequence[0] == '\0') {
        ESP_LOGE(TAG, "coupled motions aborted: empty motion sequence");
        return false;
    }
    ESP_LOGI(TAG, "gripper shell run coupled motions: %s", g_motion_sequence);
    enable_all();
    if (two_finger_clamp() != 0) {
        const gripper_status_t *status = gripper_get_status();
        if (status != NULL && status->result == GRIPPER_RESULT_FAIL_EMPTY_CLAMP) {
            ESP_LOGW(TAG, "coupled motions continue after empty clamp to test arm/finger coupling: %s", g_motion_sequence);
        } else {
            ESP_LOGE(TAG, "coupled motions aborted: clamp failed");
            return false;
        }
    }
    if (motions(g_motion_sequence) != 0) {
        ESP_LOGE(TAG, "coupled motions failed: %s", g_motion_sequence);
        return false;
    }
    ESP_LOGI(TAG, "gripper shell coupled motions done: %s", g_motion_sequence);
    return true;
}

static bool wait_without_reset(int delay_ms)
{
    int remaining_ms = delay_ms;
    while (remaining_ms > 0) {
        if (atomic_load(&g_system_reset_requested) || gripper_stop_requested()) {
            ESP_LOGW(TAG, "[reset] interrupted pending delay");
            return false;
        }
        int slice_ms = min_int(remaining_ms, 20);
        vTaskDelay(pdMS_TO_TICKS(slice_ms));
        remaining_ms -= slice_ms;
    }
    return true;
}

static bool run_solve_execution_plan(void)
{
    solve_execution_plan_t *plan = &g_solve_execution_plan;
    if (!plan->active || plan->stage_count <= 0 ||
        plan->stage_count > SOLVE_EXECUTION_MAX_STAGES) {
        ESP_LOGE(TAG, "solve execution plan is empty or invalid");
        return false;
    }

    ESP_LOGI(TAG, "[solve] execute solver=%s stages=%d estimated=%dms",
             plan->solver_name, plan->stage_count, plan->total_motion_time_ms);
    enable_all();
    if (two_finger_clamp() != 0) {
        ESP_LOGE(TAG, "[solve] execution aborted: clamp failed");
        return false;
    }

    for (int i = 0; i < plan->stage_count; i++) {
        if (atomic_load(&g_system_reset_requested) || gripper_stop_requested()) {
            ESP_LOGW(TAG, "[solve] execution interrupted before %s", plan->stage_name[i]);
            return false;
        }
        if (i > 0) {
            ESP_LOGI(TAG, "[solve] clamp both sides before %s", plan->stage_name[i]);
            if (two_finger_clamp() != 0) {
                ESP_LOGE(TAG, "[solve] clamp failed before %s", plan->stage_name[i]);
                return false;
            }
        }
        ESP_LOGI(TAG, "[solve] %s start (%d/%d): %s",
                 plan->stage_name[i], i + 1, plan->stage_count,
                 plan->stage_motion[i]);
        if (plan->stage_motion[i][0] == '\0') {
            ESP_LOGI(TAG, "[solve] %s already complete; no motion", plan->stage_name[i]);
        } else if (motions(plan->stage_motion[i]) != 0) {
            ESP_LOGE(TAG, "[solve] %s failed", plan->stage_name[i]);
            return false;
        }
        ESP_LOGI(TAG, "[solve] %s complete", plan->stage_name[i]);

        if (plan->pause_after_ms[i] > 0) {
            char reason[48];
            snprintf(reason, sizeof(reason), "pause after %s", plan->stage_name[i]);
            if (!safe_clamp_then_prepare(reason, false)) {
                return false;
            }
            ESP_LOGI(TAG, "[solve] pause %dms after %s",
                     plan->pause_after_ms[i], plan->stage_name[i]);
            if (!wait_without_reset(plan->pause_after_ms[i])) {
                return false;
            }
        }
    }

    plan->active = false;
    return true;
}

static bool finish_motion_sequence_for_cube_removal(void)
{
    return safe_clamp_then_prepare("cube removal", false);
}

static void tutorial_finish_prepared_stage(int stage)
{
    bool finished = stage + 1 >= SOLVE_EXECUTION_MAX_STAGES;
    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        tutorial_set_error("session_lock_failed", -1);
        return;
    }
    g_tutorial_session.completed_stages = stage + 1;
    g_tutorial_session.current_stage = stage + 1;
    g_tutorial_session.checking_stage = -1;
    g_tutorial_session.pending_prepare_stage = -1;
    g_tutorial_session.error[0] = '\0';
    g_tutorial_session.state = finished ? TUTORIAL_FINISHED : TUTORIAL_STAGE_COMPLETE;
    tutorial_unlock();

    if (finished) {
        g_solve_execution_plan.active = false;
        atomic_store(&g_tutorial_requested, false);
        atomic_store(&g_flip_completed, true);
        ESP_LOGI(TAG, "[tutorial] all CFOP stages complete");
    }
}

static bool tutorial_start_capture(void)
{
    int camera_state = atomic_load(&g_camera_state);
    if (camera_state > STATE_STABILIZING) {
        tutorial_set_error("camera_busy", -1);
        return false;
    }

    enable_all();
    atomic_store(&g_motor_enable, true);
    ESP_LOGI(TAG, "[tutorial] clamp cube before camera capture");
    if (two_finger_clamp() != 0) {
        tutorial_set_error("initial_clamp_failed", -1);
        return false;
    }
    atomic_store(&g_cube_clamped, true);
    if (!tutorial_begin_scanning()) {
        tutorial_set_error("session_init_failed", -1);
        return false;
    }
    clear_solve_execution_plan();
    atomic_store(&g_motor_error, false);
    atomic_store(&g_flip_completed, false);
    atomic_store(&g_tutorial_requested, true);
    atomic_store(&g_tutorial_check_requested, false);
    atomic_store(&g_tutorial_recovery_requested, false);
    atomic_store(&g_restore, true);
    ESP_LOGI(TAG, "[tutorial] cube clamped; camera capture requested");
    return true;
}

static bool tutorial_enter_plan_ready(void)
{
    if (!safe_clamp_then_prepare("tutorial plan ready", false)) {
        tutorial_set_error("plan_ready_prepare_failed", -1);
        return false;
    }
    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        tutorial_set_error("session_lock_failed", -1);
        return false;
    }
    g_tutorial_session.state = TUTORIAL_PLAN_READY;
    g_tutorial_session.error[0] = '\0';
    tutorial_unlock();
    ESP_LOGI(TAG, "[tutorial] plan ready; waiting for first stage");
    return true;
}

static bool tutorial_start_stage_check(void)
{
    int camera_state = atomic_load(&g_camera_state);
    if (camera_state > STATE_STABILIZING) {
        ESP_LOGW(TAG, "[tutorial-check] camera busy state=%d", camera_state);
        return false;
    }

    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        return false;
    }
    tutorial_state_t state = g_tutorial_session.state;
    int stage = g_tutorial_session.current_stage;
    bool allowed = (state == TUTORIAL_PLAN_READY || state == TUTORIAL_STAGE_COMPLETE) &&
                   stage >= 0 && stage < SOLVE_EXECUTION_MAX_STAGES &&
                   g_solve_execution_plan.active;
    if (!allowed) {
        tutorial_unlock();
        ESP_LOGW(TAG, "[tutorial-check] ignored state=%s stage=%d",
                 tutorial_state_name(state), stage);
        return false;
    }
    g_tutorial_session.state = TUTORIAL_STAGE_CHECKING;
    g_tutorial_session.checking_stage = stage;
    g_tutorial_session.learner_checked[stage] = false;
    g_tutorial_session.learner_passed[stage] = false;
    g_tutorial_session.learner_facelets[stage][0] = '\0';
    g_tutorial_session.learner_check_message[stage][0] = '\0';
    g_tutorial_session.error[0] = '\0';
    tutorial_unlock();

    enable_all();
    atomic_store(&g_motor_enable, true);
    ESP_LOGI(TAG, "[tutorial-check] clamp cube before checking %s",
             tutorial_stage_name(stage));
    if (two_finger_clamp() != 0) {
        tutorial_set_error("stage_check_clamp_failed", -1);
        return false;
    }

    atomic_store(&g_cube_clamped, true);
    atomic_store(&g_motor_error, false);
    atomic_store(&g_flip_completed, false);
    atomic_store(&g_tutorial_check_requested, true);
    atomic_store(&g_restore, true);
    ESP_LOGI(TAG, "[tutorial-check] camera capture requested stage=%s",
             tutorial_stage_name(stage));
    return true;
}

static void tutorial_record_stage_check_error(const char *message)
{
    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        ESP_LOGE(TAG, "[tutorial-check] failed to lock session for recognition error");
        return;
    }
    int stage = g_tutorial_session.checking_stage;
    if (stage >= 0 && stage < SOLVE_EXECUTION_MAX_STAGES) {
        g_tutorial_session.learner_checked[stage] = false;
        g_tutorial_session.learner_passed[stage] = false;
        g_tutorial_session.learner_facelets[stage][0] = '\0';
        snprintf(g_tutorial_session.learner_check_message[stage],
                 sizeof(g_tutorial_session.learner_check_message[stage]),
                 "%s", message != NULL ? message : "识别失败，请重新放置魔方后再检查。");
    }
    tutorial_unlock();
}

static bool tutorial_record_stage_check(const char facelets[55],
                                        const char white_green_pos[3])
{
    cfop_facelets_check_t facelets_check;
    int check_ret = cfop_check_facelets(facelets, &facelets_check);
    if (check_ret != CFOP_OK) {
        ESP_LOGE(TAG, "[tutorial-check] invalid recognized facelets status=%s(%d)",
                 cfop_status_name(check_ret), check_ret);
        tutorial_record_stage_check_error("识别到的魔方状态无效，请调整放置位置后重新检查。");
        return false;
    }

    char normalized[CFOP_FACELETS_LEN + 1] = {0};
    int normalize_ret = cfop_solver_normalize_camera_facelets(
        facelets, white_green_pos, normalized);
    if (normalize_ret != CFOP_SOLVER_OK) {
        ESP_LOGE(TAG, "[tutorial-check] normalization failed status=%d", normalize_ret);
        tutorial_record_stage_check_error("坐标归一化失败，请重新识别当前阶段。");
        return false;
    }

    bool cross_ok = cfop_log_cross_ok(normalized, CFOP_SOLVED_FACELETS, 'D');
    bool f2l_ok = cfop_log_f2l_ok(normalized, CFOP_SOLVED_FACELETS, 'U');
    bool oll_ok = f2l_ok && cfop_log_oll_ok(normalized, 'U');
    bool solved_ok = cfop_log_solved_ok(normalized, CFOP_SOLVED_FACELETS);

    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        return false;
    }
    int stage = g_tutorial_session.checking_stage;
    if (stage < 0 || stage >= SOLVE_EXECUTION_MAX_STAGES) {
        tutorial_unlock();
        ESP_LOGE(TAG, "[tutorial-check] missing active stage");
        return false;
    }

    bool passed = stage == 0 ? cross_ok :
                  stage == 1 ? f2l_ok :
                  stage == 2 ? oll_ok : solved_ok;
    const char *message = NULL;
    if (passed) {
        static const char *const passed_messages[SOLVE_EXECUTION_MAX_STAGES] = {
            "Cross 检查通过：白色十字完成，四个侧面棱块均与中心对齐。您可以继续下一个阶段。",
            "F2L 检查通过：底层和中层均已正确复原。您可以继续下一个阶段。",
            "OLL 检查通过：前两层保持完成，顶面颜色已全部朝上。您可以继续下一个阶段。",
            "PLL 检查通过：魔方已经完全复原，本次教学完成。",
        };
        message = passed_messages[stage];
    } else if (stage == 0) {
        message = "Cross 尚未完成：请检查白色十字以及四个侧面棱块是否与中心对齐。";
    } else if (stage == 1) {
        message = "F2L 尚未完成：请检查四组角棱配对是否都进入正确槽位。";
    } else if (stage == 2 && !f2l_ok) {
        message = "OLL 未通过：顶面操作破坏了前两层，请先恢复 F2L 再检查。";
    } else if (stage == 2) {
        message = "OLL 尚未完成：前两层正确，但顶面颜色还没有全部朝上。";
    } else {
        message = "PLL 尚未完成：仍有色块没有回到正确位置。";
    }

    g_tutorial_session.learner_checked[stage] = true;
    g_tutorial_session.learner_passed[stage] = passed;
    memcpy(g_tutorial_session.learner_facelets[stage],
           normalized, sizeof(g_tutorial_session.learner_facelets[stage]));
    snprintf(g_tutorial_session.learner_check_message[stage],
             sizeof(g_tutorial_session.learner_check_message[stage]),
             "%s", message);
    tutorial_unlock();

    ESP_LOGI(TAG,
             "[tutorial-check] stage=%s passed=%s cross=%s f2l=%s oll=%s solved=%s facelets=%s",
             tutorial_stage_name(stage), passed ? "true" : "false",
             cross_ok ? "true" : "false", f2l_ok ? "true" : "false",
             oll_ok ? "true" : "false", solved_ok ? "true" : "false", normalized);
    return true;
}

static bool tutorial_finish_stage_check(void)
{
    if (!safe_clamp_then_prepare("tutorial stage check", false)) {
        atomic_store(&g_tutorial_check_requested, false);
        atomic_store(&g_flip_completed, true);
        tutorial_set_error("stage_check_prepare_failed", -1);
        return false;
    }

    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        atomic_store(&g_tutorial_check_requested, false);
        atomic_store(&g_flip_completed, true);
        tutorial_set_error("session_lock_failed", -1);
        return false;
    }
    int stage = g_tutorial_session.checking_stage;
    bool recognized = stage >= 0 && stage < SOLVE_EXECUTION_MAX_STAGES &&
                      g_tutorial_session.learner_checked[stage];
    bool passed = recognized && g_tutorial_session.learner_passed[stage];
    g_tutorial_session.checking_stage = -1;
    if (!passed) {
        g_tutorial_session.state = g_tutorial_session.completed_stages > 0
            ? TUTORIAL_STAGE_COMPLETE
            : TUTORIAL_PLAN_READY;
    }
    tutorial_unlock();

    atomic_store(&g_tutorial_check_requested, false);
    if (passed) {
        tutorial_finish_prepared_stage(stage);
    }
    atomic_store(&g_flip_completed, true);
    ESP_LOGI(TAG, "[tutorial-check] complete stage=%d recognized=%s passed=%s",
             stage, recognized ? "true" : "false", passed ? "true" : "false");
    return recognized;
}

static bool tutorial_start_full_recovery(void)
{
    int camera_state = atomic_load(&g_camera_state);
    if (camera_state > STATE_STABILIZING) {
        ESP_LOGW(TAG, "[tutorial-recovery] camera busy state=%d", camera_state);
        return false;
    }

    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        return false;
    }
    int stage = g_tutorial_session.current_stage;
    bool allowed = (g_tutorial_session.state == TUTORIAL_PLAN_READY ||
                    g_tutorial_session.state == TUTORIAL_STAGE_COMPLETE) &&
                   stage >= 0 && stage < SOLVE_EXECUTION_MAX_STAGES &&
                   g_tutorial_session.learner_checked[stage] &&
                   !g_tutorial_session.learner_passed[stage];
    if (!allowed) {
        tutorial_state_t state = g_tutorial_session.state;
        tutorial_unlock();
        ESP_LOGW(TAG, "[tutorial-recovery] ignored state=%s stage=%d",
                 tutorial_state_name(state), stage);
        return false;
    }
    g_tutorial_session.state = TUTORIAL_RECOVERING;
    g_tutorial_session.error[0] = '\0';
    tutorial_unlock();

    enable_all();
    atomic_store(&g_motor_enable, true);
    ESP_LOGI(TAG, "[tutorial-recovery] clamp cube before full restore");
    if (two_finger_clamp() != 0) {
        tutorial_set_error("tutorial_recovery_clamp_failed", -1);
        return false;
    }

    clear_solve_execution_plan();
    atomic_store(&g_cube_clamped, true);
    atomic_store(&g_motor_error, false);
    atomic_store(&g_flip_completed, false);
    atomic_store(&g_tutorial_requested, false);
    atomic_store(&g_tutorial_check_requested, false);
    atomic_store(&g_tutorial_recovery_requested, true);
    atomic_store(&g_restore, true);
    ESP_LOGI(TAG,
             "[tutorial-recovery] camera capture requested solver=min2phase");
    return true;
}

static void tutorial_finish_full_recovery(bool success, const char *error)
{
    bool requested = atomic_exchange(&g_tutorial_recovery_requested, false);
    if (!requested) {
        return;
    }
    if (!success) {
        tutorial_set_error(error != NULL ? error : "tutorial_recovery_failed", -1);
        ESP_LOGE(TAG, "[tutorial-recovery] failed reason=%s",
                 error != NULL ? error : "tutorial_recovery_failed");
        return;
    }
    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        ESP_LOGE(TAG, "[tutorial-recovery] failed to lock completed session");
        return;
    }
    g_tutorial_session.state = TUTORIAL_RECOVERED;
    g_tutorial_session.pending_prepare_stage = -1;
    g_tutorial_session.error[0] = '\0';
    tutorial_unlock();
    ESP_LOGI(TAG, "[tutorial-recovery] full cube restore complete");
}

static bool tutorial_execute_next_stage(void)
{
    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        return false;
    }
    tutorial_state_t state = g_tutorial_session.state;
    int stage = g_tutorial_session.current_stage;
    if ((state != TUTORIAL_PLAN_READY && state != TUTORIAL_STAGE_COMPLETE) ||
        stage < 0 || stage >= SOLVE_EXECUTION_MAX_STAGES) {
        tutorial_unlock();
        ESP_LOGW(TAG, "[tutorial] next ignored state=%s stage=%d",
                 tutorial_state_name(state), stage);
        return false;
    }
    g_tutorial_session.state = TUTORIAL_STAGE_RUNNING;
    g_tutorial_session.error[0] = '\0';
    tutorial_unlock();

    const char *stage_name = g_solve_execution_plan.stage_name[stage];
    const char *stage_motion = g_solve_execution_plan.stage_motion[stage];
    ESP_LOGI(TAG, "[tutorial] %s start (%d/4): %s",
             stage_name, stage + 1, stage_motion);

    int64_t started_us = esp_timer_get_time();
    if (stage_motion[0] != '\0') {
        enable_all();
        atomic_store(&g_motor_enable, true);
        if (two_finger_clamp() != 0) {
            tutorial_set_error("stage_clamp_failed", -1);
            return false;
        }
        atomic_store(&g_cube_clamped, true);
        if (motions(stage_motion) != 0) {
            tutorial_set_error("stage_motion_failed", -1);
            atomic_store(&g_motor_error, true);
            return false;
        }
    } else {
        ESP_LOGI(TAG, "[tutorial] %s already complete; no motion", stage_name);
    }
    int actual_ms = (int)((esp_timer_get_time() - started_us) / 1000);

    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        tutorial_set_error("session_lock_failed", -1);
        return false;
    }
    g_tutorial_session.actual_time_ms[stage] = actual_ms;
    g_tutorial_session.pending_prepare_stage = stage_motion[0] != '\0' ? stage : -1;
    tutorial_unlock();

    if (stage_motion[0] != '\0' &&
        !safe_clamp_then_prepare(stage_name, false)) {
        tutorial_set_error("stage_prepare_failed", stage);
        return false;
    }

    tutorial_finish_prepared_stage(stage);
    ESP_LOGI(TAG, "[tutorial] %s complete actual=%dms", stage_name, actual_ms);
    return true;
}

static bool tutorial_retry_prepare(void)
{
    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        return false;
    }
    int stage = g_tutorial_session.pending_prepare_stage;
    bool retry_allowed = g_tutorial_session.state == TUTORIAL_ERROR &&
                         stage >= 0 && stage < SOLVE_EXECUTION_MAX_STAGES;
    tutorial_unlock();
    if (!retry_allowed) {
        ESP_LOGW(TAG, "[tutorial] prepare retry ignored");
        return false;
    }
    if (!safe_clamp_then_prepare("tutorial prepare retry", false)) {
        tutorial_set_error("stage_prepare_retry_failed", stage);
        return false;
    }
    tutorial_finish_prepared_stage(stage);
    return true;
}

static bool tutorial_abort(void)
{
    bool prepared = safe_clamp_then_prepare("tutorial abort", false);
    if (!tutorial_lock(pdMS_TO_TICKS(200))) {
        return false;
    }
    g_tutorial_session.state = prepared ? TUTORIAL_ABORTED : TUTORIAL_ERROR;
    g_tutorial_session.checking_stage = -1;
    g_tutorial_session.pending_prepare_stage = -1;
    snprintf(g_tutorial_session.error, sizeof(g_tutorial_session.error), "%s",
             prepared ? "" : "abort_prepare_failed");
    tutorial_unlock();
    g_solve_execution_plan.active = false;
    atomic_store(&g_tutorial_requested, false);
    atomic_store(&g_tutorial_check_requested, false);
    atomic_store(&g_tutorial_recovery_requested, false);
    atomic_store(&g_flip_completed, true);
    return prepared;
}

static bool handle_gripper_shell_line(const char *line)
{
    if (line == NULL || line[0] == '\0') {
        return false;
    }
    if (strcmp(line, "gh") == 0) {
        return enqueue_motion_cmd(CMD_GRIPPER_HOME);
    }
    if (strcmp(line, "arm_zero_save") == 0) {
        return enqueue_motion_cmd(CMD_ARM_ZERO_SAVE);
    }
    if (strcmp(line, "arm_home") == 0) {
        return enqueue_motion_cmd(CMD_ARM_HOME);
    }
    if (strcmp(line, "gr") == 0) {
        return enqueue_motion_cmd(CMD_GRIPPER_RELEASE);
    }
    if (strcmp(line, "gp") == 0) {
        return enqueue_motion_cmd(CMD_GRIPPER_PREPARE);
    }
    if (strcmp(line, "gc") == 0) {
        return enqueue_motion_cmd(CMD_GRIPPER_CLAMP);
    }
    if (strncmp(line, "gm ", 3) == 0) {
        const char *sequence = normalize_shell_motion_sequence(line + 3);
        return queue_shell_motion_sequence(sequence, CMD_MOTIONS);
    }
    if (strncmp(line, "gf ", 3) == 0) {
        return print_formula_motion_sequence(line + 3);
    }
    if (strncmp(line, "gx ", 3) == 0) {
        return queue_formula_motion_sequence(line + 3);
    }
    if (strcmp(line, "cfop self") == 0) {
        int ret = cfop_adapter_self_test();
        ESP_LOGI(TAG, "[cfop] self_test=%s ret=%d", ret == CFOP_OK ? "true" : "false", ret);
        return true;
    }
    if (strcmp(line, "cfop camera") == 0) {
        run_cfop_camera_test_from_facelets(g_cube_str, g_white_green_pos);
        return true;
    }
    if (strncmp(line, "cfop facelets ", 14) == 0) {
        return print_cfop_facelets_check(line + 14);
    }
    if (strncmp(line, "cfop formula ", 13) == 0) {
        return print_cfop_check(line + 13);
    }
    if (strncmp(line, "cfop ", 5) == 0) {
        return print_cfop_check(line + 5);
    }
    int current_monitor_interval_ms = 100;
    if (strcmp(line, "gi") == 0 || strcmp(line, "gcur") == 0 ||
        sscanf(line, "gi %d", &current_monitor_interval_ms) == 1 ||
        sscanf(line, "gcur %d", &current_monitor_interval_ms) == 1) {
        if (motion_start_current_monitor(current_monitor_interval_ms) != 0) {
            ESP_LOGE(TAG, "failed to start current monitor");
        }
        return true;
    }
    if (strcmp(line, "gstop") == 0) {
        gripper_request_stop();
        motion_stop_current_monitor();
        return enqueue_motion_cmd(CMD_GRIPPER_STOP);
    }
    if (strcmp(line, "gpos") == 0) {
        motion_log_positions();
        return true;
    }
    if (strcmp(line, "x3trap") == 0) {
        return enqueue_motion_cmd(CMD_ZDT_X_NODE3_TRAPEZOID);
    }
    if (strcmp(line, "x3cfg") == 0) {
        return enqueue_motion_cmd(CMD_ZDT_X_NODE3_CONFIG);
    }
    if (strcmp(line, "1") == 0) {
        stop_spin_before_capture();
        if (gripper_capture_current_release_position() != 0) {
            ESP_LOGE(TAG, "failed to capture release position");
        }
        gripper_dump_debug_state();
        return true;
    }
    if (strcmp(line, "2") == 0) {
        stop_spin_before_capture();
        if (gripper_capture_current_clamp_position() != 0) {
            ESP_LOGE(TAG, "failed to capture clamp position");
        }
        gripper_dump_debug_state();
        return true;
    }
    char side[8] = {0};
    char direction[8] = {0};
    if (sscanf(line, "gspin %7s %7s", side, direction) == 2) {
        motion_cmd_msg_t msg = {
            .type = CMD_GRIPPER_SPIN,
            .arg_int = 0,
            .arg_float = 0.0f,
            .arg_name = {0},
        };
        if ((strcmp(side, "r") == 0 || strcmp(side, "R") == 0) &&
            (strcmp(direction, "cw") == 0 || strcmp(direction, "CW") == 0)) {
            msg.arg_int = 1;
        } else if ((strcmp(side, "r") == 0 || strcmp(side, "R") == 0) &&
                   (strcmp(direction, "ccw") == 0 || strcmp(direction, "CCW") == 0)) {
            msg.arg_int = 2;
        } else if ((strcmp(side, "l") == 0 || strcmp(side, "L") == 0) &&
                   (strcmp(direction, "cw") == 0 || strcmp(direction, "CW") == 0)) {
            msg.arg_int = 3;
        } else if ((strcmp(side, "l") == 0 || strcmp(side, "L") == 0) &&
                   (strcmp(direction, "ccw") == 0 || strcmp(direction, "CCW") == 0)) {
            msg.arg_int = 4;
        } else {
            ESP_LOGE(TAG, "invalid gspin usage, expected gspin <r|l> <cw|ccw>");
            return true;
        }
        return enqueue_motion_cmd_msg(&msg);
    }
    if (sscanf(line, "gt %7s %7s", side, direction) == 2) {
        const char *sequence = NULL;
        if ((strcmp(side, "r") == 0 || strcmp(side, "R") == 0) &&
            strcmp(direction, "+") == 0) {
            sequence = "R+T";
        } else if ((strcmp(side, "r") == 0 || strcmp(side, "R") == 0) &&
                   strcmp(direction, "-") == 0) {
            sequence = "R-T";
        } else if ((strcmp(side, "r") == 0 || strcmp(side, "R") == 0) &&
                   strcmp(direction, "*") == 0) {
            sequence = "R*T";
        } else if ((strcmp(side, "l") == 0 || strcmp(side, "L") == 0) &&
                   strcmp(direction, "+") == 0) {
            sequence = "L+T";
        } else if ((strcmp(side, "l") == 0 || strcmp(side, "L") == 0) &&
                   strcmp(direction, "-") == 0) {
            sequence = "L-T";
        } else if ((strcmp(side, "l") == 0 || strcmp(side, "L") == 0) &&
                   strcmp(direction, "*") == 0) {
            sequence = "L*T";
        } else {
            ESP_LOGE(TAG, "invalid gt usage, expected gt <r|l> <+|-|*>");
            return true;
        }
        return queue_shell_motion_sequence(sequence, CMD_MOTIONS_DIRECT);
    }
    if (strcmp(line, "gstat") == 0 || strcmp(line, "gdump") == 0) {
        gripper_dump_debug_state();
        return true;
    }
    if (strcmp(line, "ghelp") == 0) {
        print_gripper_shell_help();
        return true;
    }

    int repeat_count = 0;
    if (sscanf(line, "gcycle %d", &repeat_count) == 1) {
        motion_cmd_msg_t msg = {
            .type = CMD_GRIPPER_CYCLE,
            .arg_int = repeat_count,
            .arg_float = 0.0f,
            .arg_name = {0},
        };
        return enqueue_motion_cmd_msg(&msg);
    }

    char name[32] = {0};
    float value = 0.0f;
    if (sscanf(line, "gset %31s %f", name, &value) == 2) {
        motion_cmd_msg_t msg = {
            .type = CMD_GRIPPER_SET_PARAM,
            .arg_int = 0,
            .arg_float = value,
            .arg_name = {0},
        };
        strncpy(msg.arg_name, name, sizeof(msg.arg_name) - 1);
        return enqueue_motion_cmd_msg(&msg);
    }

    ESP_LOGW(TAG, "unknown gripper shell command: %s", line);
    print_gripper_shell_help();
    return true;
}

// 从指定路径加载配置文件
static int load_main_cfg(const char* file_path) {
    FILE *file = fopen(file_path, "r");
    if (!file) {
        ESP_LOGE(TAG, "无法打开配置文件: %s", file_path);
        return -1;
    }

    // 定义所有配置项的标记
    cfg.solver_mode = CUBE_SOLVER_MIN2PHASE;

    typedef struct {
        bool background_discard_frames;
        bool stabilization_frames;
        bool stabilization_percent;
        bool thresh_diff;
        bool sat_hue_threshold;
        bool change_threshold;
        bool change_threshold_remove;
        bool led_brightness;
        bool camera_ae_level;
        bool color_detect_points;
        bool auto_cube_detect;
        bool solver_mode;
        bool performance_test;
        bool scramble_sequence;
        bool hs_equal_level;
        bool sta_ssid;
        bool sta_password;
    } ConfigFlags;
    
    ConfigFlags flags = {0};
    char line[256];
    int line_num = 0;
    int error_count = 0;

    while (fgets(line, sizeof(line), file)) {
        line_num++;
        // 移除行尾的换行符（兼容LF、CR、CRLF）
        char *newline = strpbrk(line, "\r\n");
        if (newline) *newline = '\0';

        // 跳过注释行和空行
        if (line[0] == '#' || line[0] == '\0') continue;
        
        char key[64], value[256];
        if (sscanf(line, "%63[^=]= %255[^\n]", key, value) == 2) {
            // 去除key中的尾部空格
            char *end = key + strlen(key) - 1;
            while (end > key && isspace((int)*end)) end--;
            *(end + 1) = '\0';
            // 解析并标记找到的配置项
            if (strcmp(key, "BACKGROUND_DISCARD_FRAMES") == 0) {
                cfg.background_discard_frames = atoi(value);
                flags.background_discard_frames = true;
            }
            else if (strcmp(key, "STABILIZATION_FRAMES") == 0) {
                cfg.stabilization_frames = atoi(value);
                flags.stabilization_frames = true;
            }
            else if (strcmp(key, "STABILIZATION_PERCENT") == 0) {
                cfg.stabilization_percent = atof(value);
                flags.stabilization_percent = true;
            }
            else if (strcmp(key, "THRESH_DIFF") == 0) {
                cfg.thresh_diff = atoi(value);
                flags.thresh_diff = true;
            }
            else if (strcmp(key, "SAT_HUE_THRESHOLD") == 0) {
                cfg.sat_hue_threshold = atoi(value);
                flags.sat_hue_threshold = true;
            }
            else if (strcmp(key, "CHANGE_THRESHOLD") == 0) {
                cfg.change_threshold = atoi(value);
                flags.change_threshold = true;
            }
            else if (strcmp(key, "CHANGE_THRESHOLD_REMOVE") == 0) {
                cfg.change_threshold_remove = atoi(value);
                flags.change_threshold_remove = true;
            }
            else if (strcmp(key, "LED_BRIGHTNESS") == 0) {
                cfg.led_brightness = atoi(value);
                flags.led_brightness = true;
            }
            else if (strcmp(key, "CAMERA_AE_LEVEL") == 0) {
                cfg.camera_ae_level = atoi(value);
                flags.camera_ae_level = true;
            }
            else if (strcmp(key, "AUTO_CUBE_DETECT") == 0) {
                cfg.auto_cube_detect = atoi(value);
                flags.auto_cube_detect = true;
            }
            else if (strcmp(key, "SOLVER_MODE") == 0) {
                if (strcasecmp(value, "CFOP") == 0 || strcmp(value, "0") == 0) {
                    cfg.solver_mode = CUBE_SOLVER_CFOP;
                    flags.solver_mode = true;
                } else if (strcasecmp(value, "MIN2PHASE") == 0 || strcmp(value, "1") == 0) {
                    cfg.solver_mode = CUBE_SOLVER_MIN2PHASE;
                    flags.solver_mode = true;
                } else {
                    ESP_LOGE(TAG, "Invalid SOLVER_MODE: %s", value);
                    error_count++;
                }
            }
            else if (strcmp(key, "PERFORMANCE_TEST") == 0) {
                cfg.performance_test = atoi(value);
                flags.performance_test = true;
            }
            else if (strcmp(key, "HS_EQUAL_LEVEL") == 0) {
                cfg.hs_equal_level = atoi(value);
                flags.hs_equal_level = true;
            }
            else if (strcmp(key, "STA_SSID") == 0) {
                strncpy(cfg.sta_ssid, value, sizeof(cfg.sta_ssid) - 1);
                cfg.sta_ssid[sizeof(cfg.sta_ssid) - 1] = '\0';
                flags.sta_ssid = true;
                ESP_LOGI(TAG, "Parsed STA_SSID: %s", cfg.sta_ssid);
            }
            else if (strcmp(key, "STA_PASSWORD") == 0) {
                strncpy(cfg.sta_password, value, sizeof(cfg.sta_password) - 1);
                cfg.sta_password[sizeof(cfg.sta_password) - 1] = '\0';
                flags.sta_password = true;
                ESP_LOGI(TAG, "Parsed STA_PASSWORD: %s", cfg.sta_password);
            }
            else if (strcmp(key, "COLOR_DETECT_POINTS") == 0) {
                char *ptr = value;
                int points_parsed = 0;
                
                for (int i = 0; i < 6; i++) {
                    int n = 0;
                    if (sscanf(ptr, " {%hd, %hd}%n", 
                            &cfg.color_detect_points[i].x, 
                            &cfg.color_detect_points[i].y, &n) != 2) {
                        error_count++;
                        ESP_LOGE(TAG, "Failed to parse point %d", i);
                        break;
                    }
                    points_parsed++;
                    ptr += n;  // 移动到已解析部分之后
                    
                    // 跳过后续逗号和空格（如果有）
                    while (*ptr == ',' || isspace((int)*ptr)) ptr++;
                }
                
                if (points_parsed != 6) {
                    ESP_LOGE(TAG, "仅解析了%d个点，需要6个点", points_parsed);
                    error_count++;
                } else {
                    flags.color_detect_points = true;
                }
            }
            else if (strcmp(key, "SCRAMBLE_SEQUENCE") == 0) {
                // 打乱序列加载
                strncpy(cfg.scramble_sequence, value, SCRAMBLE_SEQUENCE_LEN - 1);
                cfg.scramble_sequence[SCRAMBLE_SEQUENCE_LEN - 1] = '\0';
                flags.scramble_sequence = true;
            }
            else {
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
    #define CHECK_FLAG_WARN(flag, name) \
    if (!flag) { \
        ESP_LOGW(TAG, "缺少非必要的配置项: %s", name); \
    }
    CHECK_FLAG(flags.background_discard_frames, "BACKGROUND_DISCARD_FRAMES");
    CHECK_FLAG(flags.stabilization_frames,      "STABILIZATION_FRAMES");
    CHECK_FLAG(flags.stabilization_percent,     "STABILIZATION_PERCENT");
    CHECK_FLAG(flags.thresh_diff,               "THRESH_DIFF");
    CHECK_FLAG(flags.sat_hue_threshold,         "SAT_HUE_THRESHOLD");
    CHECK_FLAG(flags.change_threshold,          "CHANGE_THRESHOLD");
    CHECK_FLAG(flags.change_threshold_remove,   "CHANGE_THRESHOLD_REMOVE");
    CHECK_FLAG(flags.led_brightness,            "LED_BRIGHTNESS");
    CHECK_FLAG(flags.camera_ae_level,           "CAMERA_AE_LEVEL");
    CHECK_FLAG(flags.color_detect_points,       "COLOR_DETECT_POINTS");
    CHECK_FLAG(flags.auto_cube_detect,          "AUTO_CUBE_DETECT");
    CHECK_FLAG_WARN(flags.solver_mode,          "SOLVER_MODE (defaults to MIN2PHASE)");
    CHECK_FLAG(flags.performance_test,          "PERFORMANCE_TEST");
    CHECK_FLAG(flags.scramble_sequence,         "SCRAMBLE_SEQUENCE");
    CHECK_FLAG(flags.hs_equal_level,            "HS_EQUAL_LEVEL");
    CHECK_FLAG_WARN(flags.sta_ssid,             "STA_SSID");
    CHECK_FLAG_WARN(flags.sta_password,         "STA_PASSWORD");

    #undef CHECK_FLAG
    
    if (error_count > 0) {
        ESP_LOGE(TAG, "配置文件 %s 有 %d 个错误", file_path, error_count);
        return -1;
    }
    return 0;  // 成功
}

// 将配置保存到指定路径（适用于SPIFFS文件系统）
// 将配置保存到指定路径（适用于SPIFFS文件系统）
static int spiffs_replace_file(const char *tmp_path, const char *dst_path);

static void log_main_cfg_write_failure(const char *operation,
                                       const char *path,
                                       int saved_errno)
{
    size_t total_bytes = 0;
    size_t used_bytes = 0;
    const esp_err_t info_err = esp_spiffs_info(NULL, &total_bytes, &used_bytes);
    const size_t free_sram =
        heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t largest_sram =
        heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);

    if (info_err == ESP_OK) {
        ESP_LOGE(TAG,
                 "main.cfg save %s failed path=%s errno=%d (%s); "
                 "SPIFFS used=%u/%u free=%u; SRAM free=%u largest=%u",
                 operation, path, saved_errno, strerror(saved_errno),
                 (unsigned)used_bytes, (unsigned)total_bytes,
                 (unsigned)(total_bytes - used_bytes),
                 (unsigned)free_sram, (unsigned)largest_sram);
    } else {
        ESP_LOGE(TAG,
                 "main.cfg save %s failed path=%s errno=%d (%s); "
                 "SPIFFS info failed=%s; SRAM free=%u largest=%u",
                 operation, path, saved_errno, strerror(saved_errno),
                 esp_err_to_name(info_err),
                 (unsigned)free_sram, (unsigned)largest_sram);
    }
}

static int write_all_fd(int fd, const void *data, size_t length)
{
    const uint8_t *cursor = (const uint8_t *)data;
    size_t remaining = length;
    while (remaining > 0) {
        const ssize_t written = write(fd, cursor, remaining);
        if (written < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        if (written == 0) {
            errno = EIO;
            return -1;
        }
        cursor += written;
        remaining -= (size_t)written;
    }
    return 0;
}

static int save_main_cfg(const char* file_path) {
    char tmp_path[96];
    snprintf(tmp_path, sizeof(tmp_path), "%s.tmp", file_path);

    int src_fd = open(file_path, O_RDONLY);
    if (src_fd < 0) {
        const int saved_errno = errno;
        log_main_cfg_write_failure("open-source", file_path, saved_errno);
        return -1;
    }

    int dst_fd = open(tmp_path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (dst_fd < 0) {
        const int saved_errno = errno;
        log_main_cfg_write_failure("open-temporary", tmp_path, saved_errno);
        close(src_fd);
        return -1;
    }

    bool marker_found = false;
    char line[256] = {0};
    size_t line_length = 0;
    while (!marker_found) {
        char ch = '\0';
        const ssize_t read_result = read(src_fd, &ch, 1);
        if (read_result < 0) {
            if (errno == EINTR) {
                continue;
            }
            const int saved_errno = errno;
            log_main_cfg_write_failure("read-source", file_path, saved_errno);
            close(src_fd);
            close(dst_fd);
            remove(tmp_path);
            return -1;
        }
        if (read_result == 0) {
            if (line_length > 0) {
                line[line_length] = '\0';
                if (write_all_fd(dst_fd, line, line_length) != 0) {
                    const int saved_errno = errno;
                    log_main_cfg_write_failure("copy-prefix", tmp_path, saved_errno);
                    close(src_fd);
                    close(dst_fd);
                    remove(tmp_path);
                    return -1;
                }
                marker_found =
                    strstr(line, "DO NOT EDIT BELOW THIS LINE") != NULL;
            }
            break;
        }
        if (line_length >= sizeof(line) - 1) {
            ESP_LOGE(TAG, "main.cfg save failed: prefix line is too long");
            close(src_fd);
            close(dst_fd);
            remove(tmp_path);
            return -1;
        }
        line[line_length++] = ch;
        if (ch == '\n') {
            line[line_length] = '\0';
            if (write_all_fd(dst_fd, line, line_length) != 0) {
                const int saved_errno = errno;
                log_main_cfg_write_failure("copy-prefix", tmp_path, saved_errno);
                close(src_fd);
                close(dst_fd);
                remove(tmp_path);
                return -1;
            }
            marker_found =
                strstr(line, "DO NOT EDIT BELOW THIS LINE") != NULL;
            line_length = 0;
        }
    }
    close(src_fd);

    if (!marker_found) {
        ESP_LOGE(TAG, "Marker not found in %s", file_path);
        close(dst_fd);
        remove(tmp_path);
        return -1;
    }

    char dynamic_config[512];
    const int dynamic_length = snprintf(
        dynamic_config, sizeof(dynamic_config),
        "# LED brightness\n"
        "LED_BRIGHTNESS = %d\n"
        "# Scramble sequence\n"
        "SCRAMBLE_SEQUENCE = %s\n"
        "# Cube color detection points\n"
        "COLOR_DETECT_POINTS = {%d, %d}, {%d, %d}, {%d, %d}, "
        "{%d, %d}, {%d, %d}, {%d, %d}\n",
        cfg.led_brightness,
        cfg.scramble_sequence,
        cfg.color_detect_points[0].x, cfg.color_detect_points[0].y,
        cfg.color_detect_points[1].x, cfg.color_detect_points[1].y,
        cfg.color_detect_points[2].x, cfg.color_detect_points[2].y,
        cfg.color_detect_points[3].x, cfg.color_detect_points[3].y,
        cfg.color_detect_points[4].x, cfg.color_detect_points[4].y,
        cfg.color_detect_points[5].x, cfg.color_detect_points[5].y);
    if (dynamic_length < 0 ||
        (size_t)dynamic_length >= sizeof(dynamic_config)) {
        ESP_LOGE(TAG, "main.cfg save failed: generated config is too long");
        close(dst_fd);
        remove(tmp_path);
        return -1;
    }
    if (write_all_fd(dst_fd, dynamic_config, (size_t)dynamic_length) != 0) {
        const int saved_errno = errno;
        log_main_cfg_write_failure("write-dynamic", tmp_path, saved_errno);
        close(dst_fd);
        remove(tmp_path);
        return -1;
    }
    if (fsync(dst_fd) != 0) {
        const int saved_errno = errno;
        log_main_cfg_write_failure("sync-temporary", tmp_path, saved_errno);
        close(dst_fd);
        remove(tmp_path);
        return -1;
    }
    if (close(dst_fd) != 0) {
        const int saved_errno = errno;
        log_main_cfg_write_failure("close-temporary", tmp_path, saved_errno);
        remove(tmp_path);
        return -1;
    }

    if (spiffs_replace_file(tmp_path, file_path) != 0) {
        ESP_LOGE(TAG, "Failed to replace config: %s", file_path);
        remove(tmp_path);
        return -1;
    }

    ESP_LOGI(TAG, "Config updated: %s", file_path);
    return 0;
}

#if 0
static int save_main_cfg_legacy(const char* file_path) {
    // 1. 只读模式打开文件查找标记位置并计算尾部长度
    FILE *fp = fopen(file_path, "r");
    if (!fp) {
        ESP_LOGE(TAG, "Failed to open file: %s", file_path);
        return -1;
    }
    
    // 查找标记行位置并计算尾部长度
    long marker_pos = -1;
    long tail_length = 0;
    char line[128];
    while (fgets(line, sizeof(line), fp)) {
        if (strstr(line, "DO NOT EDIT BELOW THIS LINE")) {
            marker_pos = ftell(fp);
            // 计算尾部长度（从标记到文件结束）
            fseek(fp, 0, SEEK_END);
            tail_length = ftell(fp) - marker_pos;
            break;
        }
    }
    
    if (marker_pos == -1) {
        ESP_LOGE(TAG, "Marker not found");
        fclose(fp);
        return -1;
    }
    fclose(fp);
    
    // 2. 读写模式打开文件
    fp = fopen(file_path, "r+");
    if (!fp) {
        ESP_LOGE(TAG, "Failed to open file for update: %s", file_path);
        return -1;
    }
    
    // 3. 定位到标记后的位置
    if (fseek(fp, marker_pos, SEEK_SET) != 0) {
        fclose(fp);
        return -1;
    }
    
    // 4. 使用fprintf直接写入新配置
    long start_pos = ftell(fp); // 记录写入起始位置
    
    // 写入LED亮度
    if (fprintf(fp, "# 补光灯亮度\nLED_BRIGHTNESS = %d\n", cfg.led_brightness) < 0) {
        fclose(fp);
        return -1;
    }
    
    // 写入打乱公式
    if (fprintf(fp, "# 打乱公式\nSCRAMBLE_SEQUENCE = %s\n", cfg.scramble_sequence) < 0) {
        fclose(fp);
        return -1;
    }
    
    // 写入魔方位置点
    if (fprintf(fp, "# 魔方位置\nCOLOR_DETECT_POINTS = ") < 0) {
        fclose(fp);
        return -1;
    }
    
    for (int i = 0; i < 6; i++) {
        if (i > 0) {
            if (fprintf(fp, ", ") < 0) {
                fclose(fp);
                return -1;
            }
        }
        if (fprintf(fp, "{%d, %d}", 
                   cfg.color_detect_points[i].x, 
                   cfg.color_detect_points[i].y) < 0) {
            fclose(fp);
            return -1;
        }
    }
    
    if (fprintf(fp, "\n") < 0) {
        fclose(fp);
        return -1;
    }
    
    // 5. 计算实际写入长度
    long end_pos = ftell(fp);
    int written_length = end_pos - start_pos;
    
    // 6. 计算需要填充的空格数
    int padding_needed = tail_length - written_length;
    
    // 7. 用空格填充多余空间
    if (padding_needed > 0) {
        char padding[128];
        memset(padding, ' ', sizeof(padding));
        
        while (padding_needed > 0) {
            int chunk_size = padding_needed > (int)sizeof(padding) ? sizeof(padding) : padding_needed;
            if (fwrite(padding, 1, chunk_size, fp) != (size_t)chunk_size) {
                ESP_LOGE(TAG, "Padding write failed");
                break;
            }
            padding_needed -= chunk_size;
        }
        
        // 确保最后有换行符
        fputc('\n', fp);
    }
    
    // 8. 确保所有内容已写入
    fflush(fp);
    fclose(fp);
    
    ESP_LOGI(TAG, "Config updated: %s", file_path);
    return 0;
}
#endif

static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                                    int32_t event_id, void* event_data)
{
    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t* event = (wifi_event_ap_staconnected_t*) event_data;
        ESP_LOGI(TAG, "station "MACSTR" join, AID=%d",
                 MAC2STR(event->mac), event->aid);
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t* event = (wifi_event_ap_stadisconnected_t*) event_data;
        ESP_LOGI(TAG, "station "MACSTR" leave, AID=%d, reason=%d",
                 MAC2STR(event->mac), event->aid, event->reason);
    } else if (event_id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "STA started");
        esp_wifi_connect();
    } else if (event_id == WIFI_EVENT_STA_CONNECTED) {
        ESP_LOGI(TAG, "STA connected to AP");
    } else if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
        static int retry_count = 0;
        const int max_retries = 3;
        
        ESP_LOGI(TAG, "STA disconnected from AP, retry %d/%d", retry_count + 1, max_retries);
        
        if (retry_count < max_retries) {
            // 尝试重连
            esp_wifi_connect();
            retry_count++;
        } else {
            // 超过最大重试次数，禁用STA模式
            ESP_LOGW(TAG, "Maximum retry attempts reached, disabling STA mode");
            esp_wifi_set_mode(WIFI_MODE_AP);
            retry_count = 0;
        }
    }
}
static void ip_event_handler(void* arg, esp_event_base_t event_base,
                                 int32_t event_id, void* event_data)
{
    if (event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
    }
}

static void wifi_init_sta_ap(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    
    // 创建STA和AP的netif接口
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg_init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg_init));

    // 注册事件处理器
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &wifi_event_handler,
                                                        NULL,
                                                        NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &ip_event_handler,
                                                        NULL,
                                                        NULL));

    // 配置AP模式（保持原有配置）
    wifi_config_t ap_config = {
        .ap = {
            .ssid = EXAMPLE_ESP_WIFI_SSID,
            .ssid_len = strlen(EXAMPLE_ESP_WIFI_SSID),
            .channel = EXAMPLE_ESP_WIFI_CHANNEL,
            .password = EXAMPLE_ESP_WIFI_PASS,
            .max_connection = EXAMPLE_MAX_STA_CONN,
#ifdef CONFIG_ESP_WIFI_SOFTAP_SAE_SUPPORT
            .authmode = WIFI_AUTH_WPA2_WPA3_PSK,
            .sae_pwe_h2e = WPA3_SAE_PWE_BOTH,
#else
            .authmode = WIFI_AUTH_WPA2_PSK,
#endif
            .pmf_cfg = {
                .required = false,
                .capable = true
            },
        },
    };
    if (strlen(EXAMPLE_ESP_WIFI_PASS) == 0) {
        ap_config.ap.authmode = WIFI_AUTH_OPEN;
    }

    // 检查STA配置是否有效
    // Keep STA config in main.cfg, but start in SoftAP only for local control.
    bool sta_enabled = false;
    
    if (sta_enabled) {
        // 配置STA模式（从配置文件中读取）
        wifi_config_t sta_config = {
            .sta = {
                .ssid = "",
                .password = "",
                .scan_method = WIFI_FAST_SCAN,
                .sort_method = WIFI_CONNECT_AP_BY_SIGNAL,
                .threshold.rssi = -127,
                .threshold.authmode = WIFI_AUTH_OPEN,
            },
        };
        strncpy((char*)sta_config.sta.ssid, cfg.sta_ssid, sizeof(sta_config.sta.ssid));
        strncpy((char*)sta_config.sta.password, cfg.sta_password, sizeof(sta_config.sta.password));
        
        // 设置WiFi模式为AP+STA
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
        
        // 配置STA
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_config));
        
        ESP_LOGI(TAG, "STA enabled, SSID:%s", cfg.sta_ssid);
    } else {
        // 设置WiFi模式为仅AP
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
        ESP_LOGI(TAG, "STA disabled, using AP mode only");
    }
    
    // 配置AP
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_config));
    
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "wifi_init_sta_ap finished. AP SSID:%s password:%s channel:%d",
             EXAMPLE_ESP_WIFI_SSID, EXAMPLE_ESP_WIFI_PASS, EXAMPLE_ESP_WIFI_CHANNEL);
}

static const camera_config_t camera_config = {
    .pin_pwdn = CAM_PIN_PWDN,
    .pin_reset = CAM_PIN_RESET,
    .pin_xclk = CAM_PIN_XCLK,
    .pin_sccb_sda = CAM_PIN_SIOD,
    .pin_sccb_scl = CAM_PIN_SIOC,

    .pin_d7 = CAM_PIN_D7,
    .pin_d6 = CAM_PIN_D6,
    .pin_d5 = CAM_PIN_D5,
    .pin_d4 = CAM_PIN_D4,
    .pin_d3 = CAM_PIN_D3,
    .pin_d2 = CAM_PIN_D2,
    .pin_d1 = CAM_PIN_D1,
    .pin_d0 = CAM_PIN_D0,
    .pin_vsync = CAM_PIN_VSYNC,
    .pin_href = CAM_PIN_HREF,
    .pin_pclk = CAM_PIN_PCLK,

    //XCLK 20MHz or 10MHz for OV2640 double FPS (Experimental)
    .xclk_freq_hz = 20000000,
    .ledc_timer = LEDC_TIMER_1,  // 使用不同的定时器避免冲突
    .ledc_channel = LEDC_CHANNEL_1,

    .pixel_format = PIXFORMAT_JPEG, //YUV422,GRAYSCALE,RGB565,JPEG
    .frame_size = FRAMESIZE_QVGA,    //QQVGA-UXGA, For ESP32, do not use sizes above QVGA when not JPEG. The performance of the ESP32-S series has improved a lot, but JPEG mode always gives better frame rates.
    // 如果数值过小，容易报cam_hal: FB-OVF错误
    // 可以尝试在 menuconfig 中增大 Custom JPEG mode frame size (bytes) 选项的值来增大 jpeg recv buffer 的大小。
    .jpeg_quality = 8, //0-63, for OV series camera sensors, lower number means higher quality
    .fb_count = 2,     //When jpeg mode is used, if fb_count more than one, the driver will work in continuous mode.
    .fb_location = CAMERA_FB_IN_PSRAM,
    .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
};

static esp_err_t init_camera(bool first_call, int ae_level)
{
    if(first_call){
        esp_err_t err = esp_camera_init(&camera_config);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Camera Init Failed");
            return err;
        }
    }
    
    // 2. 获取传感器对象
    sensor_t *s = esp_camera_sensor_get();

    // 3. 配置各种参数
    s->set_exposure_ctrl(s, 1);  // 启用自动曝光 (0=关闭, 1=开启)
    s->set_ae_level(s, ae_level);// 曝光级别 (-5 ~ +5)
    s->set_vflip(s, 1);// 垂直镜像
    // s->set_wb_mode(s, 4); // 白平衡模式

    // 配置像素格式
    // s->set_pixformat(s, PIXFORMAT_JPEG); // 或者 PIXFORMAT_RGB565
    
    return ESP_OK;
}

// 初始化PWM控制器
static void init_pwm(void)
{
    // 配置定时器
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_MODE,
        .duty_resolution  = LEDC_DUTY_RES,
        .timer_num        = LEDC_TIMER,
        .freq_hz          = LEDC_FREQUENCY,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    // 配置通道
    ledc_channel_config_t ledc_channel = {
        .speed_mode     = LEDC_MODE,
        .channel        = LEDC_CHANNEL,
        .timer_sel      = LEDC_TIMER,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = GPIO_LED,
        .duty           = 0,
        .hpoint         = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
}

static void update_led_brightness(int led_brightness)
{
    // 默认亮度设置计算方式
    uint32_t max_duty = (1 << LEDC_DUTY_RES) - 1;  // 1023 for 10-bit
    uint32_t duty = max_duty * led_brightness / 100;
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, duty);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);
}

static void update_quads_info(void)
{
    get_2x3x3_quads(cfg.color_detect_points, cfg.color_detect_quads);
    // int max_quads_area = 0;
    // for(int i=0; i<18; i++){
    //     int area = calculate_quad_area(cfg.color_detect_quads[i]);
    //     if(area > max_quads_area){
    //         max_quads_area = area;
    //     }
    // }
    // // 预留5%的余量
    // cfg.max_quads_area = (int)(max_quads_area * 1.1f);
    // ESP_LOGI(TAG, "max_quads_area = %d", cfg.max_quads_area);
}

static void init_gpio(void)
{
    const gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << GPIO_DBG_LED),  // 选择GPIO引脚
        .mode = GPIO_MODE_OUTPUT,                // 输出模式
        .intr_type = GPIO_INTR_DISABLE,          // 禁用中断
        .pull_down_en = 0,                       // 不启用下拉电阻
        .pull_up_en = 0                          // 不启用上拉电阻
    };
    
    gpio_config(&io_conf);

    const gpio_config_t io_conf_input = {
        .pin_bit_mask = (1ULL << GPIO_KEY),
        .mode = GPIO_MODE_INPUT,
        .intr_type = GPIO_INTR_DISABLE,
        .pull_down_en = 0, 
        .pull_up_en = GPIO_PULLUP_ENABLE
    };
    
    gpio_config(&io_conf_input);
}
static bool check_restore_key_press(void)
{
    if(gpio_get_level(GPIO_KEY) == 0){
        vTaskDelay(pdMS_TO_TICKS(10));
        if(gpio_get_level(GPIO_KEY) == 0){
            return true;
        }
    }
    if(atomic_load(&g_restore)){
        atomic_store(&g_restore, false);
        return true;
    }
    return false;
}


// -------------------------------------- 颜色识别代码 -------------------------------------- 
static const uint8_t index_mapping[54] = {
    // Proven camera mapping from the working Emm42 integration (e4c3bf2).
    6,3,0,7,4,1,8,5,2,
    47,50,53,46,49,52,45,48,51,
    17,16,15,14,13,12,11,10,9,
    26,25,24,23,22,21,20,19,18,
    38,41,44,37,40,43,36,39,42,
    27,28,29,30,31,32,33,34,35
};
// -------------------------------------- Web界面部分 -------------------------------------- 
// 添加视频流处理函数
#define PART_BOUNDARY "123456789000000000000987654321"
static const char* _STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* _STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char* _STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t stream_handler(httpd_req_t *req)
{
    esp_err_t res = ESP_OK;
    res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
    if(res != ESP_OK){
        return res;
    }

    while(true){
        jpeg_buf jpg_buf;
        if (xQueueReceive(jpeg_queue, &jpg_buf, portMAX_DELAY) != pdPASS){
            continue;
        }
        if(res == ESP_OK){
            res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
        }
        if(res == ESP_OK){
            char *part_buf[64];
            size_t hlen = snprintf((char *)part_buf, 64, _STREAM_PART, jpg_buf.len);
            res = httpd_resp_send_chunk(req, (const char *)part_buf, hlen);
        }
        if(res == ESP_OK){
            res = httpd_resp_send_chunk(req, (const char *)jpg_buf.buf, jpg_buf.len);
        }
        free(jpg_buf.buf);
        if(res != ESP_OK){
            break;
        }
    }
    // Browser refresh/reconnect closes the MJPEG stream socket. Treat that as a
    // normal stream end so the URI layer does not log it as a handler failure.
    return ESP_OK;
}

// 只挂载SPIFFS不加载文件
static void mount_spiffs(void)
{
    esp_vfs_spiffs_conf_t conf = {
        .base_path = "/spiffs",
        .partition_label = NULL,
        .max_files = 12,
        .format_if_mount_failed = true};

    ESP_ERROR_CHECK(esp_vfs_spiffs_register(&conf));
    size_t total_bytes = 0;
    size_t used_bytes = 0;
    esp_err_t info_err = esp_spiffs_info(NULL, &total_bytes, &used_bytes);
    if (info_err == ESP_OK) {
        ESP_LOGI(TAG, "SPIFFS mounted: used=%u total=%u free=%u",
                 (unsigned)used_bytes, (unsigned)total_bytes,
                 (unsigned)(total_bytes - used_bytes));
    } else {
        ESP_LOGW(TAG, "SPIFFS mounted but capacity query failed: %s",
                 esp_err_to_name(info_err));
    }
}
// 修改请求处理函数，直接从文件系统读取并发送
static esp_err_t send_html_file_with_encoding(httpd_req_t *req, const char *filename, const char *content_encoding)
{
    // 打开文件
    FILE *fp = fopen(filename, "rb");
    if (!fp) {
        ESP_LOGE(TAG, "Failed to open %s", filename);
        const char *resp = "404 Not Found";
        httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
        return ESP_FAIL;
    }

    // 获取文件大小
    // struct stat st;
    // if (stat(filename, &st)) {
    //     fclose(fp);
    //     ESP_LOGE(TAG, "Failed to stat %s", filename);
    //     const char *resp = "500 Internal Server Error";
    //     httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
    //     return ESP_FAIL;
    // }

    // 设置HTTP响应头
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (content_encoding) {
        httpd_resp_set_hdr(req, "Content-Encoding", content_encoding);
    }

    // 分块发送文件内容
    char buffer[256];
    size_t read_bytes;
    while ((read_bytes = fread(buffer, 1, sizeof(buffer), fp)) > 0) {
        if (httpd_resp_send_chunk(req, buffer, read_bytes) != ESP_OK) {
            fclose(fp);
            ESP_LOGE(TAG, "File sending failed");
            return ESP_FAIL;
        }
    }

    // 结束分块传输
    httpd_resp_send_chunk(req, NULL, 0);
    fclose(fp);
    return ESP_OK;
}

static esp_err_t send_html_file(httpd_req_t *req, const char *filename)
{
    return send_html_file_with_encoding(req, filename, NULL);
}

static esp_err_t get_req_index_html_handler(httpd_req_t *req)
{
    return send_html_file_with_encoding(req, "/spiffs/index.html.gz", "gzip");
}

static bool notation_asset_allowed(const char *name)
{
    static const char *const allowed[] = {
        "move_face_R.png", "move_wide_R.png", "move_face_L.png", "move_wide_L.png",
        "move_face_U.png", "move_wide_U.png", "move_face_D.png", "move_wide_D.png",
        "move_face_F.png", "move_wide_F.png", "move_face_B.png", "move_wide_B.png",
        "move_slice_S.png", "move_slice_M.png", "move_slice_E.png",
        "move_turn_R2.png", "move_turn_Rp.png", "move_turn_Rp2.png",
        "move_rotate_X.png", "move_rotate_Y.png", "move_rotate_Z.png",
        "move_sf.png", "move_sw.png", "move_ss.png", "move_sr.png",
    };

    for (size_t i = 0; i < sizeof(allowed) / sizeof(allowed[0]); ++i) {
        if (strcmp(name, allowed[i]) == 0) {
            return true;
        }
    }
    return false;
}

static esp_err_t get_req_notation_image_handler(httpd_req_t *req)
{
    const char *prefix = "/notation/";
    const char *name = req->uri + strlen(prefix);
    if (strncmp(req->uri, prefix, strlen(prefix)) != 0 || !notation_asset_allowed(name)) {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Notation image not found");
        return ESP_FAIL;
    }

    char filename[96];
    snprintf(filename, sizeof(filename), "/spiffs/notation/%s", name);
    FILE *fp = fopen(filename, "rb");
    if (!fp) {
        ESP_LOGE(TAG, "Failed to open %s", filename);
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Notation image not found");
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "image/png");
    httpd_resp_set_hdr(req, "Cache-Control", "public, max-age=604800");
    char buffer[512];
    size_t read_bytes;
    while ((read_bytes = fread(buffer, 1, sizeof(buffer), fp)) > 0) {
        if (httpd_resp_send_chunk(req, buffer, read_bytes) != ESP_OK) {
            fclose(fp);
            return ESP_FAIL;
        }
    }
    fclose(fp);
    return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t get_req_editor_html_handler(httpd_req_t *req) {
    return send_html_file(req, "/spiffs/config.html");
}

static esp_err_t get_config_handler(httpd_req_t *req) {
    char filename[50];
    char file_param[20];
    
    if (httpd_req_get_url_query_str(req, filename, sizeof(filename)) != ESP_OK) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    
    if (httpd_query_key_value(filename, "file", file_param, sizeof(file_param)) != ESP_OK) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    
    char fullpath[50];
    snprintf(fullpath, sizeof(fullpath), "/spiffs/%s", file_param);
    
    FILE *fp = fopen(fullpath, "r");
    if (!fp) {
        httpd_resp_send_404(req);
        return ESP_FAIL;
    }
    
    // 获取文件大小
    // fseek(fp, 0, SEEK_END);
    // long fsize = ftell(fp);
    // fseek(fp, 0, SEEK_SET);
    
    // 分块发送文件内容
    char buffer[256];
    size_t read_bytes;
    
    httpd_resp_set_type(req, "text/plain");
    
    while ((read_bytes = fread(buffer, 1, sizeof(buffer), fp)) > 0) {
        if (httpd_resp_send_chunk(req, buffer, read_bytes) != ESP_OK) {
            fclose(fp);
            return ESP_FAIL;
        }
    }
    
    fclose(fp);
    httpd_resp_send_chunk(req, NULL, 0);  // 结束分块传输
    return ESP_OK;
}

static esp_err_t send_http_err(httpd_req_t *req, const char *msg)
{
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, msg);
    return ESP_FAIL;
}

static int hex_value(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    return -1;
}

static void url_decode_inplace(char *s)
{
    if (s == NULL) {
        return;
    }
    char *src = s;
    char *dst = s;
    while (*src != '\0') {
        if (*src == '+') {
            *dst++ = ' ';
            src++;
        } else if (src[0] == '%' && hex_value(src[1]) >= 0 && hex_value(src[2]) >= 0) {
            *dst++ = (char)((hex_value(src[1]) << 4) | hex_value(src[2]));
            src += 3;
        } else {
            *dst++ = *src++;
        }
    }
    *dst = '\0';
}

static bool get_form_value(const char *payload, const char *key, char *out, size_t out_size)
{
    if (payload == NULL || key == NULL || out == NULL || out_size == 0) {
        return false;
    }
    if (httpd_query_key_value(payload, key, out, out_size) != ESP_OK) {
        return false;
    }
    url_decode_inplace(out);
    return true;
}

static esp_err_t read_small_http_body(httpd_req_t *req, char *body, size_t body_size)
{
    if (req == NULL || body == NULL || body_size == 0) {
        return ESP_FAIL;
    }
    body[0] = '\0';
    if (req->content_len <= 0) {
        return ESP_OK;
    }
    if ((size_t)req->content_len >= body_size) {
        return send_http_err(req, "body too large");
    }

    int remaining = req->content_len;
    int received = 0;
    while (remaining > 0) {
        int ret = httpd_req_recv(req, body + received, remaining);
        if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (ret <= 0) {
            return ESP_FAIL;
        }
        received += ret;
        remaining -= ret;
    }
    body[received] = '\0';
    return ESP_OK;
}

static void json_append_raw(char **cursor, size_t *remaining, const char *text)
{
    if (cursor == NULL || *cursor == NULL || remaining == NULL || *remaining == 0 || text == NULL) {
        return;
    }
    int written = snprintf(*cursor, *remaining, "%s", text);
    if (written < 0) {
        return;
    }
    if ((size_t)written >= *remaining) {
        *cursor += *remaining - 1;
        *remaining = 1;
        return;
    }
    *cursor += written;
    *remaining -= written;
}

static void json_append_pair_string(char **cursor, size_t *remaining,
                                    const char *key, const char *value, bool comma)
{
    char prefix[64];
    snprintf(prefix, sizeof(prefix), "%s\"%s\":\"", comma ? "," : "", key);
    json_append_raw(cursor, remaining, prefix);
    if (value != NULL) {
        for (const char *p = value; *p != '\0'; p++) {
            char escaped[8];
            if (*p == '"' || *p == '\\') {
                snprintf(escaped, sizeof(escaped), "\\%c", *p);
                json_append_raw(cursor, remaining, escaped);
            } else if (*p == '\n') {
                json_append_raw(cursor, remaining, "\\n");
            } else if (*p == '\r') {
                json_append_raw(cursor, remaining, "\\r");
            } else {
                escaped[0] = *p;
                escaped[1] = '\0';
                json_append_raw(cursor, remaining, escaped);
            }
        }
    }
    json_append_raw(cursor, remaining, "\"");
}

static void json_append_pair_int(char **cursor, size_t *remaining,
                                 const char *key, int value, bool comma)
{
    char item[64];
    snprintf(item, sizeof(item), "%s\"%s\":%d", comma ? "," : "", key, value);
    json_append_raw(cursor, remaining, item);
}

static void json_append_pair_bool(char **cursor, size_t *remaining,
                                  const char *key, bool value, bool comma)
{
    char item[64];
    snprintf(item, sizeof(item), "%s\"%s\":%s", comma ? "," : "", key, value ? "true" : "false");
    json_append_raw(cursor, remaining, item);
}

static esp_err_t cfop_check_handler(httpd_req_t *req)
{
    static EXT_RAM_BSS_ATTR char payload[1024];
    static EXT_RAM_BSS_ATTR char formula[CFOP_FORMULA_LEN];
    static EXT_RAM_BSS_ATTR char response[4096];
    static EXT_RAM_BSS_ATTR cfop_facelets_check_t facelets_check;
    static EXT_RAM_BSS_ATTR cfop_formula_check_t formula_check;
    memset(payload, 0, sizeof(payload));
    memset(formula, 0, sizeof(formula));
    memset(response, 0, sizeof(response));

    if (req->method == HTTP_GET) {
        httpd_req_get_url_query_str(req, payload, sizeof(payload));
    } else if (read_small_http_body(req, payload, sizeof(payload)) != ESP_OK) {
        return ESP_FAIL;
    }

    char facelets[CFOP_FACELETS_LEN + 1] = {0};
    char from[CFOP_FACELETS_LEN + 1] = {0};
    char expect[CFOP_FACELETS_LEN + 1] = {0};
    bool has_formula = get_form_value(payload, "formula", formula, sizeof(formula));
    bool has_facelets = get_form_value(payload, "facelets", facelets, sizeof(facelets));
    bool has_from = get_form_value(payload, "from", from, sizeof(from));
    bool has_expect = get_form_value(payload, "expect", expect, sizeof(expect));

    if (!has_formula && !has_facelets && payload[0] != '\0' && strchr(payload, '=') == NULL) {
        strncpy(formula, payload, sizeof(formula) - 1);
        url_decode_inplace(formula);
        has_formula = true;
    }
    if (!has_formula && !has_facelets) {
        return send_http_err(req, "missing formula or facelets");
    }
    if (has_formula && has_facelets && !has_from) {
        strncpy(from, facelets, sizeof(from) - 1);
        has_from = true;
    }
    if (has_formula && has_from && !has_expect) {
        strncpy(expect, CFOP_SOLVED_FACELETS, sizeof(expect) - 1);
        has_expect = true;
    }

    memset(&facelets_check, 0, sizeof(facelets_check));
    memset(&formula_check, 0, sizeof(formula_check));

    int facelets_ret = CFOP_OK;
    int formula_ret = CFOP_OK;
    if (has_facelets) {
        facelets_ret = cfop_check_facelets(facelets, &facelets_check);
    }
    if (has_formula) {
        formula_ret = cfop_check_formula(formula,
                                         has_from ? from : NULL,
                                         has_expect ? expect : NULL,
                                         &formula_check);
    }

    bool ok = (!has_facelets || facelets_ret == CFOP_OK) &&
              (!has_formula || formula_ret == CFOP_OK);
    char *cursor = response;
    size_t remaining = sizeof(response);
    json_append_raw(&cursor, &remaining, "{");
    json_append_pair_bool(&cursor, &remaining, "ok", ok, false);

    if (has_facelets) {
        json_append_raw(&cursor, &remaining, ",\"facelets_check\":{");
        json_append_pair_int(&cursor, &remaining, "status", facelets_check.status, false);
        json_append_pair_string(&cursor, &remaining, "status_name", cfop_status_name(facelets_check.status), true);
        json_append_pair_bool(&cursor, &remaining, "valid", facelets_check.facelets_valid != 0, true);
        json_append_pair_string(&cursor, &remaining, "robot_facelets", facelets_check.robot_facelets, true);
        json_append_pair_string(&cursor, &remaining, "solver_facelets", facelets_check.solver_facelets, true);
        json_append_raw(&cursor, &remaining, "}");
    }

    if (has_formula) {
        json_append_raw(&cursor, &remaining, ",\"formula_check\":{");
        json_append_pair_int(&cursor, &remaining, "status", formula_check.status, false);
        json_append_pair_string(&cursor, &remaining, "status_name", cfop_status_name(formula_check.status), true);
        json_append_pair_bool(&cursor, &remaining, "formula_valid", formula_check.formula_valid != 0, true);
        json_append_pair_bool(&cursor, &remaining, "apply_valid", formula_check.apply_valid != 0, true);
        json_append_pair_bool(&cursor, &remaining, "verified", formula_check.verified != 0, true);
        json_append_pair_string(&cursor, &remaining, "human_formula", formula_check.formula.human_formula, true);
        json_append_pair_string(&cursor, &remaining, "robot_formula", formula_check.formula.robot_formula, true);
        json_append_pair_string(&cursor, &remaining, "orientation_before", formula_check.formula.orientation_before, true);
        json_append_pair_string(&cursor, &remaining, "orientation_after", formula_check.formula.orientation_after, true);
        json_append_pair_string(&cursor, &remaining, "from_facelets", formula_check.from_facelets, true);
        json_append_pair_string(&cursor, &remaining, "expected_facelets", formula_check.expected_facelets, true);
        json_append_pair_string(&cursor, &remaining, "actual_facelets", formula_check.actual_facelets, true);
        json_append_raw(&cursor, &remaining, "}");
    }

    json_append_raw(&cursor, &remaining, "}");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, response, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t cfop_tutorial_handler(httpd_req_t *req)
{
    const size_t response_size = 49152;
    char *response = heap_caps_calloc(1, response_size,
                                      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (response == NULL) {
        response = calloc(1, response_size);
    }
    if (response == NULL) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "out of memory");
        return ESP_FAIL;
    }
    if (!tutorial_lock(pdMS_TO_TICKS(500))) {
        free(response);
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "tutorial busy");
    }

    char *cursor = response;
    size_t remaining = response_size;
    tutorial_session_t *session = &g_tutorial_session;
    char white_center[2] = {session->white_green_pos[0], '\0'};
    char green_center[2] = {session->white_green_pos[1], '\0'};

    json_append_raw(&cursor, &remaining, "{");
    json_append_pair_int(&cursor, &remaining, "session_id", (int)session->session_id, false);
    json_append_pair_string(&cursor, &remaining, "state", tutorial_state_name(session->state), true);
    json_append_pair_int(&cursor, &remaining, "current_stage", session->current_stage, true);
    json_append_pair_int(&cursor, &remaining, "completed_stages", session->completed_stages, true);
    json_append_pair_int(&cursor, &remaining, "checking_stage", session->checking_stage, true);
    json_append_pair_int(&cursor, &remaining, "pending_prepare_stage", session->pending_prepare_stage, true);
    json_append_pair_string(&cursor, &remaining, "error", session->error, true);
    json_append_pair_string(&cursor, &remaining, "input_facelets", session->input_facelets, true);
    json_append_pair_string(&cursor, &remaining, "target_facelets", session->target_facelets, true);
    json_append_pair_string(&cursor, &remaining, "normalized_facelets",
                            g_cfop_camera_result.normalized_facelets, true);
    json_append_pair_string(&cursor, &remaining, "normalization_map",
                            g_cfop_camera_result.normalization_map, true);
    json_append_pair_string(&cursor, &remaining, "comparison_frame",
                            "white_down_green_front", true);
    json_append_pair_string(&cursor, &remaining, "white_center", white_center, true);
    json_append_pair_string(&cursor, &remaining, "green_center", green_center, true);
    json_append_pair_string(&cursor, &remaining, "equivalent_scramble",
                            session->equivalent_scramble, true);
    json_append_pair_int(&cursor, &remaining, "equivalent_scramble_moves",
                         session->equivalent_scramble_moves, true);
    json_append_pair_bool(&cursor, &remaining, "equivalent_scramble_verified",
                          session->equivalent_scramble_verified, true);
    json_append_raw(&cursor, &remaining, ",\"stages\":[");
    for (int stage = 0; stage < SOLVE_EXECUTION_MAX_STAGES; stage++) {
        if (stage > 0) {
            json_append_raw(&cursor, &remaining, ",");
        }
        json_append_raw(&cursor, &remaining, "{");
        json_append_pair_string(&cursor, &remaining, "name",
                                tutorial_stage_name(stage), false);
        json_append_pair_string(&cursor, &remaining, "raw_formula",
                                tutorial_stage_raw_formula(stage), true);
        json_append_pair_string(&cursor, &remaining, "robot_formula",
                                tutorial_stage_robot_formula(stage), true);
        json_append_pair_string(&cursor, &remaining, "before_facelets",
                                session->before_facelets[stage], true);
        json_append_pair_string(&cursor, &remaining, "after_facelets",
                                session->after_facelets[stage], true);
        json_append_pair_bool(&cursor, &remaining, "verified",
                              session->stage_verified[stage], true);
        json_append_pair_bool(&cursor, &remaining, "learner_checked",
                              session->learner_checked[stage], true);
        json_append_pair_bool(&cursor, &remaining, "learner_passed",
                              session->learner_passed[stage], true);
        json_append_pair_string(&cursor, &remaining, "learner_facelets",
                                session->learner_facelets[stage], true);
        json_append_pair_string(&cursor, &remaining, "learner_check_message",
                                session->learner_check_message[stage], true);
        json_append_pair_bool(&cursor, &remaining, "empty",
                              tutorial_stage_robot_formula(stage)[0] == '\0', true);
        json_append_pair_int(&cursor, &remaining, "estimated_ms",
                             session->estimated_time_ms[stage], true);
        json_append_pair_int(&cursor, &remaining, "actual_ms",
                             session->actual_time_ms[stage], true);
        json_append_raw(&cursor, &remaining, "}");
    }
    json_append_raw(&cursor, &remaining, "]}");
    tutorial_unlock();

    if (remaining <= 1) {
        free(response);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "tutorial response too large");
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t ret = httpd_resp_send(req, response, HTTPD_RESP_USE_STRLEN);
    free(response);
    return ret;
}

static int spiffs_replace_file(const char *tmp_path, const char *dst_path)
{
    char bak_path[96];
    snprintf(bak_path, sizeof(bak_path), "%s.bak", dst_path);

    // 清理旧备份
    remove(bak_path);

    // 先把旧文件挪到备份（若不存在则忽略）
    if (rename(dst_path, bak_path) != 0) {
        if (errno != ENOENT) {
            ESP_LOGE(TAG, "replace: rename old->bak failed (%d): %s", errno, strerror(errno));
            return -1;
        }
    }

    // 再把tmp变成正式文件
    if (rename(tmp_path, dst_path) != 0) {
        ESP_LOGE(TAG, "replace: rename tmp->dst failed (%d): %s", errno, strerror(errno));
        // 回滚
        rename(bak_path, dst_path);
        return -1;
    }

    // 成功后删除备份
    remove(bak_path);
    return 0;
}

static esp_err_t save_config_handler(httpd_req_t *req) {
    char query[64] = {0};
    char file_param[20] = {0};

    // 1) 解析并校验 query
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
        return send_http_err(req, "missing query");
    }
    if (httpd_query_key_value(query, "file", file_param, sizeof(file_param)) != ESP_OK) {
        return send_http_err(req, "missing file");
    }

    // 2) 严格校验 body 长度（关键：防空 body 清空文件）
    if (req->content_len <= 0) {
        ESP_LOGE(TAG, "save_config: empty body, file=%s", file_param);
        return send_http_err(req, "empty body");
    }

    // 限制最大大小，防异常请求
    const int MAX_CFG_SIZE = 256 * 1024;
    if (req->content_len > MAX_CFG_SIZE) {
        ESP_LOGE(TAG, "save_config: body too large=%d, file=%s", req->content_len, file_param);
        return send_http_err(req, "content too large");
    }

    char fullpath[64];
    char tmppath[72];
    snprintf(fullpath, sizeof(fullpath), "/spiffs/%s", file_param);
    snprintf(tmppath, sizeof(tmppath), "/spiffs/%s.tmp", file_param);

    // 3) 分块接收 + 写入临时文件（不占大块堆内存）
    FILE *fp = fopen(tmppath, "wb");
    if (!fp) {
        ESP_LOGE(TAG, "save_config: open tmp failed: %s", tmppath);
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    int remaining = req->content_len;
    int total_received = 0;
    char buf[1024];

    while (remaining > 0) {
        int to_read = remaining > (int)sizeof(buf) ? (int)sizeof(buf) : remaining;
        int ret = httpd_req_recv(req, buf, to_read);

        if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
            continue; // 重试
        }
        if (ret <= 0) {
            ESP_LOGE(TAG, "save_config: recv failed ret=%d, recv=%d/%d",
                     ret, total_received, req->content_len);
            fclose(fp);
            remove(tmppath);
            httpd_resp_send_500(req);
            return ESP_FAIL;
        }

        size_t written = fwrite(buf, 1, ret, fp);
        if (written != (size_t)ret) {
            ESP_LOGE(TAG, "save_config: fwrite failed, written=%u ret=%d",
                     (unsigned)written, ret);
            fclose(fp);
            remove(tmppath);
            httpd_resp_send_500(req);
            return ESP_FAIL;
        }

        total_received += ret;
        remaining -= ret;
    }

    fflush(fp);
    fclose(fp);

    if (total_received != req->content_len || total_received <= 0) {
        ESP_LOGE(TAG, "save_config: size mismatch recv=%d, content_len=%d",
                 total_received, req->content_len);
        remove(tmppath);
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    // 4) 原子替换（关键：不会把原文件直接截断成空）
    if (spiffs_replace_file(tmppath, fullpath) != 0) {
        ESP_LOGE(TAG, "save_config: rename failed %s -> %s", tmppath, fullpath);
        remove(tmppath);
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "save_config: success file=%s size=%d", file_param, total_received);

    // 5) 重新加载配置
    if (strcmp(file_param, "main.cfg") == 0) {
        if (load_main_cfg(fullpath) == 0) {
            update_led_brightness(cfg.led_brightness);
            update_quads_info();
        } else {
            ESP_LOGE(TAG, "save_config: reload main.cfg failed");
        }
    } else { // motion.cfg
        if (load_motion_cfg(fullpath) == 0) {
            init_time_table(&get_time_motions_str);
            update_camera_flip_time();
        } else {
            ESP_LOGE(TAG, "save_config: reload motion.cfg failed");
        }
    }

    httpd_resp_set_type(req, "text/plain");
    httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t download_config_handler(httpd_req_t *req) {
    char filename[50];
    if (httpd_req_get_url_query_str(req, filename, sizeof(filename)) != ESP_OK) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    char file_param[20];
    if (httpd_query_key_value(filename, "file", file_param, sizeof(file_param)) != ESP_OK) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    char fullpath[50];
    snprintf(fullpath, sizeof(fullpath), "/spiffs/%s", file_param);

    FILE *fp = fopen(fullpath, "rb");
    if (!fp) {
        httpd_resp_send_404(req);
        return ESP_FAIL;
    }

    // fseek(fp, 0, SEEK_END);
    // long fsize = ftell(fp);
    // fseek(fp, 0, SEEK_SET);

    // 设置下载头
    char header[100];
    snprintf(header, sizeof(header), "attachment; filename=\"%s\"", file_param);
    httpd_resp_set_hdr(req, "Content-Disposition", header);
    httpd_resp_set_type(req, "application/octet-stream");

    // 分块发送文件
    char buffer[256];
    size_t read_bytes;
    while ((read_bytes = fread(buffer, 1, sizeof(buffer), fp)) > 0) {
        if (httpd_resp_send_chunk(req, buffer, read_bytes) != ESP_OK) {
            fclose(fp);
            return ESP_FAIL;
        }
    }
    fclose(fp);

    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static bool parse_color_detect_points_payload(char *pos_str)
{
    char *token = strtok(pos_str, "(),");
    for (int i = 0; i < 6; i++) {
        if (token == NULL) {
            return false;
        }
        cfg.color_detect_points[i].x = atoi(token);

        token = strtok(NULL, "(),");
        if (token == NULL) {
            return false;
        }
        cfg.color_detect_points[i].y = atoi(token);

        token = strtok(NULL, "(),");
    }

    update_quads_info();
    return true;
}

static void make_color_detect_points_response(char *buffer, size_t buffer_size)
{
    snprintf(buffer, buffer_size,
             "positions:(%hd,%hd),(%hd,%hd),(%hd,%hd),(%hd,%hd),(%hd,%hd),(%hd,%hd)",
             cfg.color_detect_points[0].x, cfg.color_detect_points[0].y,
             cfg.color_detect_points[1].x, cfg.color_detect_points[1].y,
             cfg.color_detect_points[2].x, cfg.color_detect_points[2].y,
             cfg.color_detect_points[3].x, cfg.color_detect_points[3].y,
             cfg.color_detect_points[4].x, cfg.color_detect_points[4].y,
             cfg.color_detect_points[5].x, cfg.color_detect_points[5].y);
}

static void make_color_detect_points_cfg_line(char *buffer, size_t buffer_size)
{
    snprintf(buffer, buffer_size,
             "COLOR_DETECT_POINTS = {%hd, %hd}, {%hd, %hd}, {%hd, %hd}, {%hd, %hd}, {%hd, %hd}, {%hd, %hd}",
             cfg.color_detect_points[0].x, cfg.color_detect_points[0].y,
             cfg.color_detect_points[1].x, cfg.color_detect_points[1].y,
             cfg.color_detect_points[2].x, cfg.color_detect_points[2].y,
             cfg.color_detect_points[3].x, cfg.color_detect_points[3].y,
             cfg.color_detect_points[4].x, cfg.color_detect_points[4].y,
             cfg.color_detect_points[5].x, cfg.color_detect_points[5].y);
}

static void send_ws_text(httpd_req_t *req, const char *text)
{
    httpd_ws_frame_t ws_pkt_resp = {
        .payload = (uint8_t *)text,
        .len = strlen(text),
        .type = HTTPD_WS_TYPE_TEXT
    };
    httpd_ws_send_frame(req, &ws_pkt_resp);
}

static esp_err_t handle_ws_req(httpd_req_t *req)
{
    if (req->method == HTTP_GET)
    {
        ESP_LOGI(TAG, "Handshake done, the new connection was opened");
        return ESP_OK;
    }

    httpd_ws_frame_t ws_pkt;
    uint8_t *buf = NULL;
    memset(&ws_pkt, 0, sizeof(httpd_ws_frame_t));
    ws_pkt.type = HTTPD_WS_TYPE_TEXT;
    esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "httpd_ws_recv_frame failed to get frame len with %d", ret);
        return ret;
    }

    if (ws_pkt.len)
    {
        buf = calloc_psram_preferred(1, ws_pkt.len + 1);
        if (buf == NULL)
        {
            ESP_LOGE(TAG, "Failed to calloc memory for buf");
            return ESP_ERR_NO_MEM;
        }
        ws_pkt.payload = buf;
        ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "httpd_ws_recv_frame failed with %d", ret);
            free(buf);
            return ret;
        }
        // ESP_LOGI(TAG, "Got packet with message: %s", ws_pkt.payload);
    }
    // ESP_LOGI(TAG, "frame len is %d", ws_pkt.len);

    if (ws_pkt.type == HTTPD_WS_TYPE_TEXT)
    {
        if (strcmp((char *)ws_pkt.payload, "get_brightness") == 0) {
            char buff[32];
            sprintf(buff, "brightness:%d", cfg.led_brightness);
            httpd_ws_frame_t ws_pkt_resp = {
                .payload = (uint8_t *)buff,
                .len = strlen(buff),
                .type = HTTPD_WS_TYPE_TEXT
            };
            httpd_ws_send_frame(req, &ws_pkt_resp);
        }
        // 处理亮度控制消息
        else if (strncmp((char *)ws_pkt.payload, "brightness:", 11) == 0) {
            cfg.led_brightness = atoi((char *)ws_pkt.payload + 11);
            if (cfg.led_brightness < 0) cfg.led_brightness = 0;
            if (cfg.led_brightness > 100) cfg.led_brightness = 100;
            // 设置PWM占空比
            update_led_brightness(cfg.led_brightness);
            char buff[32];
            sprintf(buff, "brightness:%d", cfg.led_brightness);
            httpd_ws_frame_t ws_pkt_resp = {
                .payload = (uint8_t *)buff,
                .len = strlen(buff),
                .type = HTTPD_WS_TYPE_TEXT
            };
            httpd_ws_send_frame(req, &ws_pkt_resp);
        }
        // 保存坐标
        else if (strcmp((char *)ws_pkt.payload, "save") == 0) {
            int save_ret = save_main_cfg(MAIN_CFG_PATH);
            const char *reply = (save_ret == 0) ? "save_ok" : "save_fail";
            send_ws_text(req, reply);
        } 
        // Save coordinates from this frame so the saved file always matches the current UI.
        else if (strncmp((char *)ws_pkt.payload, "save_pos:", 9) == 0) {
            char *pos_str = (char *)ws_pkt.payload + 9;
            bool parse_ok = parse_color_detect_points_payload(pos_str);
            int save_ret = parse_ok ? save_main_cfg(MAIN_CFG_PATH) : -1;
            if (save_ret == 0) {
                if (load_main_cfg(MAIN_CFG_PATH) == 0) {
                    update_quads_info();
                } else {
                    ESP_LOGE(TAG, "Saved config could not be reloaded: %s", MAIN_CFG_PATH);
                    save_ret = -1;
                }
            }
            const char *reply = (save_ret == 0) ? "save_ok" : "save_fail";
            send_ws_text(req, reply);
            if (save_ret == 0) {
                char saved_pos[100];
                char cfg_line[160];
                make_color_detect_points_response(saved_pos, sizeof(saved_pos));
                make_color_detect_points_cfg_line(cfg_line, sizeof(cfg_line));
                ESP_LOGI(TAG, "Saved color detect points: %s", cfg_line);
                send_ws_text(req, saved_pos);
            } else {
                ESP_LOGE(TAG, "Failed to save color detect points");
            }
        }
        // 处理坐标更新消息
        else if (strncmp((char *)ws_pkt.payload, "update_pos:", 11) == 0) {
            char *pos_str = (char *)ws_pkt.payload + 11;
            // ESP_LOGI(TAG, "Received positions: %s", pos_str);
            
            // 解析坐标字符串 (格式: (x1,y1),(x2,y2),...,(x6,y6))
            char *token = strtok(pos_str, "(),");
            for (int i = 0; i < 6 && token != NULL; i++) {
                // 读取x坐标
                cfg.color_detect_points[i].x = atoi(token);
                token = strtok(NULL, "(),");
                // 读取y坐标
                if (token != NULL) {
                    cfg.color_detect_points[i].y = atoi(token);
                    token = strtok(NULL, "(),");
                }
                // ESP_LOGI(TAG, "Point %d: (%d, %d)", i, 
                //          color_detect_points[i].x, color_detect_points[i].y);
            }
            
            // 更新颜色检测四边形
            update_quads_info();
        }
        // 处理获取坐标请求
        else if (strcmp((char *)ws_pkt.payload, "get_pos") == 0) {
            // 格式化坐标字符串 (格式: (x1,y1),(x2,y2),...,(x6,y6))
            char pos_str[100];
            snprintf(pos_str, sizeof(pos_str), 
                     "positions:(%hd,%hd),(%hd,%hd),(%hd,%hd),(%hd,%hd),(%hd,%hd),(%hd,%hd)",
                     cfg.color_detect_points[0].x, cfg.color_detect_points[0].y,
                     cfg.color_detect_points[1].x, cfg.color_detect_points[1].y,
                     cfg.color_detect_points[2].x, cfg.color_detect_points[2].y,
                     cfg.color_detect_points[3].x, cfg.color_detect_points[3].y,
                     cfg.color_detect_points[4].x, cfg.color_detect_points[4].y,
                     cfg.color_detect_points[5].x, cfg.color_detect_points[5].y);
            
            httpd_ws_frame_t ws_pkt_resp = {
                .payload = (uint8_t *)pos_str,
                .len = strlen(pos_str),
                .type = HTTPD_WS_TYPE_TEXT
            };
            httpd_ws_send_frame(req, &ws_pkt_resp);
        }
        // 处理获取颜色请求，顺便返回视觉模块状态（一直更新）和电机角度信息（如果需要更新）
        // status:正在解魔方;angles:117714, 213808, -22894, -47440;colors:6,192,75,0,9,192,57,128,60,128,36,160,34,160,36,160,105,180,0,192,0,192,60,0,0,192,0,192,6,192,0,192,33,160,33,160,6,192,105,192,60,0,6,192,34,160,60,0,51,128,60,0,60,0,0,192,106,178,54,128,60,128,107,192,9,192,9,192,3,192,106,160,36,160,3,192,59,135,76,0,9,192,105,192,60,128,36,128,36,128,108,192,60,128,105,192,58,128,64,0,6,192,3,192,108,160,33,0,LBLUUFFFDRRBRRLRFFLDBLFBUBBRDUUDLLRDFRUBLDUFFDUDUBLRDB
        else if (strcmp((char *)ws_pkt.payload, "get_colors") == 0) {
            // 获取当前状态
            static const char *state_str[] = {
                "初始化",
                "背景色采集",
                "检测魔方放置",
                "图像稳定中",
                "捕获第1个面",
                "翻转到第2个面",
                "捕获第2个面",
                "翻转到第3个面",
                "捕获第3个面",
                "正在解魔方",
                "检测魔方移除"
            };
            int state = atomic_load(&g_camera_state);
            float time_cost = atomic_load(&g_time_cost_us) / 1000000.0f;
            // 估算还原进度
            int percent = 0;
            if(state <= STATE_DETECTING){
                percent = 0;
            }
            else if(state == STATE_DETECTING_REMOVE){
                percent = 100;
            }else{
                percent = roundf(1000.0f * time_cost / ((g_estimate_time.other + g_estimate_time.camera_flip * 2 + 
                           g_estimate_time.motion_sequence)) * 100.0f);
                if(percent >= 100){
                    percent = 100;
                }
            }

            int angle[4];
            int32_t *angle_encoder = get_g_angle();
            for(int i=0; i<4 ;i++){
                angle[i] = angle_encoder[i] % 16384;
                if(angle[i] < 0){
                    angle[i] += 16384;
                }
            } 
            // 构建响应字符串
            char response[1024];
            snprintf(response, sizeof(response), "status:%s(计时: %.2fs, %d%%);angles:%d, %d, %d, %d;colors:", 
                    state_str[state], time_cost, percent, angle[0], angle[1], angle[2], angle[3]);
            
            // 添加颜色数据
            char temp[20];
            for (int i = 0; i < 54; i++) {
                if (i > 0) {
                    strcat(response, ",");
                }
                snprintf(temp, sizeof(temp), "%d,%d,%d", g_color_data[i][0], g_color_data[i][1], g_color_data[i][2]);
                strcat(response, temp);
            }
            strcat(response, ",");
            strcat(response, g_cube_str);
            
            httpd_ws_frame_t ws_pkt_resp = {
                .payload = (uint8_t *)response,
                .len = strlen(response),
                .type = HTTPD_WS_TYPE_TEXT
            };
            httpd_ws_send_frame(req, &ws_pkt_resp);
            // ESP_LOGI(TAG,"%s",response);
        }
        // 测试运动控制
        else if (strcmp((char *)ws_pkt.payload, "disable_all") == 0) {
            ESP_LOGI(TAG, "web command: disable_all");
            enqueue_motion_cmd(CMD_DISABLE_ALL);
        }
        else if (strcmp((char *)ws_pkt.payload, "enable_all") == 0) {
            ESP_LOGI(TAG, "web command: enable_all");
            enqueue_motion_cmd(CMD_ENABLE_ALL);
        }
        else if (strcmp((char *)ws_pkt.payload, "clamp_cube") == 0) {
            ESP_LOGI(TAG, "web command: gc");
            enqueue_motion_cmd(CMD_GRIPPER_CLAMP);
        }
        else if (strcmp((char *)ws_pkt.payload, "release_cube") == 0) {
            ESP_LOGI(TAG, "web command: gr");
            enqueue_motion_cmd(CMD_GRIPPER_RELEASE);
        }
        else if (strcmp((char *)ws_pkt.payload, "go_home") == 0) {
            ESP_LOGI(TAG, "web command: full_home");
            enqueue_motion_cmd(CMD_GO_HOME);
        }
        else if (strcmp((char *)ws_pkt.payload, "x3trap") == 0) {
            ESP_LOGW(TAG, "web command: X firmware node 3 CD trapezoid test");
            enqueue_motion_cmd(CMD_ZDT_X_NODE3_TRAPEZOID);
        }
        else if (strcmp((char *)ws_pkt.payload, "x3cfg") == 0) {
            ESP_LOGW(TAG, "web command: read X firmware node 3 configuration");
            enqueue_motion_cmd(CMD_ZDT_X_NODE3_CONFIG);
        }
        else if (strcmp((char *)ws_pkt.payload, "prepare_cube") == 0) {
            ESP_LOGI(TAG, "web command: reset capture then gp for cube placement");
            atomic_store(&g_capture_reset, true);
            enqueue_motion_cmd(CMD_GRIPPER_PREPARE);
        }
        else if (strcmp((char *)ws_pkt.payload, "tutorial_start") == 0) {
            ESP_LOGI(TAG, "web command: tutorial_start");
            enqueue_motion_cmd(CMD_TUTORIAL_START);
        }
        else if (strcmp((char *)ws_pkt.payload, "tutorial_next") == 0) {
            ESP_LOGI(TAG, "web command: tutorial_next");
            enqueue_motion_cmd(CMD_TUTORIAL_NEXT_STAGE);
        }
        else if (strcmp((char *)ws_pkt.payload, "tutorial_check") == 0) {
            ESP_LOGI(TAG, "web command: tutorial_check");
            enqueue_motion_cmd(CMD_TUTORIAL_CHECK_STAGE);
        }
        else if (strcmp((char *)ws_pkt.payload, "tutorial_recover") == 0) {
            ESP_LOGI(TAG, "web command: tutorial_recover");
            enqueue_motion_cmd(CMD_TUTORIAL_RECOVER);
        }
        else if (strcmp((char *)ws_pkt.payload, "tutorial_retry_prepare") == 0) {
            ESP_LOGI(TAG, "web command: tutorial_retry_prepare");
            enqueue_motion_cmd(CMD_TUTORIAL_RETRY_PREPARE);
        }
        else if (strcmp((char *)ws_pkt.payload, "tutorial_abort") == 0) {
            ESP_LOGI(TAG, "web command: tutorial_abort");
            enqueue_motion_cmd(CMD_TUTORIAL_ABORT);
        }
        else if (strcmp((char *)ws_pkt.payload, "reset_capture") == 0) {
            ESP_LOGI(TAG, "web command: reset_capture");
            atomic_store(&g_capture_reset, true);
        }
        else if (strcmp((char *)ws_pkt.payload, "system_reset") == 0) {
            ESP_LOGW(TAG, "web command: system_reset");
            request_system_reset();
        }
        else if (strcmp((char *)ws_pkt.payload, "restore") == 0) {
            int state = atomic_load(&g_camera_state);
            if(!atomic_load(&g_cube_clamped)){
                ESP_LOGW(TAG, "web restore ignored: cube is not clamped");
            } else if(state <= STATE_STABILIZING){
                ESP_LOGI(TAG, "web command: restore requested");
                atomic_store(&g_restore, true);
            } else {
                ESP_LOGW(TAG, "web restore ignored: camera_state=%d", state);
            }
        }
        else if (strncmp((char *)ws_pkt.payload, "scramble:", 9) == 0) {
            char *sequence = (char *)ws_pkt.payload + 9;
            size_t len = strlen(sequence);
            if(len == 0){
                strcpy(cfg.scramble_sequence, "RANDOM");
            }
            else if (len < SCRAMBLE_SEQUENCE_LEN - 1) {
                strncpy(cfg.scramble_sequence, sequence, len);
                cfg.scramble_sequence[len] = '\0';
            } else {
                ESP_LOGE(TAG, "打乱序列过长");
            }
            save_main_cfg(MAIN_CFG_PATH);
            int state = atomic_load(&g_camera_state);
            if(!atomic_load(&g_cube_clamped)){
                ESP_LOGW(TAG, "web scramble saved but not started: cube is not clamped");
            } else if(state <= STATE_STABILIZING){
                ESP_LOGI(TAG, "web command: scramble requested sequence=%s", cfg.scramble_sequence);
                atomic_store(&g_restore, true);
            } else {
                ESP_LOGW(TAG, "web scramble saved but not started: camera_state=%d", state);
            }
        }else if (strncmp((char *)ws_pkt.payload, "formula:", 8) == 0) {
            char *formula = (char *)ws_pkt.payload + 8;
            ESP_LOGI(TAG, "web command: formula demo white-bottom/yellow-top formula=%s", formula);
            queue_formula_motion_sequence(formula);
        }else if (strncmp((char *)ws_pkt.payload, "get_scramble", 12) == 0) {
            char response[256];
            snprintf(response, sizeof(response), "scramble_sequence:%s", cfg.scramble_sequence);
            httpd_ws_frame_t ws_pkt_resp = {
                .payload = (uint8_t *)response,
                .len = strlen(response),
                .type = HTTPD_WS_TYPE_TEXT
            };
            httpd_ws_send_frame(req, &ws_pkt_resp);
        }
        else if (strncmp((char *)ws_pkt.payload, "motions:", 8) == 0) {
            char *sequence = (char *)ws_pkt.payload + 8;
            size_t len = strlen(sequence);
            if (len < MOTION_SEQUENCE_LEN) {
                strncpy(g_motion_sequence, sequence, len);
                g_motion_sequence[len] = '\0';
                g_estimate_time.motion_sequence = 0;
                enqueue_motion_cmd(CMD_MOTIONS);
            } else {
                ESP_LOGE(TAG, "动作序列过长");
            }
        }
        else{
            ESP_LOGW(TAG, "Unknown command %s.", ws_pkt.payload);
        }
    }
    free(buf);
    return ESP_OK;
}

void setup_servers(void) {
    // 主服务器配置 (处理WebSocket等)
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192; // 默认4096
    config.server_port = 80;
    config.max_uri_handlers = 16;  // 增加最大URI处理程序数量
    config.uri_match_fn = httpd_uri_match_wildcard;
    
    if (httpd_start(&camera_httpd, &config) == ESP_OK) {
        ESP_LOGI(TAG, "Main HTTP server started on port %d", config.server_port);
        
        // 注册WebSocket和网页请求
        httpd_uri_t uri_get = {
            .uri = "/",
            .method = HTTP_GET,
            .handler = get_req_index_html_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(camera_httpd, &uri_get);

        httpd_uri_t notation_images = {
            .uri = "/notation/*",
            .method = HTTP_GET,
            .handler = get_req_notation_image_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(camera_httpd, &notation_images);
        
        httpd_uri_t ws = {
            .uri = "/ws",
            .method = HTTP_GET,
            .handler = handle_ws_req,
            .user_ctx = NULL,
            .is_websocket = true
        };
        httpd_register_uri_handler(camera_httpd, &ws);

        // 配置文件编辑器
        httpd_uri_t cfg_editor = {
            .uri = "/config.html",
            .method = HTTP_GET,
            .handler = get_req_editor_html_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(camera_httpd, &cfg_editor);
        
        // 获取配置文件内容
        httpd_uri_t cfg_get = {
            .uri = "/cfg/get",
            .method = HTTP_GET,
            .handler = get_config_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(camera_httpd, &cfg_get);
        
        // 保存配置文件
        httpd_uri_t cfg_save = {
            .uri = "/cfg/save",
            .method = HTTP_POST,
            .handler = save_config_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(camera_httpd, &cfg_save);
        
        // 下载配置文件
        httpd_uri_t cfg_download = {
            .uri = "/cfg/download",
            .method = HTTP_GET,
            .handler = download_config_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(camera_httpd, &cfg_download);

        httpd_uri_t cfop_check_get = {
            .uri = "/cfop/check",
            .method = HTTP_GET,
            .handler = cfop_check_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(camera_httpd, &cfop_check_get);

        httpd_uri_t cfop_check_post = {
            .uri = "/cfop/check",
            .method = HTTP_POST,
            .handler = cfop_check_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(camera_httpd, &cfop_check_post);

        httpd_uri_t cfop_tutorial_get = {
            .uri = "/cfop/tutorial",
            .method = HTTP_GET,
            .handler = cfop_tutorial_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(camera_httpd, &cfop_tutorial_get);

    } else {
        ESP_LOGE(TAG, "Failed to start main HTTP server on port %d", config.server_port);
    }
    
    // 流服务器配置 (专门处理视频流)
    httpd_config_t stream_config = HTTPD_DEFAULT_CONFIG();
    stream_config.server_port = 81;  // 使用不同端口
    stream_config.ctrl_port += 1;    // 增加控制端口
    
    if (httpd_start(&stream_httpd, &stream_config) == ESP_OK) {
        ESP_LOGI(TAG, "Stream HTTP server started on port %d", stream_config.server_port);
        
        httpd_uri_t stream_uri = {
            .uri = "/stream",
            .method = HTTP_GET,
            .handler = stream_handler,
            .user_ctx = NULL
        };
        httpd_register_uri_handler(stream_httpd, &stream_uri);
    } else {
        ESP_LOGE(TAG, "Failed to start stream HTTP server on port %d", stream_config.server_port);
    }
}
// -------------------------------------- 电机控制 -------------------------------------- 
static bool run_safe_parallel_home(const char *context)
{
    atomic_store(&g_arm_home_ready, false);
    motion_reset_all();
    if (!motion_arm_parallel_zero_is_saved()) {
        ESP_LOGE(TAG,
                 "[arm-home] %s: arm zero is not calibrated; align both arms and enter arm_zero_save in Monitor",
                 context);
        atomic_store(&g_motor_error, true);
        return false;
    }
    ESP_LOGW(TAG, "[arm-home] %s: arm parallel home start", context);
    if (motion_arm_home_parallel() != 0) {
        ESP_LOGE(TAG, "[arm-home] %s: arm parallel home failed", context);
        atomic_store(&g_motor_error, true);
        return false;
    }

    atomic_store(&g_arm_home_ready, true);
    atomic_store(&g_motor_error, !atomic_load(&g_gripper_home_ready));
    atomic_store(&g_cube_clamped, false);
    atomic_store(&g_motor_enable, false);
    ESP_LOGI(TAG, "[arm-home] %s: safe home complete", context);
    return true;
}

static bool run_full_home(const char *context)
{
    atomic_store(&g_arm_home_ready, false);
    atomic_store(&g_gripper_home_ready, false);
    atomic_store(&g_motor_error, false);
    motion_reset_all();

    ESP_LOGW(TAG,
             "[full-home] %s step 1/2: return both arms to saved parallel zero",
             context);
    if (!run_safe_parallel_home(context)) {
        return false;
    }

    ESP_LOGW(TAG,
             "[full-home] %s step 2/2: home both fingers to mechanical-open limits",
             context);
    if (cmd_zero() != 0) {
        ESP_LOGE(TAG, "[full-home] %s finger mechanical home failed", context);
        atomic_store(&g_gripper_home_ready, false);
        atomic_store(&g_motor_error, true);
        return false;
    }
    atomic_store(&g_gripper_home_ready, true);

    atomic_store(&g_motor_error, false);
    ESP_LOGI(TAG,
             "[full-home] %s complete: arm_home_ready=true gripper_home_ready=true",
             context);
    return true;
}

static bool motion_command_allowed_before_full_home(motion_cmd_t type)
{
    return type == CMD_DISABLE_ALL ||
           type == CMD_GRIPPER_STOP ||
           type == CMD_GRIPPER_HOME ||
           type == CMD_ARM_ZERO_SAVE ||
           type == CMD_ARM_HOME ||
           type == CMD_GO_HOME ||
           type == CMD_ZDT_X_NODE3_CONFIG;
}

void motion_task(void *arg) 
{
#if ZDT_X_SAFE_TEST_STEP == 1
    (void)arg;
    int result = zdt_x_test_id_scan();
    ESP_LOGW(TAG, "ZDT_X safe test step 01 result=%d", result);
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#elif ZDT_X_SAFE_TEST_STEP == 2
    (void)arg;
    int result = zdt_x_test_comm_health();
    ESP_LOGW(TAG, "ZDT_X safe test step 02 result=%d", result);
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#elif ZDT_X_SAFE_TEST_STEP == 3
    (void)arg;
    int result = zdt_x_test_enable_disable();
    ESP_LOGW(TAG, "ZDT_X safe test step 03 result=%d", result);
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#elif ZDT_X_SAFE_TEST_STEP >= 4 && ZDT_X_SAFE_TEST_STEP <= 6
    (void)arg;
    bool zdt_x_ready = zdt_x_initialize_motor_modes() == 0 &&
                       zdt_x_test_id_scan() == 0;
    ESP_LOGW(TAG, "ZDT X startup motor ready=%d", zdt_x_ready);
    if (zdt_x_ready) {
        ESP_LOGW(TAG,
                 "Power-on full home: arms to saved parallel zero, then fingers to mechanical limits");
        if (!run_full_home("power-on")) {
            ESP_LOGE(TAG,
                     "Power-on full home incomplete; only stop, full home, gripper gh, arm_zero_save and arm_home are allowed");
            zdt_x_test_disable_all();
            atomic_store(&g_cube_clamped, false);
            atomic_store(&g_motor_enable, false);
            atomic_store(&g_motor_error, true);
        } else {
            if (cfg.auto_cube_detect == CUBE_DETECT_AUTO) {
                ESP_LOGW(TAG,
                         "AUTO_CUBE_DETECT=2: safe home complete, enter gp before camera detection");
                if (!prepare_for_cube_placement("startup placement")) {
                    ESP_LOGE(TAG, "startup placement preparation failed after safe home");
                    atomic_store(&g_motor_error, true);
                }
            } else {
                ESP_LOGI(TAG, "Power-on safe home complete; waiting for commands");
            }
        }
    }
    atomic_store(&g_auto_start_ready, true);
    while (1) {
        motion_cmd_msg_t msg;
        if (xQueueReceive(motion_cmd_queue, &msg, pdMS_TO_TICKS(1000)) != pdPASS) {
            continue;
        }
        if (msg.type == CMD_SYSTEM_RESET) {
            reset_robot_runtime_state();
            continue;
        }
        if (!zdt_x_ready) {
            ESP_LOGE(TAG, "ZDT X step 04 ignored command because ID scan failed.");
            continue;
        }
        if ((!atomic_load(&g_arm_home_ready) ||
             !atomic_load(&g_gripper_home_ready)) &&
            !motion_command_allowed_before_full_home(msg.type)) {
            ESP_LOGE(TAG,
                     "motion command=%d blocked until arm and gripper power-on home are complete "
                     "(arm=%d gripper=%d)",
                     (int)msg.type, atomic_load(&g_arm_home_ready),
                     atomic_load(&g_gripper_home_ready));
            continue;
        }
        if (msg.type == CMD_ARM_ZERO_SAVE) {
            motion_reset_all();
            if (motion_arm_save_parallel_zero() == 0) {
                atomic_store(&g_arm_home_ready, true);
                atomic_store(&g_motor_error,
                             !atomic_load(&g_gripper_home_ready));
                ESP_LOGI(TAG, "arm parallel zero calibration complete");
            } else {
                atomic_store(&g_arm_home_ready, false);
                atomic_store(&g_motor_error, true);
            }
        } else if (msg.type == CMD_GO_HOME && ZDT_X_SAFE_TEST_STEP >= 6) {
            if (!run_full_home("manual/web")) {
                zdt_x_test_disable_all();
            }
        } else if (msg.type == CMD_ARM_HOME && ZDT_X_SAFE_TEST_STEP >= 6) {
            if (!run_safe_parallel_home("Monitor arm_home")) {
                zdt_x_test_disable_all();
            }
        } else if (msg.type == CMD_ENABLE_ALL && ZDT_X_SAFE_TEST_STEP >= 6) {
            enable_all();
            atomic_store(&g_motor_enable, atomic_load(&g_cube_clamped));
        } else if (msg.type == CMD_RELEASE_CUBE && ZDT_X_SAFE_TEST_STEP >= 6) {
            if (two_finger_init() == 0) {
                atomic_store(&g_cube_clamped, false);
                atomic_store(&g_motor_enable, false);
            }
        } else if (msg.type == CMD_CLAMP_CUBE && ZDT_X_SAFE_TEST_STEP >= 6) {
            if (two_finger_clamp() == 0) {
                atomic_store(&g_cube_clamped, true);
                atomic_store(&g_motor_enable, true);
            }
        } else if (msg.type == CMD_DISABLE_ALL) {
            zdt_x_test_disable_all();
            atomic_store(&g_cube_clamped, false);
            atomic_store(&g_motor_enable, false);
        } else if (msg.type == CMD_GRIPPER_HOME) {
            motion_reset_all();
            if (cmd_zero() == 0) {
                atomic_store(&g_gripper_home_ready, true);
                atomic_store(&g_cube_clamped, false);
                atomic_store(&g_motor_enable, false);
                atomic_store(&g_motor_error, !atomic_load(&g_arm_home_ready));
            } else {
                atomic_store(&g_gripper_home_ready, false);
                zdt_x_test_disable_all();
                atomic_store(&g_cube_clamped, false);
                atomic_store(&g_motor_enable, false);
                atomic_store(&g_motor_error, true);
            }
        } else if (msg.type == CMD_GRIPPER_RELEASE) {
            atomic_store(&g_cube_clamped, false);
            atomic_store(&g_motor_enable, false);
            two_finger_init();
        } else if (msg.type == CMD_GRIPPER_PREPARE) {
            prepare_for_cube_placement("manual placement");
        } else if (msg.type == CMD_GRIPPER_SAFE_PREPARE) {
            bool tutorial_recovery =
                atomic_load(&g_tutorial_recovery_requested);
            bool prepared = safe_clamp_then_prepare(
                tutorial_recovery ? "tutorial recovery complete"
                                  : "tutorial error handoff",
                false);
            if (tutorial_recovery) {
                tutorial_finish_full_recovery(
                    prepared, prepared ? NULL : "tutorial_recovery_prepare_failed");
                atomic_store(&g_flip_completed, true);
            }
        } else if (msg.type == CMD_GRIPPER_CLAMP) {
            if (two_finger_clamp() == 0) {
                atomic_store(&g_cube_clamped, true);
                atomic_store(&g_motor_enable, true);
            }
        } else if (msg.type == CMD_GRIPPER_CYCLE) {
            atomic_store(&g_motor_enable, true);
            gripper_clear_stop_request();
            gripper_repeat(msg.arg_int, true);
        } else if (msg.type == CMD_GRIPPER_SET_PARAM) {
            if (gripper_set_debug_param(msg.arg_name, msg.arg_float) != 0) {
                ESP_LOGE(TAG, "invalid gripper param %s=%.3f", msg.arg_name, msg.arg_float);
            }
            gripper_dump_debug_state();
        } else if (msg.type == CMD_GRIPPER_STOP) {
            gripper_request_stop();
            motion_stop_current_monitor();
            gripper_dump_debug_state();
        } else if (msg.type == CMD_SYSTEM_RESET) {
            reset_robot_runtime_state();
        } else if (msg.type == CMD_GRIPPER_SPIN) {
            switch (msg.arg_int) {
                case 1:
                    zdt_x_test_finger_spin(MOTION_NODE_RIGHT_FINGER, true);
                    break;
                case 2:
                    zdt_x_test_finger_spin(MOTION_NODE_RIGHT_FINGER, false);
                    break;
                case 3:
                    zdt_x_test_finger_spin(MOTION_NODE_LEFT_FINGER, true);
                    break;
                case 4:
                    zdt_x_test_finger_spin(MOTION_NODE_LEFT_FINGER, false);
                    break;
                default:
                    ESP_LOGE(TAG, "invalid gripper spin selector=%d", msg.arg_int);
                    break;
            }
        } else if (msg.type == CMD_ZDT_X_NODE3_TRAPEZOID) {
            if (zdt_x_test_node3_trapezoid() != 0) {
                ESP_LOGE(TAG, "ZDT X node 3 CD trapezoid test failed");
            }
        } else if (msg.type == CMD_ZDT_X_NODE3_CONFIG) {
            (void)zdt_x_log_node3_config();
        } else if (msg.type == CMD_TUTORIAL_START) {
            tutorial_start_capture();
        } else if (msg.type == CMD_TUTORIAL_PLAN_READY) {
            tutorial_enter_plan_ready();
        } else if (msg.type == CMD_TUTORIAL_NEXT_STAGE) {
            tutorial_execute_next_stage();
        } else if (msg.type == CMD_TUTORIAL_CHECK_STAGE) {
            tutorial_start_stage_check();
        } else if (msg.type == CMD_TUTORIAL_CHECK_COMPLETE) {
            tutorial_finish_stage_check();
        } else if (msg.type == CMD_TUTORIAL_RECOVER) {
            tutorial_start_full_recovery();
        } else if (msg.type == CMD_TUTORIAL_RETRY_PREPARE) {
            tutorial_retry_prepare();
        } else if (msg.type == CMD_TUTORIAL_ABORT) {
            tutorial_abort();
        } else if (msg.type == CMD_MOTIONS) {
            atomic_store(&g_motor_enable, true);
            bool tutorial_recovery =
                atomic_load(&g_tutorial_recovery_requested);
            bool executed = g_solve_execution_plan.active
                ? run_solve_execution_plan()
                : run_coupled_motion_sequence_from_shell();
            if (executed && finish_motion_sequence_for_cube_removal()) {
                if (tutorial_recovery) {
                    tutorial_finish_full_recovery(true, NULL);
                }
                atomic_store(&g_flip_completed, true);
            } else {
                g_solve_execution_plan.active = false;
                atomic_store(&g_motor_error, true);
                if (tutorial_recovery) {
                    tutorial_finish_full_recovery(
                        false, "tutorial_recovery_motion_failed");
                    atomic_store(&g_flip_completed, true);
                }
            }
        } else if (msg.type == CMD_MOTIONS_DIRECT) {
            ESP_LOGI(TAG, "gripper shell run direct motions: %s", g_motion_sequence);
            enable_all();
            atomic_store(&g_motor_enable, true);
            if (motion_run_direct_sequence(g_motion_sequence) != 0) {
                ESP_LOGE(TAG, "direct motions failed: %s", g_motion_sequence);
            }
        } else if (msg.type == CMD_FLIP_TO_FACE_2) {
            enable_all();
            atomic_store(&g_motor_enable, true);
            if (two_finger_clamp() != 0) {
                ESP_LOGE(TAG, "camera flip to face 2 aborted: clamp failed");
                atomic_store(&g_motor_error, true);
            } else if (motions(CAMERA_FLIP_SEQUANCE_1) != 0) {
                ESP_LOGE(TAG, "camera flip to face 2 failed: %s", CAMERA_FLIP_SEQUANCE_1);
                atomic_store(&g_motor_error, true);
            } else {
                atomic_store(&g_flip_completed, true);
            }
        } else if (msg.type == CMD_FLIP_TO_FACE_3) {
            enable_all();
            atomic_store(&g_motor_enable, true);
            if (motions(CAMERA_FLIP_SEQUANCE_2) != 0) {
                ESP_LOGE(TAG, "camera flip to face 3 failed: %s", CAMERA_FLIP_SEQUANCE_2);
                atomic_store(&g_motor_error, true);
            } else {
                atomic_store(&g_flip_completed, true);
            }
        } else {
            ESP_LOGW(TAG, "Unsupported motion command for the ZDT X runtime.");
        }
    }
#endif
    bool motor_enable = false;
    bool motor_ready = false;
    // 检查4个电机控制器的状态
    for(int i=0; i<16; i++){
        if(motion_self_test() == 0){
            motor_ready = true;
            break;
        }else{
            ESP_LOGE(TAG, "电机状态检查失败，0.5秒后重试。");
            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }
    if(motor_ready){
        if (run_full_home("power-on legacy runtime")) {
            motor_enable = false;
        } else {
            disable_all();
            ESP_LOGE(TAG, "安全回零失败");
        }
    }

    while (1)
    {
        atomic_store(&g_motor_enable, motor_enable);
        motion_cmd_msg_t msg;
        if (xQueueReceive(motion_cmd_queue, &msg, pdMS_TO_TICKS(100)) != pdPASS){
            // 空闲时自动查询电机角度
            if(motor_ready){
                print_pos();
            }
            continue;
        }
        if (msg.type == CMD_SYSTEM_RESET) {
            reset_robot_runtime_state();
            continue;
        }
        // 如果电机状态异常，不执行任何指令
        if(!motor_ready){
            continue;
        }
        switch (msg.type) {
            case CMD_DISABLE_ALL: 
                disable_all();
                motor_enable = false;
                break;
            case CMD_ENABLE_ALL:
                enable_all();
                motor_enable = true;
                break;
            case CMD_QUERY_ANGLES:
                break;
            case CMD_CLAMP_CUBE:
                // 实现夹紧魔方逻辑
                if(motor_enable){
                    two_finger_clamp();
                    atomic_store(&g_flip_completed, true);
                }
                break;
            case CMD_RELEASE_CUBE:
                // 实现释放魔方逻辑
                if(motor_enable){
                    two_finger_init();
                    atomic_store(&g_flip_completed, true);
                }
                break;
            case CMD_GO_HOME:
                if (run_full_home("manual/web legacy runtime")) {
                    ESP_LOGI(TAG, "手臂和夹爪完整回零成功");
                } else {
                    disable_all();
                    ESP_LOGE(TAG, "手臂和夹爪完整回零失败");
                }
                atomic_store(&g_flip_completed, true);
                motor_enable = false;
                break;
            case CMD_ARM_HOME:
                if (run_safe_parallel_home("Monitor arm_home legacy runtime")) {
                    ESP_LOGI(TAG, "手臂自动回平行位成功");
                } else {
                    disable_all();
                    ESP_LOGE(TAG, "手臂自动回平行位失败");
                }
                atomic_store(&g_flip_completed, true);
                motor_enable = false;
                break;
            case CMD_ARM_ZERO_SAVE:
                motion_reset_all();
                if (motion_arm_save_parallel_zero() == 0) {
                    atomic_store(&g_arm_home_ready, true);
                    atomic_store(&g_motor_error,
                                 !atomic_load(&g_gripper_home_ready));
                } else {
                    atomic_store(&g_arm_home_ready, false);
                    atomic_store(&g_motor_error, true);
                }
                break;
            case CMD_MOTIONS: 
                if(motor_enable){
                    bool tutorial_recovery =
                        atomic_load(&g_tutorial_recovery_requested);
                    bool executed = false;
                    if (g_solve_execution_plan.active) {
                        executed = run_solve_execution_plan();
                    } else if (two_finger_clamp() == 0 && motions(g_motion_sequence) == 0) {
                        executed = true;
                    }
                    if(!executed || !finish_motion_sequence_for_cube_removal()){
                        g_solve_execution_plan.active = false;
                        atomic_store(&g_motor_error, true);
                        if (tutorial_recovery) {
                            tutorial_finish_full_recovery(
                                false, "tutorial_recovery_motion_failed");
                            atomic_store(&g_flip_completed, true);
                        }
                        disable_all();
                    } else {
                        if (tutorial_recovery) {
                            tutorial_finish_full_recovery(true, NULL);
                        }
                        atomic_store(&g_flip_completed, true);
                    }
                }
                break;
            case CMD_MOTIONS_DIRECT:
                if (motor_enable) {
                    if (motion_run_direct_sequence(g_motion_sequence) != 0) {
                        atomic_store(&g_motor_error, true);
                    }
                    atomic_store(&g_flip_completed, true);
                }
                break;
            case CMD_FLIP_TO_FACE_2:
                if(motor_enable){
                    if (two_finger_clamp() != 0) {
                        ESP_LOGE(TAG, "camera flip to face 2 aborted: clamp failed");
                        atomic_store(&g_motor_error, true);
                        break;
                    }
                    // 优化前 R1 L*F R0   L1 R+F L0   R2 R+N R0
                    // 优化后 L1 R-F L0   R2 R+N L*F R0
                    if(motions(CAMERA_FLIP_SEQUANCE_1) != 0){
                        ESP_LOGE(TAG, "camera flip to face 2 failed: %s", CAMERA_FLIP_SEQUANCE_1);
                        atomic_store(&g_motor_error, true);
                        break;
                    }
                    atomic_store(&g_flip_completed, true);
                }
                break;
            case CMD_FLIP_TO_FACE_3:
                if(motor_enable){
                    // 优化前 L1 R*F L0   R1 L+F R0   L2 L+N L0
                    // 优化后 R1 L-F R0   L2 L+N R*F L0
                    if(motions(CAMERA_FLIP_SEQUANCE_2) != 0){
                        ESP_LOGE(TAG, "camera flip to face 3 failed: %s", CAMERA_FLIP_SEQUANCE_2);
                        atomic_store(&g_motor_error, true);
                        break;
                    }
                    atomic_store(&g_flip_completed, true);
                }
                break;
            case CMD_GRIPPER_HOME:
                motion_reset_all();
                if (cmd_zero() == 0) {
                    atomic_store(&g_gripper_home_ready, true);
                    atomic_store(&g_motor_error, !atomic_load(&g_arm_home_ready));
                } else {
                    atomic_store(&g_gripper_home_ready, false);
                    atomic_store(&g_motor_error, true);
                }
                break;
            case CMD_GRIPPER_RELEASE:
                two_finger_init();
                break;
            case CMD_GRIPPER_PREPARE:
                prepare_for_cube_placement("manual placement");
                break;
            case CMD_GRIPPER_SAFE_PREPARE:
            {
                bool tutorial_recovery =
                    atomic_load(&g_tutorial_recovery_requested);
                bool prepared = safe_clamp_then_prepare(
                    tutorial_recovery ? "tutorial recovery complete"
                                      : "tutorial error handoff",
                    false);
                if (tutorial_recovery) {
                    tutorial_finish_full_recovery(
                        prepared,
                        prepared ? NULL : "tutorial_recovery_prepare_failed");
                    atomic_store(&g_flip_completed, true);
                }
                break;
            }
            case CMD_GRIPPER_CLAMP:
                two_finger_clamp();
                break;
            case CMD_GRIPPER_CYCLE:
                gripper_clear_stop_request();
                gripper_repeat(msg.arg_int, true);
                break;
            case CMD_GRIPPER_SET_PARAM:
                gripper_set_debug_param(msg.arg_name, msg.arg_float);
                gripper_dump_debug_state();
                break;
            case CMD_GRIPPER_STOP:
                gripper_request_stop();
                motion_stop_current_monitor();
                gripper_dump_debug_state();
                break;
            case CMD_ZDT_X_NODE3_TRAPEZOID:
                if (zdt_x_test_node3_trapezoid() != 0) {
                    ESP_LOGE(TAG, "ZDT X node 3 CD trapezoid test failed");
                }
                break;
            case CMD_ZDT_X_NODE3_CONFIG:
                (void)zdt_x_log_node3_config();
                break;
            case CMD_SYSTEM_RESET:
                reset_robot_runtime_state();
                break;
            case CMD_TUTORIAL_START:
                tutorial_start_capture();
                break;
            case CMD_TUTORIAL_PLAN_READY:
                tutorial_enter_plan_ready();
                break;
            case CMD_TUTORIAL_NEXT_STAGE:
                tutorial_execute_next_stage();
                break;
            case CMD_TUTORIAL_CHECK_STAGE:
                tutorial_start_stage_check();
                break;
            case CMD_TUTORIAL_CHECK_COMPLETE:
                tutorial_finish_stage_check();
                break;
            case CMD_TUTORIAL_RECOVER:
                tutorial_start_full_recovery();
                break;
            case CMD_TUTORIAL_RETRY_PREPARE:
                tutorial_retry_prepare();
                break;
            case CMD_TUTORIAL_ABORT:
                tutorial_abort();
                break;
            default:
                ESP_LOGW(TAG, "unknown motion command: %d", msg.type);
                break;
        }
    }
}

// -------------------------------------- 摄像头图像采集与魔方求解程序 -------------------------------------- 
// 解压JPEG
static jpeg_error_t jpeg_decode_one_frame(camera_fb_t *fb, uint8_t **output_buf)
{
    jpeg_error_t ret = JPEG_ERR_OK;
    jpeg_dec_io_t *jpeg_io = NULL;
    jpeg_dec_header_info_t *out_info = NULL;

    // Generate default configuration
    jpeg_dec_config_t config = DEFAULT_JPEG_DEC_CONFIG();
    config.output_type = JPEG_PIXEL_FORMAT_RGB565_LE;
    config.rotate = JPEG_ROTATE_0D;

    // Create jpeg_dec handle
    jpeg_dec_handle_t jpeg_dec = NULL;
    ret = jpeg_dec_open(&config, &jpeg_dec);
    if (ret != JPEG_ERR_OK)
    {
        return ret;
    }

    // Create io_callback handle
    jpeg_io = calloc(1, sizeof(jpeg_dec_io_t));
    if (jpeg_io == NULL)
    {
        ret = JPEG_ERR_NO_MEM;
        goto jpeg_dec_failed;
    }

    // Create out_info handle
    out_info = calloc(1, sizeof(jpeg_dec_header_info_t));
    if (out_info == NULL)
    {
        ret = JPEG_ERR_NO_MEM;
        goto jpeg_dec_failed;
    }

    // Set input buffer and buffer len to io_callback
    jpeg_io->inbuf = fb->buf;
    jpeg_io->inbuf_len = fb->len;

    // Parse jpeg picture header and get picture for user and decoder
    ret = jpeg_dec_parse_header(jpeg_dec, jpeg_io, out_info);
    if (ret != JPEG_ERR_OK) {
        goto jpeg_dec_failed;
    }

    int out_len = out_info->width * out_info->height * 2;
    // 如果没有分配输出内存，进行分配
    if(*output_buf == NULL){
        *output_buf = jpeg_calloc_align(out_len, 16);
        ESP_LOGI(TAG, "jpeg_calloc_align, size = %dKB", out_len/1024);
    }
    if (*output_buf == NULL) {
        ret = JPEG_ERR_NO_MEM;
        goto jpeg_dec_failed;
    }
    jpeg_io->outbuf = *output_buf;

    // Start decode jpeg
    ret = jpeg_dec_process(jpeg_dec, jpeg_io);
    if (ret != JPEG_ERR_OK) {
        goto jpeg_dec_failed;
    }

    // Decoder deinitialize
jpeg_dec_failed:
    jpeg_dec_close(jpeg_dec);
    if (jpeg_io) {
        free(jpeg_io);
    }
    if (out_info) {
        free(out_info);
    }
    return ret;
}

static void get_color(uint8_t *img, int width, int height, uint8_t output_buffer[18][3])
{
    for (int i = 0; i < 18; i++) {
        uint8_t dominant_h, dominant_s, dominant_v;
        // 使用avg_mode指定的模式提取18个色块的颜色信息
        extract_dominant_color_from_quad(cfg.color_detect_quads[i], img, width, height, 
                &dominant_h, &dominant_s, &dominant_v);
            
        output_buffer[i][0] = dominant_h;
        output_buffer[i][1] = dominant_s;
        output_buffer[i][2] = dominant_v;
        if ((i % 3) == 2) {
            vTaskDelay(1);
        }
    }
}
// RGB565转grey
static inline uint8_t rgb565_to_grey(uint16_t pixel) 
{
    // 提取RGB分量
    uint8_t r5 = (pixel >> 11) & 0x1F;  // 高5位是红色 (0-31)
    uint8_t g6 = (pixel >> 5)  & 0x3F;  // 中间6位是绿色 (0-63)
    uint8_t b5 = pixel & 0x1F;          // 低5位是蓝色 (0-31)

    // 整数运算：灰度 = (154 * R5 + 150 * G6 + 58 * B5) >> 6
    // 推导：标准公式转换为 5/6 位分量的系数缩放
    uint32_t sum = (r5 * 154) + (g6 * 150) + (b5 * 58);
    return (uint8_t)(sum >> 6);
} 

// 存放颜色数据，用于实时预览或者魔方解算
typedef enum{
    FACE_1 = 0,
    FACE_2 = 18,
    FACE_3 = 36
}cube_face_t;

static char sticker_face_name(uint8_t sticker_index)
{
    static const char names[6] = {'U', 'R', 'F', 'D', 'L', 'B'};
    return names[sticker_index / 9];
}

static void log_capture_group_mapping(cube_face_t face, const uint8_t color_data[18][3])
{
    int base = (int)face;
    uint8_t first_center_index = index_mapping[base + 4];
    uint8_t second_center_index = index_mapping[base + 13];

    ESP_LOGW(TAG,
             "[capture-map] group=%d first9->%c center_idx=%u hsv=(%u,%u,%u) second9->%c center_idx=%u hsv=(%u,%u,%u)",
             base / 18 + 1,
             sticker_face_name(first_center_index),
             first_center_index,
             color_data[4][0], color_data[4][1], color_data[4][2],
             sticker_face_name(second_center_index),
             second_center_index,
             color_data[13][0], color_data[13][1], color_data[13][2]);
}

static void update_g_color_data(cube_face_t face, const uint8_t color_data[18][3])
{
    // 色块映射表
    for (int i = 0; i < 18; i++) {
        // 查询存放的位置
        int index = index_mapping[i + (int)face];
        // 更新全局变量g_color_data
        g_color_data[index][0] = color_data[i][0];
        g_color_data[index][1] = color_data[i][1];
        g_color_data[index][2] = color_data[i][2];
    }
}

static void log_cube_facelets_debug(const char *facelets)
{
    if (facelets == NULL || strlen(facelets) < 54) {
        ESP_LOGW(TAG, "[cube] invalid facelets for debug log");
        return;
    }

    static const char face_names[6] = {'U', 'R', 'F', 'D', 'L', 'B'};
    for (int face = 0; face < 6; face++) {
        char face_buf[10] = {0};
        memcpy(face_buf, facelets + face * 9, 9);
        ESP_LOGI(TAG, "[cube] %c=%s center=%c",
                 face_names[face], face_buf, face_buf[4]);
    }

    static const char *edge_names[12] = {
        "UR", "UF", "UL", "UB",
        "DR", "DF", "DL", "DB",
        "FR", "FL", "BL", "BR",
    };
    static const uint8_t edge_index[12][2] = {
        {5, 10}, {7, 19}, {3, 37}, {1, 46},
        {32, 16}, {28, 25}, {30, 43}, {34, 52},
        {23, 12}, {21, 41}, {50, 39}, {48, 14},
    };
    static const char *corner_names[8] = {
        "URF", "UFL", "ULB", "UBR",
        "DFR", "DLF", "DBL", "DRB",
    };
    static const uint8_t corner_index[8][3] = {
        {8, 9, 20}, {6, 18, 38}, {0, 36, 47}, {2, 45, 11},
        {29, 26, 15}, {27, 44, 24}, {33, 53, 42}, {35, 17, 51},
    };

    char edge_buf[96] = {0};
    size_t used = 0;
    for (int i = 0; i < 12; i++) {
        int written = snprintf(edge_buf + used,
                               sizeof(edge_buf) - used,
                               "%s=%c%c%s",
                               edge_names[i],
                               facelets[edge_index[i][0]],
                               facelets[edge_index[i][1]],
                               i == 11 ? "" : " ");
        if (written < 0 || (size_t)written >= sizeof(edge_buf) - used) {
            break;
        }
        used += (size_t)written;
    }
    ESP_LOGI(TAG, "[cube] edges %s", edge_buf);

    char corner_buf[96] = {0};
    used = 0;
    for (int i = 0; i < 8; i++) {
        int written = snprintf(corner_buf + used,
                               sizeof(corner_buf) - used,
                               "%s=%c%c%c%s",
                               corner_names[i],
                               facelets[corner_index[i][0]],
                               facelets[corner_index[i][1]],
                               facelets[corner_index[i][2]],
                               i == 7 ? "" : " ");
        if (written < 0 || (size_t)written >= sizeof(corner_buf) - used) {
            break;
        }
        used += (size_t)written;
    }
    ESP_LOGI(TAG, "[cube] corners %s", corner_buf);
}

typedef struct {
    int score;
    int total_time;
    int formula_len;
    int flip_count;
    int flip_adjust_count;
    int arm_back_count;
    int twist_count;
    int sf_count;
    int dsf_count;
    int clamp_transition_count;
} mechanical_score_t;

static bool motion_token_is_twist(const char *token)
{
    return strcmp(token, "R+T") == 0 || strcmp(token, "R-T") == 0 ||
           strcmp(token, "R*T") == 0 || strcmp(token, "L+T") == 0 ||
           strcmp(token, "L-T") == 0 || strcmp(token, "L*T") == 0;
}

static bool motion_token_is_flip_token(const char *token)
{
    size_t len = strlen(token);
    return len >= 2 && token[len - 1] == 'F';
}

static bool motion_token_is_sync_flip_token(const char *token)
{
    return strstr(token, "SF") != NULL && strstr(token, "DSF") == NULL;
}

static bool motion_token_is_delayed_sync_flip_token(const char *token)
{
    return strstr(token, "DSF") != NULL;
}

static bool motion_match3(const char tokens[][8], int index,
                          const char *a, const char *b, const char *c)
{
    return strcmp(tokens[index], a) == 0 &&
           strcmp(tokens[index + 1], b) == 0 &&
           strcmp(tokens[index + 2], c) == 0;
}

static bool motion_match4_prefix(const char tokens[][8], int index,
                                 const char *a, const char *b, char face, const char *d)
{
    return strcmp(tokens[index], a) == 0 &&
           strcmp(tokens[index + 1], b) == 0 &&
           tokens[index + 2][0] == face &&
           motion_token_is_flip_token(tokens[index + 2]) &&
           strcmp(tokens[index + 3], d) == 0;
}

static mechanical_score_t analyze_mechanical_sequence(const char *sequence,
                                                      int total_time,
                                                      int formula_len)
{
    mechanical_score_t result = {
        .total_time = total_time,
        .formula_len = formula_len,
    };
    char tokens[192][8] = {0};
    int token_count = 0;
    const char *p = sequence;

    while (*p && token_count < (int)(sizeof(tokens) / sizeof(tokens[0]))) {
        while (*p == ' ') {
            p++;
        }
        if (*p == '\0') {
            break;
        }

        int len = 0;
        while (p[len] != '\0' && p[len] != ' ' &&
               len < (int)sizeof(tokens[0]) - 1) {
            tokens[token_count][len] = p[len];
            len++;
        }
        tokens[token_count][len] = '\0';
        token_count++;
        p += len;
        while (*p != '\0' && *p != ' ') {
            p++;
        }
    }

    for (int i = 0; i < token_count; i++) {
        if (motion_token_is_twist(tokens[i])) {
            result.twist_count++;
        }
        if (motion_token_is_flip_token(tokens[i])) {
            result.flip_count++;
        }
        if (motion_token_is_sync_flip_token(tokens[i])) {
            result.sf_count++;
        }
        if (motion_token_is_delayed_sync_flip_token(tokens[i])) {
            result.dsf_count++;
        }
    }

    for (int i = 0; i + 2 < token_count; i++) {
        if (motion_match3(tokens, i, "L2", "L+N", "L0") ||
            motion_match3(tokens, i, "R2", "R+N", "R0")) {
            result.arm_back_count++;
        }
    }

    for (int i = 0; i + 3 < token_count; i++) {
        if (motion_match4_prefix(tokens, i, "L2", "L+N", 'R', "L0") ||
            motion_match4_prefix(tokens, i, "R2", "R+N", 'L', "R0")) {
            result.flip_adjust_count++;
        }
    }

    result.clamp_transition_count = result.flip_count + result.arm_back_count;
    result.score = total_time +
                   result.flip_count * 80 +
                   result.flip_adjust_count * 90 +
                   result.arm_back_count * 55 +
                   result.clamp_transition_count * 25 -
                   result.sf_count * 60 -
                   result.dsf_count * 100;
    return result;
}

static bool mechanical_score_is_better(const mechanical_score_t *candidate,
                                       const mechanical_score_t *best)
{
    if (best->total_time < 0) {
        return true;
    }
    if (candidate->score != best->score) {
        return candidate->score < best->score;
    }
    if (candidate->total_time != best->total_time) {
        return candidate->total_time < best->total_time;
    }
    return candidate->formula_len < best->formula_len;
}

static void log_mechanical_candidate(const char *label,
                                     int try_count,
                                     const mechanical_score_t *score)
{
    ESP_LOGI(TAG,
             "[candidate] %s try=%d len=%d time=%d score=%d flip=%d adjust=%d back=%d twist=%d sf=%d dsf=%d clamp=%d",
             label, try_count, score->formula_len, score->total_time,
             score->score, score->flip_count, score->flip_adjust_count,
             score->arm_back_count, score->twist_count, score->sf_count,
             score->dsf_count, score->clamp_transition_count);
}

static int run_solve(const char facelets[55], char *motion_sequence, int motion_sequence_len)
{
    // 魔方求解
    int64_t time_start = esp_timer_get_time();
    // 分配变量
    Search *search = calloc_psram_preferred(1, sizeof(Search)); // 用于魔方求解的结构体，约3KB
    char result[SCRAMBLE_SEQUENCE_LEN] = {0};        // 存储魔方还原公式，128B
    int try_count = 0;                               // 调用SearchNext的计数
    int shortest_try_count = 0;                      // 最短机械步骤出现在哪一次SearchNext调用
    int total_time = -1;                             // 预估的机械步骤耗时
    mechanical_score_t best_score = {.total_time = -1};
    char *motion_temp = calloc_psram_preferred(1, motion_sequence_len); // 暂存的机械步骤，1KB
    int length = 0;                                  // 魔方还原公式的长度
    if (search == NULL || motion_temp == NULL) {
        ESP_LOGE(TAG, "solve workspace allocation failed");
        free(search);
        free(motion_temp);
        motion_sequence[0] = '\0';
        return -1;
    }

    // 搜索第一个解法
    log_cube_facelets_debug(facelets);
    length = SearchSolution(search, result, facelets, 22, 500, 1);
    if(length >= 0){
        ESP_LOGI(TAG, "SearchSolution: %s (length = %d)", result, length);
        total_time = solution_to_motion("RU", result, motion_sequence);
        if (total_time < 0) {
            motion_sequence[0] = '\0';
        } else {
            best_score = analyze_mechanical_sequence(motion_sequence, total_time, length);
            log_mechanical_candidate("SearchSolution", 0, &best_score);
        }
        // 如果剩余时间充足，尝试寻找更短的解法
        while (1) {
            int elapsed_us = esp_timer_get_time() - time_start;
            if (elapsed_us >= 150 * 1000) {
                break;  // 超过最大耗时(150ms)则退出
            }
            int ret = SearchNext(search, result, 1, 0);
            try_count++;
            if(ret >= 0){
                ESP_LOGI(TAG, "SearchNext try_count=%d: %s (length = %d)", try_count, result, ret);
                int new_time = solution_to_motion("RU", result, motion_temp);
                if (new_time < 0 || motion_temp[0] == '\0') {
                    continue;
                }
                mechanical_score_t new_score = analyze_mechanical_sequence(motion_temp, new_time, ret);
                log_mechanical_candidate("SearchNext", try_count, &new_score);
                length = ret;
                // 如果找到的新步骤，总耗时更短(魔方还原公式length短的解法，total_time不一定更短)
                if (mechanical_score_is_better(&new_score, &best_score)) {
                    total_time = new_time;
                    best_score = new_score;
                    strncpy(motion_sequence, motion_temp, motion_sequence_len - 1);
                    motion_sequence[motion_sequence_len - 1] = '\0';
                    shortest_try_count = try_count;
                    ESP_LOGI(TAG,
                             "[candidate] selected try=%d score=%d time=%d len=%d",
                             shortest_try_count, best_score.score,
                             best_score.total_time, best_score.formula_len);
                }
            }
        }
    }else{
        motion_sequence[0] = '\0';
        ESP_LOGE(TAG, "不可解的魔方");
    }

    free(search);
    free(motion_temp);

    float solve_time = (esp_timer_get_time() - time_start) / 1000.0f;
    ESP_LOGI(TAG,
             "[best] try=%d len=%d time=%d score=%d flip=%d adjust=%d back=%d twist=%d sf=%d dsf=%d clamp=%d",
             shortest_try_count, best_score.formula_len, best_score.total_time,
             best_score.score, best_score.flip_count, best_score.flip_adjust_count,
             best_score.arm_back_count, best_score.twist_count, best_score.sf_count,
             best_score.dsf_count, best_score.clamp_transition_count);
    ESP_LOGI(TAG, "机械步骤: %s (try_count=%d, total_time=%dms)", motion_sequence, shortest_try_count ,total_time);
    ESP_LOGI(TAG, "计算求解方式耗时%.2fms", solve_time);
    // return length;
    return total_time;
}

// 魔方解算测试程序
static const char *cube_solver_mode_name(cube_solver_mode_t mode)
{
    return mode == CUBE_SOLVER_MIN2PHASE ? "MIN2PHASE" : "CFOP";
}

static bool cube_facelets_are_solved(const char facelets[55])
{
    if (facelets == NULL) {
        return false;
    }
    for (int face = 0; face < 6; face++) {
        int offset = face * 9;
        char center = facelets[offset + 4];
        if (center == '\0') {
            return false;
        }
        for (int i = 0; i < 9; i++) {
            if (facelets[offset + i] != center) {
                return false;
            }
        }
    }
    return true;
}

static void clear_solve_execution_plan(void)
{
    memset(&g_solve_execution_plan, 0, sizeof(g_solve_execution_plan));
}

static bool add_formula_to_solve_execution_plan(const char *stage_name,
                                                 const char *formula,
                                                 char current_state[3])
{
    solve_execution_plan_t *plan = &g_solve_execution_plan;
    if (plan->stage_count >= SOLVE_EXECUTION_MAX_STAGES) {
        ESP_LOGE(TAG, "[solve] too many execution stages");
        return false;
    }

    int stage = plan->stage_count;
    snprintf(plan->stage_name[stage], sizeof(plan->stage_name[stage]), "%s", stage_name);
    if (formula == NULL || formula[0] == '\0') {
        ESP_LOGI(TAG, "[solve] %s has no moves", stage_name);
        plan->stage_count++;
        return true;
    }

    char initial_state[3] = {current_state[0], current_state[1], '\0'};
    char next_state[3] = {0};
    int time_ms = solution_to_motion_with_final_state(
        initial_state, formula, plan->stage_motion[stage], next_state);
    if (time_ms < 0 || plan->stage_motion[stage][0] == '\0') {
        ESP_LOGE(TAG, "[solve] %s formula-to-motion conversion failed", stage_name);
        return false;
    }

    plan->stage_time_ms[stage] = time_ms;
    plan->total_motion_time_ms += time_ms;
    current_state[0] = next_state[0];
    current_state[1] = next_state[1];
    current_state[2] = '\0';
    plan->stage_count++;

    ESP_LOGI(TAG, "[solve] plan %s initial=%s final=%s motion_time=%dms",
             stage_name, initial_state, next_state, time_ms);
    return true;
}

static int build_solve_execution_plan(const char facelets[55],
                                      const char white_green_pos[3],
                                      cube_solver_mode_t solver_mode)
{
    clear_solve_execution_plan();
    bool solved_input = cube_facelets_are_solved(facelets);
    solve_execution_plan_t *plan = &g_solve_execution_plan;
    if (solved_input && solver_mode == CUBE_SOLVER_MIN2PHASE) {
        int time_ms = run_scramble(plan->stage_motion[0], cfg.scramble_sequence,
                                   white_green_pos);
        if (time_ms < 0 || plan->stage_motion[0][0] == '\0') {
            ESP_LOGE(TAG, "[solve] scramble formula-to-motion conversion failed");
            clear_solve_execution_plan();
            return -1;
        }
        snprintf(plan->solver_name, sizeof(plan->solver_name), "SCRAMBLE");
        snprintf(plan->stage_name[0], sizeof(plan->stage_name[0]), "Scramble");
        plan->stage_time_ms[0] = time_ms;
        plan->total_motion_time_ms = time_ms;
        plan->stage_count = 1;
        plan->active = true;
        ESP_LOGI(TAG, "[solve] plan ready solver=%s stages=1 estimated=%dms",
                 plan->solver_name, plan->total_motion_time_ms);
        return 0;
    }

    char current_state[3] = "RU";
    snprintf(plan->solver_name, sizeof(plan->solver_name), "%s",
             cube_solver_mode_name(solver_mode));

    if (solver_mode == CUBE_SOLVER_CFOP) {
        if (!run_cfop_camera_test_from_facelets(facelets, white_green_pos) ||
            !g_cfop_camera_result.cfop_solved) {
            ESP_LOGE(TAG, "[solve] CFOP solver did not produce a complete solution");
            clear_solve_execution_plan();
            return -1;
        }

        if (!add_formula_to_solve_execution_plan("Cross", g_cfop_camera_result.cross_robot,
                                                 current_state) ||
            !add_formula_to_solve_execution_plan("F2L", g_cfop_camera_result.f2l_robot,
                                                 current_state) ||
            !add_formula_to_solve_execution_plan("OLL", g_cfop_camera_result.oll_robot,
                                                 current_state) ||
            !add_formula_to_solve_execution_plan("PLL", g_cfop_camera_result.pll_robot,
                                                 current_state)) {
            clear_solve_execution_plan();
            return -1;
        }

        for (int i = 0; i + 1 < plan->stage_count; i++) {
            if (plan->stage_motion[i][0] != '\0') {
                plan->pause_after_ms[i] = SOLVE_STAGE_PAUSE_MS;
                plan->total_motion_time_ms += SOLVE_STAGE_PAUSE_MS;
            }
        }
    } else {
        int time_ms = run_solve(facelets, plan->stage_motion[0],
                                sizeof(plan->stage_motion[0]));
        if (time_ms < 0 || plan->stage_motion[0][0] == '\0') {
            ESP_LOGE(TAG, "[solve] MIN2PHASE formula-to-motion conversion failed");
            clear_solve_execution_plan();
            return -1;
        }
        snprintf(plan->stage_name[0], sizeof(plan->stage_name[0]), "Solve");
        plan->stage_time_ms[0] = time_ms;
        plan->total_motion_time_ms = time_ms;
        plan->stage_count = 1;
    }

    if (plan->stage_count == 0) {
        ESP_LOGI(TAG, "[solve] solver returned an empty formula; no motions will run");
        return 1;
    }

    if (solved_input) {
        ESP_LOGI(TAG, "[solve] cube is already completed; CFOP stages contain no motions");
        return 1;
    }

    plan->active = true;
    ESP_LOGI(TAG, "[solve] plan ready solver=%s stages=%d estimated=%dms",
             plan->solver_name, plan->stage_count, plan->total_motion_time_ms);
    return 0;
}

static int run_solve_test(const char *testcase)
{
    FILE *f = fopen(testcase, "r");
    char line_buffer[80];
    int test_case_count = 0;
    if(f != NULL){
        int min = INT_MAX, max=0, avg=0;
        for(int i=0;;i++){ 
            char *line = fgets(line_buffer,79,f);
            if(line == 0){
                break;
            }
            if(strlen(line_buffer) < 54){
                continue;
            }
            line_buffer[54] = '\0';
            ESP_LOGI(TAG, "测试用例%d: %s",i, line_buffer);
            test_case_count++;
            // 测试魔方求解
            int len = run_solve(line_buffer, g_motion_sequence, sizeof(g_motion_sequence));

            if(len > max){
                max = len;
            }
            if(len < min){
                min = len;
            }
            avg += len;
            // 短暂释放CPU，可调度其他低优先级任务
            vTaskDelay(1);
        }
        fclose(f);
        ESP_LOGI(TAG, "min=%d, max=%d, avg=%.2f, test_case_count=%d\n",
                 min, max, avg / (float)test_case_count, test_case_count);
    }else{
        ESP_LOGE(TAG, "can not open %s\n",testcase);
    }
    return 0;
}

// 辅助函数：获取面的三维向量表示
static void get_face_vector(char face, int *vec) {
    switch(face) {
        case 'U': vec[0] = 0;  vec[1] = 1;  vec[2] = 0;  break;  // 上
        case 'D': vec[0] = 0;  vec[1] = -1; vec[2] = 0;  break;  // 下
        case 'F': vec[0] = 0;  vec[1] = 0;  vec[2] = 1;  break;  // 前
        case 'B': vec[0] = 0;  vec[1] = 0;  vec[2] = -1; break;  // 后
        case 'L': vec[0] = -1; vec[1] = 0;  vec[2] = 0;  break;  // 左
        case 'R': vec[0] = 1;  vec[1] = 0;  vec[2] = 0;  break;  // 右
        default:  vec[0] = 0;  vec[1] = 0;  vec[2] = 0;  break;  // 无效
    }
}

// 辅助函数：计算两个向量的叉积
static void cross_product(int *a, int *b, int *result) {
    result[0] = a[1] * b[2] - a[2] * b[1];
    result[1] = a[2] * b[0] - a[0] * b[2];
    result[2] = a[0] * b[1] - a[1] * b[0];
}

// 辅助函数：将向量转换为面对应的字符
static char vector_to_face(int *vec) {
    if (vec[0] == 1  && vec[1] == 0  && vec[2] == 0)  return 'R';
    if (vec[0] == -1 && vec[1] == 0  && vec[2] == 0)  return 'L';
    if (vec[0] == 0  && vec[1] == 1  && vec[2] == 0)  return 'U';
    if (vec[0] == 0  && vec[1] == -1 && vec[2] == 0)  return 'D';
    if (vec[0] == 0  && vec[1] == 0  && vec[2] == 1)  return 'F';
    if (vec[0] == 0  && vec[1] == 0  && vec[2] == -1) return 'B';
    return '?';  // 无效向量
}

// 辅助函数：替换解决方案中的面标签
static void transform_solution(const char *src, char *dest, const char *face_map) {
    int i = 0, j = 0;
    while (src[i] != '\0') {
        if (strchr("URFDLB", src[i])) {
            char c = src[i];
            dest[j++] = face_map[c - 'A'];  // 替换面标签
            i++;
        } else {
            dest[j++] = src[i++];  // 直接复制非面字符
        }
    }
    dest[j] = '\0';  // 结束字符串
}

static int run_scramble(char *sequence, const char *fixed_scramble,
                        const char white_green_pos[3]) {
    // 白中心块：white_green_pos[0]
    // 绿中心块：white_green_pos[1]
    int64_t time_start = esp_timer_get_time();
    sequence[0] = '\0';
    int total_time = 0;

    // 1. 初始化面映射表 - 修改为26个元素
    char face_map[26] = {0}; 
    const char* faces = "URFDLB";
    for (const char *p = faces; *p; p++) {
        face_map[*p - 'A'] = *p;
    }

    // 2. 仅当输入有效时计算新映射
    char U0 = white_green_pos[0];
    char F0 = white_green_pos[1];
    if (strchr(faces, U0) && strchr(faces, F0) && U0 != F0) {
        int U0_vec[3], F0_vec[3];
        get_face_vector(U0, U0_vec);
        get_face_vector(F0, F0_vec);
        
        // 计算右面向量 (U0 × F0)
        int x_vec[3];
        cross_product(U0_vec, F0_vec, x_vec);
        
        // 检查叉积有效性（非零向量）
        if (x_vec[0] != 0 || x_vec[1] != 0 || x_vec[2] != 0) {
            char R0 = vector_to_face(x_vec);
            if (R0 != '?') {
                // 计算其他面的映射
                face_map['U' - 'A'] = U0;
                face_map['F' - 'A'] = F0;
                face_map['R' - 'A'] = R0;
                
                int neg_U0_vec[3] = { -U0_vec[0], -U0_vec[1], -U0_vec[2] };
                face_map['D' - 'A'] = vector_to_face(neg_U0_vec);
                
                int neg_F0_vec[3] = { -F0_vec[0], -F0_vec[1], -F0_vec[2] };
                face_map['B' - 'A'] = vector_to_face(neg_F0_vec);
                
                int R0_vec[3];
                get_face_vector(R0, R0_vec);
                int neg_R0_vec[3] = { -R0_vec[0], -R0_vec[1], -R0_vec[2] };
                face_map['L' - 'A'] = vector_to_face(neg_R0_vec);
            }
        }
    }

    // 3. 处理随机或固定打乱
    if (strstr(fixed_scramble, "RANDOM")) {
        // 产生随机打乱的魔方
        char random_cube[55];
        scramble(random_cube);
        ESP_LOGI(TAG, "随机魔方: %s", random_cube);
        // 计算打乱公式
        char solution[SCRAMBLE_SEQUENCE_LEN] = {0};
        Search *search = calloc_psram_preferred(1, sizeof(Search));
        if (search == NULL) {
            ESP_LOGE(TAG, "random scramble solver allocation failed");
            return -1;
        }
        int length = SearchSolution(search, solution, random_cube, 22, 10000, 20);
        free(search);
        // 计算打乱机械步骤
        if (length >= 0) {
            char solution_rev[SCRAMBLE_SEQUENCE_LEN] = {0};
            reverse_solution(solution, solution_rev);
            ESP_LOGI(TAG, "随机打乱公式: %s", solution_rev);
            
            // 转换解决方案
            char transformed_solution[SCRAMBLE_SEQUENCE_LEN] = {0};
            transform_solution(solution_rev, transformed_solution, face_map);
            total_time = solution_to_motion("RU", transformed_solution, sequence);
        }
    } else {
        ESP_LOGI(TAG, "固定打乱公式: %s", fixed_scramble);
        
        // 转换固定打乱公式
        char transformed_scramble[SCRAMBLE_SEQUENCE_LEN] = {0};
        transform_solution(fixed_scramble, transformed_scramble, face_map);
        total_time = solution_to_motion("RU", transformed_scramble, sequence);
    }

    // 4. 性能日志
    int64_t time_end = esp_timer_get_time();
    float solve_time = (time_end - time_start) / 1000.0f;
    ESP_LOGI(TAG, "机械步骤: %s (%dms)", sequence, total_time);
    ESP_LOGI(TAG, "计算求解方式耗时%.2fms", solve_time);
    return total_time;
}

// 上位机指令接收函数
// 使用格式: #<动作序列>(<时间>)
static int receive_host_command(char *buf, int *sequence_time, int buf_size)
{
    uint8_t read_buffer[256];             // 批量读取缓冲区
    bool found_start = false;             // 是否找到起始符'#'
    int output_index = 0;                 // 输出缓冲区索引
    const int64_t RECV_TIMEOUT = 5000000; // 5秒超时
    int64_t recv_start = esp_timer_get_time();
    
    // 循环读取上位机数据
    while (true) {
        // 检查超时
        if (esp_timer_get_time() - recv_start > RECV_TIMEOUT) {
            ESP_LOGE(TAG, "上位机响应超时");
            return -1;
        }
        
        // 批量读取数据（非阻塞）
        int bytes_read = 0;
        if (g_usb_pending_after_host_switch_len > 0) {
            bytes_read = g_usb_pending_after_host_switch_len;
            memcpy(read_buffer, g_usb_pending_after_host_switch, bytes_read);
            g_usb_pending_after_host_switch_len = 0;
        } else {
            bytes_read = usb_serial_jtag_read_bytes(read_buffer, sizeof(read_buffer), 0);
        }
        if (bytes_read > 0) {
            // 处理本次读取的数据块
            for (int i = 0; i < bytes_read; i++) {
                uint8_t ch = read_buffer[i];
                
                // 忽略所有起始符前的数据
                if (ch == '#') {
                    found_start = true;
                    output_index = 0; // 重置输出缓冲区
                    continue;
                }
                if(found_start){
                    // 处理起始符后的数据
                    if (ch == ')') {
                        // 找到完整指令，立即终止字符串并返回
                        buf[output_index] = '\0';
                        
                        // 查找时间参数
                        char *time_start = strrchr(buf, '(');
                        if (!time_start) {
                            ESP_LOGE(TAG, "无效的时间参数位置");
                            return -1;
                        }

                        *sequence_time = atoi(time_start + 1);
                        *time_start = '\0'; // 分离动作序列
                        
                        ESP_LOGI(TAG, "收到上位机指令: %s (%dms)", buf, *sequence_time);
                        return 0; // 找到完整指令，立即返回
                    }
                    else if (output_index < buf_size - 1) {
                        // 安全存储有效字符
                        buf[output_index++] = ch;
                    }
                    else {
                        // 缓冲区已满但未找到结束符
                        ESP_LOGE(TAG, "指令过长超出缓冲区限制");
                        return -1;
                    }
                }
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
}

static void poll_usb_gripper_shell(bool *run_solve_local, int *run_solve_local_char_cnt)
{
    static char line_buffer[128] = {0};
    static int line_len = 0;
    uint8_t read_buffer[64];
    int bytes_read = usb_serial_jtag_read_bytes(read_buffer, sizeof(read_buffer), 0);
    for (int i = 0; i < bytes_read; i++) {
        char ch = (char)read_buffer[i];
        if (*run_solve_local && ch == '#') {
            if (++(*run_solve_local_char_cnt) == 3) {
                ESP_LOGI(TAG, "enter host run_solve mode");
                *run_solve_local = false;
                g_usb_pending_after_host_switch_len = bytes_read - i - 1;
                if (g_usb_pending_after_host_switch_len > 0) {
                    memcpy(g_usb_pending_after_host_switch, &read_buffer[i + 1], g_usb_pending_after_host_switch_len);
                }
                line_len = 0;
                continue;
            }
        } else if (*run_solve_local) {
            *run_solve_local_char_cnt = 0;
        }

        if (!(*run_solve_local)) {
            continue;
        }

        if (ch == '\r' || ch == '\n') {
            if (line_len > 0) {
                line_buffer[line_len] = '\0';
                handle_gripper_shell_line(line_buffer);
                line_len = 0;
            }
            continue;
        }
        if (line_len < (int)sizeof(line_buffer) - 1) {
            line_buffer[line_len++] = ch;
        } else {
            ESP_LOGW(TAG, "gripper shell line too long, dropped");
            line_len = 0;
        }
    }
}

static void camera_task(void *arg) 
{
    int ae_level = cfg.camera_ae_level;
    camera_stat_t state = STATE_INIT;
    int frame_counter = 0;
    uint8_t color_data_background[18][3] = {0}; // HSV背景颜色，用于检测魔方是否存在
    uint8_t color_data_prev[18][3] = {0};       // HSV上一帧颜色 
    uint8_t color_data_current[18][3] = {0};    // HSV当前帧颜色 
    uint8_t *grey_img = NULL; 
    uint8_t *rgb565_out_buf = NULL;
    int64_t time_start = 0;
    bool run_solve_local = true; 
    int run_solve_local_char_cnt = 0;
    const int64_t TIME_OUT = 5000000;// 5s
    for(int i=0; i<54; i++){
        g_cube_str[i] = '?';
    }
    g_cube_str[54] = '\0';

    if(cfg.performance_test){
        run_solve_test("/spiffs/testcase.txt");
    }
    // 初始化摄像头
    ESP_LOGI(TAG, "INIT_CAMERA");
    if(ESP_OK != init_camera(true, ae_level)) {
        atomic_store(&g_camera_state, STATE_INIT);
        ESP_LOGE(TAG, "Camera task stopped because camera initialization failed");
        vTaskDelete(NULL);
    } 

    usb_serial_jtag_driver_config_t config = {
        .rx_buffer_size = 512,
        .tx_buffer_size = 128
    };
    usb_serial_jtag_driver_install(&config);
    // 主循环
    while(true){    
        poll_usb_gripper_shell(&run_solve_local, &run_solve_local_char_cnt);
        if (atomic_exchange(&g_capture_reset, false)) {
            ESP_LOGW(TAG, "reset cube capture state");
            memset(g_color_data, 0, sizeof(g_color_data));
            memset(color_data_prev, 0, sizeof(color_data_prev));
            memset(color_data_current, 0, sizeof(color_data_current));
            for (int i = 0; i < 54; i++) {
                g_cube_str[i] = '?';
            }
            g_cube_str[54] = '\0';
            g_motion_sequence[0] = '\0';
            frame_counter = 0;
            time_start = 0;
            atomic_store(&g_restore, false);
            atomic_store(&g_motor_error, false);
            atomic_store(&g_flip_completed, true);
            atomic_store(&g_time_cost_us, 0);
            state = STATE_DETECTING;
            atomic_store(&g_system_reset_requested, false);
        }
        if(ae_level != cfg.camera_ae_level) {
            ae_level = cfg.camera_ae_level;
            ESP_LOGI(TAG, "change camera AE level to %d", ae_level);
            init_camera(false, ae_level);
        }
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGE(TAG, "esp_camera_fb_get failed");
            continue;
        }
        
        // 检查队列是否已满，如果没有满，复制一份放入队列，用于web实时预览
        if (uxQueueSpacesAvailable(jpeg_queue) != 0) {
            jpeg_buf jpg_buf = {
                .len = fb->len,
                .buf = heap_caps_malloc(fb->len,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT),
            };
            if (jpg_buf.buf != NULL) {
                memcpy(jpg_buf.buf, fb->buf, fb->len);
                if (xQueueSend(jpeg_queue, &jpg_buf, 0) != pdPASS) {
                    free(jpg_buf.buf);
                }
            }
        }
        // 如果没有开启电机控制，不进行图像处理
        if(cfg.auto_cube_detect == CUBE_DETECT_AUTO && !atomic_load(&g_auto_start_ready)){
            esp_camera_fb_return(fb);
            continue;
        }
        // AUTO_CUBE_DETECT=2 waits with gp open, so camera must still process frames before gc.
        if(atomic_load(&g_motor_enable) != true && cfg.auto_cube_detect != CUBE_DETECT_AUTO){
            esp_camera_fb_return(fb);
            continue;
        }
        // 解压JPEG
        int width = fb->width;
        int height = fb->height;
        jpeg_error_t ret = jpeg_decode_one_frame(fb, &rgb565_out_buf);

        // 释放摄像头驱动的帧缓冲区
        esp_camera_fb_return(fb);
        if(ret != JPEG_ERR_OK){
            ESP_LOGE(TAG, "jpeg_decode_one_frame failed, error code = %d", ret);
            continue;
        }
        if(state == STATE_INIT){
            // 舍弃前10帧，让摄像头稳定
            if (++frame_counter >= cfg.background_discard_frames){
                state = STATE_BACKGROUND;
                frame_counter = 0;
                ESP_LOGI(TAG, "进入背景色采集状态");
            }
        }else if(state == STATE_BACKGROUND){
            // 记录背景颜色
            get_color(rgb565_out_buf, width, height, color_data_background);
            update_g_color_data(FACE_1, color_data_background);
            ESP_LOGI(TAG, "已采集背景色");
            state = STATE_DETECTING;
        }else if(state == STATE_DETECTING){
            if(check_restore_key_press()){
                ESP_LOGI(TAG, "manual/web trigger cube capture");
                atomic_store(&g_motor_error, false);
                atomic_store(&g_flip_completed, false);
                get_color(rgb565_out_buf, width, height, color_data_current);
                update_g_color_data(FACE_1, color_data_current);
                memcpy(color_data_prev, color_data_current, sizeof(color_data_current));
                frame_counter = 1;
                state = STATE_CAPTURE_FACE_1;
                time_start = esp_timer_get_time();
            }else if(cfg.auto_cube_detect != CUBE_DETECT_MANUAL){
                // 解除堵转报错
                if(atomic_load(&g_motor_error) == true){
                    atomic_store(&g_motor_error, false);
                    enqueue_motion_cmd(CMD_GO_HOME);
                    continue;
                }
                // 检测魔方放置
                get_color(rgb565_out_buf, width, height, color_data_current);
                update_g_color_data(FACE_1, color_data_current);
                // 计算变化量
                int changed_blocks = 0;
                for(int i=0; i<18; i++){
                    uint8_t diff = hs_distanse(color_data_current[i][0], color_data_current[i][1], 
                                            color_data_background[i][0], color_data_background[i][1]);
                    if (diff > cfg.sat_hue_threshold){
                        changed_blocks += 1;
                    }
                }
                if (changed_blocks >= cfg.change_threshold){
                    // 记录初始灰度图
                    int total_pixels = width * height;
                    if(grey_img == NULL){
                        grey_img = heap_caps_malloc(total_pixels, MALLOC_CAP_SPIRAM);// 75KB
                    }
                    if(grey_img == NULL){
                        ESP_LOGE(TAG, "Failed to malloc memory for grey_img");
                    }else{
                        ESP_LOGI(TAG, "差异色块数量%d, 检测到魔方放置, 等待图像稳定", changed_blocks);
                        frame_counter = 0;
                        const uint16_t *pixel_ptr = (uint16_t *)rgb565_out_buf;
                        for(int i = 0; i< total_pixels; i++){
                            grey_img[i] = rgb565_to_grey(pixel_ptr[i]);
                        }
                        time_start = esp_timer_get_time();
                        atomic_store(&g_time_cost_us, 0);
                        state = STATE_STABILIZING;
                    }
                }
            }else{
                // 手动模式，不检测魔方放置，只识别颜色
                get_color(rgb565_out_buf, width, height, color_data_current);
                update_g_color_data(FACE_1, color_data_current);
                // 手动触发
                if(check_restore_key_press()){
                    ESP_LOGI(TAG, "手动触发魔方还原");
                    // 记录当前的色块颜色，在STATE_CAPTURE_FACE_1再采集一次，确保采集结果不受图像模糊的影响
                    memcpy(color_data_prev, color_data_current, sizeof(color_data_current));
                    frame_counter = 1;
                    state = STATE_CAPTURE_FACE_1;
                    // 以开始魔方颜色采集为节点，开始计算耗时
                    time_start = esp_timer_get_time();
                }
            }
        }else if(state == STATE_STABILIZING){
            // 这两条仅用于web预览功能，不影响整体流程
            get_color(rgb565_out_buf, width, height, color_data_current);
            update_g_color_data(FACE_1, color_data_current);

            int change_pixels = 0;
            int thresh_diff = cfg.thresh_diff;
            const uint16_t *pixel_ptr = (uint16_t *)rgb565_out_buf;
            int total_pixels = width * height;
            // 对比灰度图差异，同时将当前的图像转换为灰度图，供下一次对比
            // 为了性能，此处不提取色块颜色
            for(int i = 0; i< total_pixels; i++){
                uint8_t grey = rgb565_to_grey(pixel_ptr[i]);
                if(abs(grey - grey_img[i]) > thresh_diff){
                    change_pixels++;
                }
                grey_img[i] = grey;
            }
            float change_percent = (float)change_pixels / (float)total_pixels * 100.0f;
            if(change_percent < cfg.stabilization_percent){
                frame_counter++;
            }else{
                frame_counter=0;
            }
            if(frame_counter >= cfg.stabilization_frames){
                ESP_LOGI(TAG, "图像已经稳定%d帧，目前变化像素比例%.5f%%，开始魔方颜色识别", frame_counter, change_percent);
                // 记录当前的色块颜色，在STATE_CAPTURE_FACE_1再采集一次，确保采集结果不受图像模糊的影响
                memcpy(color_data_prev, color_data_current, sizeof(color_data_current));
                update_g_color_data(FACE_1, color_data_prev);
                frame_counter = 1;
                state = STATE_CAPTURE_FACE_1;
                // 以开始魔方颜色采集为节点，开始计算耗时
                time_start = esp_timer_get_time();
            }
            if(esp_timer_get_time() - time_start > TIME_OUT){
                ESP_LOGI(TAG, "图像已经稳定%d帧，目前变化像素比例%.5f%%，等待超时，重新检测魔方放置", frame_counter, change_percent);
                frame_counter = 0;
                state = STATE_DETECTING;
            }
        }else if(state == STATE_CAPTURE_FACE_1){
            get_color(rgb565_out_buf, width, height, color_data_current);
            update_g_color_data(FACE_1, color_data_current);
            int equal_count = 0;
            for(int i=0; i<18; i++){
                if(hs_equal(color_data_current[i][0], color_data_current[i][1], color_data_prev[i][0], color_data_prev[i][1], cfg.hs_equal_level)){
                    equal_count++;
                }
            }
            frame_counter++;
            if(equal_count == 18 && frame_counter >= CAMERA_CAPTURE_STABLE_FRAMES){
                log_capture_group_mapping(FACE_1, color_data_current);
                ESP_LOGI(TAG, "时间点%.3fs, 完成第1组颜色信息的采集，共对比图像%d帧", 1e-6f * (esp_timer_get_time() - time_start), frame_counter);
                frame_counter = 0;
                // 发送魔方翻转指令
                atomic_store(&g_flip_completed, false);
                enqueue_motion_cmd(CMD_FLIP_TO_FACE_2);
                state = STATE_FLIP_TO_FACE_2;
            }else{
                ESP_LOGI(TAG, "equal_count = %d", equal_count);
                memcpy(color_data_prev, color_data_current, sizeof(color_data_current));
                if (equal_count != 18) {
                    frame_counter = 0;
                }
            }
            atomic_store(&g_time_cost_us, (int)(esp_timer_get_time() - time_start));
        }else if(state == STATE_FLIP_TO_FACE_2){
            get_color(rgb565_out_buf, width, height, color_data_current);
            update_g_color_data(FACE_2, color_data_current);
            if(atomic_load(&g_motor_error) == true){
                ESP_LOGE(TAG, "abort cube capture: camera flip to face 2 failed");
                atomic_store(&g_flip_completed, false);
                atomic_store(&g_restore, false);
                if (atomic_load(&g_tutorial_check_requested)) {
                    tutorial_record_stage_check_error(
                        "识别翻面失败，请检查机械状态后重新检查本阶段。");
                    enqueue_motion_cmd(CMD_TUTORIAL_CHECK_COMPLETE);
                } else if (atomic_load(&g_tutorial_recovery_requested)) {
                    tutorial_finish_full_recovery(
                        false, "tutorial_recovery_camera_flip_failed");
                    atomic_store(&g_flip_completed, true);
                    enqueue_motion_cmd(CMD_RELEASE_CUBE);
                }
                frame_counter = 0;
                state = STATE_DETECTING;
                atomic_store(&g_time_cost_us, (int)(esp_timer_get_time() - time_start));
                continue;
            }
            if(atomic_load(&g_flip_completed) == true){
                 memcpy(color_data_prev, color_data_current, sizeof(color_data_current));
                 frame_counter = 0;
                 state = STATE_CAPTURE_FACE_2;
            }
            atomic_store(&g_time_cost_us, (int)(esp_timer_get_time() - time_start));
        }else if(state == STATE_CAPTURE_FACE_2){
            get_color(rgb565_out_buf, width, height, color_data_current);
            update_g_color_data(FACE_2, color_data_current);
            int equal_count = 0;
            for(int i=0; i<18; i++){
                if(hs_equal(color_data_current[i][0], color_data_current[i][1], color_data_prev[i][0], color_data_prev[i][1], cfg.hs_equal_level)){
                    equal_count++;
                }
            }
            frame_counter++;
            if(equal_count == 18 && frame_counter >= CAMERA_CAPTURE_STABLE_FRAMES){
                log_capture_group_mapping(FACE_2, color_data_current);
                ESP_LOGI(TAG, "时间点%.3fs, 完成第2组颜色信息的采集，共对比图像%d帧", 1e-6f * (esp_timer_get_time() - time_start), frame_counter);
                frame_counter = 0;
                // 发送魔方翻转指令
                atomic_store(&g_flip_completed, false);
                enqueue_motion_cmd(CMD_FLIP_TO_FACE_3);
                state = STATE_FLIP_TO_FACE_3;
            }else{
                ESP_LOGI(TAG, "equal_count = %d", equal_count);
                memcpy(color_data_prev, color_data_current, sizeof(color_data_current));
                if (equal_count != 18) {
                    frame_counter = 0;
                }
            }
            atomic_store(&g_time_cost_us, (int)(esp_timer_get_time() - time_start));
        }else if(state == STATE_FLIP_TO_FACE_3){
            get_color(rgb565_out_buf, width, height, color_data_current);
            update_g_color_data(FACE_3, color_data_current);
            if(atomic_load(&g_motor_error) == true){
                ESP_LOGE(TAG, "abort cube capture: camera flip to face 3 failed");
                atomic_store(&g_flip_completed, false);
                atomic_store(&g_restore, false);
                if (atomic_load(&g_tutorial_check_requested)) {
                    tutorial_record_stage_check_error(
                        "识别翻面失败，请检查机械状态后重新检查本阶段。");
                    enqueue_motion_cmd(CMD_TUTORIAL_CHECK_COMPLETE);
                } else if (atomic_load(&g_tutorial_recovery_requested)) {
                    tutorial_finish_full_recovery(
                        false, "tutorial_recovery_camera_flip_failed");
                    atomic_store(&g_flip_completed, true);
                    enqueue_motion_cmd(CMD_RELEASE_CUBE);
                }
                frame_counter = 0;
                state = STATE_DETECTING;
                atomic_store(&g_time_cost_us, (int)(esp_timer_get_time() - time_start));
                continue;
            }
            if(atomic_load(&g_flip_completed) == true){
                 memcpy(color_data_prev, color_data_current, sizeof(color_data_current));
                 frame_counter = 0;
                 state = STATE_CAPTURE_FACE_3;
            }
            atomic_store(&g_time_cost_us, (int)(esp_timer_get_time() - time_start));
        }else if(state == STATE_CAPTURE_FACE_3){
            get_color(rgb565_out_buf, width, height, color_data_current);
            update_g_color_data(FACE_3, color_data_current);
            int equal_count = 0;
            for(int i=0; i<18; i++){
                if(hs_equal(color_data_current[i][0], color_data_current[i][1], color_data_prev[i][0], color_data_prev[i][1], cfg.hs_equal_level)){
                    equal_count++;
                }
            }
            frame_counter++;
            if(equal_count == 18 && frame_counter >= CAMERA_CAPTURE_STABLE_FRAMES){
                log_capture_group_mapping(FACE_3, color_data_current);
                ESP_LOGI(TAG, "时间点%.3fs, 完成第3组颜色信息的采集，共对比图像%d帧", 1e-6f * (esp_timer_get_time() - time_start), frame_counter);
                frame_counter = 0;
                char white_green_pos[3];
                if(color_detect(g_color_data, g_cube_str, white_green_pos) == 0){
                    ESP_LOGI(TAG, "魔方图像识别结果：%s 白中心块：%c 绿中心块：%c", g_cube_str, white_green_pos[0], white_green_pos[1]);
                    memcpy(g_white_green_pos, white_green_pos, sizeof(g_white_green_pos));
                    g_motion_sequence[0] = '\0';
                    g_estimate_time.motion_sequence = 0;
                    atomic_store(&g_flip_completed, false);
                    bool tutorial_check_requested =
                        atomic_load(&g_tutorial_check_requested);
                    if (tutorial_check_requested) {
                        ESP_LOGI(TAG,
                                 "[solve] route=web_cfop_stage_check solver=none");
                        if (atomic_load(&g_system_reset_requested)) {
                            ESP_LOGW(TAG,
                                     "[reset] discard tutorial check generated before reset");
                            atomic_store(&g_tutorial_check_requested, false);
                        } else {
                            (void)tutorial_record_stage_check(
                                g_cube_str, white_green_pos);
                            enqueue_motion_cmd(CMD_TUTORIAL_CHECK_COMPLETE);
                        }
                    } else {
                        bool tutorial_requested = atomic_load(&g_tutorial_requested);
                        bool tutorial_recovery =
                            atomic_load(&g_tutorial_recovery_requested);
                        cube_solver_mode_t solver_mode = tutorial_requested
                            ? CUBE_SOLVER_CFOP
                            : CUBE_SOLVER_MIN2PHASE;
                        ESP_LOGI(TAG, "[solve] route=%s solver=%s",
                                 tutorial_requested ? "web_cfop_tutorial" :
                                 tutorial_recovery ? "tutorial_full_recovery" :
                                                     "default_restore",
                                 cube_solver_mode_name(solver_mode));
                        int plan_ret = -1;
                        if (!atomic_load(&g_system_reset_requested)) {
                            plan_ret = build_solve_execution_plan(g_cube_str, white_green_pos,
                                                                  solver_mode);
                        }
                        if (atomic_load(&g_system_reset_requested)) {
                            ESP_LOGW(TAG, "[reset] discard solve result generated before reset");
                            clear_solve_execution_plan();
                        } else if (tutorial_requested) {
                            if (plan_ret < 0) {
                                tutorial_set_error("cfop_plan_failed", -1);
                                enqueue_motion_cmd(CMD_GRIPPER_SAFE_PREPARE);
                            } else if (!tutorial_prepare_plan(g_cube_str, white_green_pos)) {
                                tutorial_set_error("cfop_plan_verification_failed", -1);
                                clear_solve_execution_plan();
                                enqueue_motion_cmd(CMD_GRIPPER_SAFE_PREPARE);
                            } else {
                                g_estimate_time.motion_sequence =
                                    g_solve_execution_plan.total_motion_time_ms;
                                enqueue_motion_cmd(CMD_TUTORIAL_PLAN_READY);
                            }
                        } else if (plan_ret < 0) {
                            ESP_LOGE(TAG, "[solve] no execution plan; release cube");
                            if (tutorial_recovery) {
                                tutorial_finish_full_recovery(
                                    false, "tutorial_recovery_plan_failed");
                                atomic_store(&g_flip_completed, true);
                            }
                            enqueue_motion_cmd(CMD_RELEASE_CUBE);
                        } else if (plan_ret > 0) {
                            ESP_LOGI(TAG, "[solve] no execution needed");
                            if (tutorial_recovery) {
                                enqueue_motion_cmd(CMD_GRIPPER_SAFE_PREPARE);
                            } else {
                                enqueue_motion_cmd(CMD_RELEASE_CUBE);
                            }
                        } else if (cfg.auto_cube_detect == CUBE_DETECT_ONLY_CAPTURE_FACE &&
                                   !tutorial_recovery) {
                            ESP_LOGI(TAG, "[solve] capture-only mode; discard execution plan");
                            clear_solve_execution_plan();
                            enqueue_motion_cmd(CMD_RELEASE_CUBE);
                        } else {
                            g_estimate_time.motion_sequence = g_solve_execution_plan.total_motion_time_ms;
                            enqueue_motion_cmd(CMD_MOTIONS);
                        }
                    }
#if 0
                    if(strcmp(g_cube_str, SOLVED_CUBE) == 0){
                        // 计算打乱方式
                        g_estimate_time.motion_sequence = run_scramble(g_motion_sequence, cfg.scramble_sequence, white_green_pos);
                    }else{
                        if(run_solve_local) {
                            // 本地计算模式
                            g_estimate_time.motion_sequence = run_solve(g_cube_str, g_motion_sequence, sizeof(g_motion_sequence));
                        } else {
                            // 通知上位机魔方状态
                            ESP_LOGI(TAG, "run_solve = %s", g_cube_str);
                            if(receive_host_command(g_motion_sequence, &g_estimate_time.motion_sequence, sizeof(g_motion_sequence)) != 0) {
                                // 接收失败，使用空指令
                                g_motion_sequence[0] = '\0';
                                g_estimate_time.motion_sequence = 0;
                            }
                        }
                    }
                    if(g_estimate_time.motion_sequence < 0 || g_motion_sequence[0] == '\0') {
                        ESP_LOGE(TAG, "motion sequence generation failed, release cube instead of running empty motions");
                        atomic_store(&g_flip_completed, false);
                        enqueue_motion_cmd(CMD_RELEASE_CUBE);
                    }else if(cfg.auto_cube_detect != CUBE_DETECT_ONLY_CAPTURE_FACE){
                        // 发送魔方还原指令
                        atomic_store(&g_flip_completed, false);
                        enqueue_motion_cmd(CMD_MOTIONS);
                    }else{
                        atomic_store(&g_flip_completed, false);
                        enqueue_motion_cmd(CMD_RELEASE_CUBE);
                    }
#endif
                }else{
                    atomic_store(&g_flip_completed, false);
                    if (atomic_load(&g_system_reset_requested)) {
                        ESP_LOGW(TAG, "[reset] discard color detection failure after reset");
                    } else if (atomic_load(&g_tutorial_check_requested)) {
                        tutorial_record_stage_check_error(
                            "颜色识别失败，请重新放置魔方后再检查。");
                        enqueue_motion_cmd(CMD_TUTORIAL_CHECK_COMPLETE);
                    } else if (atomic_load(&g_tutorial_recovery_requested)) {
                        tutorial_finish_full_recovery(
                            false, "tutorial_recovery_color_detection_failed");
                        atomic_store(&g_flip_completed, true);
                        enqueue_motion_cmd(CMD_RELEASE_CUBE);
                    } else if (atomic_load(&g_tutorial_requested)) {
                        tutorial_set_error("color_detection_failed", -1);
                        enqueue_motion_cmd(CMD_GRIPPER_SAFE_PREPARE);
                    } else {
                        enqueue_motion_cmd(CMD_RELEASE_CUBE);
                    }
                }
                
                state = STATE_SOLVE;
            }else{
                ESP_LOGI(TAG, "equal_count = %d", equal_count);
                memcpy(color_data_prev, color_data_current, sizeof(color_data_current));
                if (equal_count != 18) {
                    frame_counter = 0;
                }
            }
            atomic_store(&g_time_cost_us, (int)(esp_timer_get_time() - time_start));
        }else if(state == STATE_SOLVE){
            if(atomic_load(&g_flip_completed) == true){
                ESP_LOGI(TAG, "时间点%.3fs, 完成还原！", 1e-6f * (esp_timer_get_time() - time_start));
                if(cfg.auto_cube_detect == CUBE_DETECT_AUTO){
                    atomic_store(&g_flip_completed, false);
                    state = STATE_DETECTING_REMOVE;
                }else if(cfg.auto_cube_detect != CUBE_DETECT_MANUAL){
                    state = STATE_DETECTING_REMOVE;
                }else{
                    // 清空已保存的魔方颜色识别结果
                    memset(g_color_data, 0, sizeof(g_color_data));
                    for(int i=0; i<54; i++){
                        g_cube_str[i] = '?';
                    }
                    g_cube_str[54] = '\0';
                    state = STATE_DETECTING;
                }
            }
            atomic_store(&g_time_cost_us, (int)(esp_timer_get_time() - time_start));
        }else if(state == STATE_DETECTING_REMOVE){
            // 检测魔方放置
            get_color(rgb565_out_buf, width, height, color_data_current);
            // update_g_color_data(FACE_1, color_data_current);
            // 计算变化量
            int changed_blocks = 0;
            for(int i=0; i<18; i++){
                uint8_t diff = hs_distanse(color_data_current[i][0], color_data_current[i][1], 
                                           color_data_background[i][0], color_data_background[i][1]);
                if (diff > cfg.sat_hue_threshold){
                    changed_blocks += 1;
                }
            }
            if (changed_blocks <= cfg.change_threshold_remove){
                ESP_LOGI(TAG, "差异色块数量%d, 检测到魔方移除", changed_blocks);
                // 清空已保存的魔方颜色识别结果
                memset(g_color_data, 0, sizeof(g_color_data));
                for(int i=0; i<54; i++){
                    g_cube_str[i] = '?';
                }
                g_cube_str[54] = '\0';
                state = STATE_DETECTING;
            }
        }
        // 更新状态信息，用于web端显示
        atomic_store(&g_camera_state, state);
        // 短暂释放CPU，可调度其他低优先级任务
        vTaskDelay(1);
    }
    // 分配grey_img，rgb565_out_buf后不再释放，一直复用同一片内存，实际不会执行以下语句
    free(grey_img); 
    free(rgb565_out_buf);
}
// -------------------------------------- main -------------------------------------- 
void app_main(void)
{
    bool config_error = false;
    cfg.sta_ssid[0] = '\0';
    cfg.sta_password[0] = '\0';
    // --------------------------- 加载储存在FLASH中的参数 ---------------------------
    mount_spiffs();
    if(load_motion_cfg(MOTION_CFG_PATH) != 0){
        config_error = true;
    }
    if(load_main_cfg(MAIN_CFG_PATH) != 0){
        config_error = true;
    }
    int cfop_self_test_ret = cfop_adapter_self_test();
    if (cfop_self_test_ret == CFOP_OK) {
        ESP_LOGI(TAG, "CFOP adapter self-test passed");
    } else {
        ESP_LOGE(TAG, "CFOP adapter self-test failed: %d", cfop_self_test_ret);
    }
    int cfop_normalization_test_ret = cfop_solver_normalization_self_test();
    if (cfop_normalization_test_ret == CFOP_SOLVER_OK) {
        ESP_LOGI(TAG, "CFOP normalization self-test passed (24 orientations)");
    } else {
        ESP_LOGE(TAG, "CFOP normalization self-test failed: %d",
                 cfop_normalization_test_ret);
    }
    // --------------------------- 初始化WIFI热点 ---------------------------
    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    // wifi_init_softap();
    wifi_init_sta_ap();

    // --------------------------- 初始化需要使用的低速外设---------------------------
    init_pwm();
    init_rs485();
    init_gpio();

    // --------------------------- 初始化WEB服务器 ---------------------------
    // 运动控制指令队列初始化，可存储4条指令
    motion_cmd_queue = xQueueCreate(8, sizeof(motion_cmd_msg_t));
    if (motion_cmd_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create motion command queue");
        return;
    }
    g_tutorial_mutex = xSemaphoreCreateMutex();
    if (g_tutorial_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create tutorial mutex");
        return;
    }
    // jpeg传输队列
    jpeg_queue = xQueueCreate(2, sizeof(jpeg_buf));
    if (jpeg_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create jpeg queue");
        return;
    }
    setup_servers();


    // 从FLASH中加载color_detect_points，并且重新计算color_detect_quads
    update_quads_info();
    update_led_brightness(cfg.led_brightness);
    init_time_table(&get_time_motions_str);
    update_camera_flip_time();
    // --------------------------- 创建任务 ---------------------------
    if(!config_error){
        // 创建绑定到核心1的高优先级任务
        xTaskCreatePinnedToCore(
            motion_task,           // 任务函数
            "motion_task",         // 任务名称
            8192,                  // 任务栈大小(字节)
            NULL,                  // 传递参数
            configMAX_PRIORITIES-3,// 优先级（最高-3）
            NULL,                  // 任务句柄(可选)
            1                      // 核心编号(0或1)
        );
        xTaskCreatePinnedToCore(
            camera_task,           // 任务函数
            "camera_task",         // 任务名称
            8192,                  // 任务栈大小(字节)
            NULL,                  // 传递参数
            configMAX_PRIORITIES-5,// 优先级（最高-5）
            NULL,                  // 任务句柄(可选)
            1                      // 核心编号(0或1)
        );
    }
    int64_t time_start = esp_timer_get_time();
    while(true){
        int status = atomic_load(&g_camera_state);
        if(status == STATE_DETECTING){
            gpio_set_level(GPIO_DBG_LED, 1);
            vTaskDelay(pdMS_TO_TICKS(250));
            gpio_set_level(GPIO_DBG_LED, 0);
            vTaskDelay(pdMS_TO_TICKS(250));
        }else{
            gpio_set_level(GPIO_DBG_LED, 1);
            vTaskDelay(pdMS_TO_TICKS(500));
        }
        // Track both current headroom and the historical low-water mark.
        size_t free_sram = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        size_t largest_sram = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        size_t min_sram = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        size_t free_psram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        size_t min_psram = heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM);
        int64_t time_now = esp_timer_get_time();
        if(time_now - time_start > 30 * 1000000){
            time_start = time_now;
            ESP_LOGI(TAG,
                     "heap: SRAM free=%.2fKB min=%.2fKB largest=%.2fKB; PSRAM free=%.2fKB min=%.2fKB",
                     free_sram / 1024.0f, min_sram / 1024.0f,
                     largest_sram / 1024.0f, free_psram / 1024.0f,
                     min_psram / 1024.0f);
        }
    }
}
