#include "cfop_solver_core.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_log.h"

#include "cfop_adapter.h"
#include "cross.h"
#include "cube.h"
#include "f2l.h"
#include "lastlayer.h"

static const char *TAG = "cfop_solver";

static bool s_last_layer_loaded = false;
static EXT_RAM_BSS_ATTR char s_sanitized_formula[CFOP_STAGE_LEN];
static EXT_RAM_BSS_ATTR cfop_formula_result_t s_adapted_formula;

static int robot_face_offset(char face);

typedef struct {
    int x;
    int y;
    int z;
} cfop_vec3_t;

static int cfop_face_offset(char face)
{
    switch (face) {
    case 'U':
        return 0;
    case 'R':
        return 1;
    case 'F':
        return 2;
    case 'D':
        return 3;
    case 'L':
        return 4;
    case 'B':
        return 5;
    default:
        return -1;
    }
}

static bool cfop_face_vector(char face, cfop_vec3_t *vec)
{
    if (vec == NULL) {
        return false;
    }
    switch (face) {
    case 'U':
        *vec = (cfop_vec3_t){0, 0, 1};
        return true;
    case 'D':
        *vec = (cfop_vec3_t){0, 0, -1};
        return true;
    case 'F':
        *vec = (cfop_vec3_t){0, 1, 0};
        return true;
    case 'B':
        *vec = (cfop_vec3_t){0, -1, 0};
        return true;
    case 'R':
        *vec = (cfop_vec3_t){1, 0, 0};
        return true;
    case 'L':
        *vec = (cfop_vec3_t){-1, 0, 0};
        return true;
    default:
        return false;
    }
}

static cfop_vec3_t cfop_vec_neg(cfop_vec3_t vec)
{
    return (cfop_vec3_t){-vec.x, -vec.y, -vec.z};
}

static cfop_vec3_t cfop_vec_cross(cfop_vec3_t a, cfop_vec3_t b)
{
    return (cfop_vec3_t){
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

static int cfop_vec_dot(cfop_vec3_t a, cfop_vec3_t b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static bool cfop_vec_equal(cfop_vec3_t a, cfop_vec3_t b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

static char cfop_vector_to_fixed_face(cfop_vec3_t vec,
                                      cfop_vec3_t fixed_u,
                                      cfop_vec3_t fixed_r,
                                      cfop_vec3_t fixed_f)
{
    if (cfop_vec_equal(vec, fixed_u)) {
        return 'U';
    }
    if (cfop_vec_equal(vec, fixed_r)) {
        return 'R';
    }
    if (cfop_vec_equal(vec, fixed_f)) {
        return 'F';
    }
    if (cfop_vec_equal(vec, cfop_vec_neg(fixed_u))) {
        return 'D';
    }
    if (cfop_vec_equal(vec, cfop_vec_neg(fixed_r))) {
        return 'L';
    }
    if (cfop_vec_equal(vec, cfop_vec_neg(fixed_f))) {
        return 'B';
    }
    return '\0';
}

static bool cfop_face_basis(char face, cfop_vec3_t *normal,
                            cfop_vec3_t *right, cfop_vec3_t *down)
{
    if (normal == NULL || right == NULL || down == NULL) {
        return false;
    }
    switch (face) {
    case 'U':
        *normal = (cfop_vec3_t){0, 0, 1};
        *right = (cfop_vec3_t){1, 0, 0};
        *down = (cfop_vec3_t){0, 1, 0};
        return true;
    case 'R':
        *normal = (cfop_vec3_t){1, 0, 0};
        *right = (cfop_vec3_t){0, -1, 0};
        *down = (cfop_vec3_t){0, 0, -1};
        return true;
    case 'F':
        *normal = (cfop_vec3_t){0, 1, 0};
        *right = (cfop_vec3_t){1, 0, 0};
        *down = (cfop_vec3_t){0, 0, -1};
        return true;
    case 'D':
        *normal = (cfop_vec3_t){0, 0, -1};
        *right = (cfop_vec3_t){1, 0, 0};
        *down = (cfop_vec3_t){0, -1, 0};
        return true;
    case 'L':
        *normal = (cfop_vec3_t){-1, 0, 0};
        *right = (cfop_vec3_t){0, 1, 0};
        *down = (cfop_vec3_t){0, 0, -1};
        return true;
    case 'B':
        *normal = (cfop_vec3_t){0, -1, 0};
        *right = (cfop_vec3_t){-1, 0, 0};
        *down = (cfop_vec3_t){0, 0, -1};
        return true;
    default:
        return false;
    }
}

static char cfop_vector_to_face(cfop_vec3_t vec)
{
    if (cfop_vec_equal(vec, (cfop_vec3_t){0, 0, 1})) {
        return 'U';
    }
    if (cfop_vec_equal(vec, (cfop_vec3_t){1, 0, 0})) {
        return 'R';
    }
    if (cfop_vec_equal(vec, (cfop_vec3_t){0, 1, 0})) {
        return 'F';
    }
    if (cfop_vec_equal(vec, (cfop_vec3_t){0, 0, -1})) {
        return 'D';
    }
    if (cfop_vec_equal(vec, (cfop_vec3_t){-1, 0, 0})) {
        return 'L';
    }
    if (cfop_vec_equal(vec, (cfop_vec3_t){0, -1, 0})) {
        return 'B';
    }
    return '\0';
}

static int cfop_facelet_index_from_vector(cfop_vec3_t normal, cfop_vec3_t pos)
{
    char face = cfop_vector_to_face(normal);
    if (face == '\0') {
        return -1;
    }

    cfop_vec3_t face_normal;
    cfop_vec3_t right;
    cfop_vec3_t down;
    if (!cfop_face_basis(face, &face_normal, &right, &down)) {
        return -1;
    }

    int col = cfop_vec_dot(pos, right) + 1;
    int row = cfop_vec_dot(pos, down) + 1;
    if (row < 0 || row > 2 || col < 0 || col > 2) {
        return -1;
    }

    int offset = robot_face_offset(face);
    if (offset < 0) {
        return -1;
    }
    return offset + row * 3 + col;
}

static bool cfop_facelet_vectors_from_index(int index, cfop_vec3_t *normal, cfop_vec3_t *pos)
{
    static const char face_order[6] = {'U', 'R', 'F', 'D', 'L', 'B'};

    if (index < 0 || index >= 54 || normal == NULL || pos == NULL) {
        return false;
    }

    char face = face_order[index / 9];
    int local = index % 9;
    int row = local / 3 - 1;
    int col = local % 3 - 1;

    cfop_vec3_t right;
    cfop_vec3_t down;
    if (!cfop_face_basis(face, normal, &right, &down)) {
        return false;
    }

    *pos = (cfop_vec3_t){
        normal->x + right.x * col + down.x * row,
        normal->y + right.y * col + down.y * row,
        normal->z + right.z * col + down.z * row,
    };
    return true;
}

static cfop_vec3_t cfop_vector_to_fixed_coords(cfop_vec3_t old_vec,
                                               cfop_vec3_t fixed_u,
                                               cfop_vec3_t fixed_r,
                                               cfop_vec3_t fixed_f)
{
    return (cfop_vec3_t){
        cfop_vec_dot(old_vec, fixed_r),
        cfop_vec_dot(old_vec, fixed_f),
        cfop_vec_dot(old_vec, fixed_u),
    };
}

static int cfop_color_to_d4m4s74(char face)
{
    switch (face) {
    case 'F':
        return 0;
    case 'R':
        return 1;
    case 'B':
        return 2;
    case 'L':
        return 3;
    case 'U':
        return 4;
    case 'D':
        return 5;
    default:
        return -1;
    }
}

static int robot_face_offset(char face)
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

static void clear_result(cfop_solver_result_t *result)
{
    memset(result, 0, sizeof(*result));
    result->status = CFOP_SOLVER_ERR_ARG;
}

static void copy_stage(char dst[CFOP_STAGE_LEN], const char *src)
{
    if (src == NULL) {
        dst[0] = '\0';
        return;
    }
    snprintf(dst, CFOP_STAGE_LEN, "%s", src);
}

static void append_full_formula(char out[CFOP_FULL_LEN], const char *stage)
{
    if (stage == NULL || stage[0] == '\0') {
        return;
    }
    size_t len = strlen(out);
    if (len > 0 && len + 1 < CFOP_FULL_LEN) {
        out[len++] = ' ';
        out[len] = '\0';
    }
    snprintf(out + len, CFOP_FULL_LEN - len, "%s", stage);
}

static bool solver_formula_token_is_valid(const char *start, size_t len)
{
    if (start == NULL || len == 0) {
        return true;
    }

    while (len > 0 && (*start == '(' || *start == ')')) {
        start++;
        len--;
    }
    while (len > 0 && (start[len - 1] == '(' || start[len - 1] == ')')) {
        len--;
    }
    if (len == 0) {
        return true;
    }

    if (strchr("URFDLBurfdlbxyzMES", start[0]) == NULL) {
        return false;
    }
    if (len == 1) {
        return true;
    }
    if (len == 2 && (start[1] == '\'' || start[1] == '2')) {
        return true;
    }
    // Some solver tables use a redundant prime after a 180-degree turn.
    if (len == 3 && start[1] == '2' && start[2] == '\'') {
        return true;
    }
    if (len == 6 && strncmp(start + 1, "prime", 5) == 0) {
        return true;
    }
    if (len == 7 && start[1] == '2' && strncmp(start + 2, "prime", 5) == 0) {
        return true;
    }
    return false;
}

static bool solver_formula_line_is_algorithm(const char *line, size_t len)
{
    bool saw_token = false;
    size_t pos = 0;
    while (pos < len) {
        while (pos < len && isspace((unsigned char)line[pos])) {
            pos++;
        }
        size_t start = pos;
        while (pos < len && !isspace((unsigned char)line[pos])) {
            pos++;
        }
        if (pos == start) {
            continue;
        }
        saw_token = true;
        if (!solver_formula_token_is_valid(line + start, pos - start)) {
            return false;
        }
    }
    return saw_token;
}

static int sanitize_solver_formula(const char *raw, char out[CFOP_STAGE_LEN])
{
    if (raw == NULL || out == NULL) {
        return CFOP_SOLVER_ERR_ARG;
    }

    const char *scan = raw;
    const char *newline = strchr(raw, '\n');
    if (newline != NULL) {
        size_t first_line_len = (size_t)(newline - raw);
        if (!solver_formula_line_is_algorithm(raw, first_line_len)) {
            scan = newline + 1;
        }
    }

    out[0] = '\0';
    size_t out_len = 0;
    for (size_t i = 0; scan[i] != '\0'; i++) {
        char face = scan[i];
        if (strchr("URFDLBurfdlbxyzMES", face) == NULL) {
            continue;
        }

        char prev = (i == 0) ? '\0' : scan[i - 1];
        if (prev != '\0' && !isspace((unsigned char)prev) && prev != '(' && prev != ')') {
            continue;
        }

        size_t next = i + 1;
        char suffix = '\0';
        if (scan[next] == '2') {
            suffix = scan[next++];
            // R2' and R2prime are both equivalent to R2.
            if (scan[next] == '\'') {
                next++;
            } else if (strncmp(scan + next, "prime", 5) == 0) {
                next += 5;
            }
        } else if (scan[next] == '\'') {
            suffix = scan[next++];
        } else if (strncmp(scan + next, "prime", 5) == 0) {
            suffix = '\'';
            next += 5;
        }

        char after = scan[next];
        if (after != '\0' && !isspace((unsigned char)after) && after != '(' && after != ')') {
            continue;
        }

        size_t need = 2 + (suffix ? 1 : 0);
        if (out_len + need >= CFOP_STAGE_LEN) {
            return CFOP_SOLVER_ERR_ADAPT;
        }
        if (out_len > 0) {
            out[out_len++] = ' ';
        }
        out[out_len++] = face;
        if (suffix) {
            out[out_len++] = suffix;
        }
        out[out_len] = '\0';
    }
    return CFOP_SOLVER_OK;
}

static int adapt_solver_stage(const char *raw,
                              cfop_orientation_t *orientation,
                              char robot_stage[CFOP_STAGE_LEN],
                              char full_robot[CFOP_FULL_LEN])
{
    int ret = sanitize_solver_formula(raw, s_sanitized_formula);
    if (ret != CFOP_SOLVER_OK) {
        return ret;
    }

    ret = cfop_adapt_formula(s_sanitized_formula, orientation, &s_adapted_formula);
    if (ret != CFOP_OK) {
        return CFOP_SOLVER_ERR_ADAPT;
    }

    snprintf(robot_stage, CFOP_STAGE_LEN, "%s", s_adapted_formula.robot_formula);
    append_full_formula(full_robot, s_adapted_formula.robot_formula);
    return CFOP_SOLVER_OK;
}

static bool ensure_last_layer_tables(void)
{
    if (s_last_layer_loaded) {
        return true;
    }
    if (!load_olls("/spiffs/olls.csv")) {
        ESP_LOGE(TAG, "failed to load /spiffs/olls.csv");
        return false;
    }
    if (!load_plls("/spiffs/plls.csv")) {
        ESP_LOGE(TAG, "failed to load /spiffs/plls.csv");
        cleanup_last_layer();
        return false;
    }
    s_last_layer_loaded = true;
    return true;
}

static int load_robot_facelets_into_cube(const char facelets[55], int cube[6][9])
{
    static const char solver_faces[6] = {'F', 'R', 'B', 'L', 'U', 'D'};

    for (int face = 0; face < 6; face++) {
        int src_offset = robot_face_offset(solver_faces[face]);
        if (src_offset < 0) {
            return CFOP_SOLVER_ERR_ARG;
        }
        for (int i = 0; i < 9; i++) {
            int color = cfop_color_to_d4m4s74(facelets[src_offset + i]);
            if (color < 0) {
                return CFOP_SOLVER_ERR_FACELETS;
            }
            cube[face][i] = color;
        }
    }
    return CFOP_SOLVER_OK;
}

static int normalize_camera_facelets_to_white_bottom_green_front(const char facelets[55],
                                                                const char white_green_pos[3],
                                                                char normalized[55],
                                                                char normalization_map[64],
                                                                char fixed_to_original[6])
{
    static const char face_order[6] = {'U', 'R', 'F', 'D', 'L', 'B'};

    if (white_green_pos == NULL || normalized == NULL || normalization_map == NULL) {
        return CFOP_SOLVER_ERR_ARG;
    }
    if (cfop_validate_facelets(facelets) != CFOP_OK) {
        return CFOP_SOLVER_ERR_FACELETS;
    }

    cfop_vec3_t white_vec;
    cfop_vec3_t green_vec;
    if (!cfop_face_vector(white_green_pos[0], &white_vec) ||
        !cfop_face_vector(white_green_pos[1], &green_vec) ||
        cfop_vec_dot(white_vec, green_vec) != 0) {
        return CFOP_SOLVER_ERR_ARG;
    }

    cfop_vec3_t fixed_d = white_vec;
    cfop_vec3_t fixed_f = green_vec;
    cfop_vec3_t fixed_u = cfop_vec_neg(fixed_d);
    cfop_vec3_t fixed_r = cfop_vec_cross(fixed_f, fixed_u);

    char remap[6] = {0};
    memset(fixed_to_original, 0, 6);
    for (int i = 0; i < 6; i++) {
        cfop_vec3_t old_vec;
        if (!cfop_face_vector(face_order[i], &old_vec)) {
            return CFOP_SOLVER_ERR_ARG;
        }
        remap[i] = cfop_vector_to_fixed_face(old_vec, fixed_u, fixed_r, fixed_f);
        if (remap[i] == '\0') {
            return CFOP_SOLVER_ERR_ARG;
        }
        int fixed_idx = cfop_face_offset(remap[i]);
        if (fixed_idx < 0) {
            return CFOP_SOLVER_ERR_ARG;
        }
        fixed_to_original[fixed_idx] = face_order[i];
    }

    memset(normalized, 0, 55);
    for (int i = 0; i < 54; i++) {
        int color_idx = cfop_face_offset(facelets[i]);
        if (color_idx < 0) {
            return CFOP_SOLVER_ERR_FACELETS;
        }

        cfop_vec3_t old_normal;
        cfop_vec3_t old_pos;
        if (!cfop_facelet_vectors_from_index(i, &old_normal, &old_pos)) {
            return CFOP_SOLVER_ERR_FACELETS;
        }

        cfop_vec3_t new_normal = cfop_vector_to_fixed_coords(old_normal, fixed_u, fixed_r, fixed_f);
        cfop_vec3_t new_pos = cfop_vector_to_fixed_coords(old_pos, fixed_u, fixed_r, fixed_f);
        int new_index = cfop_facelet_index_from_vector(new_normal, new_pos);
        if (new_index < 0) {
            return CFOP_SOLVER_ERR_FACELETS;
        }
        normalized[new_index] = remap[color_idx];
    }
    for (int i = 0; i < 54; i++) {
        if (normalized[i] == '\0') {
            return CFOP_SOLVER_ERR_FACELETS;
        }
    }
    normalized[54] = '\0';

    snprintf(normalization_map, 64, "U->%c,R->%c,F->%c,D->%c,L->%c,B->%c",
             remap[0], remap[1], remap[2], remap[3], remap[4], remap[5]);
    return cfop_validate_facelets(normalized) == CFOP_OK ? CFOP_SOLVER_OK : CFOP_SOLVER_ERR_FACELETS;
}

int cfop_solver_normalize_camera_facelets(const char facelets[55],
                                          const char white_green_pos[3],
                                          char normalized[55])
{
    char normalization_map[64];
    char fixed_to_original[6];
    return normalize_camera_facelets_to_white_bottom_green_front(facelets,
                                                                 white_green_pos,
                                                                 normalized,
                                                                 normalization_map,
                                                                 fixed_to_original);
}

int cfop_solver_normalization_self_test(void)
{
    static const char faces[] = "URFDLB";
    int tested = 0;

    for (size_t white = 0; white < sizeof(faces) - 1; white++) {
        cfop_vec3_t white_vec;
        if (!cfop_face_vector(faces[white], &white_vec)) {
            return CFOP_SOLVER_ERR_VALIDATE;
        }
        for (size_t green = 0; green < sizeof(faces) - 1; green++) {
            cfop_vec3_t green_vec;
            if (!cfop_face_vector(faces[green], &green_vec)) {
                return CFOP_SOLVER_ERR_VALIDATE;
            }
            if (cfop_vec_dot(white_vec, green_vec) != 0) {
                continue;
            }

            char white_green_pos[3] = {faces[white], faces[green], '\0'};
            char normalized[55];
            int ret = cfop_solver_normalize_camera_facelets(CFOP_SOLVED_FACELETS,
                                                            white_green_pos,
                                                            normalized);
            if (ret != CFOP_SOLVER_OK ||
                strcmp(normalized, CFOP_SOLVED_FACELETS) != 0) {
                ESP_LOGE(TAG,
                         "normalization self-test failed white=%c green=%c ret=%d state=%s",
                         faces[white], faces[green], ret,
                         ret == CFOP_SOLVER_OK ? normalized : "invalid");
                return CFOP_SOLVER_ERR_VALIDATE;
            }
            tested++;
        }
    }

    return tested == 24 ? CFOP_SOLVER_OK : CFOP_SOLVER_ERR_VALIDATE;
}

static int cfop_solver_solve_facelets_with_map(const char facelets[55],
                                               const char initial_formula_to_robot[6],
                                               cfop_solver_result_t *result)
{
    if (facelets == NULL || result == NULL) {
        return CFOP_SOLVER_ERR_ARG;
    }

    clear_result(result);
    int ret = cfop_validate_facelets(facelets);
    if (ret != CFOP_OK) {
        result->status = CFOP_SOLVER_ERR_FACELETS;
        return result->status;
    }
    result->facelets_valid = true;
    snprintf(result->normalized_facelets, sizeof(result->normalized_facelets), "%s", facelets);
    snprintf(result->normalization_map, sizeof(result->normalization_map),
             "U->U,R->R,F->F,D->D,L->L,B->B");

    if (strcmp(facelets, CFOP_SOLVED_FACELETS) == 0) {
        result->status = CFOP_SOLVER_OK;
        result->solved_input = true;
        result->cfop_solved = true;
        return result->status;
    }

    if (!ensure_last_layer_tables()) {
        result->status = CFOP_SOLVER_ERR_TABLES;
        return result->status;
    }

    int cube[6][9];
    ret = load_robot_facelets_into_cube(facelets, cube);
    if (ret != CFOP_SOLVER_OK) {
        result->status = ret;
        return result->status;
    }
    if (!validate(cube)) {
        result->status = CFOP_SOLVER_ERR_VALIDATE;
        return result->status;
    }

    cfop_orientation_t robot_orientation;
    cfop_orientation_identity(&robot_orientation);
    if (initial_formula_to_robot != NULL) {
        memcpy(robot_orientation.formula_to_robot, initial_formula_to_robot, 6);
    }

    char *cross = solve_cross(cube);
    if (cross == NULL) {
        result->status = CFOP_SOLVER_ERR_CROSS;
        return result->status;
    }
    copy_stage(result->cross, cross);
    append_full_formula(result->full_formula, cross);
    ret = adapt_solver_stage(cross, &robot_orientation,
                             result->cross_robot, result->full_formula_robot);
    free(cross);
    if (ret != CFOP_SOLVER_OK) {
        result->status = ret;
        return result->status;
    }

    char *f2l = solve_f2l(cube);
    if (f2l == NULL) {
        result->status = CFOP_SOLVER_ERR_F2L;
        return result->status;
    }
    copy_stage(result->f2l, f2l);
    append_full_formula(result->full_formula, f2l);
    ret = adapt_solver_stage(f2l, &robot_orientation,
                             result->f2l_robot, result->full_formula_robot);
    free(f2l);
    if (ret != CFOP_SOLVER_OK) {
        result->status = ret;
        return result->status;
    }

    char *oll = solve_oll(cube);
    if (oll == NULL) {
        result->status = CFOP_SOLVER_ERR_OLL;
        return result->status;
    }
    copy_stage(result->oll, oll);
    append_full_formula(result->full_formula, oll);
    ret = adapt_solver_stage(oll, &robot_orientation,
                             result->oll_robot, result->full_formula_robot);
    free(oll);
    if (ret != CFOP_SOLVER_OK) {
        result->status = ret;
        return result->status;
    }

    char *pll = solve_pll(cube);
    if (pll == NULL) {
        result->status = CFOP_SOLVER_ERR_PLL;
        return result->status;
    }
    copy_stage(result->pll, pll);
    append_full_formula(result->full_formula, pll);
    ret = adapt_solver_stage(pll, &robot_orientation,
                             result->pll_robot, result->full_formula_robot);
    free(pll);
    if (ret != CFOP_SOLVER_OK) {
        result->status = ret;
        return result->status;
    }

    result->cfop_solved = true;
    result->status = CFOP_SOLVER_OK;
    return result->status;
}

int cfop_solver_solve_facelets(const char facelets[55], cfop_solver_result_t *result)
{
    return cfop_solver_solve_facelets_with_map(facelets, NULL, result);
}

int cfop_solver_solve_camera_facelets(const char facelets[55],
                                      const char white_green_pos[3],
                                      cfop_solver_result_t *result)
{
    if (facelets == NULL || white_green_pos == NULL || result == NULL) {
        return CFOP_SOLVER_ERR_ARG;
    }

    char normalized[55];
    char normalization_map[64];
    char fixed_to_original[6];
    int ret = normalize_camera_facelets_to_white_bottom_green_front(facelets,
                                                                   white_green_pos,
                                                                   normalized,
                                                                   normalization_map,
                                                                   fixed_to_original);
    if (ret != CFOP_SOLVER_OK) {
        clear_result(result);
        result->status = ret;
        return ret;
    }

    ret = cfop_solver_solve_facelets_with_map(normalized, fixed_to_original, result);
    snprintf(result->normalized_facelets, sizeof(result->normalized_facelets), "%s", normalized);
    snprintf(result->normalization_map, sizeof(result->normalization_map), "%s", normalization_map);
    return ret;
}
