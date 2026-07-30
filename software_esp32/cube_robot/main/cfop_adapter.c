#include "cfop_adapter.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_attr.h"

typedef enum {
    MOVE_L = 0, MOVE_LP, MOVE_L2,
    MOVE_R, MOVE_RP, MOVE_R2,
    MOVE_U, MOVE_UP, MOVE_U2,
    MOVE_D, MOVE_DP, MOVE_D2,
    MOVE_F, MOVE_FP, MOVE_F2,
    MOVE_B, MOVE_BP, MOVE_B2,
} cfop_move_t;

typedef struct {
    uint8_t ep[12];
    uint8_t er[12];
    uint8_t cp[8];
    uint8_t cr[8];
} cfop_cube_t;

typedef struct {
    char face;
    char suffix;
} cfop_token_t;

static const char FACE_ORDER[] = "URFDLB";
static const char SOLVER_FACE_ORDER[] = "FRUDLB";

static const uint8_t EDGE_TO_FACE[12][2] = {
    {7, 19},  {5, 10},  {1, 46},  {3, 37},
    {28, 25}, {32, 16}, {34, 52}, {30, 43},
    {23, 12}, {21, 41}, {48, 14}, {50, 39}
};

static const uint8_t CORNER_TO_FACE[8][3] = {
    {8, 20, 9}, {2, 11, 45}, {0, 47, 36}, {6, 38, 18},
    {29, 15, 26}, {27, 24, 44}, {33, 42, 53}, {35, 51, 17}
};

static const char EDGE_INDEX[24][3] = {
    "UF","UR","UB","UL","DF","DR","DB","DL","FR","FL","BR","BL",
    "FU","RU","BU","LU","FD","RD","BD","LD","RF","LF","RB","LB"
};

static const char CORNER_INDEX[24][4] = {
    "UFR","URB","UBL","ULF","DRF","DFL","DLB","DBR",
    "FRU","RBU","BLU","LFU","RFD","FLD","LBD","BRD",
    "RUF","BUR","LUB","FUL","FDR","LDF","BDL","RDB"
};

static const uint8_t ROUTE_TAB_EP[18][12] = {
    {0,1,2,11,4,5,6,9,8,3,10,7},
    {0,1,2,9,4,5,6,11,8,7,10,3},
    {0,1,2,7,4,5,6,3,8,11,10,9},
    {0,8,2,3,4,10,6,7,5,9,1,11},
    {0,10,2,3,4,8,6,7,1,9,5,11},
    {0,5,2,3,4,1,6,7,10,9,8,11},
    {1,2,3,0,4,5,6,7,8,9,10,11},
    {3,0,1,2,4,5,6,7,8,9,10,11},
    {2,3,0,1,4,5,6,7,8,9,10,11},
    {0,1,2,3,7,4,5,6,8,9,10,11},
    {0,1,2,3,5,6,7,4,8,9,10,11},
    {0,1,2,3,6,7,4,5,8,9,10,11},
    {9,1,2,3,8,5,6,7,0,4,10,11},
    {8,1,2,3,9,5,6,7,4,0,10,11},
    {4,1,2,3,0,5,6,7,9,8,10,11},
    {0,1,10,3,4,5,11,7,8,9,6,2},
    {0,1,11,3,4,5,10,7,8,9,2,6},
    {0,1,6,3,4,5,2,7,8,9,11,10}
};

static const uint8_t ROUTE_TAB_ER[18][12] = {
    {0,0,0,0,0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0,0,0,0,0},
    {1,0,0,0,1,0,0,0,1,1,0,0},
    {1,0,0,0,1,0,0,0,1,1,0,0},
    {0,0,0,0,0,0,0,0,0,0,0,0},
    {0,0,1,0,0,0,1,0,0,0,1,1},
    {0,0,1,0,0,0,1,0,0,0,1,1},
    {0,0,0,0,0,0,0,0,0,0,0,0}
};

static const uint8_t ROUTE_TAB_CP[18][8] = {
    {0,1,6,2,4,3,5,7},
    {0,1,3,5,4,6,2,7},
    {0,1,5,6,4,2,3,7},
    {4,0,2,3,7,5,6,1},
    {1,7,2,3,0,5,6,4},
    {7,4,2,3,1,5,6,0},
    {1,2,3,0,4,5,6,7},
    {3,0,1,2,4,5,6,7},
    {2,3,0,1,4,5,6,7},
    {0,1,2,3,5,6,7,4},
    {0,1,2,3,7,4,5,6},
    {0,1,2,3,6,7,4,5},
    {3,1,2,5,0,4,6,7},
    {4,1,2,0,5,3,6,7},
    {5,1,2,4,3,0,6,7},
    {0,7,1,3,4,5,2,6},
    {0,2,6,3,4,5,7,1},
    {0,6,7,3,4,5,1,2}
};

static const uint8_t ROUTE_TAB_CR[18][8] = {
    {0,0,2,1,0,2,1,0},
    {0,0,2,1,0,2,1,0},
    {0,0,0,0,0,0,0,0},
    {2,1,0,0,1,0,0,2},
    {2,1,0,0,1,0,0,2},
    {0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0},
    {0,0,0,0,0,0,0,0},
    {1,0,0,2,2,1,0,0},
    {1,0,0,2,2,1,0,0},
    {0,0,0,0,0,0,0,0},
    {0,2,1,0,0,0,2,1},
    {0,2,1,0,0,0,2,1},
    {0,0,0,0,0,0,0,0}
};

static int face_offset(char face)
{
    const char *p = strchr(FACE_ORDER, face);
    return p == NULL ? -1 : (int)(p - FACE_ORDER);
}

static int append_token(char *output, size_t output_size, char face, char suffix)
{
    size_t len = strlen(output);
    size_t needed = len + 2 + (suffix ? 1 : 0);
    if (needed >= output_size) {
        return CFOP_ERR_OUTPUT;
    }
    if (len > 0) {
        output[len++] = ' ';
    }
    output[len++] = face;
    if (suffix) {
        output[len++] = suffix;
    }
    output[len] = '\0';
    return CFOP_OK;
}

void cfop_orientation_identity(cfop_orientation_t *orientation)
{
    if (orientation == NULL) {
        return;
    }
    memcpy(orientation->formula_to_robot, FACE_ORDER, 6);
}

static void orientation_to_string(const cfop_orientation_t *orientation,
                                  char out[CFOP_ORIENTATION_LEN])
{
    snprintf(out, CFOP_ORIENTATION_LEN,
             "U->%c,R->%c,F->%c,D->%c,L->%c,B->%c",
             orientation->formula_to_robot[0],
             orientation->formula_to_robot[1],
             orientation->formula_to_robot[2],
             orientation->formula_to_robot[3],
             orientation->formula_to_robot[4],
             orientation->formula_to_robot[5]);
}

int cfop_validate_facelets(const char facelets[CFOP_FACELETS_LEN + 1])
{
    if (facelets == NULL || strlen(facelets) != CFOP_FACELETS_LEN) {
        return CFOP_ERR_FACELETS;
    }
    int counts[6] = {0};
    for (int i = 0; i < CFOP_FACELETS_LEN; i++) {
        int idx = face_offset(facelets[i]);
        if (idx < 0) {
            return CFOP_ERR_FACELETS;
        }
        counts[idx]++;
    }
    for (int i = 0; i < 6; i++) {
        if (counts[i] != 9) {
            return CFOP_ERR_FACELETS;
        }
    }
    return CFOP_OK;
}

int cfop_robot_to_solver_facelets(const char robot_facelets[CFOP_FACELETS_LEN + 1],
                                  char solver_facelets[CFOP_FACELETS_LEN + 1])
{
    if (cfop_validate_facelets(robot_facelets) != CFOP_OK || solver_facelets == NULL) {
        return CFOP_ERR_ARG;
    }
    int out = 0;
    for (int i = 0; i < 6; i++) {
        int src_face = face_offset(SOLVER_FACE_ORDER[i]);
        memcpy(solver_facelets + out, robot_facelets + src_face * 9, 9);
        out += 9;
    }
    solver_facelets[CFOP_FACELETS_LEN] = '\0';
    return CFOP_OK;
}

int cfop_solver_to_robot_facelets(const char solver_facelets[CFOP_FACELETS_LEN + 1],
                                  char robot_facelets[CFOP_FACELETS_LEN + 1])
{
    if (solver_facelets == NULL || robot_facelets == NULL ||
        strlen(solver_facelets) != CFOP_FACELETS_LEN) {
        return CFOP_ERR_ARG;
    }
    for (int i = 0; i < 6; i++) {
        int dst_face = face_offset(SOLVER_FACE_ORDER[i]);
        memcpy(robot_facelets + dst_face * 9, solver_facelets + i * 9, 9);
    }
    robot_facelets[CFOP_FACELETS_LEN] = '\0';
    return cfop_validate_facelets(robot_facelets);
}

static int parse_token(const char **cursor, cfop_token_t *token)
{
    const char *p = *cursor;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
        p++;
    }
    if (*p == '\0') {
        *cursor = p;
        return 1;
    }

    char face = *p++;
    if (strchr("URFDLBurfdlbxyzMES", face) == NULL) {
        return CFOP_ERR_TOKEN;
    }

    char suffix = '\0';
    if (*p == '\'' || *p == '2') {
        suffix = *p++;
    } else if (strncmp(p, "prime", 5) == 0) {
        suffix = '\'';
        p += 5;
    }

    while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') {
        return CFOP_ERR_TOKEN;
    }
    token->face = face;
    token->suffix = suffix;
    *cursor = p;
    return CFOP_OK;
}

static char inverse_suffix(char suffix)
{
    if (suffix == '\'') {
        return '\0';
    }
    if (suffix == '\0') {
        return '\'';
    }
    return '2';
}

static void rotation_once(cfop_orientation_t *orientation, const char map[6])
{
    char old_map[6];
    char new_map[6];
    memcpy(old_map, orientation->formula_to_robot, sizeof(old_map));
    memset(new_map, 0, sizeof(new_map));
    for (int i = 0; i < 6; i++) {
        int idx = face_offset(map[i]);
        if (idx >= 0) {
            new_map[idx] = old_map[i];
        }
    }
    memcpy(orientation->formula_to_robot, new_map, sizeof(new_map));
}

static int apply_rotation(cfop_orientation_t *orientation, char face, char suffix)
{
    static const char X_MAP[6]  = {'B','R','U','F','L','D'};
    static const char XI_MAP[6] = {'F','R','D','B','L','U'};
    static const char Y_MAP[6]  = {'U','F','L','D','B','R'};
    static const char YI_MAP[6] = {'U','B','R','D','F','L'};
    static const char Z_MAP[6]  = {'R','D','F','L','U','B'};
    static const char ZI_MAP[6] = {'L','U','F','R','D','B'};

    const char *map = NULL;
    if (face == 'x') {
        map = (suffix == '\'') ? XI_MAP : X_MAP;
    } else if (face == 'y') {
        map = (suffix == '\'') ? YI_MAP : Y_MAP;
    } else if (face == 'z') {
        map = (suffix == '\'') ? ZI_MAP : Z_MAP;
    } else {
        return CFOP_ERR_TOKEN;
    }

    rotation_once(orientation, map);
    if (suffix == '2') {
        rotation_once(orientation, map);
    }
    return CFOP_OK;
}

static int emit_mapped_move(char face, char suffix,
                            const cfop_orientation_t *orientation,
                            char *output, size_t output_size)
{
    int idx = face_offset(face);
    if (idx < 0) {
        return CFOP_ERR_TOKEN;
    }
    return append_token(output, output_size, orientation->formula_to_robot[idx], suffix);
}

static int handle_wide_move(cfop_token_t token,
                            cfop_orientation_t *orientation,
                            char *output, size_t output_size)
{
    char rotation = '\0';
    char rotation_suffix = '\0';
    char move_face = '\0';
    char move_suffix = token.suffix;

    switch (token.face) {
    case 'u':
        rotation = 'y'; move_face = 'D'; break;
    case 'd':
        rotation = 'y'; rotation_suffix = '\''; move_face = 'U'; break;
    case 'r':
        rotation = 'x'; move_face = 'L'; break;
    case 'l':
        rotation = 'x'; rotation_suffix = '\''; move_face = 'R'; break;
    case 'f':
        rotation = 'z'; move_face = 'B'; break;
    case 'b':
        rotation = 'z'; rotation_suffix = '\''; move_face = 'F'; break;
    default:
        return CFOP_ERR_TOKEN;
    }

    if (token.suffix == '\'') {
        rotation_suffix = inverse_suffix(rotation_suffix);
    } else if (token.suffix == '2') {
        rotation_suffix = '2';
        move_suffix = '2';
    }

    int ret = apply_rotation(orientation, rotation, rotation_suffix);
    if (ret != CFOP_OK) {
        return ret;
    }
    return emit_mapped_move(move_face, move_suffix, orientation, output, output_size);
}

static int emit_two_mapped_moves(char face1, char suffix1,
                                 char face2, char suffix2,
                                 const cfop_orientation_t *orientation,
                                 char *output, size_t output_size)
{
    int ret = emit_mapped_move(face1, suffix1, orientation, output, output_size);
    if (ret != CFOP_OK) {
        return ret;
    }
    return emit_mapped_move(face2, suffix2, orientation, output, output_size);
}

static int handle_slice_move(cfop_token_t token,
                             cfop_orientation_t *orientation,
                             char *output, size_t output_size)
{
    char rotation = '\0';
    char rotation_suffix = '\0';
    char face1 = '\0';
    char suffix1 = '\0';
    char face2 = '\0';
    char suffix2 = '\0';

    switch (token.face) {
    case 'M':
        rotation = 'x'; rotation_suffix = '\''; face1 = 'R'; face2 = 'L'; suffix2 = '\''; break;
    case 'E':
        rotation = 'y'; rotation_suffix = '\''; face1 = 'U'; face2 = 'D'; suffix2 = '\''; break;
    case 'S':
        rotation = 'z'; face1 = 'F'; suffix1 = '\''; face2 = 'B'; break;
    default:
        return CFOP_ERR_TOKEN;
    }

    if (token.suffix == '\'') {
        rotation_suffix = inverse_suffix(rotation_suffix);
        suffix1 = inverse_suffix(suffix1);
        suffix2 = inverse_suffix(suffix2);
    } else if (token.suffix == '2') {
        rotation_suffix = '2';
        suffix1 = '2';
        suffix2 = '2';
    }

    int ret = apply_rotation(orientation, rotation, rotation_suffix);
    if (ret != CFOP_OK) {
        return ret;
    }
    return emit_two_mapped_moves(face1, suffix1, face2, suffix2,
                                 orientation, output, output_size);
}

int cfop_adapt_formula(const char *input_formula,
                       cfop_orientation_t *orientation,
                       cfop_formula_result_t *result)
{
    if (input_formula == NULL || orientation == NULL || result == NULL) {
        return CFOP_ERR_ARG;
    }

    memset(result, 0, sizeof(*result));
    orientation_to_string(orientation, result->orientation_before);

    const char *p = input_formula;
    cfop_token_t token;
    while (1) {
        int parsed = parse_token(&p, &token);
        if (parsed == 1) {
            break;
        }
        if (parsed != CFOP_OK) {
            return parsed;
        }

        int ret = append_token(result->human_formula, sizeof(result->human_formula),
                               token.face, token.suffix);
        if (ret != CFOP_OK) {
            return ret;
        }

        if (token.face == 'M' || token.face == 'E' || token.face == 'S') {
            ret = handle_slice_move(token, orientation,
                                    result->robot_formula, sizeof(result->robot_formula));
        } else if (token.face >= 'A' && token.face <= 'Z') {
            ret = emit_mapped_move(token.face, token.suffix, orientation,
                                   result->robot_formula, sizeof(result->robot_formula));
        } else if (token.face == 'x' || token.face == 'y' || token.face == 'z') {
            ret = apply_rotation(orientation, token.face, token.suffix);
        } else {
            ret = handle_wide_move(token, orientation,
                                   result->robot_formula, sizeof(result->robot_formula));
        }
        if (ret != CFOP_OK) {
            return ret;
        }
    }

    orientation_to_string(orientation, result->orientation_after);
    return CFOP_OK;
}

static int cube_from_facelets(cfop_cube_t *cube, const char *facelets)
{
    if (cube == NULL || cfop_validate_facelets(facelets) != CFOP_OK) {
        return CFOP_ERR_FACELETS;
    }

    memset(cube, 0, sizeof(*cube));
    for (int i = 0; i < 12; i++) {
        int a = EDGE_TO_FACE[i][0];
        int b = EDGE_TO_FACE[i][1];
        int found = -1;
        for (int j = 0; j < 24; j++) {
            if (EDGE_INDEX[j][0] == facelets[a] && EDGE_INDEX[j][1] == facelets[b]) {
                found = j;
                break;
            }
        }
        if (found < 0) {
            return CFOP_ERR_FACELETS;
        }
        cube->ep[i] = (uint8_t)(found % 12);
        cube->er[i] = (uint8_t)(found / 12);
    }

    for (int i = 0; i < 8; i++) {
        int a = CORNER_TO_FACE[i][0];
        int b = CORNER_TO_FACE[i][1];
        int c = CORNER_TO_FACE[i][2];
        int found = -1;
        for (int j = 0; j < 24; j++) {
            if (CORNER_INDEX[j][0] == facelets[a] &&
                CORNER_INDEX[j][1] == facelets[b] &&
                CORNER_INDEX[j][2] == facelets[c]) {
                found = j;
                break;
            }
        }
        if (found < 0) {
            return CFOP_ERR_FACELETS;
        }
        cube->cp[i] = (uint8_t)(found % 8);
        cube->cr[i] = (uint8_t)(found / 8);
    }
    return CFOP_OK;
}

static void cube_to_facelets(const cfop_cube_t *cube, char *facelets)
{
    memset(facelets, 0, CFOP_FACELETS_LEN + 1);
    facelets[4] = 'U';
    facelets[13] = 'R';
    facelets[22] = 'F';
    facelets[31] = 'D';
    facelets[40] = 'L';
    facelets[49] = 'B';

    for (int i = 0; i < 12; i++) {
        const char *edge = EDGE_INDEX[cube->ep[i] + cube->er[i] * 12];
        facelets[EDGE_TO_FACE[i][0]] = edge[0];
        facelets[EDGE_TO_FACE[i][1]] = edge[1];
    }
    for (int i = 0; i < 8; i++) {
        const char *corner = CORNER_INDEX[cube->cp[i] + cube->cr[i] * 8];
        facelets[CORNER_TO_FACE[i][0]] = corner[0];
        facelets[CORNER_TO_FACE[i][1]] = corner[1];
        facelets[CORNER_TO_FACE[i][2]] = corner[2];
    }
    facelets[CFOP_FACELETS_LEN] = '\0';
}

static void cube_route(cfop_cube_t *cube, cfop_move_t move)
{
    uint8_t ep[12], er[12], cp[8], cr[8];
    for (int i = 0; i < 12; i++) {
        ep[i] = cube->ep[ROUTE_TAB_EP[move][i]];
        er[i] = cube->er[ROUTE_TAB_EP[move][i]] ^ ROUTE_TAB_ER[move][i];
    }
    for (int i = 0; i < 8; i++) {
        cp[i] = cube->cp[ROUTE_TAB_CP[move][i]];
        cr[i] = (uint8_t)((cube->cr[ROUTE_TAB_CP[move][i]] + ROUTE_TAB_CR[move][i]) % 3);
    }
    memcpy(cube->ep, ep, sizeof(ep));
    memcpy(cube->er, er, sizeof(er));
    memcpy(cube->cp, cp, sizeof(cp));
    memcpy(cube->cr, cr, sizeof(cr));
}

static int move_from_token(cfop_token_t token, cfop_move_t *move)
{
    int base = -1;
    switch (token.face) {
    case 'L': base = MOVE_L; break;
    case 'R': base = MOVE_R; break;
    case 'U': base = MOVE_U; break;
    case 'D': base = MOVE_D; break;
    case 'F': base = MOVE_F; break;
    case 'B': base = MOVE_B; break;
    default:
        return CFOP_ERR_TOKEN;
    }
    if (token.suffix == '\'') {
        base += 1;
    } else if (token.suffix == '2') {
        base += 2;
    }
    *move = (cfop_move_t)base;
    return CFOP_OK;
}

int cfop_apply_robot_formula(const char from[CFOP_FACELETS_LEN + 1],
                             const char *formula,
                             char to[CFOP_FACELETS_LEN + 1])
{
    if (from == NULL || formula == NULL || to == NULL) {
        return CFOP_ERR_ARG;
    }

    cfop_cube_t cube;
    int ret = cube_from_facelets(&cube, from);
    if (ret != CFOP_OK) {
        return ret;
    }

    const char *p = formula;
    cfop_token_t token;
    while (1) {
        int parsed = parse_token(&p, &token);
        if (parsed == 1) {
            break;
        }
        if (parsed != CFOP_OK) {
            return parsed;
        }
        if (token.face < 'A' || token.face > 'Z') {
            return CFOP_ERR_TOKEN;
        }
        cfop_move_t move;
        ret = move_from_token(token, &move);
        if (ret != CFOP_OK) {
            return ret;
        }
        cube_route(&cube, move);
    }

    cube_to_facelets(&cube, to);
    return CFOP_OK;
}

int cfop_verify_robot_formula(const char from[CFOP_FACELETS_LEN + 1],
                              const char *formula,
                              const char expected[CFOP_FACELETS_LEN + 1])
{
    char actual[CFOP_FACELETS_LEN + 1];
    int ret = cfop_apply_robot_formula(from, formula, actual);
    if (ret != CFOP_OK) {
        return ret;
    }
    return strcmp(actual, expected) == 0 ? CFOP_OK : CFOP_ERR_UNSOLVED;
}

int cfop_check_facelets(const char facelets[CFOP_FACELETS_LEN + 1],
                        cfop_facelets_check_t *check)
{
    if (check == NULL) {
        return CFOP_ERR_ARG;
    }
    memset(check, 0, sizeof(*check));
    if (facelets == NULL) {
        check->status = CFOP_ERR_ARG;
        return check->status;
    }

    int ret = cfop_validate_facelets(facelets);
    if (ret != CFOP_OK) {
        check->status = ret;
        return ret;
    }

    memcpy(check->robot_facelets, facelets, CFOP_FACELETS_LEN + 1);
    ret = cfop_robot_to_solver_facelets(facelets, check->solver_facelets);
    if (ret != CFOP_OK) {
        check->status = ret;
        return ret;
    }

    check->facelets_valid = 1;
    check->status = CFOP_OK;
    return CFOP_OK;
}

int cfop_check_formula(const char *formula,
                       const char from[CFOP_FACELETS_LEN + 1],
                       const char expected[CFOP_FACELETS_LEN + 1],
                       cfop_formula_check_t *check)
{
    if (check == NULL) {
        return CFOP_ERR_ARG;
    }
    memset(check, 0, sizeof(*check));
    if (formula == NULL) {
        check->status = CFOP_ERR_ARG;
        return check->status;
    }

    cfop_orientation_t orientation;
    cfop_orientation_identity(&orientation);
    int ret = cfop_adapt_formula(formula, &orientation, &check->formula);
    if (ret != CFOP_OK) {
        check->status = ret;
        return ret;
    }
    check->formula_valid = 1;

    if (from == NULL) {
        check->status = CFOP_OK;
        return CFOP_OK;
    }

    ret = cfop_validate_facelets(from);
    if (ret != CFOP_OK) {
        check->status = ret;
        return ret;
    }
    memcpy(check->from_facelets, from, CFOP_FACELETS_LEN + 1);

    ret = cfop_apply_robot_formula(from, check->formula.robot_formula, check->actual_facelets);
    if (ret != CFOP_OK) {
        check->status = ret;
        return ret;
    }
    check->apply_valid = 1;

    if (expected != NULL) {
        ret = cfop_validate_facelets(expected);
        if (ret != CFOP_OK) {
            check->status = ret;
            return ret;
        }
        memcpy(check->expected_facelets, expected, CFOP_FACELETS_LEN + 1);
        check->verified = strcmp(check->actual_facelets, expected) == 0;
        if (!check->verified) {
            check->status = CFOP_ERR_UNSOLVED;
            return check->status;
        }
    }

    check->status = CFOP_OK;
    return CFOP_OK;
}

static int self_test_formula(const char *formula, const char *expected_robot)
{
    static EXT_RAM_BSS_ATTR cfop_formula_check_t check;
    int ret = cfop_check_formula(formula, NULL, NULL, &check);
    if (ret != CFOP_OK) {
        return ret;
    }
    return strcmp(check.formula.robot_formula, expected_robot) == 0
        ? CFOP_OK
        : CFOP_ERR_UNSOLVED;
}

static int self_test_formula_with_orientation(const char *formula,
                                              const char initial_map[6],
                                              const char *expected_robot)
{
    cfop_orientation_t orientation;
    cfop_orientation_identity(&orientation);
    memcpy(orientation.formula_to_robot, initial_map, 6);

    static EXT_RAM_BSS_ATTR cfop_formula_result_t result;
    int ret = cfop_adapt_formula(formula, &orientation, &result);
    if (ret != CFOP_OK) {
        return ret;
    }
    return strcmp(result.robot_formula, expected_robot) == 0
        ? CFOP_OK
        : CFOP_ERR_UNSOLVED;
}

int cfop_adapter_self_test(void)
{
    char solver_facelets[CFOP_FACELETS_LEN + 1];
    char robot_facelets[CFOP_FACELETS_LEN + 1];
    int ret = cfop_robot_to_solver_facelets(CFOP_SOLVED_FACELETS, solver_facelets);
    if (ret != CFOP_OK) {
        return ret;
    }
    ret = cfop_solver_to_robot_facelets(solver_facelets, robot_facelets);
    if (ret != CFOP_OK) {
        return ret;
    }
    if (strcmp(robot_facelets, CFOP_SOLVED_FACELETS) != 0) {
        return CFOP_ERR_UNSOLVED;
    }

    ret = self_test_formula("Rprime U R Uprime", "R' U R U'");
    if (ret != CFOP_OK) {
        return ret;
    }

    ret = self_test_formula("d", "U");
    if (ret != CFOP_OK) {
        return ret;
    }

    ret = self_test_formula("d Lprime D L Dprime L dprime",
                            "U B' D B D' B U'");
    if (ret != CFOP_OK) {
        return ret;
    }

    static const char f2l_orientation_before_d[6] = {'D', 'F', 'R', 'U', 'B', 'L'};
    ret = self_test_formula_with_orientation("d Lprime Uprime L",
                                             f2l_orientation_before_d,
                                             "D L' D' L");
    if (ret != CFOP_OK) {
        return ret;
    }

    static EXT_RAM_BSS_ATTR cfop_formula_check_t inverse_check;
    ret = cfop_check_formula("R U Rprime Uprime",
                             CFOP_SOLVED_FACELETS,
                             CFOP_SOLVED_FACELETS,
                             &inverse_check);
    if (ret != CFOP_ERR_UNSOLVED || !inverse_check.apply_valid) {
        return CFOP_ERR_UNSOLVED;
    }

    static EXT_RAM_BSS_ATTR cfop_formula_check_t solved_check;
    ret = cfop_check_formula("R U Rprime Uprime U R Uprime Rprime",
                             CFOP_SOLVED_FACELETS,
                             NULL,
                             &solved_check);
    if (ret != CFOP_OK || !solved_check.apply_valid) {
        return ret == CFOP_OK ? CFOP_ERR_UNSOLVED : ret;
    }
    return CFOP_OK;
}
