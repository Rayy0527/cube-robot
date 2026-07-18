#pragma once

#include <stdbool.h>

#define CFOP_STAGE_LEN 2048
#define CFOP_FULL_LEN 6144

#define CFOP_SOLVER_OK 0
#define CFOP_SOLVER_ERR_ARG -1
#define CFOP_SOLVER_ERR_FACELETS -2
#define CFOP_SOLVER_ERR_TABLES -3
#define CFOP_SOLVER_ERR_VALIDATE -4
#define CFOP_SOLVER_ERR_CROSS -5
#define CFOP_SOLVER_ERR_F2L -6
#define CFOP_SOLVER_ERR_OLL -7
#define CFOP_SOLVER_ERR_PLL -8
#define CFOP_SOLVER_ERR_ADAPT -9

typedef struct {
    int status;
    bool solved_input;
    bool facelets_valid;
    bool cfop_solved;
    char normalized_facelets[55];
    char normalization_map[64];
    char cross[CFOP_STAGE_LEN];
    char f2l[CFOP_STAGE_LEN];
    char oll[CFOP_STAGE_LEN];
    char pll[CFOP_STAGE_LEN];
    char full_formula[CFOP_FULL_LEN];
    char cross_robot[CFOP_STAGE_LEN];
    char f2l_robot[CFOP_STAGE_LEN];
    char oll_robot[CFOP_STAGE_LEN];
    char pll_robot[CFOP_STAGE_LEN];
    char full_formula_robot[CFOP_FULL_LEN];
} cfop_solver_result_t;

int cfop_solver_solve_facelets(const char facelets[55], cfop_solver_result_t *result);
int cfop_solver_normalize_camera_facelets(const char facelets[55],
                                          const char white_green_pos[3],
                                          char normalized[55]);
int cfop_solver_normalization_self_test(void);
int cfop_solver_solve_camera_facelets(const char facelets[55],
                                      const char white_green_pos[3],
                                      cfop_solver_result_t *result);
