#pragma once

#include <stddef.h>

#define CFOP_FACELETS_LEN 54
#define CFOP_FORMULA_LEN 2048
#define CFOP_ORIENTATION_LEN 48

#define CFOP_OK 0
#define CFOP_ERR_ARG -1
#define CFOP_ERR_FACELETS -2
#define CFOP_ERR_TOKEN -3
#define CFOP_ERR_OUTPUT -4
#define CFOP_ERR_UNSOLVED -5

#define CFOP_SOLVED_FACELETS "UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB"

typedef struct {
    char formula_to_robot[6];
} cfop_orientation_t;

typedef struct {
    char human_formula[CFOP_FORMULA_LEN];
    char robot_formula[CFOP_FORMULA_LEN];
    char orientation_before[CFOP_ORIENTATION_LEN];
    char orientation_after[CFOP_ORIENTATION_LEN];
} cfop_formula_result_t;

typedef struct {
    int status;
    int facelets_valid;
    char robot_facelets[CFOP_FACELETS_LEN + 1];
    char solver_facelets[CFOP_FACELETS_LEN + 1];
} cfop_facelets_check_t;

typedef struct {
    int status;
    int formula_valid;
    int apply_valid;
    int verified;
    cfop_formula_result_t formula;
    char from_facelets[CFOP_FACELETS_LEN + 1];
    char expected_facelets[CFOP_FACELETS_LEN + 1];
    char actual_facelets[CFOP_FACELETS_LEN + 1];
} cfop_formula_check_t;

void cfop_orientation_identity(cfop_orientation_t *orientation);
int cfop_validate_facelets(const char facelets[CFOP_FACELETS_LEN + 1]);
int cfop_robot_to_solver_facelets(const char robot_facelets[CFOP_FACELETS_LEN + 1],
                                  char solver_facelets[CFOP_FACELETS_LEN + 1]);
int cfop_solver_to_robot_facelets(const char solver_facelets[CFOP_FACELETS_LEN + 1],
                                  char robot_facelets[CFOP_FACELETS_LEN + 1]);
int cfop_adapt_formula(const char *input_formula,
                       cfop_orientation_t *orientation,
                       cfop_formula_result_t *result);
int cfop_apply_robot_formula(const char from[CFOP_FACELETS_LEN + 1],
                             const char *formula,
                             char to[CFOP_FACELETS_LEN + 1]);
int cfop_verify_robot_formula(const char from[CFOP_FACELETS_LEN + 1],
                              const char *formula,
                              const char expected[CFOP_FACELETS_LEN + 1]);
int cfop_check_facelets(const char facelets[CFOP_FACELETS_LEN + 1],
                        cfop_facelets_check_t *check);
int cfop_check_formula(const char *formula,
                       const char from[CFOP_FACELETS_LEN + 1],
                       const char expected[CFOP_FACELETS_LEN + 1],
                       cfop_formula_check_t *check);
int cfop_adapter_self_test(void);
