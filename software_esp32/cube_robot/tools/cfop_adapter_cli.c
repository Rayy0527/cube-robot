#include <stdio.h>
#include <string.h>

#include "../main/cfop_adapter.h"

static void print_usage(const char *argv0)
{
    printf("Usage:\n");
    printf("  %s --formula \"Rprime d L2\" [--from FACELETS] [--expect FACELETS]\n", argv0);
    printf("  %s --facelets FACELETS\n", argv0);
    printf("  %s --self-test\n", argv0);
}

static const char *arg_value(int argc, char **argv, const char *name)
{
    for (int i = 1; i < argc - 1; i++) {
        if (strcmp(argv[i], name) == 0) {
            return argv[i + 1];
        }
    }
    return NULL;
}

int main(int argc, char **argv)
{
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--self-test") == 0) {
            int ret = cfop_adapter_self_test();
            printf("self_test=%s ret=%d\n", ret == CFOP_OK ? "true" : "false", ret);
            return ret == CFOP_OK ? 0 : 6;
        }
    }

    const char *formula = arg_value(argc, argv, "--formula");
    const char *from = arg_value(argc, argv, "--from");
    const char *expect = arg_value(argc, argv, "--expect");
    const char *facelets = arg_value(argc, argv, "--facelets");

    if (argc < 3 || (formula == NULL && facelets == NULL)) {
        print_usage(argv[0]);
        return 1;
    }

    if (facelets != NULL) {
        cfop_facelets_check_t check;
        int ret = cfop_check_facelets(facelets, &check);
        if (ret != CFOP_OK) {
            printf("facelets_valid=false ret=%d\n", ret);
            return 2;
        }
        printf("facelets_valid=true\n");
        printf("robot_facelets=%s\n", check.robot_facelets);
        printf("solver_facelets=%s\n", check.solver_facelets);
    }

    if (formula != NULL) {
        cfop_formula_check_t check;
        int ret = cfop_check_formula(formula, from, expect, &check);
        if (ret != CFOP_OK) {
            printf("check_ok=false ret=%d\n", ret);
            if (check.formula_valid) {
                printf("human_formula=%s\n", check.formula.human_formula);
                printf("robot_formula=%s\n", check.formula.robot_formula);
                if (check.apply_valid) {
                    printf("actual_facelets=%s\n", check.actual_facelets);
                }
            }
            return ret == CFOP_ERR_UNSOLVED ? 5 : 3;
        }
        printf("check_ok=true\n");
        printf("formula_valid=%s\n", check.formula_valid ? "true" : "false");
        printf("human_formula=%s\n", check.formula.human_formula);
        printf("robot_formula=%s\n", check.formula.robot_formula);
        printf("orientation_before=%s\n", check.formula.orientation_before);
        printf("orientation_after=%s\n", check.formula.orientation_after);

        if (check.apply_valid) {
            printf("apply_ok=true\n");
            printf("actual_facelets=%s\n", check.actual_facelets);
        }
        if (expect != NULL) {
            printf("verified=%s\n", check.verified ? "true" : "false");
        }
    }

    return 0;
}
