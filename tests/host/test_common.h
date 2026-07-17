#ifndef TEST_COMMON_H
#define TEST_COMMON_H

#include <math.h>
#include <stdio.h>

#define ASSERT_TRUE(condition)                                                      \
    do {                                                                            \
        if (!(condition)) {                                                          \
            fprintf(stderr, "%s:%d: FAIL: ASSERT_TRUE(%s)\n",                    \
                    __FILE__, __LINE__, #condition);                                 \
            return 1;                                                               \
        }                                                                           \
    } while (0)

#define ASSERT_EQ_INT(expected, actual)                                              \
    do {                                                                            \
        const int test_expected_value = (expected);                                  \
        const int test_actual_value = (actual);                                      \
        if (test_expected_value != test_actual_value) {                              \
            fprintf(stderr, "%s:%d: FAIL: expected %d, got %d\n",                 \
                    __FILE__, __LINE__, test_expected_value, test_actual_value);      \
            return 1;                                                               \
        }                                                                           \
    } while (0)

#define ASSERT_NEAR(expected, actual, tolerance)                                     \
    do {                                                                            \
        const double test_expected_value = (double)(expected);                       \
        const double test_actual_value = (double)(actual);                           \
        const double test_tolerance_value = (double)(tolerance);                     \
        const double test_difference = test_actual_value - test_expected_value;      \
        if (!isfinite(test_expected_value) ||                                        \
            !isfinite(test_actual_value) ||                                          \
            !isfinite(test_tolerance_value) ||                                       \
            !isfinite(test_difference) ||                                            \
            test_tolerance_value < 0.0 ||                                             \
            test_difference < -test_tolerance_value ||                               \
            test_difference > test_tolerance_value) {                                \
            fprintf(stderr, "%s:%d: FAIL: expected %.17g +/- %.17g, got %.17g\n", \
                    __FILE__, __LINE__, test_expected_value,                         \
                    test_tolerance_value, test_actual_value);                         \
            return 1;                                                               \
        }                                                                           \
    } while (0)

#endif
