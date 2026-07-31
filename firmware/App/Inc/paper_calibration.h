#ifndef PAPER_CALIBRATION_H
#define PAPER_CALIBRATION_H

#include <stdbool.h>
#include <stdint.h>

#define PAPER_A4_WIDTH_MM 297.0f
#define PAPER_A4_HEIGHT_MM 210.0f
#define PAPER_CORNER_MASK(corner) ((uint8_t)(1u << (uint8_t)(corner)))
#define PAPER_CORNER_MASK_ALL ((uint8_t)0x0Fu)

typedef enum {
    PAPER_CORNER_LB = 0,
    PAPER_CORNER_RB,
    PAPER_CORNER_RT,
    PAPER_CORNER_LT,
    PAPER_CORNER_COUNT
} paper_corner_t;

typedef struct {
    float x_mm;
    float y_mm;
} paper_point_t;

typedef enum {
    PAPER_FIT_OK = 0,
    PAPER_FIT_INCOMPLETE,
    PAPER_FIT_CORNER_ORDER,
    PAPER_FIT_SCALE,
    PAPER_FIT_ERROR
} paper_fit_result_t;

typedef struct {
    paper_point_t arm_corners[PAPER_CORNER_COUNT];
    uint8_t captured_mask;
    bool fitted;
    float a;
    float b;
    float tx_mm;
    float ty_mm;
    float scale;
    float rotation_deg;
    float rms_error_mm;
    float max_error_mm;
} paper_calibration_t;

void paper_calibration_reset(paper_calibration_t *calibration);
bool paper_calibration_capture(paper_calibration_t *calibration,
                               paper_corner_t corner, paper_point_t arm_point);
paper_fit_result_t paper_calibration_fit(paper_calibration_t *calibration);
bool paper_calibration_transform(const paper_calibration_t *calibration,
                                 float paper_x_mm, float paper_y_mm,
                                 paper_point_t *arm_point);
bool paper_calibration_contains(float paper_x_mm, float paper_y_mm);
const char *paper_corner_name(paper_corner_t corner);

#endif
