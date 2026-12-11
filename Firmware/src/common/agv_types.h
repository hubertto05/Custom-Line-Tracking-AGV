/**
 * @file agv_types.h
 * @brief Small shared types. Wheels are always named by side (LEFT/RIGHT),
 *        never by schematic index (M1/M2, ENC1/ENC2 are on opposite sides).
 */
#ifndef AGV_TYPES_H
#define AGV_TYPES_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    WHEEL_LEFT = 0,  /**< motor U2/J8 (M1), encoder J5 (ENC2) */
    WHEEL_RIGHT = 1, /**< motor U15/J9 (M2), encoder J4 (ENC1) */
    WHEEL_COUNT = 2
} wheel_id_t;

/** Which part of the line array is used to compute the lateral error. */
typedef enum {
    LINE_MODE_FULL = 0,  /**< centroid of all 5 sensors */
    LINE_MODE_LEFT = 1,  /**< leftmost dark cluster (red branch, left of heading) */
    LINE_MODE_RIGHT = 2  /**< rightmost dark cluster (blue branch) */
} line_mode_t;

typedef enum {
    CARGO_COLOR_NONE = 0, /**< empty tray / nothing recognised */
    CARGO_COLOR_RED = 1,
    CARGO_COLOR_BLUE = 2,
    CARGO_COLOR_UNKNOWN = 3 /**< something present but not classified */
} cargo_color_t;

#endif /* AGV_TYPES_H */
