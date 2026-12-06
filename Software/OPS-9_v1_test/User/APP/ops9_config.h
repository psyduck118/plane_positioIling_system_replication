#ifndef OPS9_CONFIG_H
#define OPS9_CONFIG_H

/* Initial coefficients from the measured 2210 counts per 100 mm.
 * Each axis can be calibrated separately, including its sign. */
#define OPS9_X_MM_PER_COUNT (100.0f / 2210.0f)
#define OPS9_Y_MM_PER_COUNT (100.0f / 2210.0f)

/* Directions in the black body frame, counterclockwise from black +X.
 * Blue +X points up/right and blue +Y points down/right in the assembly sketch.
 * X/Y encoder channels are assumed to match the corresponding blue axes. */
#define OPS9_X_DIRECTION_DEG 45.0f
#define OPS9_Y_DIRECTION_DEG (-45.0f)
#define OPS9_YAW_SIGN 1.0f
#define OPS9_INITIAL_HEADING_DEG 0.0f

/* Signed mm traveled by each wheel per radian of positive in-place rotation.
 * Zero assumes both measuring lines intersect the desired tracking origin. */
#define OPS9_X_ROTATION_MM_PER_RAD 0.0f
#define OPS9_Y_ROTATION_MM_PER_RAD 0.0f

#endif
