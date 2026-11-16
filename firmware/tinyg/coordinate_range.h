/* Numeric position limits are always on; they are not homing/soft limits. */
#ifndef COORDINATE_RANGE_H
#define COORDINATE_RANGE_H

/* Strictly below 2^23, binary32 absolute motor targets are spaced <= 0.5 step.
 * See N112: leave the existing 10% DDA reserve for displacement arithmetic,
 * waypoint snaps, <1 tick truncation and <=0.6 step following correction. */
#define MAX_POSITION_STEPS 8388608.0f

bool nr_axis_valid(uint8_t axis, float position);
bool nr_offset_valid(uint8_t axis, float offset);
stat_t nr_position_valid(const float position[]);
stat_t nr_homing_valid(void);
stat_t nr_block_valid(void);

#endif
