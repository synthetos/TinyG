/*
 * N112: prospective numeric-range checks. No queue, model, hardware or persistent
 * state is changed here. Positions and offsets are in machine mm/degrees.
 */
#include "tinyg.h"
#include "config.h"
#include "canonical_machine.h"
#include "stepper.h"
#include "switch.h"
#include "util.h"
#include "coordinate_range.h"

bool nr_axis_valid(uint8_t axis, float position)
{
    if (!fp_bounded_at(&position, MAX_GEOMETRY_COORDINATE)) return false;
    for (uint8_t m=0; m<MOTORS; m++) {
        if (st_cfg.mot[m].motor_map != axis) continue;
        float steps = position * st_cfg.mot[m].steps_per_unit;
        if ((fp_bits(steps) & 0x7fffffffUL) >= fp_bits(MAX_POSITION_STEPS)) return false;
    }
    return true;
}

bool nr_offset_valid(uint8_t axis, float offset)
{
    return nr_axis_valid(axis, offset) &&
        nr_axis_valid(axis, offset + (cm.gmx.origin_offset_enable ? cm.gmx.origin_offset[axis] : 0) + cm.gmx.tool_offset[axis]);
}

stat_t nr_position_valid(const float position[])
{
    for (uint8_t a=0; a<AXES; a++) {
        if (!nr_axis_valid(a, position[a])) return STAT_INPUT_VALUE_RANGE_ERROR;
    }
    return STAT_OK;
}

/* Include every possible switch-triggered stop, initial clear, latch and zero
 * backoff. A search can stop anywhere along its leg. Axis modes use the same
 * mm-to-degree conversion as _calc_ABC; homing itself selects millimeters. */
stat_t nr_homing_valid(void)
{
    ritorno(nr_position_valid(cm.gmx.position));
    for (uint8_t a=0; a<AXES; a++) {
        if (!cm.gf.target[a]) continue;
        float distance = fabs(cm.a[a].travel_max - cm.a[a].travel_min) + cm.a[a].latch_backoff;
        if (fp_EQ(cm.a[a].travel_min, cm.a[a].travel_max) && cm.a[a].axis_mode == AXIS_RADIUS)
            distance = 2*M_PI*cm.a[a].radius;
        float back = fabs(cm.a[a].latch_backoff);
        float zero = cm.a[a].zero_backoff;
        float low = -back, high = back;
        if (get_switch_mode(MIN_SWITCH(a)) & SW_HOMING_BIT) {
            low -= distance;
            high += back;
            low += min(0, zero); high += max(0, zero);
        } else {
            high += distance;
            low -= back;
            low -= max(0, zero); high -= min(0, zero);
        }
        if (a >= AXIS_A && cm.a[a].axis_mode == AXIS_RADIUS) {
            float scale = 360 / (2*M_PI*cm.a[a].radius);
            low *= scale; high *= scale;
        }
        if (!nr_axis_valid(a, cm.gmx.position[a]+low) ||
            !nr_axis_valid(a, cm.gmx.position[a]+high)) return STAT_INPUT_VALUE_RANGE_ERROR;
    }
    return STAT_OK;
}

static float _nr_units(float value, uint8_t axis, uint8_t units)
{
    return axis < AXIS_A && units == INCHES ? value*MM_PER_INCH : value;
}

/* Same angular convention as plan_arc: axis 0 = sin(theta), axis 1 = cos(theta).
 * Only cardinal points in the commanded sweep are tested, not the whole circle. */
static bool _nr_sweeps(float theta, float travel, float angle)
{
    if (fabs(travel) >= 2*M_PI) return true;
    float low = travel >= 0 ? theta : theta+travel;
    float d = angle-low;
    while (d < 0) d += 2*M_PI;
    while (d >= 2*M_PI) d -= 2*M_PI;
    return d <= fabs(travel);
}

static __attribute__((noinline)) stat_t _nr_arc(const float target[], const float work[], uint8_t units)
{
    uint8_t plane = cm.gf.select_plane ? cm.gn.select_plane : cm.gm.select_plane;
    uint8_t a = plane == CANON_PLANE_XZ ? AXIS_Z : plane == CANON_PLANE_YZ ? AXIS_Y : AXIS_X;
    uint8_t b = plane == CANON_PLANE_XZ ? AXIS_X : plane == CANON_PLANE_YZ ? AXIS_Z : AXIS_Y;
    float x = target[a]-cm.gmx.position[a], y = target[b]-cm.gmx.position[b];
    float ox, oy, radius;
    bool cw = cm.gn.motion_mode == MOTION_MODE_CW_ARC;
    if (cm.gf.arc_radius) {
        radius = _nr_units(cm.gn.arc_radius, AXIS_X, units);
        float disc = 4*radius*radius - x*x-y*y;
        float chord = hypotf(x,y);
        if (!(chord > 0)) return STAT_OK; // existing arc semantic error, not a range failure
        float h = disc > 0 ? -sqrt(disc)/chord : 0;
        if (!cw) h = -h;
        if (radius < 0) h = -h;
        ox = (x-y*h)/2; oy = (y+x*h)/2;
        radius = fabs(radius);
    } else {
        ox = _nr_units(cm.gn.arc_offset[a], a, units);
        oy = _nr_units(cm.gn.arc_offset[b], b, units);
        uint8_t mode = cm.gf.arc_distance_mode ? cm.gn.arc_distance_mode : cm.gm.arc_distance_mode;
        if (mode == ABSOLUTE_MODE) {
            if (!(cm.gf.arc_offset[a] && cm.gf.arc_offset[b])) return STAT_OK;
            ox += work[a]-cm.gmx.position[a]; oy += work[b]-cm.gmx.position[b];
        } else if (!(cm.gf.arc_offset[a] || cm.gf.arc_offset[b])) return STAT_OK;
        radius = hypotf(ox,oy);
    }
    if (!isfinite(radius) || !isfinite(ox) || !isfinite(oy)) return STAT_INPUT_VALUE_RANGE_ERROR;
    if (!(radius > 0)) return STAT_OK;
    float theta = atan2(-ox,-oy);
    float travel = atan2(x-ox,y-oy)-theta;
    if (!cm.gf.arc_radius && fp_ZERO(x) && fp_ZERO(y)) travel = cw ? 2*M_PI : -2*M_PI;
    else if (cw) { if (travel <= 0) travel += 2*M_PI; }
    else { if (travel > 0) travel -= 2*M_PI; }
    if (cm.gf.parameter) travel += (travel >= 0 ? 1 : -1)*2*M_PI*cm.gn.parameter;
    /* Match the generated center, including sin/cos rounding; adding the input
     * offsets directly could differ from the center used by segment generation. */
    float center[2] = {cm.gmx.position[a]-sin(theta)*radius,
                       cm.gmx.position[b]-cos(theta)*radius};
    for (uint8_t i=0; i<2; i++) {
        uint8_t axis = i ? b : a;
        float angle = i ? 0 : M_PI/2;
        if ((_nr_sweeps(theta,travel,angle) && !nr_axis_valid(axis,center[i]+radius)) ||
            (_nr_sweeps(theta,travel,angle+M_PI) && !nr_axis_valid(axis,center[i]-radius)))
            return STAT_INPUT_VALUE_RANGE_ERROR;
    }
    return STAT_OK;
}

stat_t nr_block_valid(void)
{
    uint8_t units = cm.gf.units_mode ? cm.gn.units_mode : cm.gm.units_mode;
    uint8_t coord = cm.gf.coord_system ? cm.gn.coord_system : cm.gm.coord_system;
    uint8_t distance = cm.gf.distance_mode ? cm.gn.distance_mode : cm.gm.distance_mode;
    uint8_t action = cm.gn.next_action;
    bool origins = cm.gmx.origin_offset_enable;
    bool motion = action == NEXT_ACTION_STRAIGHT_PROBE ||
                  action == NEXT_ACTION_GOTO_G28_POSITION || action == NEXT_ACTION_GOTO_G30_POSITION ||
                  (action == NEXT_ACTION_DEFAULT && !cm.gf.tool_offset_set &&
                   cm.gn.motion_mode != MOTION_MODE_CANCEL);
    bool any_axis = false;
    float target[AXES], work[AXES];
    if (action == NEXT_ACTION_RESET_ORIGIN_OFFSETS || action == NEXT_ACTION_SUSPEND_ORIGIN_OFFSETS)
        origins = false;
    if (action == NEXT_ACTION_RESUME_ORIGIN_OFFSETS || action == NEXT_ACTION_SET_ORIGIN_OFFSETS)
        origins = true;
    for (uint8_t a=0; a<AXES; a++) {
        float tool = cm.gf.tool_offset_cancel ? 0 : cm.gmx.tool_offset[a];
        float offset = cm.offset[coord][a];
        float origin = origins ? cm.gmx.origin_offset[a] : 0;
        float word = _nr_units(cm.gn.target[a],a,units);
        if (cm.gf.tool_offset_set && cm.gf.target[a]) tool = word;
        if (action == NEXT_ACTION_SET_ORIGIN_OFFSETS && cm.gf.target[a])
            origin = cm.gmx.position[a] - offset - tool - word;
        bool offset_change = cm.gf.tool_offset_set || cm.gf.tool_offset_cancel ||
            cm.gf.coord_system || action == NEXT_ACTION_SET_ORIGIN_OFFSETS ||
            action == NEXT_ACTION_RESET_ORIGIN_OFFSETS || action == NEXT_ACTION_SUSPEND_ORIGIN_OFFSETS ||
            action == NEXT_ACTION_RESUME_ORIGIN_OFFSETS;
        if (action == NEXT_ACTION_SET_COORD_DATA && cm.gf.target[a] &&
            cm.gf.L_word && cm.gf.parameter && (cm.gn.L_word == 2 || cm.gn.L_word == 20)) {
            if (cm.gn.parameter >= 0 && cm.gn.parameter <= COORD_SYSTEM_MAX) {
                uint8_t selected = cm.gn.parameter == 0 ? coord : (uint8_t)cm.gn.parameter;
                if (selected < G54) return STAT_OK;
                float value = cm.gn.L_word == 2 ? word : cm.gmx.position[a]-word-origin-tool;
                if (!nr_axis_valid(a,value) || !nr_axis_valid(a,value+origin+tool))
                    return STAT_INPUT_VALUE_RANGE_ERROR;
                if (selected == coord) { offset=value; offset_change=true; }
            }
        }
        work[a] = offset+origin+tool;
        if (offset_change && (!nr_axis_valid(a,offset) || !nr_axis_valid(a,origin) ||
                             !nr_axis_valid(a,tool) || !nr_axis_valid(a,work[a])))
            return STAT_INPUT_VALUE_RANGE_ERROR;
        target[a] = cm.gmx.position[a];
        if (!cm.gf.target[a]) continue;
        any_axis = true;
        if (action == NEXT_ACTION_SET_ABSOLUTE_ORIGIN) target[a] = word;
        else if (motion && cm.a[a].axis_mode != AXIS_DISABLED) {
            if (a >= AXIS_A && cm.a[a].axis_mode == AXIS_RADIUS) {
                word = cm.gn.target[a] * (units == INCHES ? MM_PER_INCH : 1);
                word = word * 360 / (2*M_PI*cm.a[a].radius);
            }
            bool absolute = distance == ABSOLUTE_MODE;
            target[a] = absolute ? word + (cm.gn.absolute_override ? 0 : offset+origin+(a < AXIS_A ? tool : 0)) : target[a]+word;
        }
    }
    if (action == NEXT_ACTION_SEARCH_HOME || action == NEXT_ACTION_HOMING_NO_SET)
        return nr_homing_valid();
    if (action == NEXT_ACTION_SET_ABSOLUTE_ORIGIN) return nr_position_valid(target);
    if (action == NEXT_ACTION_GOTO_G28_POSITION)
        ritorno(nr_position_valid(cm.gmx.g28_position));
    if (action == NEXT_ACTION_GOTO_G30_POSITION)
        ritorno(nr_position_valid(cm.gmx.g30_position));
    bool arc = action == NEXT_ACTION_DEFAULT && !cm.gf.tool_offset_set &&
        (cm.gn.motion_mode == MOTION_MODE_CW_ARC || cm.gn.motion_mode == MOTION_MODE_CCW_ARC);
    if (arc && !cm.gf.modals[MODAL_GROUP_G1] && !cm.gf.arc_radius &&
        !(cm.gf.arc_offset[0] || cm.gf.arc_offset[1] || cm.gf.arc_offset[2])) arc=false;
    if (arc && !(any_axis || cm.gf.arc_radius || cm.gf.parameter ||
        cm.gf.arc_offset[0] || cm.gf.arc_offset[1] || cm.gf.arc_offset[2])) arc=false;
    if (motion && (any_axis || arc || action == NEXT_ACTION_GOTO_G28_POSITION ||
                                      action == NEXT_ACTION_GOTO_G30_POSITION)) {
        ritorno(nr_position_valid(cm.gmx.position));
        ritorno(nr_position_valid(target));
        if (arc) ritorno(_nr_arc(target,work,units));
    }
    return STAT_OK;
}
