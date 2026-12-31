#include "motion_profile.h"
/*
 * stepper_config.c - motor configuration: microsteps, step geometry, motor settings and text output
 * This file is part of the TinyG project
 *
 * Copyright (c) 2010 - 2016 Alden S. Hart, Jr.
 * Copyright (c) 2013 - 2016 Robert Giseburt
 *
 * This file ("the software") is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License, version 2 as published by the
 * Free Software Foundation. You should have received a copy of the GNU General Public
 * License, version 2 along with the software.  If not, see <http://www.gnu.org/licenses/>.
 *
 * As a special exception, you may use this file as part of a software library without
 * restriction. Specifically, if other files instantiate templates or use macros or
 * inline functions from this file, or you compile this file and link it with  other
 * files to produce an executable, this file does not by itself cause the resulting
 * executable to be covered by the GNU General Public License. This exception does not
 * however invalidate any other reasons why the executable file might be covered by the
 * GNU General Public License.
 *
 * THE SOFTWARE IS DISTRIBUTED IN THE HOPE THAT IT WILL BE USEFUL, BUT WITHOUT ANY
 * WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES
 * OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT
 * SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF
 * OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */
/*	The motor power state (st_get_pwr, me, md, mt) stays in stepper.c with the energize logic.
 */

#include "tinyg.h"
#include "config.h"
#include "stepper.h"
#include "encoder.h"
#include "planner.h"
#include "feedlimit.h"
#include "runtime.h"			// rt.job (feed-limit advisor step 3)
#include "canonical_machine.h"
#include "report.h"
#include "hardware.h"
#include "text_parser.h"
#include "util.h"
#include "settings.h"

/*
 * _set_hw_microsteps() - set microsteps in hardware
 *
 *	For now the microsteps is the same as the microsteps (1,2,4,8)
 *	This may change if microstep morphing is implemented.
 */

static void _set_hw_microsteps(const uint8_t motor, const uint8_t microsteps)
{
#ifdef __AVR
	if (microsteps == 8) {
		hw.st_port[motor]->OUTSET = MICROSTEP_BIT_0_bm;
		hw.st_port[motor]->OUTSET = MICROSTEP_BIT_1_bm;
	} else if (microsteps == 4) {
		hw.st_port[motor]->OUTCLR = MICROSTEP_BIT_0_bm;
		hw.st_port[motor]->OUTSET = MICROSTEP_BIT_1_bm;
	} else if (microsteps == 2) {
		hw.st_port[motor]->OUTSET = MICROSTEP_BIT_0_bm;
		hw.st_port[motor]->OUTCLR = MICROSTEP_BIT_1_bm;
	} else if (microsteps == 1) {
		hw.st_port[motor]->OUTCLR = MICROSTEP_BIT_0_bm;
		hw.st_port[motor]->OUTCLR = MICROSTEP_BIT_1_bm;
	}
#endif // __AVR
}


/***********************************************************************************
 * CONFIGURATION AND INTERFACE FUNCTIONS
 * Functions to get and set variables from the cfgArray table
 ***********************************************************************************/

/* HELPERS
 * _get_motor() - helper to return motor number as an index
 */

static int8_t _get_motor(const nvObj_t *nv)
{
    return ((nv->group[0] ? nv->group[0] : nv->token[0]) - 0x31);
}

/*
 * st_motor_is_rotary() - the motor of a motor row ($Ntr...) drives A, B or C
 *
 *	Its travel per revolution is then in degrees, so G20 must not convert it (N71).
 */
bool st_motor_is_rotary(const nvObj_t *nv)
{
    int8_t m = _get_motor(nv);
    return ((m >= 0) && (m < MOTORS) && (st_cfg.mot[m].motor_map >= AXIS_A) && (st_cfg.mot[m].motor_map <= AXIS_C));
}

/*
 * _set_motor_steps_per_unit() - what it says
 * This function will need to be rethought if microstep morphing is implemented
 */

// Reject geometry that is nonfinite or cannot run even at the smallest usable
// G94 feed (EPSILON units/min). Actual move rates are limited separately.
static bool _motor_geometry_valid(float angle, float travel, uint32_t microsteps)
{
    float product = travel * angle;
    float steps = (360.0f * microsteps) / product;
    float units = product / (360.0f * microsteps);
    return isfinite(steps) && (steps > 0) &&
        (steps <= (0.9f * FREQUENCY_DDA * 60.0f / EPSILON)) &&
        isfinite(units) && (units > 0);
}

static void _set_motor_steps_per_unit(nvObj_t *nv)
{
	uint8_t m = _get_motor(nv);
	st_cfg.mot[m].units_per_step = (st_cfg.mot[m].travel_rev * st_cfg.mot[m].step_angle) / (360.0f * st_cfg.mot[m].microsteps); // unused
    st_cfg.mot[m].steps_per_unit = (360.0f * st_cfg.mot[m].microsteps) / (st_cfg.mot[m].travel_rev * st_cfg.mot[m].step_angle);
	stepper_reset();
    st_refresh_move_time();
}

/* PER-MOTOR FUNCTIONS
 * st_set_sa() - set motor step angle
 * st_set_tr() - set travel per motor revolution
 * st_set_mi() - set motor microsteps
 * st_set_pm() - set motor power mode
 */

stat_t st_set_sa(nvObj_t *nv)			// motor step angle
{
    if (st_configuration_busy()) {
        return (STAT_COMMAND_NOT_ACCEPTED);
    }
	if (!(nv->value_flt > 0) || !isfinite(nv->value_flt)) {	// 0 or less made steps/unit infinite or negative (E158)
		return (STAT_INPUT_LESS_THAN_MIN_VALUE);
	}

    uint8_t m = _get_motor(nv);
    if (!_motor_geometry_valid(nv->value_flt, st_cfg.mot[m].travel_rev, st_cfg.mot[m].microsteps)) {
        return (STAT_INPUT_VALUE_RANGE_ERROR);
    }
	set_flt(nv);
	_set_motor_steps_per_unit(nv);
	return(STAT_OK);
}

stat_t st_set_tr(nvObj_t *nv)			// motor travel per revolution
{
    if (st_configuration_busy()) {
        return (STAT_COMMAND_NOT_ACCEPTED);
    }
	if (!(nv->value_flt > 0) || !isfinite(nv->value_flt)) {	// 0 or less made steps/unit infinite or negative (E158)
		return (STAT_INPUT_LESS_THAN_MIN_VALUE);
	}

    uint8_t m = _get_motor(nv);
    bool rotary = st_motor_is_rotary(nv);           // degrees per revolution: no inch conversion (N71)
    float tr = rotary ? nv->value_flt : _to_millimeters(nv->value_flt);
    if (!_motor_geometry_valid(st_cfg.mot[m].step_angle, tr, st_cfg.mot[m].microsteps)) {
        return (STAT_INPUT_VALUE_RANGE_ERROR);
    }
	if (rotary) { set_flt(nv); } else { set_flu(nv); }
	_set_motor_steps_per_unit(nv);
	return(STAT_OK);
}

stat_t st_set_mi(nvObj_t *nv)			// motor microsteps
{
    if (st_configuration_busy()) {
        return (STAT_COMMAND_NOT_ACCEPTED);
    }

    uint32_t mi = nv->value_int;
	if (mi == 0) {						// no steps at all (E158)
		return (STAT_INPUT_LESS_THAN_MIN_VALUE);
	}
    uint8_t m = _get_motor(nv);
    if (!_motor_geometry_valid(st_cfg.mot[m].step_angle, st_cfg.mot[m].travel_rev, mi)) {
        return (STAT_INPUT_VALUE_RANGE_ERROR);
    }
	if ((mi != 1) && (mi != 2) && (mi != 4) && (mi != 8)) {
		return (STAT_INPUT_VALUE_RANGE_ERROR); // only the modes selected by the driver pins
	}
	set_u32(nv); // validated before storage, scaling or the uint8_t hardware call
	_set_motor_steps_per_unit(nv);
	_set_hw_microsteps(_get_motor(nv), nv->value_int);
	return (STAT_OK);
}

stat_t st_set_pm(nvObj_t *nv)			// motor power mode
{
	if (nv->value_int >= MOTOR_POWER_MODE_MAX_VALUE) {
        return (STAT_INPUT_VALUE_RANGE_ERROR);
    }
	set_ui8(nv);
	return (STAT_OK);
	// NOTE: The motor power callback makes these settings take effect immediately
}

/***********************************************************************************
 * TEXT MODE SUPPORT
 * Functions to print variables from the cfgArray table
 ***********************************************************************************/

#ifdef __TEXT_MODE

static const char msg_units0[] PROGMEM = " in";	// used by generic print functions
static const char msg_units1[] PROGMEM = " mm";
static const char msg_units2[] PROGMEM = " deg";
static const char *const msg_units[] PROGMEM = { msg_units0, msg_units1, msg_units2 };
#define DEGREE_INDEX 2

static const char fmt_mt[] PROGMEM = "[mt]  motor idle timeout%14.2f Sec\n";
static const char fmt_0ma[] PROGMEM = "[%s%s] m%s map to axis%15d [0=X,1=Y,2=Z...]\n";
static const char fmt_0sa[] PROGMEM = "[%s%s] m%s step angle%20.3f%s\n";
static const char fmt_0tr[] PROGMEM = "[%s%s] m%s travel per revolution%10.4f%s\n";
static const char fmt_0mi[] PROGMEM = "[%s%s] m%s microsteps%16lu [1,2,4,8]\n";
static const char fmt_0po[] PROGMEM = "[%s%s] m%s polarity%18d [0=normal,1=reverse]\n";
static const char fmt_0pm[] PROGMEM = "[%s%s] m%s power management%10d [0=disabled,1=always on,2=in cycle,3=when moving]\n";
static const char fmt_pwr[] PROGMEM = "Motor %c power enabled state:%2d\n";

void st_print_mt(nvObj_t *nv) { text_print_flt(nv, fmt_mt);}
static void _print_motor_ui8(nvObj_t *nv, const char *format)
{
    char msg[NV_MESSAGE_LEN];
    sprintf_P(msg, format, nv->group, nv->token, nv->group, (uint8_t)nv->value_int);
    text_finalize_message(msg);
}

static void _print_motor_u32(nvObj_t *nv, const char *format)		// microsteps are a uint32_t (E111)
{
    char msg[NV_MESSAGE_LEN];
    sprintf_P(msg, format, nv->group, nv->token, nv->group, (uint32_t)nv->value_int);
    text_finalize_message(msg);
}

static void _print_motor_flt_units(nvObj_t *nv, const char *format, uint8_t units)
{
    char msg[NV_MESSAGE_LEN];
    sprintf_P(msg, format, nv->group, nv->token, nv->group, nv->value_flt, GET_TEXT_ITEM(msg_units, units));
    text_finalize_message(msg);
}

static void _print_motor_pwr(nvObj_t *nv, const char *format)
{
    char msg[NV_MESSAGE_LEN];
    sprintf_P(msg, format, nv->token[strlen(nv->token) - 1], (int)nv->value_int);	// motor digit, integer state (E108)
    text_finalize_message(msg);
}

void st_print_ma(nvObj_t *nv) { _print_motor_ui8(nv, fmt_0ma);}
void st_print_sa(nvObj_t *nv) { _print_motor_flt_units(nv, fmt_0sa, DEGREE_INDEX);}
void st_print_tr(nvObj_t *nv) { _print_motor_flt_units(nv, fmt_0tr, st_motor_is_rotary(nv) ? DEGREES : cm_get_units_mode(MODEL));}
void st_print_mi(nvObj_t *nv) { _print_motor_u32(nv, fmt_0mi);}
void st_print_po(nvObj_t *nv) { _print_motor_ui8(nv, fmt_0po);}
void st_print_pm(nvObj_t *nv) { _print_motor_ui8(nv, fmt_0pm);}
void st_print_pwr(nvObj_t *nv){ _print_motor_pwr(nv, fmt_pwr);}

#endif // __TEXT_MODE
