/*
 * config.c - application independent configuration handling
 * This file is part of the TinyG project
 *
 * Copyright (c) 2010 - 2016 Alden S. Hart, Jr.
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
/*
 *	See config.h for a Config system overview and a bunch of details.
 */

#include "tinyg.h"		// #1
#include "config.h"		// #2
#include "report.h"
#include "controller.h"
#include "canonical_machine.h"
#include "planner.h"
#include "json_parser.h"
#include "text_parser.h"
#include "persistence.h"
#include "hardware.h"
#include "settings.h"
#include "help.h"
#include "util.h"
#include "xio.h"
#include "runtime.h"

/***********************************************************************************
 **** STRUCTURE ALLOCATIONS ********************************************************
 ***********************************************************************************/

nvStr_t nvStr;
nvList_t nvl;

/***********************************************************************************
 **** CODE *************************************************************************
 ***********************************************************************************/
/* Primary access points to functions bound to text mode / JSON functions
 * These gatekeeper functions check index ranges so others don't have to
 *
 * nv_set() 	- Write a value or invoke a function - operates on single valued elements or groups
 * nv_get() 	- Build a nvObj with the values from the target & return the value
 *			   	  Populate nv body with single valued elements or groups (iterates)
 * nv_print()	- Output a formatted string for the value.
 * nv_persist() - persist value to non-volatile storage. Takes special cases into account
 *
 *	!!!! NOTE: nv_persist() cannot be called from an interrupt on the AVR due to the AVR1008 EEPROM workaround
 */
/*
 * nv_refused_in_cycle() - a persisted setting written while a cycle runs (moving, homing, probing, jogging or in
 *	feedhold) or while queued work is pending or running (a lone G4 dwell does not start a cycle) is refused before
 *	it applies (N60). The busy test is the one the switch setters use. Never before config_init() has finished:
 *	it loads every setting through nv_set() after canonical_machine_init() has queued commands (and has already set
 *	MACHINE_READY), and refusing them left a board on zeroed settings (jv=0: silent). Applying it and failing only the EEPROM write left the board on a
 *	value that reverted at the next reset. The status report list counts as a setting: it is saved slot by slot.
 *	Actions, rt leaves and GETs are not affected; G10 offsets keep their own deferred write-back.
 */
bool nv_refused_in_cycle(nvObj_t *nv)
{
	if (!config_is_loaded() ||
	    ((cm.cycle_state == CYCLE_OFF) && !mp_has_runnable_buffer() && mp_runtime_is_idle())) {
		return (false);
	}
	fptrCmd set = (fptrCmd)GET_TABLE_WORD(set);
	return (cfg_has_flag(nv->index, F_PERSIST) || (set == sr_set) || (set == srs_set));
}

stat_t nv_set(nvObj_t *nv)
{
	if (nv->index >= nv_index_max()) {
        return(STAT_INTERNAL_RANGE_ERROR);
    }
	if (nv_refused_in_cycle(nv)) {
		return (STAT_SETTING_REFUSED_IN_CYCLE);	// nothing changes; the job continues (N60)
	}
	fptrCmd set = (fptrCmd)GET_TABLE_WORD(set);
	if ((set != set_grp) && (set != set_nul) && (set != rt_set_grp) && (set != rt_set_hb) && (set != rt_set_qt) &&
		(set != rt_set_fi)) {
		rt_qt_invalidate();					// a setting or action write, before it takes effect; a group
	}										// counts through its children, and rt operations never
	stat_t status = set(nv);
	if ((status == STAT_OK) && nv_index_is_single(nv->index)) {
		nv->precision = (int8_t)GET_TABLE_WORD(precision);	// SET echoes use the row's display precision, as GETs do (E076)
	}
	return (status);
}

stat_t nv_get(nvObj_t *nv)
{
	if (nv->index >= nv_index_max()) {
        return(STAT_INTERNAL_RANGE_ERROR);
    }
	fptrCmd get = (fptrCmd)GET_TABLE_WORD(get);
	if (cfg_get_is_action(get)) {
		rt_qt_invalidate();					// a GET that acts, before it takes effect
	}
	return (get(nv));
}

void nv_print(nvObj_t *nv)
{
	if (nv->index >= nv_index_max()) {
        return;
    }
	((fptrCmd)GET_TABLE_WORD(print))(nv);
}

stat_t nv_persist(nvObj_t *nv)	// nv_persist() cannot be called from an interrupt on the AVR due to the AVR1008 EEPROM workaround
{
	if (nv_index_lt_groups(nv->index) == false) {
        return(STAT_INTERNAL_RANGE_ERROR);
    }
	if (cfg_has_flag(nv->index, F_PERSIST)) {
        return(write_persistent_value(nv));
    }
	return (STAT_OK);
}

/*
 * config_init_assertions()
 * config_test_assertions() - check memory integrity of config sub-system
 */

void config_init_assertions()
{
	cfg.magic_start = MAGICNUM;
	cfg.magic_end = MAGICNUM;
	nvl.magic_start = MAGICNUM;
	nvl.magic_end = MAGICNUM;
	nvStr.magic_start = MAGICNUM;
	nvStr.magic_end = MAGICNUM;
}

stat_t config_test_assertions()
{
    if ((BAD_MAGIC(cfg.magic_start)) ||
        (BAD_MAGIC(cfg.magic_end)) ||
        (BAD_MAGIC(nvl.magic_start)) ||
        (BAD_MAGIC(nvl.magic_end)) ||
        (BAD_MAGIC(nvStr.magic_start)) ||
        (BAD_MAGIC(nvStr.magic_end)) ) {

        return(cm_panic_P(STAT_CONFIG_ASSERTION_FAILURE, PSTR("config_test_assertions()")));
    }
    return (STAT_OK);
}

/***** Generic Internal Functions *********************************************
 *
 * cfg_has_flag() - test for flag set in cfgArray table
 * cfg_is_type()  - return data type of config item
 */

bool cfg_has_flag(index_t index, uint8_t bitmask)
{
#ifdef __AVR
    return (pgm_read_byte(&cfgArray[index].flags) & bitmask);
#else
    return (cfgArray[index].flags) & bitmask);
#endif
}

valueType cfg_is_type(index_t index)
{
#ifdef __AVR
    return (pgm_read_byte(&cfgArray[index].flags) & F_TYPE_MASK);
#else
    return (cfgArray[index].flags) & F_TYPE_MASK);
#endif
}

/* Generic gets()
 *	get_nul()  - get nothing (returns STAT_PARAMETER_CANNOT_BE_READ)
 *	get_ui8()  - get value as uint8_t
 *	get_u16()  - get value as uint16_t
 *	get_u32()  - get value as uint32_t
 *  get_int()  - get value as a signed integer (up to 32 bits)
 *	get_flt()  - get value as float
 *	get_data() - get value as 32 bit integer blind cast
 */
stat_t get_nul(nvObj_t *nv)
{
	nv->valuetype = TYPE_NULL;
	return (STAT_NOOP);
}

stat_t get_ui8(nvObj_t *nv)
{
	nv->value_int = *((uint8_t *)GET_TABLE_WORD(target));
	nv->valuetype = TYPE_INTEGER;
	return (STAT_OK);
}

stat_t get_u16(nvObj_t *nv)
{
	nv->value_int = *((uint16_t *)GET_TABLE_WORD(target));
	nv->valuetype = TYPE_INTEGER;
	return (STAT_OK);
}

stat_t get_u32(nvObj_t *nv)
{
    nv->value_int = *((uint32_t *)GET_TABLE_WORD(target));
    nv->valuetype = TYPE_INTEGER;
    return (STAT_OK);
}

stat_t get_data(nvObj_t *nv)
{
	uint32_t *v = (uint32_t*)&nv->value_flt;
	*v = *((uint32_t *)GET_TABLE_WORD(target));
	nv->valuetype = TYPE_DATA;
	return (STAT_OK);
}

stat_t get_int(nvObj_t *nv)
{
//	nv->value_int = *((int32_t *)GET_TABLE_WORD(target));
	nv->value_int = *((int8_t *)GET_TABLE_WORD(target));
	nv->valuetype = TYPE_SIGNED;
	return (STAT_OK);
}

stat_t get_flt(nvObj_t *nv)
{
	nv->value_flt = *((float *)GET_TABLE_WORD(target));
	nv->precision = (int8_t)GET_TABLE_WORD(precision);
	nv->valuetype = TYPE_FLOAT;
	return (STAT_OK);
}

/* Generic sets()
 *	set_nul()   - set nothing (returns STAT_PARAMETER_IS_READ_ONLY)
 *	set_not()   - set nothing (returns STAT_OK)
 *	set_ui8()   - set value as uint8_t value
 *	set_u16()   - set value as uint16 value
 *	set_u32()   - set value as uint32 value
 *	set_01()    - set a 0 or 1 uint8_t value with validation
 *	set_012()   - set a 0, 1 or 2 uint8_t value with validation
 *	set_0123()  - set a 0, 1, 2 or 3 uint8_t value with validation
 *	set_data()  - set value as 32 bit integer blind cast
 *	set_flt()   - set value as float
 *  set_str()   - set string value - just for test, performs no action
 */
stat_t set_nul(nvObj_t *nv) { (void)nv;  return (STAT_PARAMETER_IS_READ_ONLY); }

stat_t set_not(nvObj_t *nv) { (void)nv;  return (STAT_OK); }

stat_t set_ui8(nvObj_t *nv)
{
    if (nv->value_int > UINT8_MAX) { return (STAT_INPUT_VALUE_RANGE_ERROR); }
	*((uint8_t *)GET_TABLE_WORD(target)) = (uint8_t )nv->value_int;
	return(STAT_OK);
}

stat_t set_u16(nvObj_t *nv)
{
    if (nv->value_int > UINT16_MAX) { return (STAT_INPUT_VALUE_RANGE_ERROR); }
	*((uint16_t *)GET_TABLE_WORD(target)) = (uint16_t )nv->value_int;
	return(STAT_OK);
}

stat_t set_u32(nvObj_t *nv)
{
    *((uint32_t *)GET_TABLE_WORD(target)) = (uint32_t )nv->value_int;
    return(STAT_OK);
}

stat_t set_01(nvObj_t *nv)
{
	if (nv->value_int > 1) {
        return (STAT_INPUT_VALUE_RANGE_ERROR);
    }
	return (set_ui8(nv));
}

stat_t set_012(nvObj_t *nv)
{
	if (nv->value_int > 2) {
        return (STAT_INPUT_VALUE_RANGE_ERROR);
    }
	return (set_ui8(nv));
}

stat_t set_0123(nvObj_t *nv)
{
	if (nv->value_int > 3) {
        return (STAT_INPUT_VALUE_RANGE_ERROR);
    }
	return (set_ui8(nv));
}

stat_t set_data(nvObj_t *nv)
{
	uint32_t *v = (uint32_t*)&nv->value_flt;
	*((uint32_t *)GET_TABLE_WORD(target)) = *v;
	nv->valuetype = TYPE_DATA;
	return(STAT_OK);
}

stat_t set_flt(nvObj_t *nv)
{
	*((float *)GET_TABLE_WORD(target)) = nv->value_flt;
	nv->precision = GET_TABLE_WORD(precision);
	nv->valuetype = TYPE_FLOAT;
	return(STAT_OK);
}

stat_t set_str(nvObj_t *nv)
{
    (void)nv;
    return (STAT_OK);
}

/************************************************************************************
 * Group operations
 *
 *	Group operations work on parent/child groups where the parent is one of:
 *	  axis group 			x,y,z,a,b,c
 *	  motor group			1,2,3,4
 *	  PWM group				p1
 *	  coordinate group		g54,g55,g56,g57,g58,g59,g92
 *	  system group			"sys" - a collection of otherwise unrelated variables
 *
 *	Text mode can only GET groups. For example:
 *	  $x					get all members of an axis group
 *	  $1					get all members of a motor group
 *	  $<grp>				get any named group from the above lists
 *
 *	In JSON groups are carried as parent / child objects & can get and set elements:
 *	  {"x":n}                       get all X axis parameters
 *	  {"x":{"vm":n}}                get X axis velocity max
 *	  {"x":{"vm":1000}}             set X axis velocity max
 *	  {"x":{"vm":n,"fr":n}}         get X axis velocity max and feed rate
 *	  {"x":{"vm":1000,"fr";900}}    set X axis velocity max and feed rate
 *	  {"x":{"am":1,"fr":800,....}}  set multiple or all X axis parameters
 */

/*
 * get_grp() - read data from axis, motor, system or other group
 *
 *	get_grp() is a group expansion function that expands the parent group and returns
 *	the values of all the children in that group. It expects the first nvObj in the
 *	nvBody to have a valid group name in the token field. This first object will be set
 *	to a TYPE_PARENT. The group field is left NUL - as the group field refers to a parent
 *	group, which this group has none.
 *
 *	All subsequent nvObjs in the body will be populated with their values (unless there
 *  are no more nvObj struct available). The token field will be populated as will the
 *  parent name in the group field.
 *
 *	The sys group is an exception where the children carry a blank group field, even though
 *	the sys parent is labeled as a TYPE_PARENT.
 *
 *  Example: {x:n}
 */

stat_t get_grp(nvObj_t *nv)
{
    nvObj_t *nv_parent = nv;                        // used for error recovery
    nvObj_t *nv_tmp;                                // used for error recovery
	char *parent = nv->token;				        // token in the parent nv object is the group
    uint8_t child_depth = nv->depth+1;
	char group[GROUP_LEN+1];						// group string retrieved from cfgArray child
	nv->valuetype = TYPE_PARENT;					// make first object the parent
	cm_position_snapshot_begin();					// a position group reads every axis at one instant (E166)

    // scan the config_app table looking for tokens belonging to the parent group
	for (index_t i=0; nv_index_is_single(i); i++) {
		strcpy_P(group, cfgArray[i].group);			// don't need strncpy as it's always terminated
		if (strcmp(parent, group) != 0) {           // if no match try the next one
            continue;
        }
        nv_tmp = nv;
        if ((nv = nv_next(nv)) == NULL) {           // get next nvObj or fail
            do {                                    // undo the group expansion
                nv_reset_nv(nv_tmp);
            } while (--nv_tmp >= nv_parent);
            cm_position_snapshot_end();
            return (STAT_JSON_TOO_MANY_PAIRS);
        }
		nv_populate_nv_by_index(nv, i);
        nv->depth = child_depth;
	}
	cm_position_snapshot_end();
	return (STAT_OK);
}

/*
 * set_grp() - get or set one or more values in a group
 *
 *	This functions is called "_set_group()" but technically it's a getter and
 *	a setter. It iterates the group children and either gets the value or sets
 *	the value for each depending on the nv->valuetype.
 *
 *    SET example:   {x:{vm:10000, fr:8000}}
 *    GET example:   {x:{vm:n, fr:n}}
 *    Mixed example: {x:{vm:10000, fr:n}}
 *
 *	This function serves JSON mode only as text mode shouldn't call it.
 */

stat_t set_grp(nvObj_t *nv)
{
	if (cs.comm_mode == TEXT_MODE) {
        return (STAT_UNRECOGNIZED_NAME);
    }
	nvObj_t *child = nv;                        // refuse the whole group before any child applies (N60)
	for (uint8_t i=0; i<NV_MAX_OBJECTS; i++) {
		if ((child = nv_next(child)) == NULL) break;
		if (child->valuetype == TYPE_EMPTY) break;
		if ((child->valuetype != TYPE_NULL) && (child->index < nv_index_max()) && nv_refused_in_cycle(child)) {
			return (STAT_SETTING_REFUSED_IN_CYCLE);
		}
	}
	for (uint8_t i=0; i<NV_MAX_OBJECTS; i++) {
		if ((nv = nv_next(nv)) == NULL) break;
		if (nv->valuetype == TYPE_EMPTY) break;
		else if (nv->valuetype == TYPE_NULL) { // NULL means GET the value
			ritorno(nv_get(nv));
		} else {
			ritorno(nv_set(nv));
			ritorno(nv_persist(nv));
		}
	}
	return (STAT_OK);
}

/*
 * nv_group_is_prefixed() - hack
 * nv_group_is_typesafe() - hack
 *
 *	These little functions deal with exception cases for some groups.
 *  It would be better put flags on these cfg items directly and remove these
 *  functions, which we will probably do once we bump the flags byte to 16 bits.
 *
 *  nv_group_is_prefixed() returns false if the member of the group does not
 *  use the parent token as a prefix to the child elements. SYS is a good example.
 *
 *  nv_group_is_typesafe() returns false if JSON type checking should be disabled
 *  when collecting children for this group.
 */

bool nv_group_is_prefixed(char *group)
{
	if ((strcmp_P(group, PSTR("sys"))) == 0) { return (false); }
	if ((strcmp_P(group, PSTR("set"))) == 0) { return (false); }
	if ((strcmp_P(group, PSTR("srs"))) == 0) { return (false); }
	if ((strcmp_P(group, PSTR("sr"))) == 0)  { return (false); }
	return (true);
}

bool nv_group_is_typesafe(char *group)
{
    if ((strcmp_P(group, PSTR("set"))) == 0) { return (false); }
    if ((strcmp_P(group, PSTR("sr"))) == 0)  { return (false); }
    return (true);
}

/***********************************************************************************
 ***** nvObj functions ************************************************************
 ***********************************************************************************/

/***********************************************************************************
 * nvObj helper functions and other low-level nv helpers
 */

/* nv_get_index() - get index from mnenonic token + group
 *
 * nv_get_index() is the most expensive routine in the whole config. It does a
 * linear table scan of the PROGMEM strings, which of course could be further
 * optimized with indexes or hashing.
 */
index_t nv_get_index(const char *group, const char *token)
{
    // A full mnemonic must fit and match; never truncate a name into an action.
    size_t group_len = strlen(group), token_len = strlen(token);
    if ((group_len > GROUP_LEN) || (token_len > TOKEN_LEN) ||
        (group_len + token_len > TOKEN_LEN)) { return (NO_MATCH); }

	char c;
	char str[TOKEN_LEN + GROUP_LEN+1];	// should actually never be more than TOKEN_LEN+1
	strncpy(str, group, GROUP_LEN+1);
	strncat(str, token, TOKEN_LEN+1);

	index_t i;
	index_t index_max = nv_index_max();

	for (i=0; i < index_max; i++) {
		if ((c = GET_TOKEN_BYTE(token[0])) != str[0]) {	continue; }					// 1st character mismatch
		if ((c = GET_TOKEN_BYTE(token[1])) == NUL) { if (str[1] == NUL) return(i);}	// one character match
		if (c != str[1]) continue;													// 2nd character mismatch
		if ((c = GET_TOKEN_BYTE(token[2])) == NUL) { if (str[2] == NUL) return(i);}	// two character match
		if (c != str[2]) continue;													// 3rd character mismatch
		if ((c = GET_TOKEN_BYTE(token[3])) == NUL) { if (str[3] == NUL) return(i);}	// three character match
		if (c != str[3]) continue;													// 4th character mismatch
		if ((c = GET_TOKEN_BYTE(token[4])) == NUL) { if (str[4] == NUL) return(i);}	// four character match
		if (c != str[4]) continue;													// 5th character mismatch
		if (str[5] == NUL) { return (i); } // exact five-character match
	}
	return (NO_MATCH);
}

/*
 * nv_get_type() - returns command type as a NV_TYPE enum
 */

uint8_t nv_get_type(nvObj_t *nv)
{
	if (nv->token[0] == NUL) { return (NV_TYPE_NULL); }
	if (strcmp_P(nv->token, PSTR("gc")) == 0) { return (NV_TYPE_GCODE); }

	if (strcmp_P(nv->token, PSTR("sr")) == 0) { return (NV_TYPE_REPORT); }
//	if (strcmp_P(nv->token, PSTR("sr")) == 0) {
//        if (nv->valuetype == TYPE_PARENT) {
//            return (NV_TYPE_REPORT);            // actual SR{}s
//        } else {
//	        return (NV_TYPE_CONFIG);            // (sr:f} and {sr:t}
//        }
//    }

	if (strcmp_P(nv->token, PSTR("er")) == 0) { return (NV_TYPE_REPORT); }
	if (strcmp_P(nv->token, PSTR("qr")) == 0) { return (NV_TYPE_REPORT); }
	if (strcmp_P(nv->token, PSTR("n"))  == 0) { return (NV_TYPE_LINENUM); }
	if (strcmp_P(nv->token, PSTR("msg")) == 0) { return (NV_TYPE_MESSAGE); }
	if (strcmp_P(nv->token, PSTR("err")) == 0) { return (NV_TYPE_MESSAGE); }  // errors are reported as messages
	return (NV_TYPE_CONFIG);
}
