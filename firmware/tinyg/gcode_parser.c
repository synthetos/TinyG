/*
 * gcode_parser.c - rs274/ngc Gcode parser
 * This file is part of the TinyG project
 *
 * Copyright (c) 2010 - 2016 Alden S. Hart, Jr.
 *
 * This file ("the software") is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License, version 2 as published by the
 * Free Software Foundation. You should have received a copy of the GNU General Public
 * License, version 2 along with the software.  If not, see <http://www.gnu.org/licenses/>.
 *
 * THE SOFTWARE IS DISTRIBUTED IN THE HOPE THAT IT WILL BE USEFUL, BUT WITHOUT ANY
 * WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES
 * OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT
 * SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF
 * OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */
#include "tinyg.h"			// #1
#include "config.h"			// #2
#include "controller.h"
#include "planner.h"
#include "gcode_parser.h"
#include "adc_report.h"
#include "canonical_machine.h"
#include "plan_arc.h"
#include "spindle.h"
#include "runtime.h"
#include "util.h"
#include "xio.h"			// for char definitions

struct gcodeParserSingleton {	 	  // struct to manage globals
	uint8_t modals[MODAL_GROUP_COUNT];// collects modal groups in a block
}; struct gcodeParserSingleton gp;

// local helper functions and macros
static void _normalize_gcode_block(char *str, char **com, char **msg, uint8_t *block_delete_flag);
static void _parse_clear(const char *str);
static stat_t _get_next_gcode_word(char **pstr, char *letter, float *value, uint8_t *decimals);
static stat_t _point(float value);
static stat_t _validate_gcode_block(void);
static stat_t _parse_gcode_block(char *line);	// Parse the block into the GN/GF structs
static stat_t _execute_gcode_block(void);		// Execute the gcode block

// A second code of one modal group, or a second next action, on a line is an error (NIST 3.3.5) (E152)
#define SET_MODAL(m,parm,val) ({if (cm.gf.modals[m] || cm.gf.parm) { status = STAT_GCODE_MODAL_GROUP_VIOLATION; break; } cm.gn.parm=val; cm.gf.parm=true; cm.gf.modals[m]=true; break;})
#define SET_NEXT_ACTION(val) ({if (cm.gf.next_action) { status = STAT_GCODE_MODAL_GROUP_VIOLATION; break; } cm.gn.next_action=val; cm.gf.next_action=true; break;})
#define SET_ARC_DISTANCE(val) ({if (cm.gf.arc_distance_mode) { status = STAT_GCODE_MODAL_GROUP_VIOLATION; break; } cm.gn.arc_distance_mode=val; cm.gf.arc_distance_mode=true; break;})
// M7 and M8 may share a line (NIST 3.4); either with M9, or repeated, may not
#define SET_COOLANT_ON(parm) ({if (cm.gf.parm || (cm.gf.flood_coolant && !cm.gn.flood_coolant)) { status = STAT_GCODE_MODAL_GROUP_VIOLATION; break; } cm.gn.parm=true; cm.gf.parm=true; cm.gf.modals[MODAL_GROUP_M8]=true; break;})
#define SET_NON_MODAL(parm,val) ({cm.gn.parm=val; cm.gf.parm=true; break;})
#define EXEC_FUNC(f,v) if(cm.gf.v) { status=f(cm.gn.v);}

/*
 * gc_gcode_parser() - parse a block (line) of gcode
 *
 *	Top level of gcode parser. Normalizes block and looks for special cases
 */
stat_t gc_gcode_parser(char *block)
{
	char *str = block;					// gcode command or NUL string
	char none = NUL;
	char *com = &none;					// gcode comment or NUL string
	char *msg = &none;					// gcode message or NUL string
	uint8_t block_delete_flag;

	rt_qt_invalidate();						// any G-code admitted for execution, before its side effects
	_normalize_gcode_block(str, &com, &msg, &block_delete_flag);

	// queue a "(MSG" response
	if (*msg != NUL) {
    	(void)cm_message(msg);
	}

	if (str[0] == NUL) {                    // normalization returned null string
		return (STAT_OK);                   // most likely a comment line
	}

    // Trap M30 and M2 as $clear conditions. This has no effect it not in ALARM or SHUTDOWN
    _parse_clear(str);                      // parse Gcode and clear alarms if M30 or M2 is found
    ritorno(cm_is_alarmed());               // return error status if in alarm, shutdown or panic

	// Block delete omits the line if a / char is present in the first space
	// For now this is unconditional and will always delete
//	if ((block_delete_flag == true) && (cm_get_block_delete_switch() == true)) {    // FUTURE
	if (block_delete_flag == true) {
		return (STAT_NOOP);
	}
	return(_parse_gcode_block(block));
}

/*
 * _normalize_gcode_block() - normalize a block (line) of gcode in place
 *
 *	Normalization functions:
 *   - convert all letters to UPPER case
 *	 - remove white space, control and other invalid characters
 *	 - remove (erroneous) leading zeros that might be taken to mean Octal
 *	 - identify and return start of comments and messages
 *	 - signal if a block-delete character (/) was encountered in the first space
 *
 *	So this: "  g1 x100 Y100 f400" becomes this: "G1X100Y100F400"
 *
 *	Comment and message handling:
 *	 - Comments field start with a '(' char or alternately a semicolon ';'
 *	 - Comments and messages are not normalized - they are left alone
 *	 - The 'MSG' specifier in comment can have mixed case but cannot cannot have embedded white spaces
 *	 - Normalization returns true if there was a message to display, false otherwise
 *	 - Comments always terminate the block - i.e. leading or embedded comments are not supported
 *	 	- Valid cases (examples)			Notes:
 *		    G0X10							 - command only - no comment
 *		    (comment text)                   - There is no command on this line
 *		    G0X10 (comment text)
 *		    G0X10 (comment text				 - It's OK to drop the trailing paren
 *		    G0X10 ;comment text				 - It's OK to drop the trailing paren
 *
 *	 	- Invalid cases (examples)			Notes:
 *		    G0X10 comment text				 - Comment with no separator
 *		    N10 (comment) G0X10 			 - embedded comment. G0X10 will be ignored
 *		    (comment) G0X10 				 - leading comment. G0X10 will be ignored
 * 			G0X10 # comment					 - invalid separator
 *
 *	Returns:
 *	 - com points to comment string or to NUL if no comment
 *	 - msg points to message string or to NUL if no comment
 *	 - block_delete_flag is set true if block delete encountered, false otherwise
 */

static void _normalize_gcode_block(char *str, char **com, char **msg, uint8_t *block_delete_flag)
{
	char *rd = str;				// read pointer
	char *wr = str;				// write pointer

	// Preset comments and messages to NUL string
	// The following is only required if com and msg do not already point to NUL on entry
    //	for (rd = str; *rd != NUL; rd++) {
    //        if (*rd == NUL) {
    //            *com = rd; *msg = rd; rd = str;
    //        }
    //    }

	// mark block deletes
	if (*rd == '/') { *block_delete_flag = true; }
	else { *block_delete_flag = false; }

	// normalize the command block & find the comment (if any)
	for (; *wr != NUL; rd++) {
		if (*rd == NUL) { *wr = NUL; }
		else if ((*rd == '(') || (*rd == ';')) { *wr = NUL; *com = rd+1; }
		else if ((isalnum((char)*rd)) || (strchr("-.+", *rd))) { // all valid characters
			*(wr++) = (char)toupper((char)*(rd));
		}
		else if (!isspace((unsigned char)*rd)) {			// keep anything else so the line fails as malformed:
			*(wr++) = *rd;							// deleting it spliced X0.001*9 into X0.0019 (E161)
		}
	}

	// a '%' alone on the line is the program delimiter; anywhere else it is kept and rejected (E161)
	if ((str[0] == '%') && (str[1] == NUL)) { str[0] = NUL; }

	// Perform Octal stripping - remove invalid leading zeros in number strings
	rd = str;
	while (*rd != NUL) {
		if (*rd == '.') break;							// don't strip past a decimal point
		if ((!isdigit(*rd)) && (*(rd+1) == '0') && (isdigit(*(rd+2)))) {
			wr = rd+1;
			while (*wr != NUL) { *wr = *(wr+1); wr++;}	// copy forward w/overwrite
			continue;
		}
		rd++;
	}

	// process comments and messages
	if (**com != NUL) {
		rd = *com;
		while (isspace(*rd)) { rd++; }		// skip any leading spaces before first character

        // Look for MSG active comment
		if ((tolower(*rd) == 'm') && (tolower(*(rd+1)) == 's') && (tolower(*(rd+2)) == 'g')) {
			*msg = rd+3;
		}
		for (; *rd != NUL; rd++) {
			if (*rd == ')') *rd = NUL;		// NUL terminate on trailing parenthesis, if any
		}
	}
}

/*
 * _parse_clear() - parse incoming gcode for M30 or M2 - clear if in ALARM state
 *
 *  If M30 or M2 PROGRAM_END is found clear an ALARM, but not SHUTDOWN or PANIC. 
 *  Assumes Gcode string has been normalized and has no leading or embedded whitespace.
 */
static void _parse_clear(const char *str)
{
    if (cm.machine_state != MACHINE_ALARM) { return; }
    if (*str == 'N') {
        str++;
        if (!isdigit((unsigned char)*str)) { return; }
        while (isdigit((unsigned char)*str)) { str++; }
    }
    // Only a standalone program end clears an alarm; never unlock a mixed motion block.
    if (strcmp_P(str, PSTR("M2")) == 0 || strcmp_P(str, PSTR("M02")) == 0 ||
        strcmp_P(str, PSTR("M30")) == 0) {
        cm_clear();
    }
}

/*
 * _get_next_gcode_word() - get gcode word consisting of a letter and a value
 *
 *	This function requires the Gcode string to be normalized.
 *	Normalization must remove any leading zeros or they will be converted to Octal
 *	G0X... is not interpreted as hexadecimal. This is trapped.
 */
static stat_t _get_next_gcode_word(char **pstr, char *letter, float *value, uint8_t *decimals)
{
	if (**pstr == NUL) {
        return (STAT_COMPLETE);    // no more words to process
    }
	// get letter part
	if(isupper(**pstr) == false) {
        return (STAT_INVALID_OR_MALFORMED_COMMAND);
    }
	*letter = **pstr;
	(*pstr)++;
	*decimals = 0;

	// X-axis-becomes-a-hexadecimal-number get-value case, e.g. G0X100 --> G255
	if ((**pstr == '0') && (*(*pstr+1) == 'X')) {
		*value = 0;
		(*pstr)++;
		return (STAT_OK);		// pointer points to X
	}

	// get-value general case
	char *end;
	*value = strtof(*pstr, &end);
	if(end == *pstr)
        return(STAT_BAD_NUMBER_FORMAT); // more robust test then checking for value=0;
	// strtof takes an exponent, but E is a word letter: X10E5 is X10 then E5, not X=1000000 (E159)
	for (char *p = *pstr; p < end; p++) {
		if ((*p == 'E') || (*p == 'e')) {
			char letter_e = *p;
			*p = NUL;
			*value = strtof(*pstr, &end);
			*p = letter_e;
			if (end == *pstr) { return(STAT_BAD_NUMBER_FORMAT); }
			break;
		}
	}
	if (!isfinite(*value)) { return (STAT_BAD_NUMBER_FORMAT); }
	// significant decimal digits as written (trailing zeros dropped): G92.10 has 1, G92.1005 has 4 (E150)
	for (char *p = *pstr; p < end; p++) {
		if (*p != '.') { continue; }
		uint8_t n = 0;
		for (char *d = p+1; (d < end) && isdigit(*d); d++) {
			n++;
			if (*d != '0') { *decimals = n; }
		}
	}
	*pstr = end;
	return (STAT_OK);			// pointer points to next character after the word
}

/*
 * _point() - isolate the decimal point value as an integer
 */
static uint8_t _point(float value)
{
	return((uint8_t)(value*10 - trunc(value)*10 + 0.5));	// the tenths digit, rounded (G59.1 is 59.0999 in float)
}

/*
 * _takes_subcode() - true for the codes whose decimal selects a sub-code below (E150)
 *
 *	Any other code with a decimal (G59.1, M3.1, ...) is unsupported; running it as its integer code
 *	selected the wrong coordinate system, started the spindle or ended the program.
 */
static bool _takes_subcode(char letter, uint16_t code)
{
	if (letter == 'M') { return (code == 201); }
	switch (code) {
		case 28: case 30: case 38: case 43: case 61: case 90: case 91: case 92: return (true);
		default: return (false);
	}
}

/*
 * _validate_gcode_block() - check for some gross Gcode block semantic violations
 */

static stat_t _validate_gcode_block()
{
    if ((cm.gf.feed_rate_override_enable || cm.gf.spindle_override_enable) && cm.gf.parameter &&
        cm.gn.parameter != 0 && cm.gn.parameter != 1) return STAT_P_WORD_IS_INVALID;

	//	From NIST, section 3.4 "It is an error to put a G-code from group 1 and a G-code from group 0 on
	//	the same line if both of them use axis words. If an axis word-using G-code from group 1 is implicitly
	//	in effect on a line (by having been activated on an earlier line), and a group 0 G-code that uses
	//	axis words appears on the line, the activity of the group 1 G-code is suspended for that line. The
	//	axis word-using G-codes from group 0 are G10, G28, G30, and G92" (G28.2-G28.4 and G38.2 here too) (E152)
	bool axis_words = false;
	for (uint8_t axis = AXIS_X; axis < AXES; axis++) {
		if (cm.gf.target[axis]) { axis_words = true; }
	}
	bool group0_axes = false;
	if (cm.gf.next_action) {
		switch (cm.gn.next_action) {
			case NEXT_ACTION_SEARCH_HOME: case NEXT_ACTION_SET_ABSOLUTE_ORIGIN: case NEXT_ACTION_HOMING_NO_SET:
			case NEXT_ACTION_GOTO_G28_POSITION: case NEXT_ACTION_GOTO_G30_POSITION: case NEXT_ACTION_SET_COORD_DATA:
			case NEXT_ACTION_SET_ORIGIN_OFFSETS: case NEXT_ACTION_STRAIGHT_PROBE: group0_axes = true; break;
			default: break;
		}
	}
	if (axis_words && group0_axes && cm.gf.modals[MODAL_GROUP_G1] && (cm.gn.motion_mode != MOTION_MODE_CANCEL)) {
		return (STAT_GCODE_MODAL_GROUP_VIOLATION);
	}
	// G53 is itself a group 0 code: not with G4, G10, G28.x, G30.x or G92.x on one line
	if (cm.gf.absolute_override && cm.gf.next_action) {
		switch (cm.gn.next_action) {
			case NEXT_ACTION_DWELL: case NEXT_ACTION_SET_COORD_DATA: case NEXT_ACTION_SEARCH_HOME:
			case NEXT_ACTION_SET_ABSOLUTE_ORIGIN: case NEXT_ACTION_HOMING_NO_SET: case NEXT_ACTION_SET_G28_POSITION:
			case NEXT_ACTION_GOTO_G28_POSITION: case NEXT_ACTION_SET_G30_POSITION: case NEXT_ACTION_GOTO_G30_POSITION:
			case NEXT_ACTION_SET_ORIGIN_OFFSETS: case NEXT_ACTION_RESET_ORIGIN_OFFSETS:
			case NEXT_ACTION_SUSPEND_ORIGIN_OFFSETS: case NEXT_ACTION_RESUME_ORIGIN_OFFSETS:
				return (STAT_GCODE_MODAL_GROUP_VIOLATION);
			default: break;
		}
	}
	// NIST 3.5.12: G53 is used with G0 or G1
	if (cm.gf.absolute_override && !cm.gf.next_action &&
		(cm.gn.motion_mode != MOTION_MODE_STRAIGHT_TRAVERSE) && (cm.gn.motion_mode != MOTION_MODE_STRAIGHT_FEED)) {
		return (STAT_GCODE_G53_WITHOUT_G0_OR_G1);
	}
	// NIST 3.5.15: axis words with G80 in effect are an error, unless another code uses them (group 0, G43.1, M201.3)
	if (axis_words && !cm.gf.next_action && !cm.gf.tool_offset_set && (cm.gn.motion_mode == MOTION_MODE_CANCEL)) {
		return (STAT_GCODE_AXIS_CANNOT_BE_PRESENT);
	}
	return (STAT_OK);
}

// SET_* macros write status and break out of their enclosing switch.
// Keep the significant digit count from the scanner (E150).
static stat_t _decode_g_word(float value, uint8_t decimals, bool *g80_on_line)
{
    if (!(value >= 0 && value <= 999)) {
        return (STAT_GCODE_COMMAND_UNSUPPORTED);
    }
    if ((decimals > 1) || ((decimals == 1) && !_takes_subcode('G', (uint16_t)value))) {
        return (STAT_GCODE_COMMAND_UNSUPPORTED);
    }
    stat_t status = STAT_OK;
    switch((uint16_t)value) {
        case 0:  SET_MODAL (MODAL_GROUP_G1, motion_mode, MOTION_MODE_STRAIGHT_TRAVERSE);
        case 1:  SET_MODAL (MODAL_GROUP_G1, motion_mode, MOTION_MODE_STRAIGHT_FEED);
        case 2:  SET_MODAL (MODAL_GROUP_G1, motion_mode, MOTION_MODE_CW_ARC);
        case 3:  SET_MODAL (MODAL_GROUP_G1, motion_mode, MOTION_MODE_CCW_ARC);
        case 4:  SET_NEXT_ACTION (NEXT_ACTION_DWELL);
        case 10: SET_MODAL (MODAL_GROUP_G0, next_action, NEXT_ACTION_SET_COORD_DATA);
        case 17: SET_MODAL (MODAL_GROUP_G2, select_plane, CANON_PLANE_XY);
        case 18: SET_MODAL (MODAL_GROUP_G2, select_plane, CANON_PLANE_XZ);
        case 19: SET_MODAL (MODAL_GROUP_G2, select_plane, CANON_PLANE_YZ);
        case 20: SET_MODAL (MODAL_GROUP_G6, units_mode, INCHES);
        case 21: SET_MODAL (MODAL_GROUP_G6, units_mode, MILLIMETERS);
        case 28: {
            switch (_point(value)) {
                case 0: SET_MODAL (MODAL_GROUP_G0, next_action, NEXT_ACTION_GOTO_G28_POSITION);
                case 1: SET_MODAL (MODAL_GROUP_G0, next_action, NEXT_ACTION_SET_G28_POSITION);
                case 2: SET_NEXT_ACTION (NEXT_ACTION_SEARCH_HOME);
                case 3: SET_NEXT_ACTION (NEXT_ACTION_SET_ABSOLUTE_ORIGIN);
                case 4: SET_NEXT_ACTION (NEXT_ACTION_HOMING_NO_SET);
                default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
            }
            break;
        }
        case 30: {
            switch (_point(value)) {
                case 0: SET_MODAL (MODAL_GROUP_G0, next_action, NEXT_ACTION_GOTO_G30_POSITION);
                case 1: SET_MODAL (MODAL_GROUP_G0, next_action, NEXT_ACTION_SET_G30_POSITION);
                default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
            }
            break;
        }
        case 38: {
            switch (_point(value)) {
                case 2: SET_NEXT_ACTION (NEXT_ACTION_STRAIGHT_PROBE);
                default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
            }
            break;
        }
        case 40: break; // ignore cancel cutter radius compensation
        case 43:
            if (_point(value) != 1) { return (STAT_GCODE_COMMAND_UNSUPPORTED); }
            if (cm.gf.tool_offset_set || cm.gf.tool_offset_cancel) { return (STAT_GCODE_MODAL_GROUP_VIOLATION); }
            cm.gf.tool_offset_set = true;
            break;
        case 49:
            if (cm.gf.tool_offset_set || cm.gf.tool_offset_cancel) { return (STAT_GCODE_MODAL_GROUP_VIOLATION); }
            cm.gf.tool_offset_cancel = true;
            break;
        case 53: SET_NON_MODAL (absolute_override, true);
        case 54: SET_MODAL (MODAL_GROUP_G12, coord_system, G54);
        case 55: SET_MODAL (MODAL_GROUP_G12, coord_system, G55);
        case 56: SET_MODAL (MODAL_GROUP_G12, coord_system, G56);
        case 57: SET_MODAL (MODAL_GROUP_G12, coord_system, G57);
        case 58: SET_MODAL (MODAL_GROUP_G12, coord_system, G58);
        case 59: SET_MODAL (MODAL_GROUP_G12, coord_system, G59);
        case 61: {
            switch (_point(value)) {
                case 0: SET_MODAL (MODAL_GROUP_G13, path_control, PATH_EXACT_PATH);
                case 1: SET_MODAL (MODAL_GROUP_G13, path_control, PATH_EXACT_STOP);
                default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
            }
            break;
        }
        case 64: SET_MODAL (MODAL_GROUP_G13,path_control, PATH_CONTINUOUS);
        case 80:
            if (*g80_on_line) { return (STAT_GCODE_MODAL_GROUP_VIOLATION); }
            *g80_on_line = true;
            break; // applied after the line (E152)
        case 90: {
            switch (_point(value)) {
                case 0: SET_MODAL (MODAL_GROUP_G3, distance_mode, ABSOLUTE_MODE);
                case 1: SET_ARC_DISTANCE (ABSOLUTE_MODE);       // G90.1: its own mode, not G3 (E152)
                default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
            }
            break;
        }
        case 91: {
            switch (_point(value)) {
                case 0: SET_MODAL (MODAL_GROUP_G3, distance_mode, INCREMENTAL_MODE);
                case 1: SET_ARC_DISTANCE (INCREMENTAL_MODE);
                default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
            }
            break;
        }
        case 92: {
            switch (_point(value)) {
                case 0: SET_MODAL (MODAL_GROUP_G0, next_action, NEXT_ACTION_SET_ORIGIN_OFFSETS);
                case 1: SET_NEXT_ACTION (NEXT_ACTION_RESET_ORIGIN_OFFSETS);
                case 2: SET_NEXT_ACTION (NEXT_ACTION_SUSPEND_ORIGIN_OFFSETS);
                case 3: SET_NEXT_ACTION (NEXT_ACTION_RESUME_ORIGIN_OFFSETS);
                default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
            }
            break;
        }
        case 93: SET_MODAL (MODAL_GROUP_G5, feed_rate_mode, INVERSE_TIME_MODE);
        case 94: SET_MODAL (MODAL_GROUP_G5, feed_rate_mode, UNITS_PER_MINUTE_MODE);
//        case 95: SET_MODAL (MODAL_GROUP_G5, feed_rate_mode, UNITS_PER_REVOLUTION_MODE); // reserved
        default: status = STAT_GCODE_COMMAND_UNSUPPORTED;
    }
    return (status);
}

// M400 checks the entire normalized block, including any leading N word.
static stat_t _decode_m_word(float value, uint8_t decimals, const char *buf)
{
    if (!(value >= 0 && value <= 999)) {
        return (STAT_MCODE_COMMAND_UNSUPPORTED);
    }
    if ((decimals > 1) || ((decimals == 1) && !_takes_subcode('M', (uint16_t)value))) {
        return (STAT_MCODE_COMMAND_UNSUPPORTED);
    }
    stat_t status = STAT_OK;
    switch((uint16_t)value) {
        case 0: case 60:
                SET_MODAL (MODAL_GROUP_M4, program_flow, PROGRAM_STOP);
        case 1: SET_MODAL (MODAL_GROUP_M4, program_flow, PROGRAM_OPTIONAL_STOP);
        case 2: case 30:
                SET_MODAL (MODAL_GROUP_M4, program_flow, PROGRAM_END);
        case 3: SET_MODAL (MODAL_GROUP_M7, spindle_mode, SPINDLE_CW);
        case 4: SET_MODAL (MODAL_GROUP_M7, spindle_mode, SPINDLE_CCW);
        case 5: SET_MODAL (MODAL_GROUP_M7, spindle_mode, SPINDLE_OFF);
        case 6: SET_NON_MODAL (tool_change, true);
        case 7: SET_COOLANT_ON (mist_coolant);
        case 8: SET_COOLANT_ON (flood_coolant);
        case 9: SET_MODAL (MODAL_GROUP_M8, flood_coolant, false);
        case 48: SET_MODAL (MODAL_GROUP_M9, override_enables, true);
        case 49: SET_MODAL (MODAL_GROUP_M9, override_enables, false);
        case 50: SET_MODAL (MODAL_GROUP_M9, feed_rate_override_enable, true);
        case 51: SET_MODAL (MODAL_GROUP_M9, spindle_override_enable, true);
        case 105: SET_NEXT_ACTION (NEXT_ACTION_GET_ADC);
        case 114: SET_NEXT_ACTION (NEXT_ACTION_GET_POSITION);
        case 115: SET_NEXT_ACTION (NEXT_ACTION_GET_FIRMWARE);
        case 400: {
                const char *command = buf;
                if (*command == 'N') {
                    command++;
                    if (*command < '0' || *command > '9') {
                        return (STAT_COMMAND_NOT_ACCEPTED);
                    }
                    while (*command >= '0' && *command <= '9') command++;
                }
                if ((value != 400) || strcmp_P(command, PSTR("M400"))) {
                    return (STAT_COMMAND_NOT_ACCEPTED);
                }
                SET_NEXT_ACTION (NEXT_ACTION_WAIT_FOR_COMPLETION);
            }
        case 201: {
            switch (_point(value)) {
                case 3: SET_NEXT_ACTION (NEXT_ACTION_SET_JERK);
                default: status = STAT_MCODE_COMMAND_UNSUPPORTED;
            }
            break;
        }
        default: status = STAT_MCODE_COMMAND_UNSUPPORTED;
    }
    return (status);
}

// N needs the original digits: float cannot distinguish all uint32_t line numbers.
// SET_NON_MODAL writes the value and flag, then breaks out of this switch.
static stat_t _decode_parameter(char letter, float value, const char *word_start, const char *word_end)
{
    switch (letter) {
        case 'T':
            if (!(value >= 0) || (value > TOOL_SELECT_MAX) || (value != trunc(value))) {
                return (STAT_T_WORD_IS_INVALID);    // check before narrowing the tool number (E154)
            }
            SET_NON_MODAL (tool_select, (uint8_t)value);
        case 'F':
            if (!(value >= 0)) { return (STAT_INPUT_LESS_THAN_MIN_VALUE); }
            SET_NON_MODAL (feed_rate, value);
        case 'P': SET_NON_MODAL (parameter, value); // dwell time, G10 coordinate select, rotations
        case 'S':
            if (!(value >= 0)) { return (STAT_S_WORD_IS_INVALID); }
            SET_NON_MODAL (spindle_speed, value);
        case 'X': SET_NON_MODAL (target[AXIS_X], value);
        case 'Y': SET_NON_MODAL (target[AXIS_Y], value);
        case 'Z': SET_NON_MODAL (target[AXIS_Z], value);
        case 'A': SET_NON_MODAL (target[AXIS_A], value);
        case 'B': SET_NON_MODAL (target[AXIS_B], value);
        case 'C': SET_NON_MODAL (target[AXIS_C], value);
        // U, V and W are reserved.
        case 'I': SET_NON_MODAL (arc_offset[0], value);
        case 'J': SET_NON_MODAL (arc_offset[1], value);
        case 'K': SET_NON_MODAL (arc_offset[2], value);
        case 'L':
            if (!(value >= 0) || (value > UINT8_MAX) || (value != trunc(value))) {
                return (STAT_L_WORD_IS_INVALID);    // reject truncation and wraparound (E160)
            }
            SET_NON_MODAL (L_word, value);
        case 'R': SET_NON_MODAL (arc_radius, value);
        case 'N': {
            uint32_t line = 0;
            for (const char *p = word_start + 1; p < word_end; p++) {
                if (!isdigit(*p)) { return (STAT_GCODE_GENERIC_INPUT_ERROR); }
                uint8_t digit = *p - '0';
                if (line > (UINT32_MAX - digit) / 10) { return (STAT_GCODE_GENERIC_INPUT_ERROR); }
                line = line * 10 + digit;
            }
            SET_NON_MODAL (linenum, line);
        }
        default: return (STAT_GCODE_COMMAND_UNSUPPORTED); // block error, not an alarm (E042)
    }
    return (STAT_OK);
}

/*
 * _parse_gcode_block() - parses one line of NULL terminated G-Code.
 *
 *	All the parser does is load the state values in gn (next model state) and set flags
 *	in gf (model state flags). The execute routine applies them. The buffer is assumed to
 *	contain only uppercase characters and signed floats (no whitespace).
 *
 *	A number of implicit things happen when the gn struct is zeroed:
 *	  - inverse feed rate mode is canceled - set back to units_per_minute mode
 */
static stat_t _parse_gcode_block(char *buf)
{
	char *pstr = (char *)buf;		// persistent pointer into gcode block for parsing words
	char *word_start = pstr;
  	char letter;					// parsed letter, eg.g. G or X or Y
	uint32_t words_seen = 0;
	bool repeated_word = false;
	float value = 0;				// value parsed from letter (e.g. 2 for G2)
	uint8_t decimals = 0;			// significant decimal digits of the value as written (E150)
	stat_t status = STAT_OK;
	bool g80_on_line = false;		// G80 with G0-G3 on one line (safety lines like G0 G17 G40 G49 G80 G90): the motion code wins (E152)

	// set initial state for new move
	memset(&gp, 0, sizeof(gp));						// clear all parser values
	memset(&cm.gf, 0, sizeof(GCodeFlags_t));		// clear all next-state flags
	memset(&cm.gn, 0, sizeof(GCodeInput_t));		// clear all next-state values
	cm.gn.motion_mode = cm_get_motion_mode(MODEL);	// get motion mode from previous block

	// extract commands and parameters
	while((status = _get_next_gcode_word(&pstr, &letter, &value, &decimals)) == STAT_OK) {
        if (letter != 'G' && letter != 'M') {
            uint32_t word = 1UL << (letter - 'A');
            if (words_seen & word) { repeated_word = true; }
            words_seen |= word;
        }
        switch (letter) {
            case 'G': status = _decode_g_word(value, decimals, &g80_on_line); break;
            case 'M': status = _decode_m_word(value, decimals, buf); break;
            default: status = _decode_parameter(letter, value, word_start, pstr); break;
        }
		if(status != STAT_OK) break;
		word_start = pstr;
	}
	if ((status != STAT_OK) && (status != STAT_COMPLETE)) {
        return (status);
    }
	if (g80_on_line && !cm.gf.motion_mode) {		// G80 alone in group 1 cancels the motion mode
		cm.gn.motion_mode = MOTION_MODE_CANCEL;
		cm.gf.motion_mode = true;
		cm.gf.modals[MODAL_GROUP_G1] = true;
	}
	ritorno(_validate_gcode_block());
	if (repeated_word) { return (STAT_GCODE_GENERIC_INPUT_ERROR); }
	return (_execute_gcode_block());		// if successful execute the block
}

/*
 * _execute_gcode_block() - execute parsed block
 *
 *  Conditionally (based on whether a flag is set in gf) call the canonical
 *	machining functions in order of execution as per RS274NGC_3 table 8
 *  (below, with modifications):
 *
 *	    0. record the line number
 *		1. comment (includes message) [handled during block normalization]
 *		2. set feed rate mode (G93, G94 - inverse time or per minute)
 *		3. set feed rate (F)
 *		3a. set feed override rate (M50.1)
 *		3a. set traverse override rate (M50.2)
 *		4. set spindle speed (S)
 *		4a. set spindle override rate (M51.1)
 *		5. select tool (T)
 *		6. change tool (M6)
 *		7. spindle on or off (M3, M4, M5)
 *		8. coolant on or off (M7, M8, M9)
 *		9. enable or disable overrides (M48, M49, M50, M51)
 *		10. dwell (G4)
 *		11. set active plane (G17, G18, G19)
 *		12. set length units (G20, G21)
 *		13. cutter radius compensation on or off (G40, G41, G42)
 *		14. cutter length compensation on or off (G43, G49)
 *		15. coordinate system selection (G54, G55, G56, G57, G58, G59)
 *		16. set path control mode (G61, G61.1, G64)
 *		17. set distance mode (G90, G91)
 *		18. set retract mode (G98, G99)
 *		19a. homing functions (G28.2, G28.3, G28.1, G28, G30)
 *		19b. update system data (G10)
 *		19c. set axis offsets (G92, G92.1, G92.2, G92.3)
 *		20. perform motion (G0 to G3, G80-G89) as modified (possibly) by G53
 *		21. stop and end (M0, M1, M2, M30, M60)
 *
 *	Values in gn are in original units and should not be unit converted prior
 *	to calling the canonical functions (which do the unit conversions)
 */

static stat_t _execute_gcode_block()
{
    // Check an ungated stored-position line before any command/model update.
    // Normal dispatch already guarantees this reserve; the helper later needs
    // only its two legs after preceding commands have consumed their slots.
    if ((cm.gn.next_action == NEXT_ACTION_GOTO_G28_POSITION ||
         cm.gn.next_action == NEXT_ACTION_GOTO_G30_POSITION) &&
        mp_get_planner_buffers_available() < PLANNER_BUFFER_HEADROOM) {
        return STAT_BUFFER_FULL;
    }
	stat_t status = STAT_OK;

	cm_set_model_linenum(cm.gn.linenum);
	EXEC_FUNC(cm_set_feed_rate_mode, feed_rate_mode);
    // G93 F belongs to this block only, including after an F-only line.
    if (cm.gm.feed_rate_mode == INVERSE_TIME_MODE) { cm.gm.feed_rate = 0; }
    if (cm.gf.feed_rate && ((cm.gm.feed_rate_mode != INVERSE_TIME_MODE) ||
        ((cm.gn.next_action == NEXT_ACTION_DEFAULT) && !cm.gf.tool_offset_set &&
         ((cm.gn.motion_mode == MOTION_MODE_STRAIGHT_FEED) ||
          (cm.gn.motion_mode == MOTION_MODE_CW_ARC) || (cm.gn.motion_mode == MOTION_MODE_CCW_ARC))))) {
        ritorno(cm_set_feed_rate(cm.gn.feed_rate));
    }
	EXEC_FUNC(cm_feed_rate_override_factor, feed_rate_override_factor);
	EXEC_FUNC(cm_traverse_override_factor, traverse_override_factor);
	EXEC_FUNC(cm_set_spindle_speed, spindle_speed);
	EXEC_FUNC(cm_spindle_override_factor, spindle_override_factor);
	EXEC_FUNC(cm_select_tool, tool_select);					// tool_select is where it's written
	EXEC_FUNC(cm_change_tool, tool_change);
	EXEC_FUNC(cm_spindle_control, spindle_mode); 			// spindle on or off
	EXEC_FUNC(cm_mist_coolant_control, mist_coolant);
	EXEC_FUNC(cm_flood_coolant_control, flood_coolant);		// also disables mist coolant if OFF
	EXEC_FUNC(cm_feed_rate_override_enable, feed_rate_override_enable);
	EXEC_FUNC(cm_traverse_override_enable, traverse_override_enable);
	EXEC_FUNC(cm_spindle_override_enable, spindle_override_enable);
	EXEC_FUNC(cm_override_enables, override_enables);

	if (cm.gn.next_action == NEXT_ACTION_DWELL) { 			// G4 - dwell
		ritorno(cm_dwell(cm.gn.parameter));					// return if error, otherwise complete the block
	}
	EXEC_FUNC(cm_select_plane, select_plane);
	EXEC_FUNC(cm_set_units_mode, units_mode);
	//--> cutter radius compensation goes here

	// set / cancel tool length offset compensation
    if (cm.gf.tool_offset_set) { ritorno(cm_tool_offset_set(cm.gn.target, cm.gf.target)); }
    if (cm.gf.tool_offset_cancel) { ritorno(cm_tool_offset_cancel()); }

	EXEC_FUNC(cm_set_coord_system, coord_system);
	EXEC_FUNC(cm_set_path_control, path_control);
	EXEC_FUNC(cm_set_distance_mode, distance_mode);
	EXEC_FUNC(cm_set_arc_distance_mode, arc_distance_mode);	// G90.1/G91.1 were parsed but never set (E040)
	//--> set retract mode goes here

	switch (cm.gn.next_action) {
        case NEXT_ACTION_GET_ADC: { status = adc_report(); break;}
		case NEXT_ACTION_GET_POSITION: { status = cm_get_position(); break;}
		case NEXT_ACTION_GET_FIRMWARE: { status = cm_get_firmware(); break;}
		case NEXT_ACTION_WAIT_FOR_COMPLETION: { status = controller_request_motion_sync(); break;}
		case NEXT_ACTION_SET_JERK: { status = cm_set_jerk(cm.gn.target, cm.gf.target); break;}
		case NEXT_ACTION_SET_G28_POSITION:  { status = cm_set_g28_position(); break;}                               // G28.1
		case NEXT_ACTION_GOTO_G28_POSITION: { status = cm_goto_g28_position(cm.gn.target, cm.gf.target); break;}    // G28
		case NEXT_ACTION_SET_G30_POSITION:  { status = cm_set_g30_position(); break;}                               // G30.1
		case NEXT_ACTION_GOTO_G30_POSITION: { status = cm_goto_g30_position(cm.gn.target, cm.gf.target); break;}    // G30

		case NEXT_ACTION_SEARCH_HOME:         { status = cm_homing_cycle_start(); break;}                           // G28.2
		case NEXT_ACTION_SET_ABSOLUTE_ORIGIN: { status = cm_set_absolute_origin(cm.gn.target, cm.gf.target); break;}// G28.3
		case NEXT_ACTION_HOMING_NO_SET:       { status = cm_homing_cycle_start_no_set(); break;}                    // G28.4

		case NEXT_ACTION_STRAIGHT_PROBE: { status = cm_straight_probe(cm.gn.target, cm.gf.target); break;}			// G38.2
		case NEXT_ACTION_SET_COORD_DATA: { status = cm_set_coord_offsets(cm.gn.parameter, cm.gn.L_word, cm.gn.target, cm.gf.target); break;}

		case NEXT_ACTION_SET_ORIGIN_OFFSETS:     { status = cm_set_origin_offsets(cm.gn.target, cm.gf.target); break;}
		case NEXT_ACTION_RESET_ORIGIN_OFFSETS:   { status = cm_reset_origin_offsets(); break;}
		case NEXT_ACTION_SUSPEND_ORIGIN_OFFSETS: { status = cm_suspend_origin_offsets(); break;}
		case NEXT_ACTION_RESUME_ORIGIN_OFFSETS:  { status = cm_resume_origin_offsets(); break;}

		case NEXT_ACTION_DEFAULT: {
            // G43.1 axis words set offsets; they must not also execute a move.
            if (cm.gf.tool_offset_set && (cm.gn.motion_mode != MOTION_MODE_CANCEL)) { break; }
			cm_set_absolute_override(cm.gn.absolute_override);	// apply override setting to gm struct
			switch (cm.gn.motion_mode) {
				case MOTION_MODE_CANCEL:            { status = cm_cancel_motion_mode(); break;}
				case MOTION_MODE_STRAIGHT_TRAVERSE: { status = cm_straight_traverse(cm.gn.target, cm.gf.target); break;}
				case MOTION_MODE_STRAIGHT_FEED:     { status = cm_straight_feed(cm.gn.target, cm.gf.target); break;}

        		case MOTION_MODE_CW_ARC:                                                                            // G2
        		case MOTION_MODE_CCW_ARC:           { status = cm_arc_feed(cm.gn.target, cm.gf.target,              // G3
                		                                                   cm.gn.arc_offset, cm.gf.arc_offset,
            		                                                       cm.gn.arc_radius, cm.gf.arc_radius,
            		                                                       cm.gn.parameter,  cm.gf.parameter,
            		                                                       cm.gf.modals[MODAL_GROUP_G1],
            		                                                       cm.gn.motion_mode); break; }
			}
		}
	}
	cm_set_absolute_override(false);	 // un-set absolute override once the move is planned

	// do the program stops and ends : M0, M1, M2, M30, M60
	if (cm.gf.program_flow == true) {
		if (cm.gn.program_flow == PROGRAM_STOP) {
			cm_program_stop();
		} else if (cm.gn.program_flow == PROGRAM_OPTIONAL_STOP) {
			cm_optional_program_stop();
		} else {
			cm_program_end();
		}
	}
	return (status);
}


/***********************************************************************************
 * CONFIGURATION AND INTERFACE FUNCTIONS
 * Functions to get and set variables from the cfgArray table
 ***********************************************************************************/

stat_t gc_run_gc(nvObj_t *nv)
{
	return(gc_gcode_parser(nv->str));
}

/***********************************************************************************
 * TEXT MODE SUPPORT
 * Functions to print variables from the cfgArray table
 ***********************************************************************************/

#ifdef __TEXT_MODE

// no text mode functions here. Move along

#endif // __TEXT_MODE

#undef SET_MODAL
#undef SET_NON_MODAL
#undef EXEC_FUNC
