/*
 * json_serialize.c - JSON serialization and output for TinyG
 * This file is part of the TinyG project
 *
 * Copyright (c) 2011 - 2016 Alden S. Hart, Jr.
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

#include "tinyg.h"
#include "config.h"					// JSON sits on top of the config system
#include "controller.h"
#include "json_parser.h"
#include "canonical_machine.h"
#include "report.h"
#include "util.h"
#include "xio.h"                    // for char definitions

// Notes
//  replace static sprintf's in serialize w/strcat_P
//      pre-populate 'str' value with pointer to the actual strings?
// Should we trap NAN of INF float getting to json_print_response()?

/****************************************************************************
 * json_serialize() - make a JSON object string from NV list
 *
 *	*nv is a pointer to the first element in the nv list to serialize
 *	*out_buf is a pointer to the output string - usually what was the input string
 *	Returns the character count of the resulting string
 *
 * 	Operation:
 *	  - The nvObj list is processed start to finish with no recursion
 *	  - Assume the first object is depth 0 or greater (the opening curly)
 *	  - Assume remaining depths have been set correctly; but might not achieve closure;
 *		e.g. list starts on 0, and ends on 3, in which case provide correct closing curlies
 *	  - Assume there can be multiple, independent, non-contiguous JSON objects at a
 *		given depth value. These are processed correctly - e.g. 1,2,2,1,2,2,1,2,2
 *    - Objects of TYPE_EMPTY or TYPE_SKIP are passed over (ignored)
 *	  - If a JSON object has no data it's represented as {}
 *	  - The list must have a terminating nvObj where nv->nx == NULL.
 *		The terminating object may or may not have data (empty or not empty).
 *
 *	Returns:
 *	   -  length of string (size)
 *     -  0 if string is empty
 *     - -1 if string overflowed buffer
 */

// a quoted, escaped string (key or value) that must end before out_max, or NULL (E102)
static char *_serialize_string(char *str, const char *src, const char *out_max)
{
    if (str >= out_max) { return (NULL); }
    return (strcat_string(str, src, out_max - str));
}

int16_t json_serialize(nvObj_t *nv, char *out_buf, int16_t out_size)
{
    char *str = out_buf;
    char *out_max = out_buf + out_size - 16;        // 16 is a pad to allow value expansion & closing, but ...
                                                    //...does not need to account for strings which are sized separately

    if ((nv = nv_relink_nv_list()) == NULL) {       // remove TYPE_EMPTY and TYPE_SKIP pairs
        *str = NUL;
        return (0);
    }
    int8_t initial_depth = nv->depth;
    int8_t prev_depth = initial_depth - 1;          // forces open curly to write

    // JSON text container special handling.
    // See _json_parser_kernal() / controller_dispatch_txt_container()
    if (nv->valuetype == TYPE_TXTCON) {
        nv = nv_next(nv);                           // skip over head pair
        prev_depth = 1;                             // text containers are always at depth 1
    }

    // Serialize the list - Note: nv points to opening r{} or first usable object past continuation text
    while (true) {
		if (str >= out_max) { return (-1); }        // the pad covers the curlies or comma below
        // write opening curlies, closing curlies, or leading comma for the current NV pair
        if (nv->depth > prev_depth) {               // one or more opening curlies
            while (nv->depth > prev_depth) {
                *str++ = '{';
                prev_depth++;
            }
        }
        else if (nv->depth < prev_depth) {
            *str++ = '}';
            prev_depth--;
            continue;                               // continue w/o advancing to next NV
        }
        else if (nv->depth == prev_depth) {
            *str++ = ',';
        }

        // serialize name
        if ((str = _serialize_string(str, nv->token, out_max)) == NULL) { return (-1); }
        *str++ = ':';

		// serialize value
        switch (nv->valuetype) {
            case TYPE_NULL :    {   str = strcat_literal_P(str, PSTR("null")); break; }

            case TYPE_BOOLEAN : {   if (nv->value_int) { str = strcat_literal_P(str, PSTR("true")); }
    			                                  else { str = strcat_literal_P(str, PSTR("false")); } 
                                    break; 
                                }

            case TYPE_INTEGER : {   str = strcat_integer(str, nv->value_int); break; }

            case TYPE_STRING :  {   if ((str = _serialize_string(str, nv->str, out_max)) == NULL) { return (-1); }
                                    break;
                                }

            case TYPE_FLOAT :   {   if (prep_float(nv)) { str = strcat_float(str, nv->value_flt, nv->precision); }
                                                   else { str = strcat_literal_P(str, PSTR("null")); }
                                    break;              // bad float value - does not change status codes
                                }

            case TYPE_SIGNED :  {   str = strcat_signed(str, nv->value_int); break; }

            case TYPE_DATA :    {   uint32_t *v = (uint32_t*)&nv->value_flt;
                                    str += sprintf_P(str, PSTR("\"0x%lx\""), *v); break; 
                                }

            case TYPE_ARRAY :   {   if ((str + strlen(nv->str) + 2) >= out_max) { return (-1); }
                                    str += sprintf_P(str, PSTR("[%s]"), nv->str); break;
                                }

            case TYPE_PARENT :  {   if (nv->nx->depth <= nv->depth) { str = strcat_literal_P(str, PSTR("{}")); }
                                    break;                     // handles parent with null child object ^
                                }

            default :           {    break; }
//            default :           { str += sprintf_P(str, PSTR("TYPE ERROR %d"), nv->valuetype); break; }
        }
		if (str >= out_max) { return (-1); }        // test for buffer overrun
        prev_depth = nv->depth;
	    if ((nv = nv_next(nv)) == NULL) { break; }
	}

    // finish up closing curlies and terminate string
	if ((str + prev_depth - initial_depth + 3) > (out_buf + out_size)) { // test for space
        return (-1);
    }
    while (prev_depth-- > initial_depth) {	        // write closing curlies
        *str++ = '}';
    }
	str += sprintf(str, "}\n");	                    // sprintf ensures a NUL termination
    json_relax(out_buf);
	return (str - out_buf);
}

/*
 * json_print_response() - JSON responses with headers, footers and observing JSON verbosity
 *
 *	  r{} header is returned for every setting except $jv=0
 *	  f{} footer is returned for every setting except $jv=0
 *
 *	JV_SILENT = 0,	// no response is provided for any command
 *	JV_FOOTER,		// responses contain footer only; no command echo, gcode blocks or messages
 *	JV_CONFIGS,		// echo configs; gcode blocks are not echoed; messages are not echoed
 *	JV_MESSAGES,	// echo configs; gcode messages only (if present); no block echo or line numbers
 *	JV_LINENUM,		// echo configs; gcode blocks return messages and line numbers as present
 *	JV_VERBOSE		// echos all configs and gcode blocks, line numbers and messages
 *
 *	This gets a bit complicated. The first nvObj is the header, which must be set by reset_nv_list().
 *	The first object in the body will always have the gcode block or config command in it,
 *	which you may or may not want to display. This is followed by zero or more displayable objects.
 *	Then if you want a gcode line number you add that here to the end. Finally, a footer goes
 *	on all the (non-silent) responses.
 *
 *  NV types labeled as TYPE_EMPTY signal the end of the incoming NV list
 */
#define MAX_TAIL_LEN 8

void json_print_response(uint8_t status)
{
	if (js.json_verbosity == JV_SILENT) {               // silent responses
		js.tid_present = false;							// a tid belongs to this line only (E049)
		cs.linelen = 0;									// nothing reported: no bytes carried to a later footer (E164)
        return;
    }
	if (status == STAT_NO_DISPLAY) {                    // upstream function has already performed output
		js.tid_present = false;
    	return;
	}
    if (controller_defer_motion_response(status, true)) {
        js.tid_present = false;
        cs.linelen = 0;
        return;
    }
	nvObj_t *nv = NV_HEAD;	                            // setup the response header
    if (nv->valuetype != TYPE_TXTCON) {                 // include r{} if not a text container
	    nv->valuetype = TYPE_PARENT;
	    strcpy(nv->token, "r");
    }
	nv = NV_BODY;	                                    // start body processing
	if (status == STAT_JSON_SYNTAX_ERROR) {             // wrap syntax errors. These would blow up the host's JSON parser
    	nv_add_string((const char *)"err", cs.saved_buf);	// raw; the serializer escapes it (E102)
	}

    // Filter the NV pairs down to the JSON verbosity reporting level
    // Always do full echo during initialization or if there is an error
    else if ((cm_get_machine_state() != MACHINE_INITIALIZING) || (status != STAT_OK)) {
		nvType nv_type;
		do {
            if (nv->valuetype == TYPE_EMPTY) {		    // find end of list
                break;
            }
            // filter output according to JV settings
			nv_type = nv_get_type(nv);
            if (nv_type == NV_TYPE_REPORT) {            // always display all of status, queue and exception reports
                break;
			} else if (nv_type == NV_TYPE_GCODE) {
				if (!js.echo_json_gcode_block) {	    // skip command echo if not enabled
					nv->valuetype = TYPE_SKIP;
				}
			} else if (nv_type == NV_TYPE_LINENUM) {    // skip line number echo if not enabled
				if ((js.echo_json_linenum == false) || (nv->value_int == 0)) { // do not report line# 0
					nv->valuetype = TYPE_SKIP;
				}
            } else if (nv_type == NV_TYPE_CONFIG) {     // skip config echo if not enabled
		        if (js.echo_json_configs == false) {
					nv->valuetype = TYPE_SKIP;
				}
			} else if (nv_type == NV_TYPE_MESSAGE) {    // skip message echo if not enabled
			    if (js.echo_json_messages == false) {
    			    nv->valuetype = TYPE_SKIP;
			    }
            }
		} while ((nv = nv_next(nv)) != NULL);
	}
	bool tid_present = js.tid_present;					// kept for the overflow reply below
	if (js.tid_present) {								// the tid goes back at the top level, exactly,
		for (nv = NV_BODY; nv != NULL; nv = nv_next(nv)) {	// whatever the JSON verbosity (E049)
			if (nv->valuetype == TYPE_EMPTY) { break; }
			if (strcmp(nv->token, "tid") == 0) { nv->valuetype = TYPE_SKIP; }	// not the float echo
		}
		if ((nv = nv_add_integer("tid", js.tid)) != NULL) {
			nv->depth = 0;								// a peer of r{} and f[]
		}
		js.tid_present = false;
	}
    nv = NV_FOOT;                                       // Add the footer
	char footer_string[NV_FOOTER_LEN];

    if (xio.rx_mode == RX_MODE_CHAR) {                  // character style footer?
        sprintf(footer_string, "2,%d,%u", status, (unsigned int)cs.linelen);	// unsigned: E164 counts can pass 32767
        cs.linelen = 0;									// reset linelen so it's only reported once
    } else {                                            // or line_mode style footer
        sprintf(footer_string, "3,%d,%d", status, xio_get_line_buffers_available());
    }
	nv->str = footer_string;					// footer stays live through serialization; shared storage may be full
	nv->depth = 0;                                      // footer is a peer to r{} response
	nv->valuetype = TYPE_ARRAY;
	strcpy(nv->token, "f");                             // terminate the list

	// serialize the JSON response and print it if there were no errors
	int16_t size = json_serialize(NV_HEAD, cs.out_buf, sizeof(cs.out_buf));
	if (size < 0) {                                     // too big: still answer the line, with its tid and footer (E102)
		char *str = cs.out_buf + sprintf_P(cs.out_buf, PSTR("{\"r\":{},"));
		if (tid_present) { str += sprintf_P(str, PSTR("\"tid\":%lu,"), js.tid); }
		// the body is lost, so an OK becomes BUFFER_FULL; the footer's other fields stay
		sprintf_P(str, PSTR("\"f\":[%c,%d%s]}\n"), footer_string[0],
				  (status == STAT_OK) ? STAT_BUFFER_FULL : status, strrchr(footer_string, ','));
		json_relax(cs.out_buf);
	}
	if (size != 0) {
        fputs(cs.out_buf, stdout);
	}
    nv->str = NULL;                                 // do not retain the stack-backed footer
    nv->valuetype = TYPE_EMPTY;
}

/*
 * json_print_list() - command to select and produce a JSON formatted output
 */

void json_print_list(stat_t status, uint8_t flags)
{
	switch (flags) {
		case JSON_NO_DISPLAY: { break; }
		case JSON_OBJECT: { json_print_object(nvl.list); break; }
		case JSON_RESPONSE: { json_print_response(status); break; }
	}
}

/*
 * json_print_object() - serialize and print the nvObj array directly (w/o header & footer)
 *
 *	Ignores JSON verbosity settings and everything else - just serializes the list & prints
 *	Useful for reports and other simple output.
 *	Object list must be terminated by nv->nx == NULL
 */
void json_print_object(nvObj_t *nv)
{
	if (json_serialize(nv, cs.out_buf, sizeof(cs.out_buf)) > 0) {
        fputs(cs.out_buf, stdout);
    }
    // fails silently on 0 or -1 return. May want to revisit this.
}

/*
 * json_relax() - convert strict syntax string to relaxed mode if in relaxed mode
 *
 * Assumes the string is well-formed JSON - so very limited error checking is performed
 *  e.g. JSON strings will never start with an opening quote
 */

char *json_relax(char *str)
{
    if (js.json_syntax == JSON_SYNTAX_STRICT) {
        return (str);
    }
    char *wr = str;  // write pointer
    char *start = str;
    bool in_string = false;

    for (; *str != 0; *wr++ = *str, str++) {
        if (in_string) {
            if (*str == '\\') {                         // copy an escape pair whole: \\ and \" do not close (E102)
                *wr++ = *str++;
                if (*str == 0) { break; }
            } else if (*str == '"') {                   // find closing quote
                in_string = false;
            }
            continue;
        } else {
            if (*str == '"') {
                if (*(str-1) == ':') {  // opening quote
                    in_string = true;
                    continue;
                }
                str++;
            }
        }
    }
    *wr = 0;
    return (start);
}
