/*
 * nv_list.c - nvObj objects and the nv list: build, relink, add values and messages, print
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

/******************************************************************************
 * nvObj low-level object and list operations
 *
 * nv_prev()            - return pointer to previous NV or NULL if at start
 * nv_next()            - return pointer to next NV or NULL if at end
 * nv_next_empty()      - return pointer to next empty NV or NULL if none
 *
 * nv_reset_nv()		- quick clear for a new nv object
 * nv_reset_nv_list()	- clear entire header, body and footer for a new use
 * nv_relink_nv_list()  - relink nx and pv pointers removing EMPTY and SKIP
 * nv_populate_nvObj_by_index() - setup a nv object by providing the index
 *
 * nv_copy_string()		- used to write a string to shared string storage and link it
 * nv_add_object()		- write contents of parameter to  first free object in the body
 * nv_add_integer()		- add an integer value to end of nv body (Note 1)
 * nv_add_float()		- add a floating point value to end of nv body
 * nv_add_string()		- add a string object to end of nv body
 * nv_add_message()     - add a message to NV body if messages are enabled
 * nv_add_message_P()   - add a PSTR message to NV body if messages are enabled
 *
 *	Note: Functions that return a nv pointer point to the object that was modified or
 *	a NULL pointer if there was an error.
 *
 *	Note: Adding a really large integer (like a checksum value) may lose precision due
 *	to the cast to a float. Sometimes it's better to load an integer as a string if
 *	all you want to do is display it.
 *
 *	Note: A trick is to cast all string constants for nv_copy_string(), nv_add_object(),
 *	nv_add_string() and nv_add_message() to (const char *). Examples:
 *
 *		nv_add_string((const char *)"msg", string);
 *
 *	On the AVR this will save a little static RAM. The "msg" string will occupy flash
 *	as an initializer and be instantiated in stack RAM when the function executes.
 *	On the ARM (however) this will put the string into flash and skip RAM allocation.
 */

/*
 * Wrappers for nx/pv allowing later substitution w/more space efficient methods
 * Return pointer to next or previous NV object or NULL it at end or beginning
 */
nvObj_t *nv_prev(nvObj_t *nv) { return (nv->pv); }
nvObj_t *nv_next(nvObj_t *nv) { return (nv->nx); }

nvObj_t *nv_next_empty(nvObj_t *nv) {
    do {
        if (nv->valuetype == TYPE_EMPTY) {
            return (nv);
        }
    } while ((nv = nv->nx) != NULL);
    return (NULL);
}

nvObj_t *nv_reset_nv(nvObj_t *nv)			// clear a single nvObj structure
{                                           // depth and pointers are NOT affected
	nv->valuetype = TYPE_EMPTY;				// selective clear is actually faster than calling memset()
	nv->index = NO_MATCH;
	nv->value_int = 0xFFFFFFFF;
	nv->precision = 0;
	nv->token[0] = NUL;
	nv->group[0] = NUL;
	nv->str = NULL;
	return (nv);							// return pointer to nv as a convenience to callers
}

/*
 * nv_reset_nv_list() - clear the NV list and set up as a parent or a plain list
 *
 *  - Clear all nvObjs in the nvList:
 *      - set nvObj[i].valuetype = TYPE_EMPTY
 *      - zero all values and NUL terminate all strings
 *
 *  - nvObj[0] is reserved for 'r' header (NV_HEAD)
 *      - set nvObj[0].valuetype = TYPE_EMPTY
 *      - set nvObj[0].depth = 0
 *
 *  - if "parent" arg is NULL or an empty string:
 *      - set nvObj[1..N].depth = 1             // set all depths to 1
 *
 *  - else if "parent" arg is non-NUL:
 *      - set nvObj[1].valuetype = TYPE_PARENT
 *      - set nvObj[1].token = "parent"
 *      - set nvObj[1].depth = 1
 *      - set nvObj[2..N].depth = 2             // set all remaining depths to 2
 *
 *  -  return nv pointing to NV_BODY (nvObj[1])
 */

nvObj_t *nv_reset_nv_list(char *parent)
{
    // set up linked list and initialize elements
	nvStr.wp = 0;							    // reset the shared string
    uint8_t nv_num=0;
	nvObj_t *nv = NV_HEAD;                      // nvl.list[0]
    uint8_t depth = (parent != NULL && *parent != NUL) ? 2 : 1;   // element depth = 2 if there is a parent
	for (uint8_t i=0; i<NV_LIST_LEN; i++, nv++) {
		nv->pv = (i == 0) ? NULL : (nv-1); // never form a pointer before the list
		nv->nx = (nv+1);
        nv->nv_num = nv_num++;
		nv->depth = depth;
		nv->index = 0;
		nv->precision = 0;
		nv->valuetype = TYPE_EMPTY;
		nv->token[0] = NUL;
	}
	(--nv)->nx = NULL;                          // correct the ends
	nv = nvl.list;
	nv->pv = NULL;

    // reserve r{} element
    nv->depth = 0;

    // setup parent element if one was requested. This is a convenience for calling routines
    nv = NV_BODY;
    if (parent != NULL && *parent != NUL) {
	    nv->depth = 1;
	    nv->valuetype = TYPE_PARENT;
	    strcpy(nv->token, parent);
    }
    return (NV_BODY);
}

/*
 * nv_relink_nv_list() - relink nx and pv pointers removing EMPTY and SKIP
 *
 *  Relink list and return pointer to first non-zero element, or NULL if not found
 */
nvObj_t *nv_relink_nv_list()
{
    nvObj_t *nv = NV_HEAD;  // nvl.list     // read pointer - advances for each loop iteration
    nvObj_t *pv;                            // previous non-EMPTY/SKIP pair
    nvObj_t *hd;                            // adjusted head
    uint8_t i=0, j=0;

    // skip past empty/skip leading elements
    for ( ; j<NV_LIST_LEN; j++, i++) {
        if ((nv->valuetype == TYPE_EMPTY) || (nv->valuetype == TYPE_SKIP)) {
            nv = nv_next(nv);
            continue;
        }
        break;
    }
    if (j == NV_LIST_LEN) {                 // empty list
        return (NULL);
    }
    hd = nv;                                // mark the head
    pv = nv;
	for ( ; i<NV_LIST_LEN; i++, nv++) {
        // skip over TYPE_EMPTY and TYPE_SKIP
//        if (nv->valuetype < TYPE_NULL) {
        if ((nv->valuetype == TYPE_EMPTY) || (nv->valuetype == TYPE_SKIP)) { // skip past
            continue;
        }
        pv->nx = nv;                        // Note: the first pair is messed up but gets corrected
        nv->pv = pv;
        pv = nv;
	}
    hd->pv = NULL;                          // correct the ends
    pv->nx = NULL;
    return (hd);
}

/*
 * nv_populate_nv_by_index() - fill in details of an nvObj given the index field
 */

void nv_populate_nv_by_index(nvObj_t *nv, index_t index)
{
	if (index >= nv_index_max()) { return; } // sanity

	nv->str = NULL;
	nv->index = index;
    nv->valuetype = cfg_is_type(index);
    if (nv->valuetype == TYPE_FLOAT) {
       	nv->precision = (int8_t)GET_TABLE_WORD(precision);
    }
	strcpy_P(nv->token, cfgArray[nv->index].token);         // NB: token field is always NUL terminated

    if (cfg_has_flag(nv->index, F_NOSTRIP)) {
        nv->group[0] = NUL;                                 // don't carry the group
    } else {
	    strcpy_P(nv->group, cfgArray[nv->index].group);     // NB: group string is always NUL terminated
        strcpy(nv->token, &nv->token[strlen(nv->group)]);   // strip group from the token
    }
    // run the getter to get the value into nv->value_int or nv->value_flt; through nv_get() so a GET that
    // acts (an md or me in a status report or group) ends runtime quiescence as a direct GET does
	(void)nv_get(nv);
}

/*
 * nv_copy_string() - copy source string to the string allocation buffer and set pointer in NV obj
 */
stat_t nv_copy_string(nvObj_t *nv, const char *src)
{
	if ((nvStr.wp + strlen(src) + 1) > NV_SHARED_STRING_LEN) {	// room for the NUL too (E048)
        return (STAT_BUFFER_FULL);
    }
	char *dst = &(nvStr.string[nvStr.wp]);
	strcpy(dst, src);						// copy string to current head position
											// string has already been tested for overflow, above
	nvStr.wp += strlen(src)+1;				// advance head for next string
	nv->str = dst;
	return (STAT_OK);
}

/* UNUSED
stat_t nv_copy_string_P(nvObj_t *nv, const char *src_P)
{
	char buf[NV_SHARED_STRING_LEN];
	strncpy_P(buf, src_P, NV_SHARED_STRING_LEN);
	return (nv_copy_string(nv, buf));
}
*/

static void _add_object_helper(nvObj_t *nv, const char *token, valueType valuetype)
{
	nv->valuetype = valuetype;
	strncpy(nv->token, token, TOKEN_LEN);

    if ((nv_prev(nv))->valuetype == TYPE_PARENT) {
        nv->depth = (nv_prev(nv))->depth + 1;
    } else {
        nv->depth = (nv_prev(nv))->depth;
    }
}

nvObj_t *nv_add_object(const char *token)  // add an object to the body using a token
{
	nvObj_t *nv = NV_BODY;
	for (uint8_t i=0; i<NV_BODY_LEN; i++) {
		if (nv->valuetype != TYPE_EMPTY) {
			if ((nv = nv_next(nv)) == NULL) {
                return (NULL);               // not supposed to find a NULL; here for safety
            }
			continue;
		}
		// load the index from the token or die trying
		if ((nv->index = nv_get_index((const char *)"",token)) == NO_MATCH) { return (NULL);}
		nv_populate_nv_by_index(nv, nv->index);
		return (nv);
	}
	return (NULL);
}

nvObj_t *nv_add_integer(const char *token, const uint32_t value)// add TYPE_INTEGER object to the body
{
	nvObj_t *nv = NV_BODY;
	for (uint8_t i=0; i<NV_BODY_LEN; i++) {
		if (nv->valuetype != TYPE_EMPTY) {
			if ((nv = nv_next(nv)) == NULL) {
    			return (NULL);               // not supposed to find a NULL; here for safety
			}
			continue;
		}
        _add_object_helper(nv, token, TYPE_INTEGER);
		nv->value_int = value;
		return (nv);
	}
	return (NULL);
}

nvObj_t *nv_add_float(const char *token, const float value)	// add TYPE_FLOAT object to the body
{
	nvObj_t *nv = NV_BODY;
	for (uint8_t i=0; i<NV_BODY_LEN; i++) {
		if (nv->valuetype != TYPE_EMPTY) {
			if ((nv = nv_next(nv)) == NULL) {
    			return (NULL);               // not supposed to find a NULL; here for safety
			}
			continue;
		}
        _add_object_helper(nv, token, TYPE_FLOAT);
		nv->value_flt = value;
		return (nv);
	}
	return (NULL);
}

// ASSUMES A RAM STRING. If you need to post a FLASH string use pstr2str to convert it to a RAM string
nvObj_t *nv_add_string(const char *token, const char *string) // add a string object to the body
{
	nvObj_t *nv = NV_BODY;
	for (uint8_t i=0; i<NV_BODY_LEN; i++) {
		if (nv->valuetype != TYPE_EMPTY) {
			if ((nv = nv_next(nv)) == NULL) {
    			return (NULL);               // not supposed to find a NULL; here for safety
			}
			continue;
		}
        _add_object_helper(nv, token, TYPE_STRING);
		if (nv_copy_string(nv, string) != STAT_OK) {
            return (NULL);
        }
		nv->index = nv_get_index((const char *)"", nv->token);
        return (nv);
	}
	return (NULL);
}

/*
 * nv_add_message() - queue a RAM string as a message in the response (conditionally)
 * nv_add_message_P()
 *
 *  Adds a message to the NV list if in JSON mode and messages are enabled for display
 *	Note: If you need to post a FLASH string use pstr2str to convert it to a RAM string
 */

nvObj_t *nv_add_message(const char *msg)
{
	if ((cs.comm_mode == JSON_MODE) && (js.echo_json_messages != true)) { return (NULL);}
	return(nv_add_string((const char *)"msg", msg));
}

nvObj_t *nv_add_message_P(const char *msg_P)
{
    char msg[LINE_MSG_LEN];
    strcpy_P(msg, msg_P);
    return(nv_add_message(msg));
}

/**** nv_print_list() - print nv_array as JSON or text **********************
 *
 * 	Generate and print the JSON and text mode output strings. Use this function
 *	for all text and JSON output that wants to be in a response header.
 *	Don't just printf stuff.
 *
 *	Inputs:
 *	  json_flags = JSON_OBJECT_FORMAT - print just the body w/o header or footer
 *	  json_flags = JSON_RESPONSE_FORMAT - print a full "r" object with footer
 *
 *	  text_flags = TEXT_INLINE_PAIRS - print text as name/value pairs on a single line
 *	  text_flags = TEXT_INLINE_VALUES - print text as comma separated values on a single line
 *	  text_flags = TEXT_MULTILINE_FORMATTED - print text one value per line with formatting string
 */

void nv_print_list(stat_t status, uint8_t text_flags, uint8_t json_flags)
{
	if (cs.comm_mode == JSON_MODE) {
		json_print_list(status, json_flags);
	} else {
		text_print_list(status, text_flags);
	}
}
