/*
 * util.c - a random assortment of useful functions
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
/* util contains a dog's breakfast of supporting functions that are not specific to tinyg:
 * including:
 *	  - math and min/max utilities and extensions
 *	  - vector manipulation utilities
 */

#include "tinyg.h"
#include "util.h"

#ifdef __AVR
#include <avr/interrupt.h>
#include "xmega/xmega_rtc.h"
#endif

bool FLAGS_NONE[AXES] = { false, false, false, false, false, false };
bool FLAGS_ONE[AXES]  = { true, false, false, false, false, false };
bool FLAGS_ALL[AXES]  = { true, true, true, true, true, true };

/**** Vector utilities ****
 * copy_vector()			- copy vector of arbitrary length
 * get_axis_vector_length()	- return the length of an axis vector
 */

float vector[AXES];	// statically allocated global for vector utilities

/*
void copy_vector(float dst[], const float src[])
{
	memcpy(dst, src, sizeof(dst));
}
*/

float get_axis_vector_length(const float a[], const float b[])
{
	return (sqrt(square(a[AXIS_X] - b[AXIS_X]) +
				 square(a[AXIS_Y] - b[AXIS_Y]) +
				 square(a[AXIS_Z] - b[AXIS_Z]) +
				 square(a[AXIS_A] - b[AXIS_A]) +
				 square(a[AXIS_B] - b[AXIS_B]) +
				 square(a[AXIS_C] - b[AXIS_C])));
}

/**** Math and other general purpose functions ****/

/* Slightly faster (*) multi-value min and max functions
 * 	min3() - return minimum of 3 numbers
 * 	min4() - return minimum of 4 numbers
 * 	max3() - return maximum of 3 numbers
 * 	max4() - return maximum of 4 numbers
 *
 * Implementation tip: Order the min and max values from most to least likely in the calling args
 *
 * (*) Macro min4 is about 20uSec, inline function version is closer to 10 uSec (Xmega 32 MHz)
 * 	#define min3(a,b,c) (min(min(a,b),c))
 *	#define min4(a,b,c,d) (min(min(a,b),min(c,d)))
 *	#define max3(a,b,c) (max(max(a,b),c))
 *	#define max4(a,b,c,d) (max(max(a,b),max(c,d)))
 */

float min3(float x1, float x2, float x3)
{
	float min = x1;
	if (x2 < min) { min = x2;}
	if (x3 < min) { return (x3);}
	return (min);
}

float min4(float x1, float x2, float x3, float x4)
{
	float min = x1;
	if (x2 < min) { min = x2;}
	if (x3 < min) { min = x3;}
	if (x4 < min) { return (x4);}
	return (min);
}

float max3(float x1, float x2, float x3)
{
	float max = x1;
	if (x2 > max) { max = x2;}
	if (x3 > max) { return (x3);}
	return (max);
}

float max4(float x1, float x2, float x3, float x4)
{
	float max = x1;
	if (x2 > max) { max = x2;}
	if (x3 > max) { max = x3;}
	if (x4 > max) { return (x4);}
	return (max);
}


/**** String utilities ****
 * str_unescape() - strip the quotes around a tokenized JSON string (the tokenizer already unescaped it)
 * str_concat()   - concatenate src to dst string and return pointer to NUL of dst string
 * str_asciify()  - turn string into good old American 7 but ASCII - obliterate smart quotes
 */

char *str_unescape(char *str)
{
    char *wr = str;                 // write pointer
	char *start_str = str;

    if (*str == '"') { str++; }     // skip leading quote in string
    while ((*wr = *(str++)) != 0) { wr++; } // shift down over it, NUL included
    if ((wr > start_str) && (*(wr-1) == '"')) { *(wr-1) = 0; } // drop the closing quote only (E082)
    return (start_str);
}

// remove or replace any 8-bit characters with good old American 7 bit ASCII
char *str_asciify(char *str)
{
    char *wr = str;                                     // write pointer
	char *start_str = str;

    do {
        if ((*str == 0xE2) && (*(str+1) == 0x80) && (*(str+2) != 0)) {     // replace so-called "smart" quotes everywhere
            str += 2;
            if ((*str == 0x9C) || (*str == 0x9D)) {
                *wr++ = '\"';
            }
        }
        *str = *str & 0x7F;         // should not be seeing any MSBs in ASCII. Make sure
    } while (str++, *str != 0);     // NUL
    return (start_str);
}

/*
 * str2float() - wrapped version of strtod with additional error checking
 * str2long()  - exact unsigned decimal conversion with integral exponent support
 */
// 
stat_t str2float(const char *str, float *value)
{ 
    char *end;
    *value = (float)strtod(str, &end);
    if (end == str) { return (STAT_BAD_NUMBER_FORMAT); } // failed to convert
    if (*end != 0) { return (STAT_BAD_NUMBER_FORMAT); }  // nonsense following float string
    if (isnan(*value)) { *value = 0; return (STAT_FLOAT_IS_NAN); }
    if (isinf(*value)) { *value = 0; return (STAT_FLOAT_IS_INFINITE); }
    return (STAT_OK);
}

stat_t str2long(const char *str, uint32_t *value)
{
    if (*str == '-') { return (STAT_INPUT_VALUE_RANGE_ERROR); }
    if (*str == '+') { str++; }
    const char *digits_start = str;
    uint16_t digits = 0, fraction = 0;
    bool point = false;
    while ((*str >= '0' && *str <= '9') || *str == '.') {
        if (*str == '.') {
            if (point) { return (STAT_BAD_NUMBER_FORMAT); }
            point = true;
        } else {
            digits++;
            if (point) { fraction++; }
        }
        str++;
    }
    if (digits == 0) { return (STAT_BAD_NUMBER_FORMAT); }
    const char *digits_end = str;
    int16_t exponent = 0;
    if (*str == 'e' || *str == 'E') {
        str++;
        bool negative = (*str == '-');
        if (*str == '-' || *str == '+') { str++; }
        if (*str < '0' || *str > '9') { return (STAT_BAD_NUMBER_FORMAT); }
        do {
            if (exponent < 1000) {
                exponent = exponent * 10 + (*str - '0');
                if (exponent > 1000) { exponent = 1000; }
            }
            str++;
        } while (*str >= '0' && *str <= '9');
        if (negative) { exponent = -exponent; }
    }
    if (*str != 0) { return (STAT_BAD_NUMBER_FORMAT); }

    // JSON input is bounded to 254 bytes. Count decimal places exactly: AVR double
    // cannot distinguish UINT32_MAX from UINT32_MAX+1, nor a tiny fractional tail.
    int16_t shift = exponent - (int16_t)fraction;
    int16_t keep = (int16_t)digits + ((shift < 0) ? shift : 0);
    uint32_t result = 0;
    for (const char *p=digits_start; p<digits_end; p++) {
        if (*p == '.') { continue; }
        uint8_t digit = *p - '0';
        if (keep-- > 0) {
            if (result > (UINT32_MAX - digit) / 10) { return (STAT_INPUT_VALUE_RANGE_ERROR); }
            result = result * 10 + digit;
        } else if (digit != 0) {
            return (STAT_VALUE_TYPE_ERROR);       // non-integral value
        }
    }
    while (shift-- > 0 && result != 0) {
        if (result > UINT32_MAX / 10) { return (STAT_INPUT_VALUE_RANGE_ERROR); }
        result *= 10;
    }
    *value = result;
    return (STAT_OK);
}

/*
 * pstr2str() - return an AVR style progmem string as a RAM string. No effect on ARMs
 *
 *	This function deals with FLASH memory string confusion between the AVR serias and ARMs.
 *	AVRs typically have xxxxx_P() functions which take strings from FLASH as args.
 *	On ARMs there is no need for this as strings are handled identically in FLASH and RAM.
 *
 *	This function copies a string from FLASH to a pre-allocated RAM buffer - see main.c for
 *	allocation and max length. On the ARM it's a pass through that just returns the address
 *	of the input string
 */
char *pstr2str(const char *pgm_string)
{
#ifdef __AVR
	strncpy_P(text_item, pgm_string, TEXT_ITEM_LEN);
	return (text_item);
#endif
}

/*
 * adapted string concatenation functions
 *
 *  strcat_string()    - add a string to a base string with opening/closing quotes
 *  strcat_literal_P() - add a PSTR string to a base string with no opening / closing quotes
 *  strcat_integer()   - add an unsigned integer value to a string
 *  strcat_signed()    - add a signed integer value to a string
 *  strcat_float()     - add a floating point valu to a string with defined precision digits
 *
 *  All the above perform the same basic function:
 *    - add an element to a base string defined as the dst. 
 *    - terminate the string with NUL
 *    - return a pointer to the terminating NUL
 *    - numeric routines perform the approriate conversion
 *    _ _P routines accept PSTR strings as input
 */

// strcat_string() escapes quote, backslash and control bytes so the output stays valid JSON (E102).
// It writes nothing and returns NULL unless the whole quoted string and its NUL fit in capacity.
char *strcat_string(char *str, const char *src, size_t capacity)
{
    size_t need = 3;                                // two quotes and the NUL
    for (const char *s = src; *s != 0; s++) {
        unsigned char c = *s;
        need += (c < 0x20) ? 6 : ((c == '"') || (c == '\\')) ? 2 : 1;
    }
    if (need > capacity) { return (NULL); }
    *str++ = '"';
    while (*src != 0) {
        unsigned char c = *src++;
        if (c < 0x20) {
            *str++ = '\\'; *str++ = 'u'; *str++ = '0'; *str++ = '0';
            *str++ = "0123456789abcdef"[c >> 4];
            *str++ = "0123456789abcdef"[c & 0x0F];
            continue;
        }
        if ((c == '"') || (c == '\\')) { *str++ = '\\'; }
        *str++ = c;
    }
    *str++ = '"';
    *str = 0;
    return (str);
}

char *strcat_literal_P(char *str, const char *src)
{
#ifdef __AVR
    strcpy_P(str, src);
    while (*str++ != 0);
    return (--str);
#endif
}

char *strcat_integer(char *str, const uint32_t value)
{
    str += sprintf_P(str, PSTR("%lu"), value);
    return (str);
}

char *strcat_signed(char *str, const int32_t value)
{
    str += sprintf_P(str, PSTR("%ld"), (long)value);
    return (str);
}

char *strcat_float(char *str, const float value, const uint8_t precision)
{
    fntoa(str, value, precision);
    while (*str++ != 0);
    return (--str);
}


/*
 * fntoa() - return ASCII string given a float and a decimal precision value
 *
 *	Returns length of string, less the terminating NUL character
 */
char fntoa(char *str, float n, uint8_t precision)
{
    // handle special cases
	if (isnan(n)) {
		strcpy(str, "nan");
		return (3);

	} else if (isinf(n)) {
		strcpy(str, "inf");
		return (3);

	} else if (precision == 0 ) { return((char)sprintf_P((char *)str, PSTR("%0.0f"), (double) n));
	} else if (precision == 1 ) { return((char)sprintf_P((char *)str, PSTR("%0.1f"), (double) n));
	} else if (precision == 2 ) { return((char)sprintf_P((char *)str, PSTR("%0.2f"), (double) n));
	} else if (precision == 3 ) { return((char)sprintf_P((char *)str, PSTR("%0.3f"), (double) n));
	} else if (precision == 4 ) { return((char)sprintf_P((char *)str, PSTR("%0.4f"), (double) n));
	} else if (precision == 5 ) { return((char)sprintf_P((char *)str, PSTR("%0.5f"), (double) n));
	} else if (precision == 6 ) { return((char)sprintf_P((char *)str, PSTR("%0.6f"), (double) n));
	} else if (precision == 7 ) { return((char)sprintf_P((char *)str, PSTR("%0.7f"), (double) n));
	} else					    { return((char)sprintf_P((char *)str, PSTR("%f"), (double) n)); }
}

/*
 * compute_checksum() - calculate the checksum for a string
 *
 *	Stops calculation on null termination or length value if non-zero.
 * 	This is based on the the Java hashCode function. See http://en.wikipedia.org/wiki/Java_hashCode()
 */
/*
#define HASHMASK 9999
uint16_t compute_checksum(char const *string, const uint16_t length)
{
	uint32_t h = 0;
	uint16_t len = strlen(string);
	if (length != 0) len = min(len, length);
    for (uint16_t i=0; i<len; i++) {
		h = 31 * h + string[i];
    }
    return (h % HASHMASK);
}
*/
/*
 * SysTickTimer_getValue() - this is a hack to get around some compatibility problems
 */

#ifdef __AVR
uint32_t SysTickTimer_getValue()
{
	uint8_t saved_sreg = SREG;						// four bytes the RTC interrupt rewrites (E190)
	cli();
	uint32_t ticks = rtc.sys_ticks;
	SREG = saved_sreg;
	return (ticks);
}
#endif // __AVR
