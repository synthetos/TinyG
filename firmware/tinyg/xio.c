/*
 * xio.c - Xmega IO devices - common code file
 * Part of TinyG project (g1)
 *
 * Copyright (c) 2010 - 2016 Alden S. Hart Jr.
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
/* ----- XIO - Xmega Device System ----
 *
 * XIO provides common access to native and derived xmega devices (see table below)
 * XIO devices are compatible with avr-gcc stdio and also provide some special functions
 * that are not found in stdio.
 *
 * Stdio support:
 *	- http://www.nongnu.org/avr-libc/user-manual/group__avr__stdio.html
 * 	- Stdio compatible putc() and getc() functions provided for each device
 *	- This enables fgets, printf, scanf, and other stdio functions
 * 	- Full support for formatted printing is provided (including floats)
 * 	- Assignment of a default device to stdin, stdout & stderr is provided
 *	- printf() and printf_P() send to stdout, so use fprintf() to stderr
 *		for things that should't go over RS485 in SLAVE mode
 *
 * Facilities provided beyond stdio:
 *	- Supported devices include:
 *		- USB (derived from USART)
 *		- RS485 (derived from USART)
 *		- SPI devices and slave channels
 *		- Program memory "files" (read only)
 *	- Stdio FILE streams are managed as bindings to the above devices
 *	- Additional functions provided include:
 *		- open() - initialize parameters, addresses and flags
 *		- gets() - non-blocking input line reader - extends fgets
 *		- ctrl() - ioctl-like knockoff for setting device parameters (flags)
 *		- signal handling: interrupt on: feedhold, cycle_start, ctrl-x software reset
 *		- interrupt buffered RX and TX functions
 *		- XON/XOFF software flow control
 */
/* ----- XIO - Some Internals ----
 *
 * XIO layers are: (1) xio virtual device (root), (2) xio device type, (3) xio devices
 *
 * The virtual device has the following methods:
 *	xio_init() - initialize the entire xio system
 *	xio_open() - open a device indicated by the XIO_DEV number
 *	xio_ctrl() - set control flags for XIO_DEV device
 *	xio_gets() - get a string from the XIO_DEV device (non blocking line reader)
 *	xio_getc() - read a character from the XIO_DEV device (not stdio compatible)
 *	xio_putc() - write a character to the XIO_DEV device (not stdio compatible)
 *  xio_set_baud() - set baud rates for devices for which this is meaningful
 *
 * The device type layer currently knows about USARTS, SPI, and File devices. Methods are:
 *	xio_init_<type>() - initializes the devices of that type
 *
 * The device layer currently supports: USB, RS485, SPI channels, PGM file reading. methods:
 *	xio_open<device>() - set up the device for use or reset the device
 *	xio_ctrl<device>() - change device flag controls
 *	xio_gets<device>() - get a string from the device (non-blocking)
 *	xio_getc<device>() - read a character from the device (stdio compatible)
 *	xio_putc<device>() - write a character to the device (stdio compatible)
 *
 * The virtual level uses XIO_DEV_xxx numeric device IDs for reference.
 * Lower layers are called using the device structure pointer xioDev_t *d
 * The stdio compatible functions use pointers to the stdio FILE structs.
 */
#include <string.h>					// for memset()
#include <stdio.h>					// precursor for xio.h
#include <avr/pgmspace.h>			// precursor for xio.h
#include <avr/interrupt.h>			// cli() in xio_flush_input()

#include "xio.h"					// all device includes are nested here
#include "tinyg.h"					// needed by init() for default source
#include "config.h"					// needed by init() for default source
#include "controller.h"				// needed by init() for default source
#include "report.h"
#include "util.h"
#include "canonical_machine.h"      // for assertions cm_panic

buf_mgr_t bm;
buf_pool_t bufpool;
xioSingleton_t xio;
xioDev_t ds[XIO_DEV_COUNT];
xioUsart_t us[XIO_DEV_USART_COUNT];
xioSpi_t spi[XIO_DEV_SPI_COUNT];
xioFile_t fs[XIO_DEV_FILE_COUNT];

static uint8_t active_rx_mode;
static void _free_processed_buffer(void);
static char *_next_buffer_to_process(devflags_t *flags);
static void _init_readline_charmode(void);
static void _init_readline_linemode(void);

static char *_readline_charmode(devflags_t *flags, uint16_t *size);
static char *_readline_linemode(devflags_t *flags, uint16_t *size);
static devflags_t _classify_line(const char *line, uint16_t size);

/********************************************************************************
 * XIO Initializations, Resets and Assertions
 */
/*
 * xio_init() - initialize entire xio sub-system
 */
void xio_init()
{
	// set memory integrity check
	xio_set_stderr(0);				// set a bogus value; may be overwritten with a real value

    active_rx_mode = RX_MODE_CHAR;
	memset(&xio, 0, sizeof(xioSingleton_t));	// clear all values

	// setup device types
	xio_init_usart();
	xio_init_spi();
	xio_init_file();

	// open individual devices (file device opens occur at time-of-use)
	xio_open(XIO_DEV_USB,  0, USB_FLAGS);

#ifdef XIO_DEV_RS485
	xio_open(XIO_DEV_RS485,0, RS485_FLAGS);
#endif
#ifdef XIO_DEV_SPI1
	xio_open(XIO_DEV_SPI1, 0, SPI_FLAGS);
#endif
#ifdef XIO_DEV_SPI2
	xio_open(XIO_DEV_SPI2, 0, SPI_FLAGS);
#endif

    // set up XIO buffers and pointers
    _init_readline_charmode();
    _init_readline_linemode();

	xio_init_assertions();
}

/*
 * xio_init_assertions()
 * xio_test_assertions() - validate operating state
 *
 * NOTE: xio device assertions are set up as part of xio_open_generic()
 *		 This system is kind of brittle right now because if a device is
 *		 not set up then it will fail in the assertions test. Need to fix this.
 */

void xio_init_assertions() { return; }

uint8_t xio_test_assertions()
{
    if ((BAD_MAGIC(ds[XIO_DEV_USB].magic_start)) ||   (BAD_MAGIC(ds[XIO_DEV_USB].magic_end)) ||
        (BAD_MAGIC(ds[XIO_DEV_RS485].magic_start)) || (BAD_MAGIC(ds[XIO_DEV_RS485].magic_end)) ||
        (BAD_MAGIC(ds[XIO_DEV_SPI1].magic_start)) ||  (BAD_MAGIC(ds[XIO_DEV_SPI1].magic_end)) ||
//        (BAD_MAGIC(ds[XIO_DEV_SPI2].magic_start)) ||  (BAD_MAGIC(ds[XIO_DEV_SPI2].magic_end)) ||
        (stderr != xio.stderr_shadow)) {
        return(cm_panic_P(STAT_XIO_ASSERTION_FAILURE, PSTR("xio_test_assertions()")));
    }
    return (STAT_OK);
}

/*
 * xio_isbusy() - return TRUE if XIO sub-system is busy
 *
 *	This function is here so that the caller can detect that the serial system is active
 *	and therefore generating interrupts. This is a hack for the earlier AVRs that require
 *	interrupts to be disabled for EEPROM write so the caller can see if the XIO system is
 *	quiescent. This is used by the G10 deferred writeback persistence functions.
 *
 *	Idle conditions:
 *	- The serial RX buffer is empty, indicating with some probability that data is not being sent
 *	- The serial TX buffers are empty
 */

uint8_t xio_isbusy()
{
	if (xio_get_rx_bufcount_usart(&USBu) != 0) return (true);
	if (xio_get_tx_bufcount_usart(&USBu) != 0) return (true);
	return (false);
}

/*
 * xio_reset_working_flags()
 */

void xio_reset_working_flags(xioDev_t *d)
{
	d->signal = 0;
	d->flag_in_line = 0;
	d->flag_eol = 0;
	d->flag_eof = 0;
}

/*
 * xio_init_device() - generic initialization function for any device
 *
 *	This binds the main fucntions and sets up the stdio FILE structure
 *	udata is used to point back to the device struct so it can be gotten
 *	from getc() and putc() functions.
 *
 *	Requires device open() to be run prior to using the device
 */
void xio_open_generic(uint8_t dev, x_open_t x_open,
								   x_ctrl_t x_ctrl,
								   x_gets_t x_gets,
								   x_getc_t x_getc,
								   x_putc_t x_putc,
								   x_flow_t x_flow)
{
	xioDev_t *d = &ds[dev];
	memset (d, 0, sizeof(xioDev_t));
	d->magic_start = MAGICNUM;
	d->magic_end = MAGICNUM;
	d->dev = dev;

	// bind functions to device structure
	d->x_open = x_open;
	d->x_ctrl = x_ctrl;
	d->x_gets = x_gets;
	d->x_getc = x_getc;	// you don't need to bind getc & putc unless you are going to use them directly
	d->x_putc = x_putc;	// they are bound into the fdev stream struct
	d->x_flow = x_flow;

	// setup the stdio FILE struct and link udata back to the device struct
	fdev_setup_stream(&d->file, x_putc, x_getc, _FDEV_SETUP_RW);
	fdev_set_udata(&d->file, d);		// reference yourself for udata
}

/********************************************************************************
 * PUBLIC ENTRY POINTS - access the functions via the XIO_DEV number
 * xio_open() - open function
 * xio_gets() - entry point for non-blocking get line function
 * xio_getc() - entry point for getc (not stdio compatible)
 * xio_putc() - entry point for putc (not stdio compatible)
 *
 * It might be prudent to run an assertion such as below, but we trust the callers:
 * 	if (dev < XIO_DEV_COUNT) blah blah blah
 *	else  return (_FDEV_ERR);	// XIO_NO_SUCH_DEVICE
 */
FILE *xio_open(uint8_t dev, const char *addr, flags_t flags)
{
	return (ds[dev].x_open(dev, addr, flags));
}

int xio_gets(const uint8_t dev, char *buf, const int size)
{
	return (ds[dev].x_gets(&ds[dev], buf, size));
}

int xio_getc(const uint8_t dev)
{
	return (ds[dev].x_getc(&ds[dev].file));
}

int xio_putc(const uint8_t dev, const char c)
{
	return (ds[dev].x_putc(c, &ds[dev].file));
}

/*
 * xio_ctrl() - PUBLIC set control flags (top-level XIO_DEV access)
 * xio_ctrl_generic() - PRIVATE but generic set-control-flags
 */
int xio_ctrl(const uint8_t dev, const flags_t flags)
{
	return (xio_ctrl_generic(&ds[dev], flags));
}

#define SETFLAG(t,f) if ((flags & t) != 0) { d->f = true; }
#define CLRFLAG(t,f) if ((flags & t) != 0) { d->f = false; }

int xio_ctrl_generic(xioDev_t *d, const flags_t flags)
{
	SETFLAG(XIO_BLOCK,		flag_block);
	CLRFLAG(XIO_NOBLOCK,	flag_block);
	SETFLAG(XIO_XOFF,		flag_xoff);
	CLRFLAG(XIO_NOXOFF,		flag_xoff);
	SETFLAG(XIO_ECHO,		flag_echo);
	CLRFLAG(XIO_NOECHO,		flag_echo);
	SETFLAG(XIO_CRLF,		flag_crlf);
	CLRFLAG(XIO_NOCRLF,		flag_crlf);
	SETFLAG(XIO_IGNORECR,	flag_ignorecr);
	CLRFLAG(XIO_NOIGNORECR,	flag_ignorecr);
	SETFLAG(XIO_IGNORELF,	flag_ignorelf);
	CLRFLAG(XIO_NOIGNORELF,	flag_ignorelf);
	SETFLAG(XIO_LINEMODE,	flag_linemode);
	CLRFLAG(XIO_NOLINEMODE,	flag_linemode);
	return (XIO_OK);
}

/*
 * xio_set_baud() - PUBLIC entry to set baud rate
 *	Currently this only works on USART devices
 */
int xio_set_baud(const uint8_t dev, const uint8_t baud)
{
	xioUsart_t *dx = (xioUsart_t *)&us[dev - XIO_DEV_USART_OFFSET];
	xio_set_baud_usart(dx, baud);
	return (XIO_OK);
}

/*
 * xio_fc_null() - flow control null function
 */
void xio_fc_null(xioDev_t *d)
{
    (void)d;
	return;
}

/*
 * xio_set_stdin()  - set stdin from device number
 * xio_set_stdout() - set stdout from device number
 * xio_set_stderr() - set stderr from device number
 *
 *	stderr is defined in stdio as __iob[2]. Turns out stderr is the last RAM
 *	allocated by the linker for this project. We usae that to keep a shadow
 *	of __iob[2] for stack overflow detection and other memory corruption.
 */
void xio_set_stdin(const uint8_t dev) { stdin  = &ds[dev].file; }
void xio_set_stdout(const uint8_t dev) { stdout = &ds[dev].file; }
void xio_set_stderr(const uint8_t dev)
{
	stderr = &ds[dev].file;
	xio.stderr_shadow = stderr;		// this is the last thing in RAM, so we use it as a memory corruption canary
}

/***************************************************************************************
 * readline() - serial reader wrapper
 *
 *  Arguments:
 *   *flags - One of: DEV_IS_CTRL, DEV_IS_DATA, DEV_IS_BOTH
 *   *size  - Set max size for buffer
 *
 *  Returns:
 *    *char - which will be one of:
 *          - a valid char pointer to buffer containing a full line of text
 *          - NULL (0) if there is no text to process
 *          - _FDEV_ERR (-1) if the line overflowed the input buffer
 *
 *   *flags - returns set to one of: DEV_IS_CTRL, DEV_IS_DATA, DEV_IS_NONE
 */

char *readline(devflags_t *flags, uint16_t *size)
{
    if (active_rx_mode != xio.rx_mode) {
        xioDev_t *usb = &ds[XIO_DEV_USB];
        if (active_rx_mode == RX_MODE_LINE) {
            // The controller has released its line. Drain posted lines before reusing the pool.
            _free_processed_buffer();
            for (uint8_t i=0; i<RX_HEADERS; i++) {
                if (bm.buf[i].state == BUFFER_FULL) {
                    char *line = _next_buffer_to_process(flags);
                    *size = line ? strlen(line) + 1 : 0;
                    return (line);
                }
            }
            // A USART read may already have started the following line in another pool slot.
            if (usb->flag_in_line && usb->len) {
                memmove(bufpool.rx_pool, usb->buf, usb->len);
                usb->buf = bufpool.rx_pool;
                usb->size = min(RX_BUFFER_POOL_SIZE, UINT8_MAX);  // as xio_gets_usart(): len is uint8_t
            } else {
                usb->flag_in_line = false;
                usb->len = 0;
            }
        } else {
            // Finish a retained/partial character-mode line before changing its reader.
            if ((xio.buf_state == BUFFER_FULL) ||
                (usb->flag_in_line && usb->len)) {
                return (_readline_charmode(flags, size));
            }
            usb->flag_in_line = false;
            usb->len = 0;
        }
        _init_readline_linemode();
        _init_readline_charmode();
        xio.buf_state = BUFFER_FREE;
        xio.buf_size = 0;
        active_rx_mode = xio.rx_mode;
    }
    if (active_rx_mode == RX_MODE_CHAR) {
        return (_readline_charmode(flags, size));
    }
    char *line = _readline_linemode(flags, size);
    *size = (line && (line != (char *)_FDEV_ERR)) ? strlen(line) + 1 : 0;   // a damaged line has no length (E162)
    return (line);
}

// ****************************************************************************
// **** LINE MODE READLINE ****************************************************
// ****************************************************************************
/*
 * Terms:
 *  - "Header" refers to the buffer control structure buf_hdr_t
 *  - "Buffer" refers to the actual character buffer RAW allocated from the rx pool
 *  - "Pool" refers to a char array from which buffers are allocated
 *  - "Free" refers to a header that is unallocated and available for use
 *  - "Used" refers to a header that has an allocated buffer and is in some state of use
 *  - "Base" refers to the bottom of the memory pool or header list
 *  - "Top" refers to the top of the memory pool or header list
 *
 * Operation:
 *  - The header list (buf) is a circular FIFO implemented as a forward linked list
 *      - "used" headers point to the dynamically allocated memory buffers (bufp)
 *      - "free" headers have no allocated memory
 *  - Headers are added to the top (newest element) and removed from the base (oldest element).
 *      - When 2 or more headers in use the used_base and used_top are 2 distinct headers
 *      - If only one header is in use then used_base and used_top point to the same header whose state != BUFFER_FREE
 *      - If no headers are in use then used_base and used_top point to the same header whose state == BUFFER_FREE
 *      - If the header queue is full (maxed out) used_base and used_top are adjacent, with no free headers in between
 *      - The used_top header is usually FILLING
 *      - The used_base header is usually FULL
 *      - There is a possible case of used_base == used_top where state == BUFFER_FRAGMENT. this is cleaned up.
 *  - Free (unused) headers start above used_top and are advanced "upwards"
 *      - All data in a free header is invalid except the BUFFER_FREE state
 *
 * Assumptions and Constraints. We can guarantee or must anticipate the following behaviors:
 *  - There can only be zero or one BUFFER_FILLING header, otherwise this in a system error
 *  - There can only be zero or one BUFFER_PROCESSING header, otherwise this in a system error
 *  - When readline() is called it should always attempt free the current BUFFER_PROCESSING, if one exists
 *      - Based on assumption that readline is only called after the controller is done with the PROCESSING buffer
 */
static void _init_readline_linemode()
{
    bm.pool_base = bufpool.rx_pool;                 // base address of RX buffer pool
    bm.pool_top = bufpool.rx_pool + sizeof(bufpool.rx_pool); // address of top of RX buffer pool

    bm.used_base = bm.buf;                          // initialize to first header block
    bm.used_top = bm.buf;                           // same
    bm.fragments = 0;
    bm.free_headers = RX_HEADERS;                   // used to report buffers available
    bm.out_of_ram = false;
    bm.requested_size = RX_BUFFER_MIN_SIZE;         // this parameter may be overwritten later
    for (uint8_t i=0; i<RX_HEADERS; i++) {          // initialize buffer headers
        bm.buf[i].bufnum = i;                       // +++++ DIAGNOSTIC ONLY - NUMBER THE HEADER
        bm.buf[i].size = 0;
        bm.buf[i].state = BUFFER_FREE;
        bm.buf[i].bufp = bm.pool_base;              // point all bufs to the base of RAM
        bm.buf[i].pv = &bm.buf[i ? i-1 : RX_HEADERS-1]; // link pv without a before-array pointer
        bm.buf[i].nx = &bm.buf[(i+1 == RX_HEADERS) ? 0 : i+1]; // circular nx link
    }
}

//#pragma GCC optimize ("O0")

/*
 * xio_reset_readline_linemode()
 */

void xio_reset_readline_linemode()
{
    _init_readline_linemode();
}

/*
 * xio_flush_input() - drop the input a host '%' asked for: RX ring bytes before its mark (all of them
 *	without a mark), the line being read, line-mode buffers and a held char-mode line (E146)
 *
 *  Main loop only (requested queue flush). The RX ISR also writes the ring and line state.
 */

// Main loop only: discard canned-file lines while preserving unread USB bytes.
void xio_cancel_pgm_source(void)
{
    if (xio.primary_src != XIO_DEV_PGM) { return; }
    controller_reset_source();
    _init_readline_linemode();
    xio.buf_state = BUFFER_FREE;
}

void xio_flush_input()
{
    xio_cancel_pgm_source();
    uint8_t sreg = SREG;
    cli();
    xio_drop_usb_rx_before_mark();          // a host '%' keeps what was sent after it (E146)
    xio_fc_usart(&USB);                     // release XOFF/RTS only if what is kept is under the low mark
    SREG = sreg;
    _init_readline_linemode();
    xio.buf_state = BUFFER_FREE;
}

/*
 * xio_rx_data_pending() - a data line was read but has not run yet (rt quiescence token)
 *
 *	Line mode holds several lines and serves control lines first, so an older data line can still be
 *	waiting while a control line runs. Character mode retains one data line while the planner is full.
 */
uint8_t xio_rx_data_pending(void)
{
    if (active_rx_mode == RX_MODE_CHAR) {
        return (xio.buf_state == BUFFER_FULL);
    }
    for (uint8_t i=0; i<RX_HEADERS; i++) {
        if ((bm.buf[i].state == BUFFER_FULL) && (bm.buf[i].flags & DEV_IS_DATA)) {
            return (true);
        }
    }
    return (false);
}

/*
 * xio_get_line_buffers_available()
 */

uint8_t xio_get_line_buffers_available()
{
    if (bm.out_of_ram) {
        return (0);
    }
    return (bm.free_headers);
}

/*
 * xio_is_control() - return true if line is a control line
 */
/*
uint8_t xio_is_control(char *str)
{
    return (strchr("{$?!~%Hh", *str) != NULL);  // a match indicates control line
}
*/
/*
 * _get_free_buffer() - get a free buffer header and allocate space
 *
 *   Args:
 *    - requested_size - will fail if the requested size cannot be allocated
 *
 *   Returns:
 *    - char * pointer to a buffer of size at least 'requested_size'
 *    - NULL if this the request is not possible
 */

static char *_get_free_buffer(uint16_t requested_size)
{
    buf_mgr_t *b = &bm;                     // local pointer to buffer manager
    buf_hdr_t *top = b->used_top;           // local pointer to top of used list
    buf_hdr_t *free = top->nx;              // local pointer to (ostensibly) free header

    // setup base and top pointers and look for no-free-headers case
    if ((top == b->used_base) && (top->state == BUFFER_FREE)) { // if there are zero used buffers
        b->free_headers = RX_HEADERS;
        free = top;
    }
    if (free->state != BUFFER_FREE) {       // buffer headers are maxed out
        b->free_headers = 0;
        return (NULL);                      // this happens if there are no more free headers left
    }

    // initialize the buffer pointer to a meaningful location
    if (top->state != BUFFER_FREE) {                    // meaning the buffer pointer is valid
        free->bufp = top->bufp + top->size +1;          // set buffer pointer just past used_top
    } else if (b->used_base->state != BUFFER_FREE) {    // meaning the used_base buffer pointer is valid
        free->bufp = b->used_base->bufp + b->used_base->size +1;
    } else {
       free->bufp = b->pool_base;
    }

//    free->bufp = top->bufp + top->size +1;              // set the buffer pointer just past used_top
    if ((free->bufp < b->pool_base) || (free->bufp > b->pool_top)) {
        free->bufp = b->pool_base;                      // never supposed to happen, but protects against memory faults
    }

    bool wrapped = (top->state != BUFFER_FREE) && (b->used_base->state != BUFFER_FREE) &&
                   (top->bufp < b->used_base->bufp);
    char *limit = wrapped ? b->used_base->bufp : b->pool_top;

    // A wrapped allocation must stop before the oldest live buffer.
    if ((uint16_t)(limit - free->bufp) > requested_size) {      // is there enough RAM at the top?
        free->size = limit - free->bufp -1;           // claim all available RAM (no reason not to)

    // if not, attempt to allocate free RAM below the used_base (wraparound case)
    } else if (!wrapped && (b->used_base->state != BUFFER_FREE) &&
               ((uint16_t)(b->used_base->bufp - b->pool_base) > requested_size)) {
        free->bufp = b->pool_base;                          // reset the pointer to the base
        free->size = b->used_base->bufp - b->pool_base -1;  // claim all available RAM

    // this happens if there is insufficient RAM left
    } else {
        bm.out_of_ram = true;
        return (NULL);
    }
    b->out_of_ram = false;
    b->free_headers--;
    free->state = BUFFER_FILLING;      // claim the header
    b->used_top = free;                // advance the top to the filling buffer
    return (free->bufp);
}

/*
 * _get_filling_buffer() - get char * pointer to the currently filling buffer or NULL if none found
 *
 *  If there is a filling buffer it will always be found at the top of the used headers
 */

static char *_get_filling_buffer()
{
    if (bm.used_top->state == BUFFER_FILLING) {
        return (bm.used_top->bufp);
    }
    return (NULL);  // This is OK. Didn't have a buffer that was filling
}

/*
 * _post_buffer() - post a FILLING buffer to FULL status
 */

static void _post_buffer()
{
    char c = NUL;
    buf_mgr_t *b = &bm;
    buf_hdr_t *top = b->used_top;           // posting buffer is always at top of used list

    // clean up the buffer by cursoring past any leading white space, and discard blank lines
    // the FOR loop shouldn't ever finish - it's here for protection
    for (uint8_t i=0; i<top->size; i++, top->bufp++) {
        c = *(top->bufp);
        if (c == NUL) {                     // blank line. NOTE: LFs and CRs were replaced w/NUL during xio_gets_usart()
            top->state = BUFFER_FREE;       // undo the buffer and return
            if (top != b->used_base) {      // drop the top down unless top == base
                b->used_top = top->pv;
            }
            b->free_headers++;
            return;
        }
        if (c <= ' ') {                     // remove leading white space
            continue;
        }
        break;
    }

    // set the size, accounting for the terminating NUL. Gives back unused RAM
    top->size = strlen(top->bufp) + 1;

    // set flags for buffer
    top->flags = _classify_line(top->bufp, top->size);
    top->state = BUFFER_FULL;
}

/*
 * _json_wraps_gcode() - scan top-level keys without changing the input buffer
 */

static bool _json_space(char c)
{
    return (((c > NUL) && (c <= ' ')) || (c == 0x7f));
}

static bool _json_wraps_gcode(const char *line, const char *end)
{
    uint16_t depth = 1;
    uint8_t key_length = 0;
    bool key = true, quoted = false, gc = true, txt = true;

    for (const char *p = line + 1; (p < end) && (*p != NUL); p++) {
        char c = *p;
        if ((uint8_t)c >= 0x80) { return (true); } // tokenizer normalizes non-ASCII input
        if (key) {
            if (c == '"') { continue; }
            if (_json_space(c)) { continue; }    // tokenizer removes whitespace inside keys too
            if (c == ':') {
                const char *v = p + 1;
                while ((v < end) && _json_space(*v)) { v++; }
                if ((v == end) || (*v == NUL)) { return (false); }
                if (gc && (key_length == 2) && (*v != 'n') && (*v != 'N')) {
                    return (true);
                }
                if (txt && (key_length == 3) && (*v == '"') && (++v < end) && (*v != NUL) &&
                    (*v != '"') && (strchr_P(PSTR("$?Hh"), *v) == NULL)) {
                    return (true);              // nested JSON in txt also waits for planner room
                }
                key = false;
                continue;
            }
            if (c == '}') { return (false); }
            if ((c >= 'A') && (c <= 'Z')) { c += 'a' - 'A'; }
            gc = gc && (key_length < 2) && (c == pgm_read_byte(PSTR("gc") + key_length));
            txt = txt && (key_length < 3) && (c == pgm_read_byte(PSTR("txt") + key_length));
            if (key_length < 4) { key_length++; }
            continue;
        }
        if (quoted) {
            // Match the tokenizer: only a quote immediately following '\\' is escaped.
            if (c == '\\') {
                if ((p + 1 < end) && (p[1] == '"')) { p++; }
            } else if (c == '"') {
                quoted = false;
            }
            continue;
        }
        if (c == '"') { quoted = true; }
        else if ((c == '{') || (c == '[')) { depth++; }
        else if ((c == '}') || (c == ']')) {
            if (--depth == 0) { return (false); }
        } else if ((c == ',') && (depth == 1)) {
            key = gc = txt = true;
            key_length = 0;
        }
    }
    return (false);
}

/*
 * _classify_line() - use the same planner gate in line and character receive modes
 */

static devflags_t _classify_line(const char *line, uint16_t size)
{
    const char *end = line + size;
    while ((line < end) && _json_space(*line)) { line++; }
    if ((line == end) || (*line == NUL)) { return (DEV_IS_CTRL); }
    if ((*line == '?') && ((line+1) < end) && (line[1] != NUL)) {
        line++;                 // the dispatcher drops one stray '?' and runs the rest: classify the rest,
    }                           // so '?G1' waits for planner room like 'G1' (E053); a lone '?' stays CTRL
    if (*line == '{') {
        return (_json_wraps_gcode(line, end) ? DEV_IS_DATA : DEV_IS_CTRL);
    }
    return ((strchr_P(PSTR("$?!~%Hh"), *line) == NULL) ? DEV_IS_DATA : DEV_IS_CTRL);
}

/*
 * _next_buffer_to_process() - Search ctrl first, then data; send NULL if nothing to process
 */

/*
 * _post_overflow() - post a truncated (overlong) line, flagged so the controller rejects it
 *
 *	The line is answered with one error and never run, so its text doesn't matter - but it must be
 *	posted: _post_buffer() drops a blank line, and an overlong line of only spaces would then get no
 *	answer (and flagging used_top afterwards would hit the previous command).
 */
static void _post_overflow(char *bufp)
{
    buf_hdr_t *hdr = bm.used_top;                       // the overflowing line's own header
    char *c = bufp;
    while ((*c != NUL) && (*c <= ' ')) { c++; }
    if (*c == NUL) {
        strcpy_P(bufp, PSTR("(line too long)"));        // whitespace only: give it text so it is posted
    }
    _post_buffer();
    hdr->flags |= DEV_IS_OVERFLOW;
}

static char *_next_buffer_to_process(devflags_t *flags)
{
    buf_hdr_t *hdr = bm.used_base;     // initialize header pointer to first used block

    // scan the used list for the lowest ctrl header
    if (*flags & DEV_IS_CTRL) {                             // use '&' to allow DEV_IS_BOTH
        for (uint8_t i=0; i<RX_HEADERS; i++, hdr=hdr->nx) { // only process headers once
            if (hdr->state == BUFFER_FREE) {                // terminate the scan
                break;
            }
            if ((hdr->state == BUFFER_FULL) && (hdr->flags & DEV_IS_CTRL)) {
                *flags = (DEV_IS_CTRL) | (hdr->flags & DEV_IS_OVERFLOW);                     // set as control only
                hdr->state = BUFFER_PROCESSING;
                return (hdr->bufp);
            }
        }
    }

    // next scan the used list for the lowest data header
    hdr = bm.used_base;                                     // reset pointer to first used block
    if (*flags & DEV_IS_DATA) {                             // use '&' to allow DEV_IS_BOTH
        for (uint8_t i=0; i<RX_HEADERS; i++, hdr=hdr->nx) { // make sure you only process the header queue once
            if (hdr->state == BUFFER_FREE) {                // exit the scan
                break;
            }
            if ((hdr->state == BUFFER_FULL) && (hdr->flags & DEV_IS_DATA)) {
                *flags = (DEV_IS_DATA) | (hdr->flags & DEV_IS_OVERFLOW);
                hdr->state = BUFFER_PROCESSING;
                return (hdr->bufp);
            }
        }
    }

    // This is OK. Didn't have anything to process
    *flags = (DEV_IS_NONE);
    return (NULL);
}

/*
 * _free_processed_buffer() - return the processing buffer to the free list or exit silently
 *
 *  There are some conditions. Generally, the buffer to free will be found at used_base.
 *  But not if there is a mix of CTRL and DATA buffers - so you have to scan. It might
 *  also encounter FRAGMENTS, which should be skipped over.
 *  Invalidate bufp because we can't know what it's eventually going to become
 */

static void _free_processed_buffer()
{
    buf_mgr_t *b = &bm;
    buf_hdr_t *hdr = b->used_base;      // local pointer to header

    // scan the used list for the PROCESSING header - if one exists. It may not
    for (uint8_t i=0; i<RX_HEADERS; i++, hdr=hdr->nx) {     // make sure you only process the header queue once
        if (hdr->state == BUFFER_FREE) {                    // exit the scan if you hit the free region
            break;
        }
        if (hdr->state == BUFFER_PROCESSING) {              // free it - with conditions
            if (hdr == b->used_base) {                      // processing buffer is the base
                hdr->bufp = NULL;
                hdr->state = BUFFER_FREE;
                b->free_headers++;
                if (hdr != b->used_top) {                   // adjust base
                    b->used_base = b->used_base->nx;
                }
            } else if (hdr == b->used_top) {                // processing buffer is the top
                hdr->bufp = NULL;
                hdr->state = BUFFER_FREE;
                b->free_headers++;
                b->used_top = hdr->pv;                      // pv is still in use (or a fragment)
            } else {                                        // buffer is in the middle of used list
                hdr->state = BUFFER_FRAGMENT;
                b->fragments++;
            }
            break;
        }
    }

    // reclaim a fragment from the base (defragmentation routine)
    if (b->used_base->state == BUFFER_FRAGMENT) {
        b->used_base->state = BUFFER_FREE;
        if (b->used_base != b->used_top) {          // if they are the same don't advance the pointer
            b->used_base = b->used_base->nx;
        }
        b->fragments--;
        b->free_headers++;                       // this header is reusable again, so return its credit
    }
}

/*
 * _readline_linemode() - read a line using dynamic allocation
 *
 * Operation summarized as:
 *    1. free PROCESSING buffer (either frees or no-op)
 *    2. get FILLING buffer and continue to fill if one was returned
 *    3. if no FILLING buffer get a FREE buffer (which becomes a new FILLING buffer)
 *    4. read from RX into FILLING buffer
 *      4a. if buffer is not complete, exit
 *    5. if buffer is complete: post buffer
 *    6. get next buffer to process and return as char *
 */

/* A file must not inherit a partially received USB line or its saved buffer pointer. */
uint8_t xio_prepare_pgm_source(void)
{
    if (xio.primary_src == XIO_DEV_PGM) { return (STAT_COMMAND_NOT_ACCEPTED); }
    if (ds[XIO_DEV_USB].flag_in_line && ds[XIO_DEV_USB].len != 0) {
        return (STAT_COMMAND_NOT_ACCEPTED);
    }
    ds[XIO_DEV_USB].flag_in_line = false;
    return (STAT_OK);
}

static stat_t _readline_source(char *bufp, uint16_t size)
{
    stat_t status = xio_gets(xio.primary_src, bufp, size);
    if (status == XIO_EOF) {
        bufp[0] = NUL;                 // fgets leaves stale bytes at EOF: never post them
        controller_reset_source();
        if (cs.comm_mode == TEXT_MODE) {
            printf_P(PSTR("End of command file\n"));
        } else {
            rpt_exception(STAT_EOF, "");
        }
    }
    return (status);
}

static char *_readline_linemode(devflags_t *flags, uint16_t *size)
{
    (void)size;
    char *bufp;         // local pointer to allocated buffer
    stat_t status;
    buf_mgr_t *b = &bm;

	// Free a previously processing buffer (assumes calling readline means a free should occur)
    _free_processed_buffer();                           // 1. Free a buffer is one is processing
    bool file_source = (xio.primary_src == XIO_DEV_PGM);
    if (file_source) {
        // Do not read ahead across file commands: a later CTRL must not overtake DATA.
        for (uint8_t i=0; i<RX_HEADERS; i++) {
            if (b->buf[i].state == BUFFER_FULL) {
                return (_next_buffer_to_process(flags));
            }
        }
    }

	// Resume a partially filled buffer if one exists
	// NB: xio_gets_usart() can return overflowed lines, these are truncated and terminated
    if ((bufp = _get_filling_buffer()) != NULL) {       // 2. Get a buffer if one is filling
        buf_hdr_t *filled = b->used_top;                // a blank line moves used_top: keep the header
        status = _readline_source(bufp, min(b->used_top->size, b->requested_size));
    	if (status == XIO_EAGAIN) {
            return(_next_buffer_to_process(flags));     // no more chars to read
    	}
    	if (status == XIO_LINE_DAMAGED) {
            *bufp = NUL;                                // discard it: a blank line frees its buffer
            _post_buffer();
            return ((char *)_FDEV_ERR);                 // lost input: answered once by the controller (E162)
    	}
    	if (status == XIO_BUFFER_FULL) {
            _post_overflow(bufp);                       // truncated: the controller rejects it
    	} else {
            _post_buffer();                             // post your newly filled buffer
        }
        // Return a completed control line before starting another buffer above it. Freed from the top
        // of the used list it gives its slot back; under a newer buffer it would become a fragment,
        // reclaimed only once the G-code waiting at the base runs - so each question asked in a
        // feedhold would cost a slot until no input could be read (N117)
        if ((filled->state == BUFFER_FULL) && (filled->flags & DEV_IS_CTRL) && (*flags & DEV_IS_CTRL)) {
            return (_next_buffer_to_process(flags));
        }
    }

    if (file_source && bufp != NULL) {
        return (_next_buffer_to_process(flags));
    }

    // Get a new free buffer
    if ((bufp = _get_free_buffer(b->requested_size)) == NULL) { // 3. get a FREE buffer
        return(_next_buffer_to_process(flags));         // no buffer available
    }
    if ((status = _readline_source(bufp, min(b->used_top->size, b->requested_size))) == XIO_EAGAIN) { // 4.
        return(_next_buffer_to_process(flags));         // 4a. buffer is not yet full
    }
    if (status == XIO_LINE_DAMAGED) {
        *bufp = NUL;                                    // discard it: a blank line frees its buffer
        _post_buffer();
        return ((char *)_FDEV_ERR);                     // lost input: answered once by the controller (E162)
    }
    if (status == XIO_BUFFER_FULL) {
        _post_overflow(bufp);                           // truncated: the controller rejects it
    } else {
        _post_buffer();                                 // 5. post newly filled buffer
    }
    return(_next_buffer_to_process(flags));             // 6. return the next buffer to process
}

//#pragma GCC reset_options


// ****************************************************************************
// **** CHARACTER MODE READLINE ***********************************************
// ****************************************************************************
/*
 * _readline_charmode() - character-mode serial reader (streaming)
 *
 *	Arguments:
 *	  - Flags request DEV_IS_CTRL, DEV_IS_CTRL, or either (both); returns type detected.
 *	  - Size is ignored on input, set to line length on return.
 *	  - Returns pointer to buffer or NULL pointer if no data.
 *
 *	Function:
 *	  - Read active RX device(s). Return an input line or a NULL pointer if no completed line.
 *		THe *flags arg is set to indicate the type of line returned, and *size is set to
 *		length of the returned line. The *size returned includes the space taken by the
 *		terminating CR or LF, so this is one (1) more than a standard strlen().
 *
 *		Currently this function does no special handling for doubly terminated lines e.g. CRLF.
 *		In this case the first termination returns the line; the second returns a null line of *size = 1
 *
 *	  - Data Blocking: This function has a special behavior to support sending CTRLs while
 *		executing cycles. If the flags request ctrl but not data and a data line is read from
 *		the RX device, the buffer (containing a data line) will not be returned. The buffer
 *		will be held until a call is made that requests data (may request both DATA and CTRL).
 */

static void _init_readline_charmode()
{
    xio.bufp = bufpool.rx_pool;     // use the RX pool for character mode
}

static char *_exit_line(devflags_t flag, devflags_t *flags, uint16_t *size)
{
	*flags = flag;
	*size = xio.buf_size;
	return (xio.bufp);
}

static char *_exit_null(devflags_t *flags, uint16_t *size)
{
	*size = 0;
	*flags = DEV_IS_NONE;
	return ((char *)NULL);
}

static char *_readline_charmode(devflags_t *flags, uint16_t *size)
{
	// Handle cases where you are already holding a completed buffer
	if (xio.buf_state == BUFFER_FULL) {
		if (*flags & DEV_IS_DATA) {
			xio.buf_state = BUFFER_FREE;				// indicates it's OK to start filling this buffer again
			return (_exit_line(DEV_IS_DATA, flags, size));
		} else {
			return(_exit_null(flags, size));
		}
	}
	// Read the input device and process the line
	stat_t status;
	if ((status = xio_gets(xio.primary_src, xio.bufp, RX_BUFFER_POOL_SIZE)) == XIO_EAGAIN) {
		return(_exit_null(flags, size));
	}
	if (status == XIO_LINE_DAMAGED) {					// lost input: never run it; the controller alarms (E162)
		*size = 0;
		*flags = DEV_IS_NONE;
		return ((char *)_FDEV_ERR);
	}
	xio.buf_size = strlen(xio.bufp)+1;                  // set size. Add 1 to account for the terminating CR or LF
    if (status == XIO_BUFFER_FULL) {
        return (_exit_line(DEV_IS_OVERFLOW | DEV_IS_CTRL, flags, size));
    }

	//*** got a full buffer ***
	if (status == STAT_EOF) {							// EOF can come from file devices only
		if (cs.comm_mode == TEXT_MODE) {
			printf_P(PSTR("End of command file\n"));
		} else {
			rpt_exception(STAT_EOF, "");				// not really an exception
		}
		controller_reset_source();						// reset to active source to default source
		xio.bufp[0] = NUL;              // immediate EOF leaves the previously executed line intact
		return (_exit_null(flags, size));
	}
	if (*(xio.bufp) == NUL) {                           // look for lines with no data (nul)
		return (_exit_line(DEV_IS_NONE, flags, size));
	}

    if (_classify_line(xio.bufp, xio.buf_size) == DEV_IS_CTRL) {
		return (_exit_line(DEV_IS_CTRL, flags, size));
	}
	if (*flags & DEV_IS_DATA) {							// got a data line
		return (_exit_line(DEV_IS_DATA, flags, size));	// case where it's OK to return the data line
	}
	xio.buf_state = BUFFER_FULL;						// case where it's not OK to return the DATA line
	return(_exit_null(flags, size));
}

