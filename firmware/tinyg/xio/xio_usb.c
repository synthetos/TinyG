/*
 * xio_usb.c - FTDI USB device driver for xmega family
 * 			 - works with avr-gcc stdio library
 *
 * Part of TinyG project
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

#include <stdio.h>						// precursor for xio.h
#include <stdbool.h>					// true and false
#include <avr/pgmspace.h>				// precursor for xio.h
#include <avr/interrupt.h>
#include <avr/sleep.h>					// needed for blocking TX

#include "../xio.h"						// includes for all devices are in here
#include "../xmega/xmega_interrupts.h"

// application specific stuff that's littered into the USB handler
#include "../tinyg.h"
#include "../override.h"
#include "../config.h"					// needed to find flow control setting
#include "../hardware.h"
#include "../controller.h"
#include "../canonical_machine.h"		// trapped characters communicate directly with the canonical machine

// Resume and queue flush are recognized between lines (leading space is allowed).
// Feedhold remains immediate even mid-line; it does not change the framing state.
// Terminate a partial line before resuming or flushing. Reset/enquiry/flow control are unchanged.
static volatile bool rx_in_line;
static volatile uint8_t usb_rx_seen;			// a byte came in since xio_usb_take_rx_seen()
static volatile uint8_t usb_tx_seen;			// output was queued since xio_usb_take_tx_seen() (N116)
static bool usb_boot_discard; // boot-time partial input needs a clean boundary
static volatile uint8_t usb_activity;			// a byte came in or went out since xio_usb_is_quiet() last looked

// Framing heuristic (E195): a line in progress that has had no byte for about a second is taken to be
// left by a host that went away, and a '{' after it (how a host opens a session) starts a fresh line.
// The RX interrupt puts RX_STALE_LINE_MARK in the ring ahead of that '{', so every such boundary
// travels with the bytes, and the reader drops the stale start when it gets there. Any host pause of
// that length just before a '{' inside a line has the same effect.
#define RX_STALE_LINE_TICKS 103					// RTC ticks (9.77 ms each): just over a second
static volatile uint8_t rx_quiet_ticks;			// RTC ticks since the last byte for the ring, saturating

void xio_usb_rtc_callback(void)					// RTC interrupt (lo)
{
	uint8_t saved_sreg = SREG;					// the RX interrupt (med) zeroes the count: keep the increment whole
	cli();
	if (rx_quiet_ticks < UINT8_MAX) {
		rx_quiet_ticks++;
	}
	SREG = saved_sreg;
}

/*
 * xio_putc_usb()
 * USB_TX_ISR - USB transmitter interrupt (TX) used by xio_usb_putc()
 *
 * 	These are co-routines that work in tandem.
 * 	xio_putc_usb() is a more efficient form derived from xio_putc_usart()
 *
 *	The TX interrupt dilemma: TX interrupts occur when the USART DATA register is
 *	empty (and the ISR must disable interrupts when nothing's left to read, or they
 *	keep firing). If the TX buffer is completely empty (TXCIF is set) then enabling
 *	interrupts does no good. The USART won't interrupt and the TX circular buffer
 *	never empties. So the routine that puts chars in the TX buffer must always force
 *	an interrupt.
 */

static int _putc_usb_raw(const char c);

// Keep wait servicing out of the ordinary writer's register-save path.
static int __attribute__((noinline)) _putc_usb_wait(const char c)
{
    buffer_t next = USBu.tx_buf_head - 1;
    if (next == 0) { next = TX_BUFFER_SIZE - 1; }
    while (next == USBu.tx_buf_tail) {
        cm_tx_blocked_callback();
        sleep_mode();
    }
    return _putc_usb_raw(c);
}

static int _putc_usb_raw(const char c)
{
    buffer_t next = USBu.tx_buf_head - 1;
    if (next == 0) { next = TX_BUFFER_SIZE - 1; }
    if (next == USBu.tx_buf_tail) { return _putc_usb_wait(c); }
    USBu.usart->CTRLA = CTRLA_RXON_TXOFF;
    usb_activity = true;
    usb_tx_seen = true;
    USBu.tx_buf[next] = c;
    USBu.tx_buf_head = next;
    USBu.usart->CTRLA = CTRLA_RXON_TXON;
    // A tail call writes the expansion through the same space and stop checks.
    if ((c == '\n') && USB.flag_crlf) { return _putc_usb_raw(CR); }
    return XIO_OK;
}

int xio_putc_usb(const char c, FILE *stream)
{
    (void)stream;
	if (xio.json_escape) {						// inside a {"txt":"..."} string: keep the reply one valid JSON line (E137)
		if ((c == '"') || (c == '\\')) { _putc_usb_raw('\\'); return (_putc_usb_raw(c)); }
		if (c == '\n') { _putc_usb_raw('\\'); return (_putc_usb_raw('n')); }
		if (c == '\t') { _putc_usb_raw('\\'); return (_putc_usb_raw('t')); }
		if ((uint8_t)c < 0x20) { return (XIO_OK); }	// other control bytes have no place in the string
	}
	return (_putc_usb_raw(c));
}

ISR(USB_TX_ISR_vect) //ISR(USARTC0_DRE_vect)		// USARTC0 data register empty
{
	// If the CTS pin (FTDI's RTS) is HIGH, then we cannot send anything, so exit
	if ((xio.enable_flow_control == FLOW_CONTROL_RTS) && (USBu.port->IN & USB_CTS_bm)) {
		USBu.usart->CTRLA = CTRLA_RXON_TXOFF;		// stop TX interrupts; the CTS edge ISR re-enables them
		return;
	}

	// Send an RX-side XON or XOFF character if queued
	if (USBu.fc_char_rx != NUL) {					// an XON/ of XOFF needs to be sent
		USBu.usart->DATA = USBu.fc_char_rx;			// send the XON/XOFF char and exit
		USBu.fc_char_rx = NUL;
		return;
	}

	// Halt transmission while in TX-side XOFF. Disable the interrupt, or it re-fires continuously;
	// XON and the next xio_putc_usb() re-enable it.
	if (USBu.fc_state_tx == FC_IN_XOFF) {
		USBu.usart->CTRLA = CTRLA_RXON_TXOFF;
		return;
	}

	// Otherwise process normal TX transmission
	if (USBu.tx_buf_head != USBu.tx_buf_tail) {		// buffer has data
		advance_buffer(USBu.tx_buf_tail, TX_BUFFER_SIZE);
		USBu.usart->DATA = USBu.tx_buf[USBu.tx_buf_tail];
	} else {
		USBu.usart->CTRLA = CTRLA_RXON_TXOFF;		// buffer empty: stop TX interrupts until xio_putc_usb()
	}
}

/*
 * Pin Change (edge-detect) interrupt for CTS pin.
 */

ISR(USB_CTS_ISR_vect)
{
	USBu.usart->CTRLA = CTRLA_RXON_TXON;		// force another interrupt
}

/*
 * USB_RX_ISR - USB receiver interrupt (RX)
 *
 * RX buffer states can be one of:
 *	- buffer has space	(CTS should be asserted)
 *	- buffer is full 	(CTS should be not_asserted)
 *	- buffer becomes full with this character (write char and assert CTS)
 *
 * Signals:
 *	- Signals are captured at the ISR level and either dispatched or flag-set
 *	- As RX ISR is a critical code region signal handling is stupid and fast
 *	- signal characters are not put in the RX buffer
 *
 * Flow Control:
 *	- Flow control is not implemented. Need to work RTS line.
 *	- Flow control should cut off at high water mark, re-enable at low water mark
 *	- High water mark should have about 4 - 8 bytes left in buffer (~95% full)
 *	- Low water mark about 50% full
 */

// Remember where input was lost: the reader must not splice what follows onto this line (E162)
static void _usb_rx_lost(void)				// lost right after the last byte kept, at the head
{
	if (!USBu.rx_lost) {
		USBu.rx_lost = true;
		USBu.rx_lost_first = USBu.rx_buf_head;
	}
	USBu.rx_lost_last = USBu.rx_buf_head;
	if (USBu.rx_flush_marked && !USBu.rx_lost_after_mark) {	// lost after a '%': the flush must keep it
		USBu.rx_lost_after_mark = true;
		USBu.rx_lost_post_first = USBu.rx_buf_head;		// may equal the mark if nothing was kept since
	}
	if (USBu.rx_buf_head == USBu.rx_buf_tail) {		// the reader took that byte (only a USART loss, E193):
		USBu.rx_lost_open = true;						// the loss is where it reads now, so the stretch is
		advance_buffer(USBu.rx_lost_last, RX_BUFFER_SIZE);	// open and ends at the next byte kept, or the
	}												// reader reports it if the ring is still empty
}

static bool _usb_override_byte(uint8_t c,uint8_t status)
{
    if (!ov_usb_armed()) { return false; }
    return ov_usb_byte(c,cm_is_alarmed()==STAT_OK,
        !(status & (USART_BUFOVF_bm | USART_FERR_bm | USART_PERR_bm)));
}

ISR(USB_RX_ISR_vect)	//ISR(USARTC0_RXC_vect)	// serial port C0 RX int
{
	uint8_t status = USBu.usart->STATUS;		// read before DATA: the error flags travel with the frame
	char c = USBu.usart->DATA;					// can only read DATA once
	// Startup input has had no reply. Drop its uncertain tail without reporting loss.
	if (usb_boot_discard && (c != CHAR_RESET)) {
		if (rx_quiet_ticks >= 2) {
			usb_boot_discard = false;
		} else {
			rx_quiet_ticks = 0;
			if ((c == '\r') || (c == '\n')) { usb_boot_discard = false; }
			return;
		}
	}
	usb_rx_seen = true;							// saving G10 offsets waits for a quiet wire (N83)
	usb_activity = true;						// any byte, realtime characters too (rt heartbeat)

	if (status & USART_BUFOVF_bm) {				// the USART lost a frame before this one while this
		_usb_rx_lost();							// interrupt could not run (E193)
	}

	// trap async commands - do not insert character into RX queue
	if (c == CHAR_RESET) {	 					// trap Kill signal
		hw_hard_reset();             // a blocked main loop must not defer reset
		return;
	}
	if (c == CHAR_FEEDHOLD) {					// trap feedhold signal
		cm_request_feedhold();
		return;
	}
	if (c == CHAR_KILL_JOB) {					// trap job kill (^d), in or out of a line: alarm from the main loop (E096)
		cm_request_job_kill();
		return;
	}
	if (!rx_in_line && c == CHAR_QUEUE_FLUSH) {				// trap queue flush signal
		cm_request_queue_flush();
		if (cm.queue_flush_input) {				// honored: what the ring holds now came before the '%'
			USBu.rx_flush_mark = USBu.rx_buf_head;	// the flush drops up to here, not what follows (E146)
			USBu.rx_flush_marked = true;
			USBu.rx_lost_after_mark = false;		// losses so far came before the '%' (E162)
		}
		return;
	}
	if (!rx_in_line && c == CHAR_END_HOLD) {				    // trap cycle start signal
		cm_request_end_hold();
		return;
	}
	if (c == CHAR_ENQUIRY) {				    // trap ENC request
    	controller_request_enquiry();
    	return;
	}
	if (USB.flag_xoff && xio.enable_flow_control == FLOW_CONTROL_XON) {
		if (c == XOFF) {						// trap incoming XON/XOFF signals
			USBu.fc_state_tx = FC_IN_XOFF;
			return;
		}
		if (c == XON) {
			USBu.fc_state_tx = FC_IN_XON;
			USBu.usart->CTRLA = CTRLA_RXON_TXON;	// re-enable the TX interrupt to resume sending
			return;
		}
	}

    if (_usb_override_byte((uint8_t)c,status)) { return; }
    if (c == RX_STALE_LINE_MARK) {				// reserved for the ring (E195): a host's own is dropped
        return;
    }
    bool stale = (c == '{') && rx_in_line && (rx_quiet_ticks >= RX_STALE_LINE_TICKS);	// E195
    rx_quiet_ticks = 0;

    // Keep reset, enquiry and flow control independent of line framing.
    if (c == '\r' || c == '\n') {
        rx_in_line = false;
    } else if (c != ' ' && c != '\t') {
        rx_in_line = true;
    }

	// normal character path; a stale line's mark goes in ahead of the '{' (E195)
	for (uint8_t n = (stale ? 2 : 1); n > 0; n--) {
		char k = ((n == 2) ? RX_STALE_LINE_MARK : c);
		advance_buffer(USBu.rx_buf_head, RX_BUFFER_SIZE);
		if (USBu.rx_buf_head != USBu.rx_buf_tail) {	// buffer is not full
			USBu.rx_buf[USBu.rx_buf_head] = k;		// write char unless full
			USBu.rx_buf_count++;
			if ((USB.flag_xoff) && (xio_get_rx_bufcount_usart(&USBu) > XOFF_RX_HI_WATER_MARK)) {
				xio_xoff_usart(&USBu);
			}
		} else { 										// buffer-full - toss the incoming character
			if ((++USBu.rx_buf_head) > RX_BUFFER_SIZE-1) {	// reset the head
				USBu.rx_buf_count = RX_BUFFER_SIZE-1;	// reset count for good measure
				USBu.rx_buf_head = 1;
			}
			_usb_rx_lost();
		}
	}
}

/*
 * xio_usb_is_quiet() - nothing unread or half-read coming in, nothing waiting to go out (rt heartbeat)
 * xio_usb_try_send_line() - send a whole line only if it can go at once (rt heartbeat)
 *
 *	The main loop is the only producer of TX output. An empty ring has room for a line of up to
 *	XIO_TRY_SEND_MAX bytes even with every LF sent as LF CR, so _putc_usb_raw() never waits; a longer
 *	line, output already queued, or TX paused by XOFF or CTS, and the line is skipped.
 */
uint8_t xio_usb_is_quiet(void)
{
	uint8_t saved_sreg = SREG;					// take and clear as one: a byte between them must not be lost
	cli();
	bool active = usb_activity;
	usb_activity = false;
	SREG = saved_sreg;
	return (!active && (USBu.rx_buf_head == USBu.rx_buf_tail) && !(USB.flag_in_line && USB.len) &&
			(USBu.tx_buf_head == USBu.tx_buf_tail));
}

/*
 * xio_usb_rx_unread() - bytes in the RX ring or a partly read line (feed-limit supply gaps). Unlike
 *	xio_usb_is_quiet() it has no side effect: the heartbeat's activity latch is left alone.
 */
uint8_t xio_usb_rx_unread(void)
{
	uint8_t saved_sreg = SREG;
	cli();
	bool unread = (USBu.rx_buf_head != USBu.rx_buf_tail) || (USB.flag_in_line && USB.len);
	SREG = saved_sreg;
	return (unread);
}

/*
 * xio_usb_take_rx_seen() - was a byte received since the last call?
 */
uint8_t xio_usb_take_rx_seen(void)
{
	uint8_t saved_sreg = SREG;					// take and clear as one, as in xio_usb_is_quiet()
	cli();
	uint8_t seen = usb_rx_seen;
	usb_rx_seen = false;
	SREG = saved_sreg;
	return (seen);
}

/*
 * xio_usb_take_tx_seen() - was output queued since the last call? (N116)
 */
uint8_t xio_usb_take_tx_seen(void)
{
	uint8_t saved_sreg = SREG;					// take and clear as one, as for usb_rx_seen
	cli();
	uint8_t seen = usb_tx_seen;
	usb_tx_seen = false;
	SREG = saved_sreg;
	return (seen);
}

uint8_t xio_usb_try_send_line(const char *line)
{
	if ((strlen(line) > XIO_TRY_SEND_MAX) || (USBu.tx_buf_head != USBu.tx_buf_tail) || (USBu.fc_state_tx == FC_IN_XOFF) ||
		((xio.enable_flow_control == FLOW_CONTROL_RTS) && (USBu.port->IN & USB_CTS_bm))) {
		return (false);
	}
	for (; *line != NUL; line++) {
		_putc_usb_raw(*line);
	}
	return (true);
}

/*
 * xio_usb_try_send_frame() - as xio_usb_try_send_line(), for a longer line: it goes out whole now or not at
 *	all. The room check is exact: every byte, with each LF counted twice (LF CR), must fit the empty TX
 *	ring (TX_BUFFER_SIZE - 2 bytes), so _putc_usb_raw() never waits; XOFF or CTS arriving meanwhile only
 *	pauses draining.
 */
uint8_t xio_usb_tx_ready(void)					// TX ring empty and output not paused by XOFF or CTS
{
	return ((USBu.tx_buf_head == USBu.tx_buf_tail) && (USBu.fc_state_tx != FC_IN_XOFF) &&
			!((xio.enable_flow_control == FLOW_CONTROL_RTS) && (USBu.port->IN & USB_CTS_bm)));
}

uint8_t xio_usb_try_send_frame(const char *line)
{
	uint16_t need = 0;
	for (const char *c = line; *c != NUL; c++) {
		need += (*c == '\n') ? 2 : 1;
	}
	if ((need > (TX_BUFFER_SIZE - 2)) || !xio_usb_tx_ready()) {
		return (false);
	}
	for (; *line != NUL; line++) {
		_putc_usb_raw(*line);
	}
	return (true);
}

/*
 * xio_get_usb_rx_free() - returns free space in the USB RX buffer
 *
 *	Remember: The queues fill from top to bottom, w/0 being the wrap location
 */
buffer_t xio_get_usb_rx_free(void)
{
	return (RX_BUFFER_SIZE - xio_get_rx_bufcount_usart(&USBu));
}

/*
 * xio_reset_usb_rx_buffers() - clears the USB RX buffer
 */
void xio_reset_usb_rx_buffers(void)
{
    rx_in_line = false;
	// reset xio_gets() buffer
	USB.len = 0;
	USB.flag_in_line = false;

	// reset RX interrupt circular buffer
	USBu.rx_buf_head = 1;		// can't use location 0 in circular buffer
	USBu.rx_buf_tail = 1;
	USBu.rx_flush_marked = false;
	USBu.rx_lost = false;		// nothing kept: no lost input to account for (E162)
	USBu.rx_lost_after_mark = false;
	USBu.rx_lost_open = false;
	USBu.rx_line_damaged = false;
	USBu.rx_gap_report = false;
}

// Called before enabling RX interrupts, after all startup EEPROM writes.
void xio_usb_startup_complete(void)
{
	uint8_t saved_sreg = SREG;
	cli();
	bool discarded = usb_rx_seen || rx_in_line || USB.len ||
		(USBu.rx_buf_head != USBu.rx_buf_tail) || USBu.rx_lost || USBu.rx_lost_open ||
		USBu.rx_line_damaged || USBu.rx_gap_report;
	while (USBu.usart->STATUS & USART_RXCIF_bm) {
		(void)USBu.usart->DATA;
		discarded = true;
	}
	xio_reset_usb_rx_buffers();
	USBu.rx_buf_count = 0;
	usb_rx_seen = false;
	rx_quiet_ticks = 0;
	usb_boot_discard = discarded;
	SREG = saved_sreg;
}

/*
 * xio_drop_usb_rx_before_mark() - drop what arrived before a host '%', keep what followed (E146)
 *
 *	Caller masks interrupts. Unread ring bytes up to the mark and the line being read go; bytes the
 *	host sent after the '%' stay in the ring. With no mark (a '%' line or {qf}) everything goes.
 */
void xio_drop_usb_rx_before_mark(void)
{
	if (!USBu.rx_flush_marked) {
		xio_reset_usb_rx_buffers();
		return;
	}
	// Lost input before the '%' goes with the dropped bytes; lost input after it still counts (E162).
	// The ISR records the order, since a loss right after the '%' sits at the mark itself.
	USBu.rx_lost_open = false;
	USBu.rx_line_damaged = false;
	USBu.rx_gap_report = false;
	if (!USBu.rx_lost_after_mark) {
		USBu.rx_lost = false;
	} else if (USBu.rx_lost_post_first == USBu.rx_flush_mark) {	// lost right after the '%': the first line read lost its head
		USBu.rx_line_damaged = true;
		USBu.rx_gap_report = true;								// and the loss is reported at once
		USBu.rx_lost_open = (USBu.rx_lost_last != USBu.rx_flush_mark);	// later losses: inside the stretch from the start
		USBu.rx_lost = USBu.rx_lost_open;
	} else {
		USBu.rx_lost_first = USBu.rx_lost_post_first;
	}
	USBu.rx_lost_after_mark = false;
	USBu.rx_buf_tail = USBu.rx_flush_mark;
	USBu.rx_flush_marked = false;
	USBu.rx_buf_count = xio_get_rx_bufcount_usart(&USBu);
	USB.len = 0;				// the partial line was read before the mark
	USB.flag_in_line = false;	// rx_in_line stays: it follows the bytes kept in the ring
}

/* Non-destructive framing query; used only with interrupts masked by the opt-in setter. */
uint8_t xio_usb_input_boundary(void)
{
    return !(USBu.usart->STATUS & USART_RX_DATA_READY_bm) && !rx_in_line &&
        USBu.rx_buf_head==USBu.rx_buf_tail && (!USB.flag_in_line || USB.len==0);
}
