/*
 * config_nvm.c - loading settings from NVM: layout marker, migrations, defaults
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
 *	config_init() loads every setting at boot: from the current NVM layout, by migrating an older layout
 *	or a master 440.20/440.21 board, or from the defaults. Settings that cannot be loaded run on their
 *	defaults and are reported once TX starts. The nv access and list functions stay in config.c.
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

static void _set_defa(nvObj_t *nv);
/*
 * Settings that could not be loaded at boot run on their defaults, and the host is told once TX starts (N61).
 *	A stored value the setter refuses is replaced by its default in RAM. The EEPROM value is kept: a refusal can come
 *	from the firmware rather than the value (a draft of N60 refused every setting at boot), and the user's saved
 *	settings must survive that. A default that nv_set() refuses is applied by calling the row's own setter, past
 *	nv_set()'s gates, so its side effects (steps per unit, driver pins, echo flags, jerk caches) happen as usual.
 *	A setter that refuses its own default is a firmware defect (test_config_defaults checks every default against
 *	its setter): that setting is left as it was and reported separately as not restored, never as restored.
 */
#define CONFIG_REPORT_NAMES 8               // settings named in a report; any more are counted

typedef struct cfgReportList {
    index_t index[CONFIG_REPORT_NAMES];
    index_t count;                          // settings in the list, named or not
    index_t last;                           // the last one added, to add each once
} cfgReportList_t;

static cfgReportList_t config_restored = { .last = NO_MATCH };  // running on their defaults
static cfgReportList_t config_failed = { .last = NO_MATCH };    // default refused by its own setter

static void _report_list_add(cfgReportList_t *list, index_t index)
{
    if (index == list->last) {
        return;
    }
    list->last = index;
    if (list->count < CONFIG_REPORT_NAMES) {
        list->index[list->count] = index;
    }
    list->count++;
}

static void _report_list_send(cfgReportList_t *list, stat_t status)
{
    if (list->count == 0) {
        return;
    }
    char msg[(TOKEN_LEN + 1) * CONFIG_REPORT_NAMES + 16];
    char *wr = msg;
    index_t named = (list->count < CONFIG_REPORT_NAMES) ? list->count : CONFIG_REPORT_NAMES;
    for (index_t i = 0; i < named; i++) {
        if (i) { *wr++ = ','; }
        strncpy_P(wr, cfgArray[list->index[i]].token, TOKEN_LEN);
        wr[TOKEN_LEN] = NUL;
        wr += strlen(wr);
    }
    *wr = NUL;
    if (list->count > named) {
        sprintf_P(wr, PSTR(" (+%u more)"), (unsigned)(list->count - named));
    }
    list->count = 0;
    list->last = NO_MATCH;
    rpt_exception(status, msg);             // printed whatever the JSON verbosity
}

static stat_t _load_config_default(nvObj_t *nv)
{
    nv->value_flt = GET_TABLE_FLOAT(default_value);
    if (cfg_is_type(nv->index) != TYPE_FLOAT) {
        nv->value_int = (uint32_t)nv->value_flt;
        nv->valuetype = TYPE_INTEGER;
    } else {
        nv->valuetype = TYPE_FLOAT;
    }
    stat_t status = nv_set(nv);
    if (status != STAT_OK) {
        status = ((fptrCmd)GET_TABLE_WORD(set))(nv);        // the row's own setter, past nv_set()'s gates
        if (status != STAT_OK) {
            _report_list_add(&config_failed, nv->index);   // left as it was: never reported as restored
        }
    }
    return (status);
}

// a stored value the setter refused: run on the default and report it
static void _load_config_fallback(nvObj_t *nv)
{
    if (_load_config_default(nv) == STAT_OK) {
        _report_list_add(&config_restored, nv->index);
    }
}

void config_report_load_failure(void)
{
    _report_list_send(&config_restored, STAT_SETTINGS_RESTORED_TO_DEFAULTS);
    _report_list_send(&config_failed, STAT_CONFIG_ASSERTION_FAILURE);
}

static bool config_loaded;                  // set when config_init() has loaded every setting (N60)

bool config_is_loaded(void) { return (config_loaded); }

/************************************************************************************
 * NVM layout version (E022)
 *
 *	NVM record 0 used to hold the firmware build number, and config_init() loaded defaults whenever it
 *	differed from the running build - so every release wiped every setting. Record 0 now holds a
 *	layout marker that changes only when the persisted layout changes: NVM records are indexed by
 *	cfgArray position: inserting, removing or moving any earlier row changes persisted indexes.
 *	Layout 3 removes output-pause settings; layout 2 is migrated through a power-cut journal.
 *	Layout 2 migrates layout 1 (including legacy 449.01) because the old indexes are unchanged.
 *	Erased EEPROM and unknown layouts initialize defaults.
 */
#define CONFIG_NVM_LAYOUT			3
#define CONFIG_NVM_LAYOUT_MARKER	(10000.0 + CONFIG_NVM_LAYOUT)	// can't be mistaken for a build number
#define CONFIG_NVM_LAYOUT_1_BUILD	449.01							// record 0 of a layout-1 board before markers

static bool _nvm_layout_is_current(nvObj_t *nv)
{
	if (nv->value_int == 0xFFFFFFFF) {
		return (false);
	}
	if (fp_EQ(nv->value_flt, CONFIG_NVM_LAYOUT_MARKER)) {
		return (true);
	}
	return ((CONFIG_NVM_LAYOUT == 1) && fp_EQ(nv->value_flt, CONFIG_NVM_LAYOUT_1_BUILD));
}

static bool _nvm_layout_is_legacy(nvObj_t *nv)
{
    return ((CONFIG_NVM_LAYOUT >= 2) &&
            (fp_EQ(nv->value_flt, 10001.0) || fp_EQ(nv->value_flt, CONFIG_NVM_LAYOUT_1_BUILD)));
}

static void _write_nvm_layout_marker(nvObj_t *nv)
{
	nv->index = 0;
	nv->value_flt = CONFIG_NVM_LAYOUT_MARKER;
	write_persistent_value(nv);
}

/************************************************************************************
 * Master settings migration (N92)
 *
 *	Master builds 440.20 and 440.21 keep the build number in record 0 and every F_INITIALIZE row as a
 *	float at its master index * 4 (config_master.h). A board upgraded from master used to load the
 *	defaults: switch type, protocol and every machine setting changed at once. _migrate_master() puts
 *	each master value into the live settings by token, then writes the edge layout and the marker last.
 *	A value edge refuses runs on its default and is reported (status 118). Mapped on purpose:
 *	  - jv 1 or 2 becomes 3: master echoed configuration values at every verbosity;
 *	  - zsn 0 becomes 4: master probed on Z-min whatever its mode, edge needs a probe-mode switch;
 *	  - rxm becomes 0: master's character-mode protocol, which its hosts speak;
 *	  - saved status report indexes are translated by token into the current table.
 *
 *	The two layouts overlap in EEPROM, and a record is written one byte at a time, so a power loss part
 *	way through must not re-read a master record an edge value has already replaced:
 *	  - Before the first overlapping write, each master value whose record is written no later than its
 *	    own edge row is copied to a journal record past the edge table.
 *	  - Rows are written in index order. A checkpoint "edge rows below N are written" goes to one of two
 *	    slots at the top of EEPROM before any row write that would lose the master source of a row
 *	    already written since the last checkpoint, and before the status report defaults and the marker.
 *	  - A checkpoint is a sequence number, N with a tag, and a check byte. Its check byte is first set to
 *	    a value no partly written slot can match and is written last, so a torn checkpoint is invalid
 *	    and the other slot still holds the previous one.
 *	  - A boot that finds a checkpoint (record 0 is master, or torn on its way to the marker) loads the
 *	    rows below N as edge values, reads the rest from the journal or from master records not yet
 *	    written, and finishes with the same result. The checkpoints are cleared after the marker.
 */
#include "config_master.h"

#define MASTER_BUILD_A	440.20
#define MASTER_BUILD_B	440.21
#define NVM_RECORDS		((E2END + 1) / NVM_VALUE_LEN)
#define CHECKPOINT_A	(NVM_RECORDS - 2)		// the two checkpoint slots; the journal ends below them
#define CHECKPOINT_B	(NVM_RECORDS - 1)
#define CHECKPOINT_TAG	0xB0					// high nibble of byte 2; bytes: seq, N low, tag | N high, check

static bool _nvm_layout_is_master(nvObj_t *nv)
{
	return ((nv->value_int != 0xFFFFFFFF) &&
	        (fp_EQ(nv->value_flt, (float)MASTER_BUILD_A) || fp_EQ(nv->value_flt, (float)MASTER_BUILD_B)));	// as stored
}

static uint8_t _checkpoint_check(uint32_t v)			// byte 3 of a checkpoint, over bytes 0-2
{
	return ((uint8_t)(v ^ (v >> 8) ^ (v >> 16) ^ 0xA5));
}

static index_t _checkpoint_rows(uint32_t v)			// N of a valid checkpoint, else 0
{
	index_t rows = (index_t)(((v >> 8) & 0xFF) | ((v >> 8) & 0x0F00));
	if ((((v >> 16) & 0xF0) != CHECKPOINT_TAG) || ((uint8_t)(v >> 24) != _checkpoint_check(v)) ||
	    (rows < 1) || (rows > nv_index_max())) {
		return (0);
	}
	return (rows);
}

static index_t _master_checkpoint(index_t *slot, uint8_t *seq)	// the newest valid checkpoint's N, or 0
{
	nvObj_t a, b;
	a.index = CHECKPOINT_A;
	b.index = CHECKPOINT_B;
	read_persistent_value(&a);
	read_persistent_value(&b);
	index_t na = _checkpoint_rows(a.value_int);
	index_t nb = _checkpoint_rows(b.value_int);
	if ((nb > 0) && ((na == 0) || ((int8_t)((uint8_t)b.value_int - (uint8_t)a.value_int) > 0))) {
		*slot = CHECKPOINT_B;
		*seq = (uint8_t)b.value_int;
		return (nb);
	}
	*slot = CHECKPOINT_A;
	*seq = (uint8_t)a.value_int;
	return (na);
}

static void _write_master_checkpoint(index_t rows)	// edge rows below this one hold edge values
{
	index_t slot;
	uint8_t seq;
	index_t newest = _master_checkpoint(&slot, &seq);
	if (newest == rows) { return; }
	if (newest > 0) {
		slot = (slot == CHECKPOINT_A) ? CHECKPOINT_B : CHECKPOINT_A;	// keep the newest until this one is valid
		seq++;
	} else {
		seq = 0;
	}
	uint32_t n = seq | ((uint32_t)(rows & 0xFF) << 8) | ((uint32_t)(CHECKPOINT_TAG | (rows >> 8)) << 16);
	n |= (uint32_t)_checkpoint_check(n) << 24;
	nvObj_t r;
	r.index = slot;
	read_persistent_value(&r);
	uint8_t hold = 0;										// a check byte that matches no state on the way to n
	for (bool clash = true; clash; ) {
		uint32_t s = r.value_int;
		clash = false;
		for (uint8_t k = 0; k < 4; k++) {
			clash |= (hold == _checkpoint_check(s));
			s = (s & ~(0xFFUL << (8 * k))) | (n & (0xFFUL << (8 * k)));
		}
		if (clash) { hold++; }
	}
	write_persistent_byte(slot, 3, hold);
	for (uint8_t k = 0; k < 4; k++) {						// bytes 0-2, then the check byte commits it
		write_persistent_byte(slot, k, (uint8_t)(n >> (8 * k)));
	}
}

static void _clear_master_checkpoints(void)
{
	nvObj_t r;
	for (r.index = CHECKPOINT_A; r.index <= CHECKPOINT_B; r.index++) {
		read_persistent_value(&r);
		if (_checkpoint_rows(r.value_int) > 0) {
			write_persistent_byte(r.index, 3, ~_checkpoint_check(r.value_int));
		}
	}
}

static bool _master_journaled(index_t mi, index_t ei)	// is master record mi written before edge row ei?
{
	return ((mi <= ei) && (mi < nv_index_max()) && cfg_has_flag(mi, F_INITIALIZE));
}

static bool _master_source_pending(index_t row, index_t safe)	// would writing row lose the source of a row in [safe, row)?
{
	if (row >= MASTER_NV_ROWS) { return (false); }
	const char *p = master_tokens;
	for (index_t mi = 0; mi < row; mi++) { p += strlen_P(p) + 1; }
	if (pgm_read_byte(p) == NUL) { return (false); }
	char token[TOKEN_LEN+1];
	strncpy_P(token, p, TOKEN_LEN);
	token[TOKEN_LEN] = NUL;
	index_t ei = nv_get_index("", token);
	return ((ei != NO_MATCH) && cfg_has_flag(ei, F_INITIALIZE) && (ei >= safe) && (ei < row));
}

static bool _is_sr_slot(const char *token)				// se00 - se29: status report list slots
{
	return ((token[0] == 's') && (token[1] == 'e') && (token[2] >= '0') && (token[2] <= '9'));
}

static index_t _master_report_index(float old)
{
    if (!isfinite(old) || old < 0 || old >= MASTER_NV_ROWS || old != floorf(old)) {
        return NO_MATCH;
    }
    const char *p = master_report_tokens;
    for (index_t i = 0; i < (index_t)old; i++) { p += strlen_P(p) + 1; }
    char token[TOKEN_LEN + 1];
    strncpy_P(token, p, TOKEN_LEN);
    token[TOKEN_LEN] = NUL;
    return nv_get_index("", token);
}

static bool _migrate_master(nvObj_t *nv, index_t done)	// done: the checkpoint's N, 0 on the first boot
{
	nvObj_t m;												// master values: read_persistent_value() reads index * 4
	index_t journal = nv_index_max();
    // Preserve the saved list before any master source records can be overwritten.
    if (done == 0) {
        for (uint8_t i = 0; i < NV_STATUS_REPORT_LEN; i++) {
            m.index = MASTER_SR_FIRST + i;
            read_persistent_value(&m);
            m.index = CHECKPOINT_A - NV_STATUS_REPORT_LEN + i;
            write_persistent_value(&m);
        }
    }

	for (nv->index=0; nv_index_is_single(nv->index); nv->index++) {	// defaults first, written later
		if (cfg_has_flag(nv->index, F_INITIALIZE)) {
			strncpy_P(nv->token, cfgArray[nv->index].token, TOKEN_LEN);
			_load_config_default(nv);
		}
	}
	for (nv->index=1; nv->index < done; nv->index++) {		// written before an interruption: edge values
		if (cfg_has_flag(nv->index, F_INITIALIZE)) {
			strncpy_P(nv->token, cfgArray[nv->index].token, TOKEN_LEN);
			if (_is_sr_slot(nv->token)) { continue; }		// written last, from the saved report journal
			read_persistent_value(nv);
			nv->valuetype = (cfg_is_type(nv->index) == TYPE_FLOAT) ? TYPE_FLOAT : TYPE_INTEGER;
			if (nv_set(nv) != STAT_OK) {
				_load_config_fallback(nv);
			}
		}
	}
	const char *p = master_tokens;
	for (index_t mi = 0; mi < MASTER_NV_ROWS; p += strlen_P(p) + 1, mi++) {
		if (pgm_read_byte(p) == NUL) { continue; }			// a row master did not load at boot
		strncpy_P(nv->token, p, TOKEN_LEN);
		nv->token[TOKEN_LEN] = NUL;
		nv->index = nv_get_index("", nv->token);
		if ((nv->index == NO_MATCH) || !cfg_has_flag(nv->index, F_INITIALIZE)) { continue; }
		m.index = mi;
		if (_master_journaled(mi, nv->index)) {
			if (journal >= CHECKPOINT_A - NV_STATUS_REPORT_LEN) {					// no room to keep it safely
				_report_list_add(&config_restored, nv->index);
				continue;
			}
			m.index = journal++;
			if (done == 0) {								// first boot: copy it before any overlapping write
				nvObj_t src;
				src.index = mi;
				read_persistent_value(&src);
				m.value_int = src.value_int;
				write_persistent_value(&m);
			}
		}
		if (nv->index < done) { continue; }					// loaded above as an edge value
		read_persistent_value(&m);
		if (cfg_is_type(nv->index) == TYPE_DATA) {
			nv->value_int = m.value_int;					// raw bits on both
			nv->valuetype = TYPE_INTEGER;
		} else if (!isfinite(m.value_flt)) {
			_report_list_add(&config_restored, nv->index);	// keeps its default
			continue;
		} else if (cfg_is_type(nv->index) == TYPE_FLOAT) {
			nv->value_flt = m.value_flt;
			nv->valuetype = TYPE_FLOAT;
		} else {
			nv->value_int = (uint32_t)lround(m.value_flt);	// master kept integers as floats
			nv->valuetype = TYPE_INTEGER;
			if ((strcmp(nv->token, "jv") == 0) && ((nv->value_int == 1) || (nv->value_int == 2))) {
				nv->value_int = 3;
			}
			if ((strcmp(nv->token, "zsn") == 0) && (nv->value_int == 0)) {
				nv->value_int = 4;
			}
		}
		if (nv_set(nv) != STAT_OK) {
			_load_config_fallback(nv);
		}
	}
	strcpy(nv->token, "rxm");
	if ((nv->index = nv_get_index("", nv->token)) != NO_MATCH) {
		nv->value_int = 0;
		nv->valuetype = TYPE_INTEGER;
		nv_set(nv);
	}
	index_t safe = (done > 1) ? done : 1;					// rows below it count as written on a resume
	_write_master_checkpoint(safe);							// the journal is complete
	for (nv->index = safe; nv_index_is_single(nv->index); nv->index++) {	// the edge layout
		if (cfg_has_flag(nv->index, F_INITIALIZE) && cfg_has_flag(nv->index, F_PERSIST)) {
			strncpy_P(nv->token, cfgArray[nv->index].token, TOKEN_LEN);
			if (_is_sr_slot(nv->token)) { continue; }		// written from the report journal below
			nv_get(nv);
			m.index = nv->index;
			read_persistent_value(&m);
			if (m.value_int != nv->value_int) {
				if (_master_source_pending(nv->index, safe)) {
					safe = nv->index;
					_write_master_checkpoint(safe);
				}
				nv_persist(nv);
			}
		}
	}
	_write_master_checkpoint(nv_index_max());
    index_t report_first = nv_get_index("", "se00");
    for (uint8_t i = 0; i < NV_STATUS_REPORT_LEN; i++) {
        m.index = CHECKPOINT_A - NV_STATUS_REPORT_LEN + i;
        read_persistent_value(&m);
        m.value_int = _master_report_index(m.value_flt);
        m.index = report_first + i;
        write_persistent_value(&m);
    }
    sr_init_status_report_P(PSTR(""));
	_write_nvm_layout_marker(nv);								// commit the migration
    // A successful write call alone does not prove the EEPROM stamp took.
    // Keep both checkpoints and startup incomplete until the marker reads back.
    nv->index = 0;
    read_persistent_value(nv);
    if (!_nvm_layout_is_current(nv)) { return (false); }
	_clear_master_checkpoints();
    return (true);
}

// Layout 2 removed three adjacent output-pause settings and their later activation stamp.
// Keep original suffix records and status selections in unused EEPROM before touching either.
// The journal stamp commits only after the copy; the layout marker commits only after the move.
#define LAYOUT2_JOURNAL_STAMP 0xC302A65FUL
#define LAYOUT2_JOURNAL_FLAG (CHECKPOINT_A - 1)

static bool _layout2_journal_ready(void)
{
    nvObj_t n;
    n.index = LAYOUT2_JOURNAL_FLAG;
    read_persistent_value(&n);
    return n.value_int == LAYOUT2_JOURNAL_STAMP;
}

static index_t _layout2_index(uint32_t old, index_t first, index_t after_stamp)
{
    if (old == (uint32_t)NO_MATCH || old >= (uint32_t)(nv_index_max() + 4)) { return NO_MATCH; }
    if (old < (uint32_t)first) { return (index_t)old; }
    if (old < (uint32_t)(first + 3) || old == (uint32_t)(after_stamp + 3)) { return NO_MATCH; }
    return (index_t)(old - ((old < (uint32_t)(after_stamp + 3)) ? 3 : 4));
}

static void _migrate_layout2(nvObj_t *nv)
{
    index_t first = nv_get_index("", "prbp");
    index_t after_stamp = nv_get_index("", "rtjob");
    index_t reports = nv_get_index("", "se00");
    index_t end = first;
    while (nv_index_is_single(end)) { end++; }
    index_t journal = end + 4; // above every old single-valued record, including removed rows
    index_t count = end - first;
    if (first == NO_MATCH || after_stamp == NO_MATCH || reports == NO_MATCH ||
        journal + count + NV_STATUS_REPORT_LEN > LAYOUT2_JOURNAL_FLAG) {
        cm_panic_P(STAT_CONFIG_ASSERTION_FAILURE, PSTR("Layout journal capacity"));
        return;
    }
    nvObj_t n;
    if (!_layout2_journal_ready()) {
        for (index_t i = 0; i < count + NV_STATUS_REPORT_LEN; i++) {
            n.index = (i < count) ? first + i + ((first + i < after_stamp) ? 3 : 4)
                                  : reports + i - count;
            read_persistent_value(&n);
            n.index = journal + i;
            if (write_persistent_value(&n) != STAT_OK) { return; }
        }
        n.index = LAYOUT2_JOURNAL_FLAG;
        n.value_int = LAYOUT2_JOURNAL_STAMP;
        if (write_persistent_value(&n) != STAT_OK) { return; }
    }
    for (index_t i = 0; i < count + NV_STATUS_REPORT_LEN; i++) {
        n.index = journal + i;
        read_persistent_value(&n);
        if (i < count) {
            n.index = first + i;
        } else {
            n.index = reports + i - count;
            n.value_int = _layout2_index(n.value_int, first, after_stamp);
        }
        if (write_persistent_value(&n) != STAT_OK) { return; }
    }
    _write_nvm_layout_marker(nv);
    nv->index = 0;
    read_persistent_value(nv);
    if (nv->value_flt != CONFIG_NVM_LAYOUT_MARKER) { return; }
    n.index = LAYOUT2_JOURNAL_FLAG;
    n.value_int = 0;
    write_persistent_value(&n);
}

/************************************************************************************
 * config_init() - called once on hard reset
 *
 * Load a current layout, migrate the append-only layout-1 prefix, or initialize defaults
 * for an erased or unknown layout. Migration writes new initialized rows before its marker.
 *
 *	You can assume the cfg struct has been zeroed by a hard reset.
 *	Do not clear it as the version and build numbers have already been set by controller_init()
 *
 * NOTE: Config assertions are handled from the controller
 */
void config_init()
{
	nvObj_t *nv = nv_reset_nv_list(NUL);
	config_init_assertions();

#ifdef __AVR
	cm_set_units_mode(MILLIMETERS);				// must do inits in millimeter mode
	nv->index = 0;								// this will read the first record in NVM

	read_persistent_value(nv);
    if (fp_EQ(nv->value_flt, 10002.0) || _layout2_journal_ready()) {
        _migrate_layout2(nv);
        nv->index = 0;
        read_persistent_value(nv);
        if (!_nvm_layout_is_current(nv)) { return; }
    }
    bool migrate = _nvm_layout_is_legacy(nv);
    bool initialized = true;
	index_t checkpoint_slot;
	uint8_t checkpoint_seq;
	index_t master_done = _master_checkpoint(&checkpoint_slot, &checkpoint_seq);
	if (_nvm_layout_is_master(nv) ||						// a board upgraded from master 440.20/440.21 (N92),
	    ((master_done > 0) && !migrate && !_nvm_layout_is_current(nv))) {	// or its marker write was cut
		rpt_print_loading_configs_message();
		if (!_migrate_master(nv, master_done)) { return; }
	} else if (!_nvm_layout_is_current(nv) && !migrate) {	// case (1) NVM is not setup or has another layout
		_set_defa(nv);
	} else {									// case (2) NVM is setup and in revision
        index_t first_new = nv_index_max();
        if (migrate) {
            strcpy_P(nv->token, PSTR("spep"));
            first_new = nv_get_index("", nv->token);
            if (first_new == NO_MATCH) {
                cm_panic_P(STAT_CONFIG_ASSERTION_FAILURE, PSTR("Missing layout-2 boundary"));
                return;
            }
        }
		rpt_print_loading_configs_message();
		for (nv->index=0; nv_index_is_single(nv->index); nv->index++) {
            if (cfg_has_flag(nv->index, F_INITIALIZE)) {
				strncpy_P(nv->token, cfgArray[nv->index].token, TOKEN_LEN);	// read the token from the array
                if ((migrate && (nv->index >= first_new))) {
                    if (_load_config_default(nv) == STAT_OK) {
                        if (nv_persist(nv) != STAT_OK) { initialized = false; }
                    } else {
                        initialized = false;
                    }
                } else {
                    read_persistent_value(nv);
                    nv->valuetype = (cfg_is_type(nv->index) == TYPE_FLOAT) ? TYPE_FLOAT : TYPE_INTEGER;
                    if (nv_set(nv) != STAT_OK) {
                        _load_config_fallback(nv);
                    }
                }
			}
		}
        sr_init_status_report_P(PSTR(""));      // load status report setup from NVram
        if (migrate && initialized) { _write_nvm_layout_marker(nv); } // commit the migration last
	}
#endif
	if (master_done > 0) {
		_clear_master_checkpoints();				// left by a migration that wrote its marker
	}
	config_loaded = true;                       // from here a SET while work runs is refused (N60)
}

/*
 * set_defaults() - reset persistence with default values for machine profile
 * _set_defa() - helper function and called directly from config_init()
 */

static void _set_defa(nvObj_t *nv)
{
	if (config_loaded && cm_persistence_busy()) {	// a lone dwell starts no cycle (N68)
    	rpt_exception_P(STAT_COMMAND_NOT_ACCEPTED, PSTR("Cannot reset to defaults when moving"));
        return;
	}
	cm_set_units_mode(MILLIMETERS);				// must do inits in MM mode
	for (nv->index=0; nv_index_is_single(nv->index); nv->index++) {
        if (cfg_has_flag(nv->index, F_INITIALIZE)) {
            strncpy_P(nv->token, cfgArray[nv->index].token, TOKEN_LEN);
            if (_load_config_default(nv) == STAT_OK) {
                nv_persist(nv);
            }
		}
	}
    sr_init_status_report_P(SR_DEFAULTS);       // reset status reports to defaults
	_write_nvm_layout_marker(nv);               // (...and the layout marker replaces it)
	rpt_print_initializing_message();           // don't start TX until all the NVM persistence is done
}

stat_t set_defaults(nvObj_t *nv)
{
	// failsafe. nv->value_int must be true or no action occurs
	if (nv->value_int != true) {
        return(help_defa(nv));
    }
	_set_defa(nv);

	// The values in nv are now garbage. Mark the nv as $defa so it displays nicely.
    nv_reset_nv_list("r");
	strncpy(nv->token, "defa", TOKEN_LEN);
	nv->index = nv_get_index("", nv->token);	// correct, but not required
	nv->valuetype = TYPE_INTEGER;
	nv->value_int = 1;
	return (STAT_OK);
}

