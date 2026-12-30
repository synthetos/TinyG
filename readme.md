<p align="center"><img src="docs/images/tinyg-edge-next-2026.png" alt="TinyG edge-next, 2026 update: a stepper motor face with a jerk-limited S-curve, and the words TINYG EDGE-NEXT" width="720"></p>

# TinyG EDGE-NEXT: bleeding edge, expect bugs

> **WARNING: this branch is experimental. It WILL have bugs.**
> Do not run it on a production machine or on a job you cannot afford to lose.
> For production use the `master` branch.

**What this is.** `edge-next` is the 450.x line, the next step after `edge-0.97` (449.01). It started with well over a hundred fixes found by a code audit of edge-0.97 (motion planning, feedhold, homing, probing, G-code parsing, serial input and flow control, settings storage) and has had bug-fix releases since. The current build and its notes are on the [releases page](https://github.com/synthetos/TinyG/releases); `{fb:n}` reports the build a board runs.

**How it was tested.** Most fixes have a test that fails on the old firmware and passes on the new one, run on real TinyG v8 boards over USB; many also have a desktop test of the C code. Some fixes are checked only by desktop tests, a build, or review, and timing claims rely on logic-analyzer captures only where one was taken. That makes it better tested than earlier edge builds, but it is still new code, and it has had far less real-world use than `master`. Some behaviour changed on purpose (for example, G-code lines that used to run with a silently wrong meaning are now rejected with an error, and lost serial input raises ALARM 13 instead of running).

**Before you flash it:**
* Save your settings first (`$$` in text mode, or your host's backup). EEPROM settings normally carry over, but keep a copy.
* Keep the `master` (or `edge-0.97`) hex at hand, so you can flash back with the bootloader if something goes wrong.
* Test with the spindle off and in the air before cutting.
* Use line mode (`{rxm:1}`) or RTS/CTS flow control. XON/XOFF works, but it is the least robust choice.

**Found a bug?** Please open an issue at https://github.com/synthetos/TinyG/issues. Include the build number (`{fb:n}`), your settings (`$$`), the G-code or commands that trigger it, and what you expected.

**Building and testing.**
* Build: `cd firmware/tinyg && make` builds `build/tinyg.hex`. Releases and every tested build use one pinned compiler (avr-gcc 7.3.0) in a container; see [tools/avr-toolchain](tools/avr-toolchain/README.md).
* Desktop tests of the C code: [tests/host](tests/host/README.md).
* Tests on a real board over USB (with optional Atmel-ICE, logic analyzer and switchbox): [tests/hil](tests/hil/README.md).
* CI runs the host tests and the harness's hardware-free tests on every push, then builds; tagged releases are published from that build.

---

![TinyG v7 Board](http://farm9.staticflickr.com/8186/8436183471_6b3708cd0d_c.jpg)

TinyG is a 6 axis motion control system designed for high-performance on small to mid-sized machines. Some features:

* 6 axis motion (XYZABC axes)
* jerk controlled motion for acceleration planning
* status displays ('?' character)
* XON/XOFF and RTS/CTS protocol over USB serial
* RESTful interface using JSON

See these links for more details.

* [Synthetos](https://www.synthetos.com/)
* [TinyG Wiki](https://github.com/synthetos/TinyG/wiki)
* [TinyG Support Forum](https://www.synthetos.com/forum/tinyg/)
* [TinyG Github](https://github.com/synthetos/TinyG)
* [Synthetos Web Store](https://www.synthetos.com/webstore/)

**See also TinyG G2 [Arduino Due ARM Port](https://github.com/synthetos/g2) and the [G2 wiki](https://github.com/synthetos/g2/wiki)**

### BRANCHES

* MASTER is the current production code. This is not updated very frequently.

* EDGE-NEXT (this branch) is the 450.x line: edge-0.97 plus the audit fixes and later bug-fix releases (see the [releases page](https://github.com/synthetos/TinyG/releases)). Expect bugs; not for production.

* EDGE branches are work-in-process for the next Master releases. Depending on the velocity of changes they will be somewhere between alpha and beta. An attempt is made to keep everything working and usable, but there are no guarantees for edge branches. Generally speaking, edge branches should not be used for production uses - use the master branch instead.

* Edge-0.97 is designed to be (mostly) backwards compatible with Master 440.xx. Changes are new features and additions that do not break current processing. However, there are a few changes that affect communication and other behaviors. These are listed below as Changes Affecting Migration from Master 440.xx to Edge-0.97.

* Edge-0.98 ports-in functionality available in the g2 code base. There are many changes that affect migration from Master 440.xx or edge-0.98. Please refer the the edge-0.98 readme or wiki for details.

### HISTORY

The sections below describe edge-0.97 relative to master 440.xx and are kept for reference. They are not updated for the 450.x line; see the releases page and the wiki for current behaviour.

#### SUMMARY OF CHANGES
Features added:
* `G10 L20` support
* `G43/G48` Tool Length Offset
* `ENQ` and `{enq:n}` behaviors for clear board connect sequence
* Linemode serial tranmission `{rxm:1}`
* Switch state readers `{inN:null}`
* JSON transaction IDs `{tid:NNNNN}`
* JSON text containers `{txt:"...."}`
* Incremental status report configuration `{srs:...}`
* Minimum length moves and minimum time moves are accepted and not reported as errors

#### CHANGES AFFECTING MIGRATION FROM MASTER TO EDGE-0.97
The following are changes between Master build 440.xx and Edge-0.97 that directly affect communications or operation:

* Revised the footer array and removed checksum from the response footer. See Line mode.
* Status code changes (error.h)
* Default flow control is now RTS/CTS, not XON/OFF


#### EDGE VERSION CHANGES
CHanges relative to master 440.20<br>
Many of these features are still in test, and some are still in development. See STATUS bullets for details.

* [Line mode ](https://github.com/synthetos/TinyG/wiki/Sending-Data-to-TinyG-using-RX-Packet-Mode)
  * Line mode permits buffer management on a per-line basis, significantly simplifying synchronization of tinyg with the host
  * {rxm:0} selects character mode, {rxm:1} selects line mode operation
  * STATUS: relatively stable


* Footer changes `{f[3,0,24]}`
  * The checksum has been removed from the footer (array element 4)
  * In character mode the footer revision (first array element) is set to `2`
  * In line mode the footer revision (first array element) is set to `3`
  * The second array element is still the status code
  * STATUS: stable


* Status Codes
  * There will be some changes here - new codes and some re-arrangement. Still need to update


* [Transaction ID {tid}](https://github.com/synthetos/TinyG/wiki/Text-Wrappers-and-Transaction-IDs)
  * The `tid` tag is a transaction ID and will be returned in the {r} response
  * STATUS: in test


* [Text Containers {txt}](https://github.com/synthetos/TinyG/wiki/Text-Wrappers-and-Transaction-IDs)
  * Text commands can be delivered wrapped in JSON, with their responses returned as text wrapped in JSON. This supports intermixing text mode commands in JSON communication. It is intended to simplify end-user command-line access with programmatic JSON.
  * STATUS: in test


* [Status Report settings](https://github.com/synthetos/TinyG/wiki/TinyG-Status-Reports#set-status-report-fields---firmware-build-44022-and-later)
  * Status reports can now be set and cleared incrementally. Individual elements can be added and removed without resetting the entire report string. This has become useful as more and more items are being requested in a status report. It allows a report specification to be built from multiple JSON lines, and avoids the problem of one line that may be too long for the system to handle.
  * STATUS: in test, relatively stable as of 446.xx


* JA Changes
  * A new cornering algorithm based entirely on jerk has been implemented. This is more accurate and higher performing that the approximation using centripetal acceleration.
  * `{ja:}` has changed meaning from `Junction Acceleration` to `Junction Aggression`. This is a unitless constant that is used in the integration of the jerk over the cornering distance. Reasonable values are from 0.25 to 2.00, with 0.75 being a good starting point. Higher numbers for faster cornering.
  * `{_jd}` (Junction Deviation) is no longer used and has been deprecated. It will be accepted for a phase out period, then removed.
  * STATUS: stable


* Arc handling


* Tool Length Offset


* G10 L20 (actually in earlier code)


* Default Flow Control
  * Has been changed from XON/XOFF to RTS/CTS
  * We have found RTS/CTS to be more universally and correctly implemented than XON/XOFF
