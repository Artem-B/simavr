simavr - a lean and mean Atmel AVR simulator for linux
======

_simavr_ is an AVR simulator for linux, or any platform that uses avr-gcc. It uses 
avr-gcc's own register definition to simplify creating new targets for supported AVR
devices. The core was made to be small and compact, and hackable so allow quick 
prototyping of an AVR project. The AVR core is now stable for use with parts 
with <= 128KB flash, and with preliminary support for the bigger parts. The 
simulator loads ELF files directly, and there is even a way to specify simulation 
parameters directly in the emulated code using an .elf section. You can also 
load multipart HEX files.

```diff
- _simavr_ is provided **AS IS**. If you think you should report "security vulnerabilities"
- and waste everyones time with them, you are either a grifter OR an idiot, or both. And
- anyone checking the CV you brag about it will see this paragraph, first.
```

Installation
------------
On OSX, we recommend using [homebrew](https://brew.sh):

    brew tap osx-cross/avr
    brew install --HEAD simavr

On Ubuntu, SimAVR is available in the Bionic package source:

    apt-get install simavr

(Note that the command is made available under the name `simavr` not `run_avr`.)

Otherwise, `make` is enough to just start using __bin/simavr__. To install the __simavr__ command system-wide, `make install RELEASE=1`.

### Build Options

* `BUILD_MODE` selects optimization and trace flags (default: `release`, matching upstream; unrelated to `RELEASE=1`, which controls install rpath):
  * `release`: `-O2 -g` (no trace overhead; throughput on Clang 22 / Ryzen 9 5900X, `atmega16 @ 8 MHz`, `run_cycle_limit=10000`, median of 3 runs: `cpu_stress` 173.3 Mcyc/s, `alu_m328p` 174.2 Mcyc/s — matching baseline revision [`13d4ed32`][13d4ed32] at 172.4 / 173.9 Mcyc/s)
  * `fast`: `-O3 -g` (`cpu_stress` 180.4 Mcyc/s on `orig` core)
  * `trace`: `-O2 -g -DCONFIG_SIMAVR_TRACE=1`
  * `debug`: `-O0 -g -DCONFIG_SIMAVR_TRACE=1`
* `SIMAVR_TRACE=1` enables `CONFIG_SIMAVR_TRACE=1` in any `BUILD_MODE` (e.g., `make BUILD_MODE=fast SIMAVR_TRACE=1`). Note: upstream `test_atmega328p_ivsel` currently hangs when `CONFIG_SIMAVR_TRACE=1` is enabled.
* `SIMAVR_CORE` selects the execution engine (`orig` by default; `threaded` enables the pre-decoded direct-threaded interpreter in `sim_core_fast.c`; `sljit` enables the portable SLJIT JIT backend in `sim_core_sljit.c` with `threaded` fallback).
* Clang 22+ `-Werror` compatibility: `-Wno-gcc-install-dir-libstdcxx` is probed with `-Werror=unknown-warning-option` so older Clang and GCC builds remain unaffected.
* Run `make clean` (with the same `CC` if overriding the compiler) when switching `BUILD_MODE`, `SIMAVR_CORE`, or `SIMAVR_TRACE`.

Optional Direct-Threaded Core
-----------------------------
By default (`SIMAVR_CORE=orig`), _simavr_ builds the upstream switch-based interpreter in `simavr/sim/sim_core.c`. On GCC and Clang, you can opt in to a faster pre-decoded direct-threaded interpreter (`simavr/sim/sim_core_fast.c`):

    make SIMAVR_CORE=threaded

Key characteristics compared to stock `SIMAVR_CORE=orig`:
* **Pre-decoded dispatch & macro-op fusion**: Lazily decodes flash into a flat computed-goto table and fuses common adjacent 16-bit instruction pairs (compare/decrement/mask + branch, 16-bit `ADD+ADC`/`SUB+SBC`/`SUBI+SBCI`/`CP+CPC`, `LDI+LDI`, `LDI+EOR`, `LSR+ROR`, `PUSH`/`POP` pairs, and skip+`RJMP` loops) while keeping each second word decodable standalone for branch targets and cycle-limit boundaries.
* **Fast-path memory & stack access**: Inlines unhooked SRAM and stack operations and falls back to the standard IO/watchpoint/IRQ paths whenever callbacks, GDB, or tracepoints are active.
* **Compatibility**: Bit-exact and cycle-exact with `SIMAVR_CORE=orig` across single-step (`run_cycle_limit = 1`) and batched execution (`run_cycle_limit > 1`). The decode cache is automatically invalidated on `avr_reset()`, `avr_loadcode()`, `avr_load_firmware()`, SPM flash erase/write, and GDB flash writes; callers that mutate `avr->flash` directly after execution begins should call `avr_core_invalidate_decode_cache(avr)`. Under `BUILD_MODE=trace`/`debug` (`CONFIG_SIMAVR_TRACE=1`), execution stays on the fast core whenever `avr->trace == 0` and dynamically switches to `sim_core.c`'s tracing decoder while `avr->trace != 0`.
* **Performance**: Removes per-instruction bit-field decoding and improves indirect-branch prediction (`BUILD_MODE=release` `-O2`, Clang 22, Ryzen 9 5900X, `run_cycle_limit=10000`, median of 3 runs): `cpu_stress` 592.2 Mcyc/s (**3.43x** vs. [`13d4ed32`][13d4ed32] 172.4, **2.25x** vs. optimized `orig` 262.7), `alu_m328p` 555.3 Mcyc/s (**3.19x** vs. [`13d4ed32`][13d4ed32]), `alu_m128` 380.9 Mcyc/s (**2.14x** vs. [`13d4ed32`][13d4ed32]), and timer/I/O `io_timer` 315.5 Mcyc/s (**2.40x** vs. [`13d4ed32`][13d4ed32] 131.5, **1.75x** vs. optimized `orig` 180.4).

### Optional SLJIT JIT Core (`SIMAVR_CORE=sljit`)

For higher simulation throughput, `simavr` includes an optional portable basic-block / superblock micro-JIT (`simavr/sim/sim_core_sljit.c`) built on [SLJIT](https://github.com/zherczeg/sljit). SLJIT is not required, compiled, or linked when using the default `orig` or `threaded` cores.

Initialize the optional submodule once, then clean and build with `SIMAVR_CORE=sljit` (`make clean` is needed when switching `SIMAVR_CORE` in an already-built tree):

```sh
git submodule update --init third_party/sljit
make clean
make SIMAVR_CORE=sljit BUILD_MODE=release
```

Alternatively, point at an existing SLJIT checkout without initializing the submodule:

```sh
make clean
make SIMAVR_CORE=sljit BUILD_MODE=release SLJIT_DIR=/path/to/sljit_src
```

Key properties:
* **Run-cycle slice requirement**: `avr->run_cycle_limit` defaults to `1` in `simavr`, and the JIT only enters when the remaining cycle budget exceeds 2 cycles (`rem > 2`). Embedding hosts must raise `avr->run_cycle_limit` (for example to `10000`) for JIT execution to engage; at the default limit of `1`, execution stays in the interpreter.
* **Portability**: Uses portable SLJIT LIR (no hand-written host assembly); verified on x86-64 and x86-32 (other SLJIT targets such as ARM64, RISC-V, PPC, MIPS, LoongArch, s390x, and ARM32 are supported by SLJIT LIR but untested in CI).
* **Automatic fallback & cache invalidation**: Transparently falls back to the interpreter when `avr->trace != 0` or binary instruction tracing (`avr->bin_trace`) is active, as well as for GDB sessions, SRAM tracepoints, `SPM`/self-programming, unsupported/side-effecting opcodes (`RETI`, `SLEEP`, `ELPM`, etc.), or hosts that disallow executable `mmap`. Compiled code is automatically invalidated on flash writes (`SPM`), reset, GDB watchpoints, and dynamic I/O hook/IRQ registration.
* **Performance vs. [`13d4ed32`][13d4ed32]**: Preserves bit-exact and cycle-exact equivalence with `orig`/`threaded` (`BUILD_MODE=release` `-O2`, Clang 22, Ryzen 9 5900X, `run_cycle_limit=10000`, median of 3 runs): `cpu_stress` 972.1 Mcyc/s (**5.64x** vs. [`13d4ed32`][13d4ed32] 172.4, **3.70x** vs. optimized `orig` 262.7, **1.64x** vs. `threaded` 592.2), `alu_m328p` 809.4 Mcyc/s (**4.65x** vs. [`13d4ed32`][13d4ed32]), `alu_m128` 483.2 Mcyc/s (**2.71x** vs. [`13d4ed32`][13d4ed32]), and timer/I/O `io_timer` 447.6 Mcyc/s (**3.40x** vs. [`13d4ed32`][13d4ed32] 131.5, **1.42x** vs. `threaded` 315.5); `BUILD_MODE=fast` (`-O3`) measures 945.1 / 789.4 / 473.9 Mcyc/s on `cpu_stress` / `alu_m328p` / `alu_m128`.

Supported IOs
--------------
* _eeprom_
* _watchdog_
* _IO ports_ (including pin interrupts)
* _Timers_, 8 &16 (Normal, CTC and Fast PWM, the overflow interrupt too)
* The _UART_, including tx & rx interrupts (there is a loopback/local echo test mode too)
* _SPI_, master/slave including the interrupt
* _i2c_ Master & Slave
* External _Interrupts_, INT0 and so on.
* _ADC_
* Self-programming (ie bootloaders!)
* A lot more!

Emulated Cores (very easy to add new ones!)
--------------
+ ATMega2560
+ AT90USB162 (with USB!)
+ ATMega1281
+ ATMega1280
+ ATMega128
+ ATMega128rf1
+ ATMega16M1
+ ATMega169
+ ATMega162
+ ATMega164/324/644
+ ATMega48/88/168/328
+ ATMega8/16/32
+ ATTiny25/45/85
+ ATTIny44/84
+ ATTiny2313/2313v
+ ATTiny13/13a
+ Many more!

Extras:
-------
* fully working _gdb_ support including some pretty cool “passive modes”.
* There is also very easy support for “VCD” (Value Change Dump), compressed VCD (`.vcd.zst`/`.vcd.gz`), and native binary FST (`.fst`) waveforms for tools like _gtkwave_ (see below and [Fast Tracing & Logging](doc/TRACING.md)).
* Fast binary instruction tracing (`--bin-trace` / `simavr_trace_dump`, 10–47x faster and up to 2,450x smaller on disk than [`13d4ed32`][13d4ed32] text `avr->trace`), structured binary `AVR_LOG` capture (`--bin-log` / `simavr_log_dump`, up to 48x faster than `std_logger`), native `.fst` waveforms (3.6x faster and 8.4–106x smaller than [`13d4ed32`][13d4ed32] `.vcd`), and in-memory circular tail ring buffers (see [doc/TRACING.md](doc/TRACING.md)).
* You can even source your own VCD files (for example from your logic analyzer) and feed them into your simulation.
* There are a few examples of real life firmwares running on simavr, including OpenGL rendering of the display…
* There is some support for _Arduino_

Performance Improvements (vs. [`13d4ed32`][13d4ed32])
----------------------------------------------------
Generic `libsimavr` hot-path optimizations with unchanged simulation semantics:

* **Core decode & memory fast paths (`sim_core.c`)**: inlined GPR, SRAM, and SP accessors (preserving GDB watchpoints, I/O callbacks, and tracepoints), power-of-2 flash PC wrap, direct watchdog reset dispatch on `WDR`, and fast-path `LPM`/`ELPM` when `SPMCSR.SELFPRGEN` is clear.
* **IRQ dispatch (`sim_irq.h`, `sim_irq.c`)**: inlined fast path inside `libsimavr` (`SIMAVR_INTERNAL`) for filtered and unhooked `avr_raise_irq` / `avr_raise_irq_float` calls while keeping the public header API and existing exported symbols unchanged.
* **Lazy peripheral hooks (`sim_vcd_file.c`, `avr_acomp.c`)**: VCD signal IRQs connect only while recording (or in text mode; source IRQs must outlive `avr_vcd_stop()`/`avr_vcd_close()`), and analog comparator mux dependencies (`ADMUX`/`ADCSRA`/`PRR`) hook only once `ACME` is enabled.
* **Timers, I/O ports & interrupts (`sim_cycle_timers.c`, `avr_timer.c`, `avr_watchdog.c`, `avr_ioport.c`, `sim_interrupts.c`)**: cycle-timer slot reuse and head-only sleep recompute on cancel, skipped redundant timer cancels and `Tn` pin disconnects, deferred watchdog timer rescheduling on `WDR`, bitmask-driven IOPORT pin updates, and single-pending interrupt dispatch.
* **Measured throughput vs. [`13d4ed32`][13d4ed32] (`BUILD_MODE=release` `-O2`, Clang 22, Ryzen 9 5900X, `run_cycle_limit=10000`, median of 3 runs)**: `cpu_stress` 172.4 -> 262.7 Mcyc/s (**1.52x**), `io_timer` (Timer0 CTC + 4-port I/O) 131.5 -> 180.4 Mcyc/s (**1.37x**), `alu_m128` 178.3 -> 249.5 Mcyc/s (**1.40x**), `alu_m328p` 173.9 -> 248.4 Mcyc/s (**1.43x**); `BUILD_MODE=fast` (`-O3`) achieves 262.2 / 243.2 / 233.1 Mcyc/s on `cpu_stress` / `alu_m128` / `alu_m328p`.

### Speedup vs. Upstream [`13d4ed32`][13d4ed32] Across All Build Modes and Cores

Direct sweep across 15 batched workloads (`run_cycle_limit=10000`, Clang 22.1.8, Ryzen 9 5900X pinned to core 0, median of 5 runs):

![Geomean speedup across all 12 build modes and cores](doc/img/perf-build-modes.png)

![Per-workload speedup in release mode](doc/img/perf-workloads.png)

## Integration:

- Simavr is the default debugging tool for supported AVR MCUs in [*PlatformIO*](https://platformio.org). If you select a debug build without specifying the tool, simavr will be started.
- There is basic support to use simavr inside the [*Arduino IDE 2*](https://docs.arduino.cc/software/ide-v2/tutorials/getting-started/ide-v2-downloading-and-installing/) as part of the debugging solution [PyAvrOCD](https://pyavrocd.io). Simply install a [debug-enabled Arduino board package](https://pyavrocd.io/supporting-packages/) and choose the programmer `simavr`. If you now start the debugger, the simulator will be started. There is some basic support for assembly-level debugging and the `PERIPHERAL` pane provides access to the I/O registers.
- The [*Arduino Maker Workshop*](https://github.com/thelastoutpostworkshop/arduino-maker-workshop) VS Code extension integrates simavr as well, again via PyAvrOCD. Due to using a recent version of Cortex-Debug, instruction-level debugging, memory inspection, and peripheral register display, are  all supported.
- Simavr is one of many simulators integrated into [PICSimLab](https://github.com/lcgamboa/picsimlab), a realtime emulator of diverse development boards with MPLABX/avr-gdb debugger integration.
- [Simutron](https://sourceforge.net/projects/simutron/) is a GUI for simavr. However, the project does not appear to be active. 

Documentation And Further Information
-------------------------------------

* [Introduction](https://htmlpreview.github.io/?https://raw.githubusercontent.com/buserror/simavr/refs/heads/master/doc/Intro.html)
* [Manual / Developer Guide](doc/manual/manual.pdf?raw=true)
* [Fast Tracing, Waveforms & Binary Logging](doc/TRACING.md)
* [Examples](examples)
* [Mailing List](https://groups.google.com/g/simavr)
* IRC: _#simavr_ on Libera Chat

Contributing
------------

Patches are always welcome! Please submit your changes via Github pull requests.

VCD Support -- built in logic analyzer 
-----------
_simavr_ can output most of its pins, firmware variables, interrupts and a few other
things as signals to be dumped into a file that can be plotted using gtkwave for
further, precise analysis.
A firmware can contain instructions for _simavr_ to know what to trace, and the file is
automatically generated.
Example:

	const struct avr_mmcu_vcd_trace_t _mytrace[]  _MMCU_ = {
		{ AVR_MCU_VCD_SYMBOL("UDR0"), .what = (void*)&UDR0, },
		{ AVR_MCU_VCD_SYMBOL("UDRE0"), .mask = (1 << UDRE0), .what = (void*)&UCSR0A, },
	};

Will tell _simavr_ to generate a trace everytime the UDR0 register changes and everytime
the interrupt is raised (in UCSR0A). The *_MMCU_* tag tells gcc that it needs compiling,
but it won't be linked in your program, so it takes literally zero bytes, this is a code
section that is private to _simavr_, it's free!
A program running with these instructions and writing to the serial port will generate
a file that will display:

	$ ./simavr/run_avr tests/atmega88_example.axf
	AVR_MMCU_TAG_VCD_TRACE 00c6:00 - UDR0
	AVR_MMCU_TAG_VCD_TRACE 00c0:20 - UDRE0
	Loaded 1780 .text
	Loaded 114 .data
	Loaded 4 .eeprom
	Starting atmega88 - flashend 1fff ramend 04ff e2end 01ff
	atmega88 init
	avr_eeprom_ioctl: AVR_IOCTL_EEPROM_SET Loaded 4 at offset 0
	Creating VCD trace file 'gtkwave_trace.vcd'
	Read from eeprom 0xdeadbeef -- should be 0xdeadbeef..
	Read from eeprom 0xcafef00d -- should be 0xcafef00d..
	simavr: sleeping with interrupts off, quitting gracefully

And when the file is loaded in gtkwave, you see:
![gtkwave](doc/img/gtkwave1.png)

You get a very precise timing breakdown of any change that you add to the trace, down
to the AVR cycle. For compressed VCD (`.vcd.zst`/`.vcd.gz`), native binary `.fst`
waveforms, circular tail buffers (`--vcd-ring`), binary instruction tracing
(`--bin-trace`), and structured binary logging (`--bin-log`), see
[doc/TRACING.md](doc/TRACING.md).

Example:
--------
_simavr_ is really made to be the center for emulating your own AVR projects, not just
a debugger, but also the emulating the peripherals you will use in your firmware, so 
you can test and develop offline, and now and then try it on the hardware.

You can also use _simavr_ to do test units on your shipping firmware to validate it
before you ship a new version, to prevent regressions or mistakes.

_simavr_ has a few 'complete projects/ that demonstrate this, most of them were made
using real hardware at some point, and the firmware binary is _exactly_ the one that
ran on the hardware. The key here is to emulate the _parts_ or peripherals that
are hooked to the AVR. Of course, you don't have to emulate the full hardware, you just
need to generate the proper stimulus so that the AVR is fooled.

HD44780 LCD Board Demo
----------------------

![lcd](doc/img/hd44780.png)

This example board hooks up an Atmega48 to an emulated HD44780 LCD and display a running
counter in the 'lcd'. Everything is emulated, the firmware runs exactly like this
on a real hardware.

![lcd-gtkwave](doc/img/hd44780-wave.png)

And this is a gtkwave trace of what the firmware is doing. You can zoom in, measure, etc
in gtkwave, select traces to see etc.

Quite a few other examples are available!

[13d4ed32]: https://github.com/buserror/simavr/commit/13d4ed32433ad7a37bb757b7e0f7dbb5373396c0
