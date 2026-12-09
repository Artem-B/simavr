# Fast Tracing, Waveforms, and Binary Logging

This document summarizes the tracing, waveform, and logging extensions over stock `simavr`.

## Summary vs. Stock `simavr`

| Area | Stock `simavr` | Fast-tracing extensions |
| --- | --- | --- |
| `BUILD_MODE=trace` (`CONFIG_SIMAVR_TRACE`) | Forces slow interpreter unconditionally | Runtime-switchable: runs fast threaded / SLJIT cores whenever `avr->trace == 0` |
| Waveform output (`-o`) | stdio-buffered `fprintf` ASCII `.vcd` only | 128 KB buffered `.vcd`, inline `.vcd.zst`/`.vcd.gz`, native binary `.fst`, plus `--vcd-ring <N>` tail buffer |
| Instruction tracing | Text disassembly on stdout (compile-time only) | Fixed 16-byte binary `.simtrace` (`.zst`/`.gz`) on all cores, `--bin-trace-ring`, PC/cycle filters, `simavr_trace_dump` |
| `AVR_LOG` output | Synchronous `vfprintf` text to stderr | Format-interned binary `.simlog` (`.zst`/`.gz`), `--bin-log-ring`, level mirroring, `simavr_log_dump` (text/JSONL) |

## 1. Runtime-Switchable Fast Cores under `BUILD_MODE=trace`

Building with `BUILD_MODE=trace` (`CONFIG_SIMAVR_TRACE=1`) keeps the fast threaded interpreter (`sim_core_fast.c`) and SLJIT backend (`sim_core_sljit.c`) compiled in. When `avr->trace == 0`, execution stays on the fast core; toggling `avr->trace` on (e.g. via `-t` or a firmware command/IO hook) transparently switches to the tracing interpreter with per-instruction disassembly and register-diff output.

## 2. Fast Waveforms: Buffered VCD, Compressed VCD, Native FST, and Ring Tail

Waveform format is selected automatically from the output filename suffix (`-o <file>` or `avr_vcd_init()`):

| Suffix | Format | Compression |
| --- | --- | --- |
| `.vcd` | Buffered ASCII VCD (128 KB chunks, direct integer/bit formatting) | None |
| `.vcd.zst` | Buffered VCD streamed through zstd (level 1) | `CONFIG_SIMAVR_ZSTD` |
| `.vcd.gz` | Buffered VCD streamed through gzip (level 1) | `CONFIG_SIMAVR_ZLIB` |
| `.fst` | Native GTKWave binary FST (columnar per-signal VC blocks) | `CONFIG_SIMAVR_LZ4` (preferred), `CONFIG_SIMAVR_ZLIB`, or raw LZ4 literals |

Raw `.vcd` streams flush periodically every `vcd->period` via cycle timer. Compressed streams (`.zst`/`.gz`) keep data buffered inside the codec for compression ratio, and `.fst` writes its geometry, hierarchy, and final header on `avr_vcd_stop()`, so compressed and `.fst` outputs are complete only after a clean close (including `avr_terminate()` / `SIMAVR_CMD_EXIT_CODE_*`).

**Circular tail buffer (`--vcd-ring <N>` / `avr_vcd_set_ring_buffer()`):** must be configured before `avr_vcd_start()`; records the most recent `N` signal transitions in memory with zero disk I/O during execution, tracks evicted signal values to emit accurate initial `$dumpvars` / FST initial-frame state, and flushes on `avr_vcd_stop()`.

```sh
./simavr/run_avr -m atmega328p -f 16000000 -o wave.fst firmware.elf
./simavr/run_avr -m atmega328p -f 16000000 -o tail.vcd.zst --vcd-ring 100000 firmware.elf
```

## 3. Binary Instruction Tracing (`--bin-trace` & `simavr_trace_dump`)

Works with all cores (`orig`, `threaded`, `sljit`) regardless of `CONFIG_SIMAVR_TRACE`; when SLJIT is built, enabling `--bin-trace` bypasses JIT execution and runs in the threaded interpreter so every instruction is captured. Each executed instruction appends one 16-byte host-endian record (`cycle`, byte `pc`, `sp`, packed `sreg`, `flags`) with delta-encoded cycles and an embedded flash image for standalone offline disassembly.

`run_avr` flags:
- `--bin-trace <file>`: output `.simtrace`, `.simtrace.zst`, or `.simtrace.gz`
- `--bin-trace-ring <N>`: keep only the last `N` instructions in memory (rounded up to a power of 2); flushed on close
- `--bin-trace-pc <min:max>`: filter recorded instructions by inclusive byte PC range (decimal or `0x` hex; either bound optional)
- `--bin-trace-cycles <min:max>`: filter recorded instructions by inclusive cycle range

Offline decoder (`simavr_trace_dump`, built alongside `run_avr`):

```sh
./simavr/run_avr --bin-trace trace.simtrace.zst --bin-trace-ring 65536 firmware.elf
./simavr/simavr_trace_dump -e firmware.elf -t 50 --pc-range 0x100:0x400 trace.simtrace.zst
```

Options: `-e/--elf <file>` (symbol resolution), `-s/--skip <N>`, `-n/--limit <N>` (non-tail mode), `-t/--tail <N>` (last `N` records after `--skip`), `--pc-range <min:max>`, `--cycle-range <min:max>`.

## 4. Structured Binary `AVR_LOG` (`--bin-log` & `simavr_log_dump`)

Intercepts `AVR_LOG()` calls without running `vsnprintf()` on the hot path: format strings are interned once into `FMT_DEF` records and events store compact host-endian typed binary arguments (`cycle`, `pc`, `level`, `fmt_id`, packed args). Unusual specifiers (`%L`, positional `%1$d`, static `%.Ns`, or oversized payloads) automatically fall back to raw formatted text (`fmt_id = 0`).

`run_avr` flags:
- `--bin-log <file>`: output `.simlog`, `.simlog.zst`, or `.simlog.gz`
- `--bin-log-ring <N>`: circular in-memory ring holding the last `N` log events
- `--bin-log-mirror <L>`: also forward messages with `level <= L` to the previous logger (default `2` = `LOG_ERROR`; `0` disables mirroring)

Offline decoder (`simavr_log_dump`):

```sh
./simavr/run_avr -v -v -v --bin-log sim.simlog.zst --bin-log-ring 10000 firmware.elf
./simavr/simavr_log_dump --json --level WARN --grep UART -t 100 sim.simlog.zst
```

Options: `-j/--json` (JSON Lines), `-r/--raw` (message text only), `-l/--level <lvl>` (`1..5` or `OUT`/`ERROR`/`WARN`/`TRACE`/`DEBUG`), `-g/--grep <substr>`, `-s/--skip <N>`, `-n/--limit <N>` (non-tail mode), `-t/--tail <N>` (last `N` matching records after `--skip`), `--pc-range <min:max>`, `--cycle-range <min:max>`.

## 5. Build Toggles (`Makefile.common`)

Inline compression libraries are auto-detected via `pkg-config` and can be overridden explicitly (`auto`, `1`, or `0`):

```sh
make SIMAVR_ZSTD=0 SIMAVR_ZLIB=0 SIMAVR_LZ4=0   # dependency-free build (raw .vcd/.simtrace/.simlog + literal .fst)
make SIMAVR_ZSTD=1 SIMAVR_ZLIB=1 SIMAVR_LZ4=1   # require all three codecs
```

## 6. Benchmarks (vs. [`13d4ed32`][13d4ed32])

Measured on AMD Ryzen 9 5900X with Clang 22.1.8 (`BUILD_MODE=release` / `trace`, `-O2`, `SIMAVR_CORE=sljit`, `atmega16 @ 8 MHz`, `run_cycle_limit=10000`, median of 3 runs) against baseline revision [`13d4ed32`][13d4ed32] (`-O2`):

### Idle `BUILD_MODE=trace` (`avr->trace = 0`, 40M cycles)

| Workload | [`13d4ed32`][13d4ed32] trace (`-O2`) | `threaded` (`-O2`) | `sljit` (`-O2`) | Speedup vs. [`13d4ed32`][13d4ed32] |
| --- | ---: | ---: | ---: | ---: |
| `io_timer` (Timer0 CTC + 4-port I/O) | 107.5 Mcyc/s | 329.8 Mcyc/s | 447.9 Mcyc/s | **4.17x** |
| `cpu_stress` (ALU loop) | 143.9 Mcyc/s | 582.6 Mcyc/s | 953.1 Mcyc/s | **6.63x** |

### Waveform Recording (`io_timer`, 20M cycles, 36 signals)

| Mode | Throughput (`-O2`) | Speedup vs. [`13d4ed32`][13d4ed32] `.vcd` | Disk size | Size reduction |
| --- | ---: | ---: | ---: | ---: |
| [`13d4ed32`][13d4ed32] `.vcd` | 72.9 Mcyc/s | 1.00x | 8.51 MiB | 1.0x |
| Buffered `.vcd` | 162.7 Mcyc/s | 2.23x | 8.51 MiB | 1.0x |
| Inline `.vcd.gz` | 134.2 Mcyc/s | 1.84x | 2.42 MiB | 3.5x |
| Inline `.vcd.zst` | 188.7 Mcyc/s | 2.59x | 1.74 MiB | 4.9x |
| Native `.fst` (LZ4) | 262.3 Mcyc/s | **3.60x** | 1.01 MiB | **8.4x** |
| Ring 65k `.vcd.zst` | 323.5 Mcyc/s | 4.44x | 124.6 KiB | 70.0x |
| Ring 65k `.fst` | 332.2 Mcyc/s | **4.56x** | 82.1 KiB | **106x** |

### Binary Instruction Trace (40M cycles; baseline text size scaled linearly from 2M cycles)

| Workload & Mode | Throughput (`-O2`) | Speedup vs. [`13d4ed32`][13d4ed32] text | Disk size | Size reduction |
| --- | ---: | ---: | ---: | ---: |
| `io_timer` [`13d4ed32`][13d4ed32] `avr->trace=1` | 3.5 Mcyc/s | 1.0x | ~2,316 MiB | 1.0x |
| `io_timer` `.simtrace` | 82.9 Mcyc/s | 23.7x | 507.9 MiB | 4.6x |
| `io_timer` `.simtrace.zst` | 33.9 Mcyc/s | 9.7x | 31.3 MiB | 74.0x |
| `io_timer` ring 1M `.simtrace.zst` | 110.2 Mcyc/s | **31.6x** | 1,014 KiB | **2,338x** |
| `cpu_stress` [`13d4ed32`][13d4ed32] `avr->trace=1` | 3.7 Mcyc/s | 1.0x | ~2,134 MiB | 1.0x |
| `cpu_stress` `.simtrace` | 113.0 Mcyc/s | 30.6x | 487.7 MiB | 4.4x |
| `cpu_stress` `.simtrace.zst` | 46.5 Mcyc/s | 12.6x | 26.5 MiB | 80.6x |
| `cpu_stress` ring 1M `.simtrace.zst` | 172.9 Mcyc/s | **46.8x** | 891.8 KiB | **2,450x** |

### Structured Binary `AVR_LOG` (1M mixed peripheral events, `-O2`)

| Mode | Throughput | vs. `std_logger` | vs. buffered `vfprintf` | Disk size | Size reduction |
| --- | ---: | ---: | ---: | ---: | ---: |
| [`13d4ed32`][13d4ed32] `std_logger` (unbuffered) | 0.62 Mmsg/s | 1.0x | — | 31.9 MiB | 1.0x |
| Buffered `vfprintf` (128 KB) | 10.87 Mmsg/s | 17.5x | 1.00x | 31.9 MiB | 1.0x |
| Binary `.simlog` | 26.62 Mmsg/s | 42.9x | 2.45x | 25.5 MiB | 1.25x |
| Binary `.simlog.gz` | 5.13 Mmsg/s | 8.3x | 0.47x | 6.08 MiB | 5.25x |
| Binary `.simlog.zst` | 25.20 Mmsg/s | 40.6x | 2.32x | 342.4 KiB | 95.4x |
| Ring 65k `.simlog.zst` | 29.89 Mmsg/s | **48.2x** | **2.75x** | 147.7 KiB | **221x** |

[13d4ed32]: https://github.com/buserror/simavr/commit/13d4ed32433ad7a37bb757b7e0f7dbb5373396c0
