# tinyPFA

Phase/Frequency Analyzer firmware derived from NanoVNA-H4 / DiSlord's NanoVNA-D.
Target: **STM32F303xC** (Cortex-M4 @ 72 MHz), ChibiOS 19, TLV320AIC3204 codec over I2S.

## Build

The toolchain lives in ChibiStudio (same as tinyGPSDO):

```
PATH = C:\ChibiStudio\tools\GNU Tools ARM Embedded\11.3 2022.08\bin   (arm-none-eabi-gcc 11.3.1)
       C:\ChibiStudio\tools\msys2\usr\bin                             (GNU Make 4.3)
make -j8
```

**Run make from PowerShell, not Git Bash.** MSYS2's `make.exe` and Git Bash both load a
Cygwin runtime; mixing them aborts with `cygheap base mismatch detected`.

The Makefile forces `TARGET=F303`; artifacts land in `build/`.

## Code size and memory are the primary constraint

**Write extremely RAM- and ROM-efficient code. RAM and ROM are the binding limit
on every new feature — not CPU time, not elegance.**

Budget on this target, measured from `build/ch.map` (re-measure after any
sizeable change):

| Resource | Total | Used | Free |
|---|---|---|---|
| Flash (`flash0`) | 142 KB | 107,628 B (74.0%) | 37,780 B (~36.9 KB) |
| SRAM (`ram0`) | 40 KB | 37,504 B | 3,456 B to end of RAM, 3,424 B below the boot breadcrumb |
| USB packet memory (PMA) | 512 B | 500 B | 12 B |

Measured after the main stack went 256 → 512 B and the process stack 512 →
768 B (see "Stack space"), with the PN start-up AGC, LO centring, FLOOR
CORRECT and the USB suspend fix plus its `usbdiag` ring (`USB_DIAG` in
halconf.h: 972 B flash, mostly the command's format strings, and 232 B `.bss`;
set it FALSE to get both back), with the stacks shrunk by 400 B (see "Stack
space"), and with the `adc` experiment command (`__ADC_EXPERIMENT__` in
nanovna.h: ~900 B flash, 5 B `.bss`). The streaming modes cost ~1,900 B
flash and 800 B of `.bss` (almost all of it the shared `stream_buffer`). The
phase noise mode costs ~6.1 KB flash (`pn.o` text is 5.2 KB, a third of it the
panel drawing at `-Og` — the place to trim if flash gets tight) and 320 B of
`.bss`; its 10.6 KB of frames and results overlay `measured[]` and cost nothing.
The PMA figure is exact and enforced by a `_Static_assert` in [usbcfg.c](usbcfg.c).

Read the free-RAM figure as `__ram0_free__` in `build/ch.map`, **not** from the
linker's `ram0 100.00%` line or from `arm-none-eabi-size`. The heap section is
declared out to the end of RAM, so the linker always reports ram0 as full and
`size` folds that region into `bss` (it prints ~40 KB of bss for a 40 KB chip).
Neither number means anything here.

The heap is disabled (`CH_CFG_USE_HEAP FALSE`), so the region above `__ram0_free__`
is genuinely free for `.bss` growth — but it is the only slack there is, and
these live at the top of it:

- `BOOT_FROM_SYTEM_MEMORY_MAGIC_ADDRESS` is **0x20009FF0**, 16 bytes below the
  end of RAM. `.bss` must never grow past it or the DFU handoff in
  `__early_init` breaks silently.
- `BOOT_MAGIC_SEEN_ADDRESS` (the `dfu status` breadcrumb) is 16 bytes below
  that, **0x20009FE0**. That is the real ceiling for `.bss`.
- The stacks are at the *bottom* of RAM (0x20000000–0x20000410), not the top, so
  they are not the thing that constrains `.bss`.

## Stack space: check it after every change

**Rule: after changing anything that runs in an ISR or a thread, check the stack
margins and report them.** A stack overflow here does not crash loudly — the
device simply hangs (screen frozen, USB dead), which is easy to mistake for a
USB problem.

| Stack | Where | Size | Used by | Static worst case | Measured peak |
|---|---|---|---|---|---|
| Main / exceptions (MSP) | 0x20000000–0x20000190 | 400 B (`USE_EXCEPTIONS_STACKSIZE`) | every ISR, nested ones included | 336 B | 256 B |
| Process (`main` thread) | 0x20000190–0x20000410 | 640 B (`USE_PROCESS_STACKSIZE`) | start-up, the shell loop and every shell command that is not `CMD_WAIT_MUTEX` | 336 + 220 = 556 B | 440 B |
| Thread1 (`sweep`) | `waThread1` | 864 B + 268 B context/margin = 1136 B | UI, sweep / `pn_process`, drawing, `CMD_WAIT_MUTEX` commands | 832 + 220 = 1052 B | 760 B |

Shrunk on 2026-11-29 from 512 / 768 / 1024 B (400 B of RAM back) after the static
analysis below showed Thread1 had only ~12 B to spare on its deepest path. Two
changes made room: `lcd_drawstring` stopped being a `lcd_printf` macro, and
`browser_open_file` moved its directory scan into a noinline helper. The serial
shell thread (`waThread2`, `VNA_SHELL_THREAD`) is compiled out.

Per-thread overhead on top of the function frames: ~220 B. That is the 104 B FPU
exception frame, plus either the fake frame `_port_irq_epilogue` pushes when an
ISR reschedules or the 100 B `port_intctx` of the context switch. A ChibiOS working
area reserves 268 B (intctx + extctx + `PORT_INT_REQUIRED_STACK` 64). That 64 is
not slack: it covers the ISR-exit frame, so do not trim it. The process stack is a
plain linker region, so it needs the same ~220 B inside its size.

How to check:

1. **Static, whole call graph:**
   - Build with call graphs into a separate folder:
     `make -j8 BUILDDIR=build_ci USE_COPT=-fcallgraph-info=su`. Same code; the
     binary differs only in the build timestamp.
   - Run `python python/tools/stackan.py build_ci/obj` for the worst chain of
     `main`, `Thread1` and every `Vector*`.
   - It resolves calls through function pointers with a table: shell commands
     split by their `CMD_*` flags, menu callbacks, keypad inputs, trace value
     functions, printf streams per front end, USB callbacks.
   - Add a new dispatch site to that table, or the chain stops there.
   - `--top N` lists the largest frames. `--redir A>B=C`, `--set F=N`,
     `--node`, `--exclude F` are what-ifs.
   - Threads: add ~220 B. Main stack: the deepest priority-3 chain + 104 B FPU frame
     + the deepest priority-2 chain. The tick, USART1 and the touch ADC (priority 2)
     preempt the I2S DMA, USB, SPI and I2C ISRs (priority 3).
2. **Single frames:** `-fstack-usage` is on, so `sort -u build/obj/*.su` lists
   every frame.
3. **On the device:** exercise the change (including shell traffic), then run
   `threads`. It prints each thread's untouched stack (`stk free`, from
   `CH_DBG_FILL_THREADS`) and the main stack's high-water mark (crt0 fills it with
   0x55 at boot). Measured peaks are well below the static worst case: the deep
   paths (SD card file create, screen mirroring) are rare. Size by the static
   figure.

Deepest paths at the current sizes:
- **Thread1:** a command script from the SD browser switching DISK LOG on, with
  FatFs `f_open` + `dir_register` (136 + 136 B) creating the file.
- **Main thread:** `reset dfu` drawing its message while screen mirroring sends it
  over USB.
- **Main stack:** `pn_isr` preempted by the tick or USART1.
- What costs the most: FatFs frames (`f_unlink` 256 B, `f_rename` 272 B),
  `pn_draw_panel` 176 B, `browser_draw_page` 176 B, and `chvprintf` 112 B behind
  every `lcd_printf` / `shell_printf`.

**Every interrupt handler outside ChibiOS needs `OSAL_IRQ_PROLOGUE()` /
`OSAL_IRQ_EPILOGUE()`.** The DMA handlers ([NANOVNA_STM32_F303/dma_v1.c](NANOVNA_STM32_F303/dma_v1.c),
the I2S data at 1 kHz) and the EXTI handlers ([NANOVNA_STM32_F303/exti_v1.c](NANOVNA_STM32_F303/exti_v1.c))
lacked them until 2026-12-13.
- When the tick (priority 2) preempts such a handler and wakes a thread, the
  tick's own epilogue sees a nested return and leaves the switch to the outer
  handler. Without an epilogue the switch is lost.
- The idle thread then spins forever (`b .`, no yield) with the woken thread
  READY. Only another epilogued ISR rescues it: with USB connected the SOF does
  so every ms; without USB nothing does.
- Symptom: CLEAR CONFIG without USB restarted into a black screen, since at
  least v1.2.00-133. `main` was READY in `i2s_align()`'s 30 ms sleep,
  Thread1 not yet created, the PC in `_idle_thread`, and no fault.
- Found with an ST-Link/V2 on SWD, using openocd 0.11 from ChibiStudio
  (`interface/stlink.cfg`, `transport select hla_swd`, `target/stm32f3x.cfg`,
  `reset_config none` to attach without a reset).
- The F072 copies in `NANOVNA_STM32_F072/` have the same gap but are not built.

The main stack was 256 B until phase noise mode overflowed it: `pn_isr`'s chain
(Vector 8 + `i2s_lld_serve_rx_interrupt` 16 + `pn_isr` 96 + `dsp_process_sub` 56
≈ 176 B) + 104 B FPU frame + the tick (~40 B) ≈ 320 B. It ran for minutes and
then hung whenever the tick landed in the deepest part of `pn_isr`. NORMAL mode
peaked around 240 B of the 256 — it was already within 16 B of the same fate.

Before adding anything, assume it has to pay for itself in bytes. In practice:

- Prefer `const` tables in flash over generated code; prefer patch tables over
  duplicated full configuration blocks.
- Reuse existing buffers (`rx_buffer`, `spi_buffer`) rather than adding new ones.
  A new static array is a real cost — justify it. A mode that replaces the sweep
  can overlay `measured[]` (11,228 B, see `pn_work_t` in [pn.c](pn.c), guarded by
  a `_Static_assert`). `spi_buffer` (8 KB) is also the LCD cell buffer and holds
  the FatFs objects at its top, so only borrow it inside one Thread1 call.
- Prefer `uint8_t`/`uint16_t` over `int` for stored state. Bitfields and packed
  enums over one-flag-per-byte.
- Avoid `float`/`double` formatting paths and stdio; the project has its own
  compact `chprintf`/`my_atoi` replacements — use them.
- Guard optional features behind `#define` switches in [nanovna.h](nanovna.h) so
  they can be compiled out, and follow the existing `__FEATURE__` naming.
- Do not pull in new ChibiOS subsystems (`halconf.h`) casually — each one costs
  both flash and RAM.
- `-Og` is deliberate; do not change optimization flags to work around size.

Check the cost of a change with `arm-none-eabi-size build/ch.elf` and the
`--print-memory-usage` output the linker already emits.

## USB packet memory is the tightest resource of all

The STM32F303xC has **512 bytes** of USB PMA, and ChibiOS's allocator is a bump
allocator reset only at bus reset ([hal_usb_lld.c](ChibiOS/os/hal/ports/STM32/LLD/USBv1/hal_usb_lld.c)
`usb_pm_reset`). Consequences:

- Endpoints cannot be allocated lazily on alt-setting changes — `pmnext` only
  moves forward, so repeated `usbInitEndpointI()` calls leak PMA until the
  `"PMA overflow"` assert fires. Allocate every endpoint exactly once per bus
  reset; `usb_event()` guards this with a flag, because `SET_CONFIGURATION` can
  arrive more than once between resets.
- `usbDisableEndpointsI()` is **not** a way to rewind the allocator: it calls
  `usb_pm_reset()` without re-allocating EP0, so the next endpoint allocated
  lands on top of the control buffers.
- The current allocation is exact and has 12 bytes spare. Any new endpoint, or
  any increase to an existing `wMaxPacketSize`, must be paid for by shrinking
  another. See the table in [usbcfg.c](usbcfg.c).

### USB dead after a firmware update: a dropped wakeup leaves FSUSP set

Symptom: after flashing, the device enumerates (Windows lists the composite
device, the COM port and the audio function) but opening the port fails with
"A device attached to the system is not functioning" — `SET_LINE_CODING` on EP0
gets no answer — and writes get no reply. The firmware itself keeps running: the
battery keeps it alive across a replug, and RAM state such as `agc off` survived.
Only a replug (bus reset) brought USB back.

Cause, as far as the evidence goes: ChibiOS's USBv1 driver sets `CNTR_FSUSP` on
SUSP, but on WKUP cleared it only if `FNR_RXDP` read 0 — a noise filter meant for
`STM32_USB_LOW_POWER_ON_SUSPEND`, which is FALSE here. If the wakeup interrupt is
serviced after the host's resume K-state has ended, RXDP samples live traffic,
the wakeup is dropped, FSUSP stays set and the peripheral answers nothing (EP0
included) while the driver sits in `USB_SUSPENDED` — and the shell only reads
when the state is `USB_ACTIVE`.

Fix (`d07db22`): [hal_usb_lld.c](ChibiOS/os/hal/ports/STM32/LLD/USBv1/hal_usb_lld.c)
clears FSUSP on every wakeup when LP mode is off (a genuinely idle bus raises SUSP
again 3 ms later), and `usb_event()` restarts CDC receive on `USB_EVENT_WAKEUP`,
because `sduDisconnectI()` on SUSPEND resets the queues and only
`sduConfigureHookI()` restarts the receive transaction.

Status: unproven. A second "lockup" the same day (with `d07db22` running, in PN
mode, ~15 min after boot) turned out to be a different failure: the screen was
frozen too, i.e. the firmware had hung — the main-stack overflow described under
"Stack space", not USB. The USB symptom itself came back on 2026-11-29 with
`d07db22` and the bigger stacks running, the screen still updating: right after a
BULK capture whose host script stopped the stream by sending `mode normal` and
closing the port while blocks were still flowing; the next open failed. So the
wakeup fix does not cover it. It is **not streaming-specific**: on 2026-11-29 a
script that opened and closed the port around every command ran `mode pn`, waited
150 s, read `pn`, `capture` and `gain` fine, then sent `mode normal` with only a
3 s timeout, did not check that the reply arrived, and closed; the very next open
failed the same way (release v1.2.00-228-g48edfa2, no BULK; screen kept updating).
Then two cleaner observations on 2026-11-29 showed **no close-while-sending is
needed — an idle device with the port closed locks up by itself**:
- A replug at 12:03:12 enumerated fine (EP0 alive). The port stayed closed and
  untouched; the first open at 12:08 failed.
- A controlled test: reboot, then at 12:09:17 one session read every reply up to
  `ch> ` and closed cleanly. The port stayed closed and idle for 6 min in NORMAL
  mode, and the open at 12:15:26 failed.
The Windows power plan has **USB selective suspend enabled**, so the prime suspect
is the bus suspend → resume path (SUSP / WKUP handling, `usb_event` SUSPEND /
WAKEUP). Counterpoint: a 150 s closed-port idle in PN mode reopened fine. Host
scripts must still read every reply up to `ch> ` before closing. Nothing in
`set_stream_mode()` touches USB.

Code analysis (2026-11-29). Verified from the code:
- The only state that silences the whole peripheral, EP0 included, while the CPU
  runs is `CNTR_FSUSP` = 1. It is set on every SUSP and cleared only by WKUP or a
  bus reset.
- EP0 cannot wedge in software: every SETUP resets the EP0 state machine.
- The LP ISR handles RESET → SUSP → WKUP in that order, from one ISTR read. A SUSP
  that is pending alongside a RESET therefore sets FSUSP *after* the reset.
- `_usb_wakeup()` sets USB_ACTIVE unconditionally. After a RESET+WKUP in one pass
  that means ACTIVE with no endpoints configured: a real bug, but it would hang
  rather than go quiet.
- Close-while-sending only affects the CDC data endpoints. A write waits at most
  `USB_WRITE_TIMEOUT` (100 ms, halconf.h) and returns short, so the "blocks
  forever" comment in `stream_send_block()` is out of date.
- The queues are reset on SUSPEND while a packet is still on EP1. When that
  packet's completion arrives, `sduDataTransmitted()` releases a buffer from an
  empty queue, so the counter wraps and stale buffers are resent.

Proposed fix:
- Never set FSUSP (without LP_MODE it saves nothing), and wake on the first SOF
  while USB_SUSPENDED.
- `_usb_wakeup()` restores ACTIVE / SELECTED / READY from the configuration and
  address.
- `sduDataTransmitted()` releases a buffer only if the queue is non-empty.

Diagnostic: a small `.bss` ring of the RESET / SUSP / WKUP passes (ISTR, CNTR,
RXDP/RXDM, state) plus the SETUPs, frozen at the first RESET with configuration
≠ 0, i.e. the replug. Count USB events (reset / suspend /
wakeup / configured) in RAM and
read them back after the replug — the firmware survives it on battery.

## Streaming modes

Four runtime modes, selected from CONFIG → MODE or the shell `mode` command (see
`stream_mode` in [main.c](main.c)). The mode is deliberately **not persisted** —
the device always boots into NORMAL so it can never come up looking hung with the
DSP stopped.

- `STREAM_NORMAL` — codec at 192 kHz, DSP runs. Default.
- `STREAM_BULK` — codec at 192 kHz, DSP stopped, raw I2S blocks over the CDC
  with a sequence/drop header so the host can detect gaps.
  **`stream_process()` must send a burst per Thread1 iteration**, not one block.
  The ISR only ever holds one block, so one-per-iteration caps the stream at the
  UI loop rate; that sits near 500 Hz against a 1 kHz ISR, so every other block
  was dropped and no two blocks were ever contiguous — which silently destroys
  any FFT resolution better than 1 kHz. With `STREAM_BURST` 16: 983 blocks/s,
  63 gaps in ~20000 blocks, contiguous runs up to 5000 blocks (5 s, 0.2 Hz bins).
  Blocks are only contiguous when `seq` advances by one **and** `drops` is
  unchanged; `seq` counts sent blocks, not elapsed ones.
- `STREAM_AUDIO` — codec at 48 kHz, DSP stopped, raw samples out the USB Audio
  Class 1.0 isochronous endpoint. 48 kHz is the ceiling the PMA budget allows;
  192 kHz stereo would need 768 B/frame and cannot fit.
- `STREAM_PN` — codec at 192 kHz, the normal DSP and `sweep()` replaced by the
  phase noise pipeline in [pn.c](pn.c). See "Phase noise mode" below.

### The audio Input Terminal must NOT declare itself a microphone

`wTerminalType` on the UAC Input Terminal is **0x0603 (Line connector)**, not
0x0201 (Microphone). This is load-bearing, not cosmetic.

Windows applies microphone-class processing — AGC, noise suppression, echo
cancellation — to any capture endpoint that declares itself a microphone. With
0x0201 the captured level wandered continuously and the data was useless for
measurement. With 0x0603 Windows sets `PKEY_AudioEndpoint_FormFactor = 2`
(LineLevel), applies none of it, and the level is stable.

Nothing on the device was ever at fault: the AIC3204's own AGC block (page 0
registers 0x56–0x65) is never written and sits disabled at its reset default,
`do_agc()` is unreachable while streaming (both call sites are inside `sweep()`,
which does not run in a streaming mode), and `usb_audio_fill()` does not scale.

Related: the Input Terminal's `iTerminal` string names the endpoint. With
`iTerminal = 0` Windows falls back to calling it "Microphone" even when the form
factor is LineLevel.

**Any descriptor change that must be visible to Windows needs a `bcdDevice`
bump.** Windows caches per hardware ID (VID/PID/REV), including the capture
endpoint's cached name and form factor under `MMDevices\Audio\Capture`. Without a
new REV it serves the stale set and the change looks like it did nothing.
`idProduct` stays 0x5740 — [python/nanovna.py](python/nanovna.py) matches on it.

### IF offset: automatic per mode, and the measured audio response

`set_stream_mode()` swaps the IF automatically: entering AUDIO saves the user's
value and switches to `USB_AUDIO_RATE/8` (6 kHz), leaving restores it. NORMAL and
BULK keep the user's IF (default 8 kHz since 2026-12-08, 24 kHz before). Without
this, an IF picked for 192 kHz can sit at or beyond the 24 kHz audio Nyquist and
the stream carries nothing usable.

**`cmd_offset` must retune the LO.** `si5351_set_frequency_offset()` only rebuilds
the DSP table and invalidates the si5351 cache; the LO keeps the old offset until
something calls `set_frequency()`, which in a streaming mode never happens. The
shell `offset` command lacked that call, which presented as "changing the IF does
nothing" — easily mistaken for a filter problem. `menu_offset_acb` in
[ui.c](ui.c) has always done it; keep the two in step.

Measured audio-chain response, 10 MHz input, gain pinned, stepping CW so the beat
walks the band (two independent methods agreed to 0.05 dB):

| beat | 1k | 4k | 8k | 12k | 16k | 24k | 32k | 48k | 64k | 88k |
|---|---|---|---|---|---|---|---|---|---|---|
| dB | −0.01 | −0.06 | −0.29 | −0.66 | −1.15 | −2.32 | −3.62 | −6.29 | −8.80 | −14.17 |

−3 dB at ≈28 kHz, 14.2 dB p-p over 1–88 kHz, S/N 94 dB falling to 88 dB at the
top. Flat within 0.3 dB below 8 kHz. So low IF costs nothing and high IF costs
level — but S/N barely moves, because the noise is filtered along with the
signal.

The low end was measured separately with 512 ms runs (1.95 Hz bins) and band
power rather than peak bins — single-bin peaks suffer up to 1.4 dB of Hann
scalloping, which shows up as ~0.5 dB of fake scatter below 1 kHz:

| beat | 10 Hz | 15 Hz | 20 Hz | 30 Hz | 100 Hz | 1 kHz | 2 kHz |
|---|---|---|---|---|---|---|---|
| dB | −0.83 | −0.34 | −0.09 | −0.03 | −0.01 | −0.01 | 0.00 |

The high-pass corner is around **4 Hz** (first-order fit), so there is no
low-frequency limit anywhere near the usable IF range — flat within 0.03 dB from
30 Hz up. The noise floor does rise towards DC (−101.8 dBFS at 2 kHz, −94.2 dBFS
at 10 Hz, 1/f), but S/N is still 97 dB at 10 Hz.

[python/pfa_stream.py](python/pfa_stream.py) divides this response out by
piecewise-linear interpolation (`FLATNESS_DB`, `--raw` to disable). Measured
across three runs it flattens a 14.2 dB tilt to 0.9 dB p-p. Run-to-run spread of
the response itself was 1.5 dB, so ±0.5 dB is about the floor without more
averaging — the table is the mean of two runs. Corrected levels can read above
0 dBFS; that is the level referred to a flat chain, not clipping.

The codec rate switch reprograms only the rate-dependent AIC3204 registers via a
patch table, and stops/restarts the I2S so channel (L/R) alignment cannot slip.

## Phase noise mode

`mode pn` or CONFIG → MODE → PHASE NOISE. Displays L(f) = S_φ(f)/2 of the B−A
phase in dBc/Hz against log offset, 0.1 Hz – 1 kHz. Both mixers share the si5351
LO and both ADC channels share the codec clock, so LO and sample-clock noise
cancel in B−A. What remains is DUT + REF (two-oscillator method: subtract 3 dB
for an identical pair) + the instrument's own residual.

Pipeline ([pn.c](pn.c)):

- **ISR** (`pn_isr`, called instead of `dsp_process`): each 192 sample block is
  split into four 48 sample sub-blocks (`dsp_process_sub` in [dsp.c](dsp.c),
  unwindowed table — `generate_DSP_Table` builds it while `stream_mode ==
  STREAM_PN`), giving a 4 kHz B−A phase stream. Unwrapped in fixed point, 2³²
  per cycle: an int32 difference *is* the wrapped increment. The beat, estimated
  over the first 0.5 s, is subtracted so the residual stays small. Four CIC2
  decimate-by-10 stages in modular uint64 arithmetic (exact and wrap-safe;
  signed overflow would be UB) give 4 kHz, 400 Hz, 40 Hz and 4 Hz streams, each
  filling a 512 point float frame relative to its first sample.
- **Thread1** (`pn_process`, instead of `sweep()`): one full frame per pass —
  least-squares detrend, Hann, zero-padded 1024 point FFT in `spi_buffer`, CIC2
  droop divided out, **linear power** averaged into log-spaced bins (averaging
  dB reads ~2.5 dB low). Each stage serves exactly one decade, [fs/40, fs/4].
- Bins are evenly spaced in log f (`sweep_points` over 4 decades), so the
  existing linear-index trace plotting already draws a log axis; only the grid
  (`pn_grid_x`) and the labels are new.

Frame times are 0.128 s, 1.28 s, 12.8 s and 128 s, so the 0.1–1 Hz decade gets
its first frame about 2 minutes after the mode starts.

Rules that are easy to break:

- **No droop correction on stage 0.** It is a boxcar (rectangular sub-block
  decimated by its own length), whose aliases sum to exactly flat for white
  noise — and the floor that dominates 100 Hz – 1 kHz is white. Correcting it
  read the floor 0.9 dB high at 1 kHz. The CIC2 stages' aliased sum tracks |H|²
  within 0.06 dB, so those are corrected.
- No transient frame needs discarding after a restart: the residual starts at
  0, so the CIC's implied zero history matches its input.
- **Start and restart run a start-up sequence before measuring** (`sweep()` and
  `do_agc()` never run in this mode, so nothing else manages gain or LO):
  1. Gain search, only while the AGC is on: one PGA step per channel per 250 ms
     towards −3 dBFS (±0.5 dB deadband, ≤ 4 passes). A manual `gain N` turns the
     AGC off and is kept; `gain auto` re-enables it and restarts PN.
  2. LO centring (always): see "Spurs at multiples of the IF offset" below.
  Changing the gain or the IF by hand mid-run steps the phase: restart after it.
- The IF must be a multiple of 4 kHz (the 8 kHz default is) so each sub-block
  holds whole IF cycles and DC / 2·IF fall in nulls.
- The beat must stay far below the 2 kHz unwrap limit; the header shows it.
- Changing `sweep_points` restarts the averaging and clears a stored floor.

Commands: `pn` (correction state, frames per decade, beat, IF offset, levels in
dBFS, then offset and L(f) per bin as displayed), `pn restart`, `pn floor [off]`,
`pn correct [off]`. Menu: PN RESTART; PN STORE FLOOR, which snapshots the current
curve as a second trace (RAM only, kept while in the mode); PN FLOOR CORRECT. The
IF offset in the `pn` header is averaged since the last start-up pass, not
instantaneous.

**FLOOR CORRECT** subtracts the stored floor in power: L = 10·log10(10^(L_meas/10)
− 10^(L_floor/10)), only where L_meas ≥ L_floor + 3 dB (the error amplification
is 1/(10^(margin/10) − 1) for the floor and one more for the measurement: ±0.5 dB
in either becomes ±0.5 / ±1.0 dB at 3 dB margin, ±1.9 / ±2.4 dB at 1 dB). Closer
bins keep their raw value, are drawn dimmed (`LCD_BW_TEXT_COLOR`) and read "<" at
the marker; the jitter then shows "(max)". The trace, marker, slope and jitter all
use the corrected values; the floor itself is always stored raw. The gains and
ADC levels are stored with the floor, and the panel warns when they differ (gain
changed, or level by > 1 dB) — the floor only applies at its own operating point.
It removes only the instrument's noise, not the reference's, and spurs do not
subtract cleanly. Verified 2026-11-29: corrected bins follow the formula, limited
bins show their raw value exactly, the mismatch warning appears at another gain.

### Spurs at multiples of the IF offset (fixed by LO centring)

δ is the input's offset from the exact IF bin: the LO sits above the input, so
δ = f_LO − f_in − IF. Each 48-sample sub-block is rectangular and nulls the IF's
mirror image (and the images of its harmonics) only at δ = 0. With δ ≠ 0 a little
leaks in and rotates against the carrier, giving spurs at **δ, 2δ, 3δ …** (2δ, the
fundamental's image, is strongest). They cancel in B − A only when both carriers
have the same phase, so they are larger with two different sources.

Measured 2026-11-29: a raw capture gave δ = +19.09 Hz on both inputs and spurs at
19.05 / 38.02 / 57.55 Hz (−109 / −106 / −118 dBc/Hz); moving the LO +1 Hz moved
them to 20.4 / 39.8 / 60.3 Hz. The earlier "2.1 Hz spur" was the same thing with
δ ≈ 2.1 Hz. An external detuned 10 MHz leak was ruled out: it would not move with
the LO.

Cause of large δ: PN mode never retunes the LO during a run, and NORMAL mode's PLL
only tracks while it is running, so swapping the source after entering PN mode
left δ at many Hz. Fix: the start-up sequence measures δ on the ref channel from
the sub-block rotation (`pn_if_offset`, 250 ms) and adds δ·cc_xtal/f_LO to
`current_props.pll` (raising pll lowers every si5351 output by f·Δpll/cc_xtal; the
NORMAL PLL uses the same correction), then re-measures; up to two retunes, about
0.03 Hz residual, spurs pushed below 0.1 Hz. Verified from a deliberately detuned
LO (+5 Hz within PN mode). The retune uses the sweep start frequency.

Not done yet: TCXO drift moves δ again during a long run (about −0.04 Hz average
over 80 s here); a slow continuous correction would keep it there. A retune is
common to both channels, so it largely cancels in B − A.

Validation: a numpy mirror of the exact algorithm reproduced a known white FM +
white PM spectrum within 0.02 dB per decade above 1 Hz (−0.25 dB in the 0.1–1 Hz
decade with 8 frames). On hardware the on-device result matched an independent
host analysis of the raw BULK stream within 0.1 dB from 10 Hz to 1 kHz.

### Measured residual floor

Both inputs from one DG992 output (10 MHz, −3 dBm with the 50 Ω load setting,
teed to both inputs, so ≈ −6.5 dBm per input if they are 50 Ω), 2026-11-28:

| gain | carrier | sample peak | B−A floor (white) | AM-ratio additive estimate |
|---|---|---|---|---|
| 40 | −0.9 / −0.2 dBFS | 91–95% FS | −125.7 dBc/Hz | disagrees (compression) |
| 30 | −5.9 / −5.0 dBFS | 51–57% FS | −124.9 dBc/Hz | matches within 0.5 dB |

- At gain 30 the residual is purely additive white noise (mixer + ADC) from ~5 Hz
  to 8 kHz: the AM noise of |sig|/|ref|, where the source's AM cancels, equals
  the B−A PM floor, as additive noise must.
- One channel alone (DG992 + si5351 LO) reads −92.5 dBc/Hz at 10 Hz against
  −124.4 for B−A: 32 dB of common noise cancels.
- Close in (PN mode, gain 30): −123…−125 from 2.5 to 10 Hz, ≈ −121.5 at
  1–1.8 Hz, ≈ −117 at 0.1–1 Hz (rising; few frames). A reproducible **spur near
  2 Hz at ≈ −106 dBc/Hz** — cause not found.
- Integrated residual: 26 µrad = 0.41 ps at 10 MHz over 10 Hz – 1 kHz (PN mode);
  78 µrad = 1.24 ps over 10 Hz – 10 kHz (BULK analysis).
- With ≈ −6.5 dBm inputs use **gain 30**, not the gain 40 recommended under "ADC
  operating point": that table was measured at −10 dBm, and 3.5 dB more input
  puts gain 40 into compression.

**What the floor is made of** — PGA gain sweep at −6.5 dBm per input (PN mode,
100 Hz–1 kHz): gain 0 → −116.7, 10 → −120.0, 20 → −123.0, 30 → −124.9,
40 → −125.8 dBc/Hz. A fixed noise before the PGA plus a fixed ADC noise fits
within 0.5 dB: **front end −125.2 dBc/Hz** (scales with input level) and **ADC
−132.3 dBc/Hz** with the carrier at about −5.5 dBFS (does not scale — more input
means less gain).

**Mixer test** — DG992 stepped in 3 dB steps, gain lowered to keep the ADC at
≈ −5.5 dBFS (per-input level ≈ DG992 setting − 3.5 dB):

| DG992 | gain | input-referred A/B | 10–100 Hz | 100 Hz–1 kHz |
|---|---|---|---|---|
| −9 dBm | 42 | −26.9 / −25.9 | −119.5 | −120.0 |
| −6 dBm | 36 | −23.8 / −22.9 | −122.6 | −122.6 |
| −3 dBm | 30 | −20.9 / −20.0 | −124.5 | −124.9 |
| 0 dBm | 24 | −17.9 / −17.0 | −126.4 | −127.0 |
| +3 dBm | 18 | −15.0 / −14.1 | −128.7 | −128.0 |
| +6 dBm | 12 | −11.9 / −11.2 | −129.3 | −128.1 |

- The mixers are linear to at least +2.5 dBm per input: the input-referred level
  rises 2.9–3.1 dB per 3 dB step (≤ 0.2 dB compression).
- The floor improves dB-for-dB up to ≈ −0.5 dBm per input and then stops at
  ≈ −128.5 dBc/Hz: the last 3 dB bought nothing, against the 1.4 dB the two-term
  model predicts. A level-independent component — ADC floor plus, probably,
  imperfect cancellation of the common source/LO noise — sets the limit.
- **Best operating point: ≈ −0.5 dBm per input with gain 18** (−128.5 dBc/Hz,
  3.5 dB better than −6.5 dBm / gain 30). In general keep the ADC near −6 dBFS:
  gain ≈ 30 − 2 × (input dBm + 6.5).
- Correction to "stops at −128.5": that stall was mostly the ADC floor at −6 dBFS.
  Running the ADC hotter keeps improving it — −132.0 dBc/Hz at about −2 dBFS
  (2026-11-28). The PN start-up gain search therefore targets −3 dBFS.

Single source on both inputs, 2026-11-29 (a different source, so not directly
comparable with the table): −129.0 dBc/Hz flat 10 Hz–1 kHz at gains 11/6 (A −5.7,
B −7.5 dBFS; the model predicted −129.6), and −131.6 dBc/Hz with the start-up AGC
(gains 18/16, −3.2 / −2.5 dBFS).

**tinyPFA vs tinyPNA on the same DUT (2026-11-29):** the tinyPFA read 1.3–2.8 dB
higher at 10–200 Hz and up to 7.3 dB higher at 1 kHz. Subtracting the tinyPNA
reading as power leaves a flat −127.0…−127.8 dBc/Hz from 50 Hz to 1 kHz — the
tinyPFA's own floor at those levels (its B input was 6 dB below A, and the weaker
channel dominates the floor) — and below 50 Hz a rise that fits the tinyPFA's own
reference (it measures DUT + REF; the tinyPNA cross-correlates its references
away). No scaling error in either instrument. Rule: a tinyPFA reading is the DUT
only where the DUT is ≥ 10 dB above the floor; at the floor it reads +3 dB.
Watch the tinyPNA's references too: with 5 MHz references (scaled ×2, +6 dB per
arm) its close-in floor is reference-limited.

## DFU (F303): jump directly, never via reset

`enter_dfu()` on F303 jumps straight into the system bootloader ROM. The
magic-word-in-RAM plus `NVIC_SystemReset()` route that works on F072 does **not**
work here — proved with a boot breadcrumb: after a `dfu` the recorded value is
`0x00000000`, which `__early_init` only writes when it *does* take the branch. So
the magic survives, the branch is taken, the jump runs, and the device then
resets back into the application. Do not spend time on that path again.

The direct jump needs all of the following, in this order:

1. **`usbDisconnectBus()` and `chThdSleepMilliseconds(50)` while the kernel is
   still running.** Releasing the D+ pull-up (`SYSCFG_PMC_USB_PU` — this part has
   no `BCDR`) is what makes the host see a real detach and re-enumerate the ROM.
   Sleeping *after* `__disable_irq()` deadlocks: no SysTick, no scheduler, so the
   jump never executes and the board just vanishes off USB.
2. `__disable_irq()`, then stop SysTick and clear/disable every NVIC line.
3. **Reset the APB peripherals** (`APB1RSTR`/`APB2RSTR` pulsed, then clear
   `APB1ENR`/`APB2ENR`). The ROM's USB init assumes it starts from reset; leaving
   `USBEN` set with the peripheral configured stops it attaching. Leave AHB alone
   so PA11/PA12 keep their USB alternate function.
4. Clock tree back to HSI with the PLL off — the ROM reconfigures the PLL for USB
   itself and should not inherit 72 MHz.
5. Enable the SYSCFG clock again (step 3 cleared it), set `MEM_MODE` to map system
   memory at 0, set `SCB->VTOR`, `__enable_irq()`, load MSP from the ROM vector
   table and jump.

Interrupts must be **enabled** at the jump: the ROM services USB from them.

`dfu status` prints the boot breadcrumb and the ROM vector table. Known-good
values on this part: system memory `0x1FFFD800`, MSP `0x20001258`, entry
`0x1FFFF1BD`. If MSP/entry ever read `0xFFFFFFFF`, system memory is not readable
and no jump can work.

Flashing end to end, no manual button pressing:

```
dfu                                     # over the VCP
dfu-util -a 0 -s 0x08000000:leave -D build/ch.bin
```

This works from `f30c474` on. Older builds' `dfu` / `reset dfu` take the
magic-word route and just reboot on F303 — use the button once to get past them.
After the `:leave` the shell answers within ~2 s. The `bcdDevice` bump moved the
VCP from COM18 to COM20; find it by VID 0483 / PID 5740 and USB serial "400"
rather than assuming (another unit on this PC shares the VID/PID). If
the port enumerates but will not open, see "USB dead after a firmware update".

## Synthesizer: Si5351A or a clone, detected at boot

`si5351_detect()` in [si5351.c](si5351.c) reads reserved registers 5, 6, 184 and
185 once in `si5351_init()`, before Thread1 exists (the I2C helpers have no lock).
The method comes from the tinyGPSDO firmware:

| Part | reg 5 | reg 6 | reg 184/185 (shown, not used) | Plan |
|---|---|---|---|---|
| Si5351A | `FF` | `00` | `60 60` | `band_strategy_H4_SI5351` |
| SMC5351A (= SJWCH5351A-GT, "SWC5351") | `00` | `FF` | `17 17` | `band_strategy_H4_SMC5351` |
| anything else | | | | the manual MODE setting (`config._band_mode`) |

- The SMC5351A pattern was confirmed on the tinyGDO 12E5070913C2 (2026-12-08);
  the tinyGPSDO project measured three boards.
- **The tinyPFA on the bench reads `00 00` / `00 00`**, with the reads verified:
  register 183 read back the `0x40` the driver writes. That is a third,
  unidentified part, so it stays "unknown" and keeps the Si5351 plan.
- `info` ends with `Synthesizer: <name> (r5 r6 r184 r185)`. The VERSION screen
  shows the same next to the TCXO, and the CONFIG → EXPERT SETTINGS → MORE → MODE
  button shows the part. A `?` (`Si5351?`, `MS5351?`) means not identified; only
  then does the button toggle.
- **The SMC5351 table** keeps the VCO within 150–950 MHz (it locks to about
  990 MHz), and fractional dividers at 8 or more, otherwise exactly 4, 6 or 8.
  - Bands: PLLA 832 MHz to 103.9 MHz, then VCO = 8 f / 6 f / 4 f to 237 MHz,
    then the LO's odd harmonics.
  - The edges are absolute, so THRESHOLD does not apply to it.
  - Checked 2026-12-08 on the SMC5351 tinyGDO with the tinyGTC: VCO 948 MHz
    with DIVBY4 (237 MHz), 900 MHz with /6, and 896 MHz with /8 all locked and
    exact.
  - The /8 and /6 corners at ~949 MHz would need raw register writes, so they
    are not tested.
  - The "MS5351" table is for a different clone (MS5351M, NanoVNA v3.6). It runs
    the VCO to 1200 MHz, which the SMC5351 cannot do.
- **Fixed 2026-12-08: nothing above 101 MHz worked.**
  - In `SI5351_FIXED_MULT` bands only INTERNAL SIDE (off by default) retuned
    PLLB, yet CLK2, the codec's 8 MHz MCLK, was computed as if PLLB were at
    `freq × fdiv`. At 110 MHz the codec got ~7.56 MHz, the ADC ran at ~181 kHz,
    and the IF missed the DSP.
  - Measured with ZG010 on both inputs through 20 dB: 10/50/100 MHz −7 dBm, but
    110/150/200 MHz −46/−62/−36 dBm with 26–178 Hz PLL errors.
  - Now, without the side channel, a band change puts PLLB at
    `PLL_N_2 × xtal` (832 MHz) and CLK2 is derived from it, as in the fixed-PLL
    bands.
  - After the fix: 110, 150, 200 and 237 MHz all read −8 dBm (−9 at 237), with
    B−A steady near zero.
- `sweep cw <Hz>` is misparsed: `my_atoui("cw")` reads the `c` as a hex digit,
  so it sets start 800 Hz / stop <Hz>. Use `sweep <Hz> <Hz>` (and do not trust
  `sweep center`).

## ADC operating point, and the AGC trap

**`do_agc()` overwrites the MICPGA gain at the end of every sweep.** Any `gain N`
issued in NORMAL mode is undone within milliseconds, silently. Set the gain
*after* entering a streaming mode, where `sweep()` and therefore `do_agc()` never
run. Symptom if you get this wrong: every gain setting measures identically,
because you are always measuring AGC's choice.

`ENABLE_GAIN_COMMAND` and `ENABLE_I2C_COMMAND` are now enabled. `i2c page reg`
reads a codec register back (`i2c page reg data` still writes) — use it to
confirm a setting landed before trusting a measurement. The shell answers
`gain?` for a command that is compiled out; that is not an argument error.

Measured C/N density vs MICPGA gain, IF at band centre (48 kHz), 192 kHz stream,
fixed −10 dBm mixer level, ENBW-corrected:

| gain | 0 | 24 | 36 | 40 | 48 | 54 | 56 | 58 |
|---|---|---|---|---|---|---|---|---|
| C/N dBc/Hz | 109.5 | ~117 | 115.6 | 115.7 | 115.8 | 115.8 | 116.9 | 117.5 ⚠clip |
| headroom | 26 dB | 15 | 11.3 | 9.5 | 4.2 | 1.3 | 0.7 | — |

**C/N is flat within 0.2 dB from gain 36 upwards.** The carrier and the noise
floor rise together, so above the knee (~gain 30–36) the PGA buys nothing — the
mixer's own output noise dominates the ADC. The apparent improvement at 56/58 is
a clipping artifact; do not trust a "best C/N" row that is flagged CLIP.

**Use `gain 40` (20 dB)**: within 0.2 dB of the best achievable C/N with 9.5 dB
of headroom. Implied single-channel floor ≈ −113 dBc/Hz. AGC's own choice sits
near −99 dBc/Hz because it rails (see the cross-wiring note below).

These figures are at −10 dBm per input. At ≈ −6.5 dBm gain 40 compresses; use
gain 30 (see "Measured residual floor"). That later measurement puts the B−A
floor at −124.9 dBc/Hz, about 9 dB better than this table implies at −10 dBm
(B−A ≈ −115.7, the sum of two −118.7 channels) although the input is only
3.5 dB higher. Unexplained so far; trust the B−A measurement for the floor.

**The even/odd sample to physical channel mapping is NOT stable.** The two
channels swapped roles between runs (ref 120.4/sig 115.6, later ref 115.8/sig
120.3). In PCM/DSP mode the I2S DMA can start on either half of a frame, so an
I2S restart or a power cycle can swap L/R. Do not assume even = ref; check it.

### L/R swapped across an I2S restart: a stale half word in SPI2->DR

**Root cause.** `initI2S()` arms the DMA *before* configuring SPI2, then sets
`SPI_CR2_RXDMAEN`. If a received half word is still sitting in `SPI2->DR` with
`RXNE` set — `stopI2S()` disables I2S but cannot drain DR — it is transferred the
instant `RXDMAEN` is set, lands in `rx_buffer[0]`, and shifts every sample after
it by one. L and R swap. Whether a stale word is present depends on where in the
frame the I2S happened to be disabled, so it presents as a coin flip.

**Fix:** `rccResetSPI2()` in `initI2S()` immediately after `rccEnableSPI2()`,
before `RXDMAEN`. Verified: `i2s realigns 0` at boot and across repeated
AUDIO↔NORMAL round trips, and the mapping measured stable through the USB data
path over three restarts.

Do **not** rely on the I2S resynchronising by itself — this is a DMA/peripheral
state problem, not a frame-sync problem.

Historic (before the fix): three restarts gave even←left, even←left, even←right.

Seen since: `i2s realigns 1` on the boot right after a DFU `:leave` (2026-11-28,
and twice on 2026-11-29); other DFU boots read 0. `i2s_align()` corrected it every
time, but per the above a non-zero count means a stale half word got through —
the `rccResetSPI2()` fix does not fully cover the boot that follows a DFU jump.

The `dsp.c` / `plot.c` / `do_agc()` wiring is *correct* (even = ref = `amp_a`,
corrected and driven by `l_gain` = reg 0x3B). But when the alignment lands the
other way, `do_agc()` drives each channel's gain from the *other* channel's
error — positive feedback — and the loop runs to 0/90 with one channel clipped
instead of settling. That is why the AGC misbehaved only sometimes, and it also
silently swaps ref and sig for measurement purposes.

`i2s_align()` in [main.c](main.c) pins it: drive the two MICPGAs 47 dB apart
(their own noise differs by ~36 dB, so no input signal is needed), see which
sample index follows, and restart the I2S until the alignment matches what
`dsp.c` assumes. Call it after **every** `initI2S()` — boot and the codec rate
switch in `set_stream_mode()`. Verified stable across restarts afterwards.

Do not "fix" this by swapping constants in `dsp.c` or `plot.c`; the wiring is
right and a fixed swap would be wrong half the time.

### AGC target and manual override

`ADC_TARGET_LEVEL` is **6** (was 12, which settled the loop at gain ~52 with
only ~3 dB of headroom). The loop drives `level_a` to this value and `level_a`
tracks gain 1:1, so 6 dB lower target = 12 fewer gain steps. With the alignment
pinned the AGC now settles at **gain 40/38**, measured C/N 115.5 (ref) and 119.6
(sig) dBc/Hz with 8–9 dB of headroom — within 0.4 dB of the best achievable.

`gain N` now also clears `agc_enabled`, so a deliberate operating point sticks in
NORMAL mode; `gain auto` hands control back. `gain` with no argument reports the
current gains and the AGC state.

`cmd_gain` had two bugs, now fixed: `argc == 0 && argc > 2` (never true, so a bare
`gain` read `argv[0]` out of bounds) and `argc == 3` where it meant `2`, so the
second per-channel argument was ignored.

`ENABLE_STAT_COMMAND` does **not** compile — `cmd_stat` uses `DSP_WAIT`, whose
expansion references `break_on_operation`, a parameter of `sweep()`.

### ADC rate, decimation filter and IF: measured (2026-12-08)

The experiment command `adc {rate} {aosr} {prb} [0 hann|1 flat]` (`__ADC_EXPERIMENT__`
in nanovna.h, about 900 B of flash) reprograms the codec at runtime. NADC = NDAC = 2,
MADC = 49.152 MHz / (rate·AOSR), and the I2S is restarted and realigned. The NORMAL
mode DSP table, frequency readout and tau follow `ADC_RATE`. PN mode still assumes
192 kHz, so use it in NORMAL mode only.

Harness: [python/tools/pfa_adc.py](python/tools/pfa_adc.py) runs a JSON plan of
configurations over the VCP. Reserve the unit in tinyMCP first.
[python/tools/pfa_adc_analyze.py](python/tools/pfa_adc_analyze.py) prints, per
run, the white floor, close-in L(f) bands and σ(tau) for each decimation.

Method: one tinyGDO output split to both inputs, ≈ −3 dBFS. The AGC settles, then the
gains are pinned. The unwrapped log is captured at tau 0.01 s with decimation 1, and
longer taus are emulated by averaging groups of readings. The white floor implied
by the 10 ms readings (ENBW 1.5/(2τ) for back-to-back Hann blocks) matched PN mode
to 0.1 dB. Baseline repeats spread ±0.2 dB.

- **ADC noise follows the modulator clock (rate × AOSR), not the sample rate or
  the filter.** White B−A floor at PGA gain 0, where the ADC dominates, IF 10 kHz:
  6.144 MHz −119.0 ± 0.3 dBc/Hz (48k/A128, 96k/B64, 96k/A64, 192k/C32), 12.288 MHz
  −121.5 ± 0.25 (96k/A128, 192k/B64, 384k/C32), 24.6 MHz −117.6 (384k/B64; channel A
  dead under the AGC) and −115.6 (192k/A128 at IF 24k).
- **Keep 192 kHz / AOSR 64 / PRB_R7.** It runs ADC_MOD_CLK at 12.288 MHz, above TI's
  6.758 MHz limit (SLAA557 table 2-25), yet it is the quietest setting. TI's in-spec
  192 kHz setting (AOSR 32, filter C) is 2.5 dB worse in ADC noise and 0.5 dB worse
  at the operating point. Filter A at AOSR 64 measures the same as B. 384k/C32 ties
  with the default but has ADC_FS out of spec. 48 kHz is 0.9 dB worse: AOSR 128 is
  the maximum, so it is stuck at 6.144 MHz.
- At the operating point the ADC is only ~15–20 % of the noise. The rest is
  input-referred: front end at IF 24k ≈ −128.6 dBc/Hz, ADC ≈ −136 dBc/Hz.
- **The IF is the real lever.** The codec's own input noise sits after the
  mixer-output roll-off (−3 dB ≈ 28 kHz), so a lower IF gives a better white floor.
  Close-in noise also grows with the IF, whatever the harmonic aliasing (28 kHz,
  which has none, is as bad as 24 kHz). 192k/B64, AGC, 120 s captures:

  | IF | white | 0.05–0.2 Hz | 0.2–1 Hz | σ(1 s) dec 1 | σ(3 s) dec 1 |
  |---|---|---|---|---|---|
  | 4k | −129.5 | −116 | −120 | 1.1–1.3 µrad | 1.0 |
  | **8k** | **−129.3** | **−119** | **−125** | **0.66–0.68** | **0.57–0.60** |
  | 12k | −129.0 | −116 | −123 | 0.73–0.92 | 0.67–0.87 |
  | 16k | −128.5 | −115 | −122 | 0.96 | 1.17 |
  | 20k | −128.1 | −113…−116 | −120…−121 | 1.1 | 0.8–1.2 |
  | 24k | −127.8 | −110…−114 | −118.6 | 1.3–1.5 | 1.2–1.5 |
  | 28k | −127.2 | −111 | −118 | 1.45 | 1.45 |
  | 48k | −124.9 | −100 | −107 | 6 | — |

  At 4 kHz the codec's 1/f noise starts to show at 0.2–1 Hz. At 48 kHz (fs/4) the 3rd
  harmonic also aliases onto the IF. **8 kHz is the best IF, and the default since
  2026-12-08** (`FREQUENCY_IF_K` 8, was 24): against 24 kHz the white floor is
  1.5 dB lower and σ at 1–3 s is halved (1 µrad = 16 fs at 10 MHz). The IF is part
  of the saved config, so a unit with a saved 24 kHz keeps it until 8 kHz is picked
  in the IF menu. Leaving WIDE mode now restores `FREQUENCY_OFFSET`, not rate/8.
- **Decimation** (only the first tau/D of each tau is averaged into a phase reading)
  trades the white-PM floor (∝ √D) against a low bias of the first ADEV points. The
  ADEV variance at m·τ0 is a factor 1 − 1/(2mD) of the true value for white FM; the
  simulation matched to 0.001. Flicker FM is biased about half as much. ADEV(τ0)
  error for white / flicker FM: D=2 −13.5 / −6 %, D=3 −8.5 / −2.8 %, D=5 −5 / −1.3 %.
  Measured σ(0.1 s) relative to D=5: D=1 0.45, D=2 0.63, D=3 0.78, exactly √(D/5).
  **Default 2 since 2026-12-08** (was 5, and FFT OFF set 10, now also 2). Saved
  properties (slot 0) keep their own value.
- Combined effect at the new defaults (IF 8k, dec 2), one source on both inputs:
  σ(0.1 s) 1.9 µrad and σ(1 s) 0.9 µrad, against 3.7 and 2.0 µrad at IF 24k / dec 5.
  ADEV 5.3e-13 at 0.1 s, 6.0e-14 at 1 s, 5.8e-15 at 10 s. PN mode at 8 kHz: −130.0 at
  10 Hz, −128.7 at 100 Hz, −129.5 dBc/Hz at 1 kHz.
- A flat window instead of Hann gives 17 % lower σ at the same density. But once B
  is a few Hz off A, the 2·IF image leaks in at several times the noise. Keep Hann.
- **The B−A phase sum is accumulated relative to the first vector of each tau**
  (`delta_ref` in [dsp.c](dsp.c), fixed 2026-12-08). The float `summed_delta_angle`
  used to sum the raw values, which reach ±1 half-cycle, so at tau 10 s it grew to
  ~1000 and its rounding became noise.
  - Measured with both sums side by side on the same data, B−A set to several values
    with a test offset. Old-sum error reading to reading (real noise in brackets):
    - tau 0.1 s: 0.15 µrad (2.1).
    - tau 1 s: 0.35–0.73 (0.9–1.1).
    - tau 10 s: 1.1–2.7 (1.2–1.4). σ was up to 2.4× too high, plus a bias of up to
      64 µrad (1 ps at 10 MHz) that depends on the phase value.
  - Near −1 the old sum also hid real variation, like a dead zone, once its float
    step exceeded the per-vector noise. At a B−A phase near 0 it was exact.
  - The relative sum's own rounding is below 0.05 µrad.
  - A simulation with a fixed B−A phase underestimated the effect 10×. The real
    phase drifts by more than one float step between readings, so the rounding
    error wanders.

## Display and UI rules

- **`lcd_drawstring` draws a string as is** (it was a `#define` for `lcd_printf`
  until 2026-11-29). It handles the colour escapes, `'\n'` and the current font,
  but not `%`. Use it for fixed or preformatted text: it saves `lcd_printf`'s
  ~160 B of stack on every drawing chain. Menu labels go through `plot_printf`
  once and are then drawn as is, so a literal percent sign in a label is `%%`, not
  `%%%%`.
- **Fonts are proportional.** Trailing spaces do not erase a longer previous
  string, so a field whose length changes leaves stale characters. Clear the
  rest of the field explicitly (see `text()` in [pn.c](pn.c)).
- **Respect the area while a menu is open.** `ui_mode_menu()` narrows it with
  `set_area_size(AREA_WIDTH_NORMAL - MENU_BUTTON_WIDTH, …)`. Cells clip to
  `area_width` by themselves; panel text must use
  `lcd_set_right_border(area_width + OFFSETX)` like `draw_measurements()`, and
  `lcd_fill()` must be clamped by hand — the border only clips glyph blits.
  `ui_mode_normal()` restores the area and `request_to_draw_cells_behind_menu()`
  repaints behind the menu. The keypad and file browser set the area to 0×0, and
  `draw_all()` then returns early.
- **Never request `REDRAW_CLRSCR` from anything a menu callback can reach.**
  `menu_invoke()` redraws the menu straight after the callback; `draw_all()` runs
  later, and the clear wipes the menu while ui.c still thinks it is open. The
  area stays narrowed behind an invisible menu, and taps on the blank strip hit
  invisible buttons. Clear only the visible panel (`clear_measurement_area()` in
  [plot.c](plot.c)) and request `REDRAW_AREA`.
- **The big-digit panel caches glyphs** (`font_cache` / `clear_cache()` in
  plot.c). Anything that overwrites that area must clear the cache, or the normal
  panel later skips digits it believes are already on screen.

## Testing on the device remotely

Everything can be driven over the VCP without touching the instrument:

- Flash with `dfu` + `dfu-util` (see the DFU section).
- `capture` sends the screen as 480×320 big-endian RGB565, 307,200 bytes after
  the command echo.
- `touch x y` followed by `release x y` is a tap. A tap on the plot opens the
  menu; its buttons are at x > `LCD_WIDTH - MENU_BUTTON_WIDTH` (389). Button
  heights depend on the item count, so find positions from a screenshot.
- `pn`, `gain`, `dfu status` and `i2c page reg` read back state without changing
  it. So do bare `mode`, `tau`, `decimation` and `log` (since 2026-12-03): usage
  line, then `current: <value>` in the words that set it again:
  - `normal|bulk|audio|pn`;
  - seconds with 3 decimals (tau is whole 2 ms blocks at the default bandwidth, so
    `tau 0.005` reads back `0.006`);
  - the factor;
  - `<phase|unwrapped|frequency> <usb|off>`.
  tinyMCP's tools parse these; keep the format.
- **Find the port by USB serial "400"**, not by VID/PID alone: another unit (COM14)
  shares 0483:5740.
- Other Claude sessions use the tinyPFA through the tinyMCP server: `phase_noise`,
  `stability` and state queries. Before flashing or a long test, ask the tinyMCP
  session to reserve the unit for you. Tell it "done" afterwards, and send it any
  change to the console format.
- Every helper must read each reply up to the `ch> ` prompt before sending the
  next command or closing the port. `capture`, `touch` and `release` included.
- A remote tap must last ~0.5 s between `touch` and `release`, or the UI loop
  misses it in NORMAL mode. In NORMAL mode a tap on the plot selects the nearest
  trace; in PN mode it opens the menu.

## Releases

1. Commit, then do a clean build: the version is `git describe --tags`, passed
   in as `-DVERSION`, which make does not track. Check with the `version`
   command.
2. Add the release to [changelog.txt](changelog.txt), newest first, with a
   heading line that starts with the version up to the commit count
   (`v1.2.00-231`, the `-g<hash>` optional). It is written for users
   downloading firmware, not developers.
3. Run `dorelease.bat` (git-ignored, CRLF). It refuses a release without a
   changelog entry, copies `.bin`/`.hex`, makes the `.dfu`, moves older files
   to `Z:\tinyPFA\DFU\old`, and puts `changelog.txt` next to the firmware.
   That folder is served as http://dfu.tinydevices.org/tinyPFA/DFU/.

## Conventions

- Follow the existing brace/indent style (2 spaces, K&R). `.clang-format` exists
  but the tree is not uniformly formatted — match the surrounding file.
- Shell commands: `VNA_SHELL_FUNCTION(cmd_x)` plus an entry in the command table
  in [main.c](main.c). Keep help strings short; they cost flash.
- Menus: `menuitem_t` tables in [ui.c](ui.c), `MT_ADV_CALLBACK` when the label is
  dynamic.
