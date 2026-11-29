# S-LX STM32F103C8T6 flight target

Autonomous onboard guidance only (IMU + baro + preprogrammed path). No radio,
GNSS, pyro or ground-control interface. Rule 13 posture: `rocket/AVIONICS.md`
§2.1; parachute deployment is left to the F32 motor's ejection charge.

## Builds

| Command | Image | Console |
| --- | --- | --- |
| `make ROCKET=s-lx` | `s-lx-bluepill-f103-<version>.elf/.ihx` | hard-disabled |
| `make -f Makefile.bench ROCKET=s-lx` | `s-lx-bluepill-f103-bench-<version>.elf/.ihx` | USB command shell |

Both builds share this directory and therefore the same `.o` files. Run
`make clean` when switching between them. **Never fly the bench image.**

## Integrated AltOS subsystems

1. **CRC-CCITT on the flight CSV** (`ao_crc_ccitt.c`). Each CSV row is fed
   through `ao_crc16_ccitt()`; on log close a `CRC16,<hex>\r\n` footer is
   appended. The footer keeps `SLX_CSV_HEADER` (and the SDK
   `TELEMETRY_HEADER`) unchanged — host parsers need no schema update.

2. **Debounced arm switch** (`ao_button.c` + `stm32f1/ao_fast_timer.c`). PA0
   is active low with the internal pull-up; the AltOS button driver samples it
   from a 10 kHz TIM4 interrupt and requires a stable 50 ms interval before
   `ao_button_get(AO_BUTTON_ARM)` changes. TIM4 is otherwise unused on this
   target.

4. **AltOS binary log** (`ao_log_fat.c`). Runs in parallel with the CSV on the
   same microSD card using the 32-byte `AO_LOG_FORMAT_TELEMEGA` record layout.
   `ao_log_fat.c` opens its file on a GPS-time record, so a synthetic dated
   record (2027-01-01) is written at startup — no GNSS receiver is needed.
   All flights append to `20270101LOG` because the target has no RTC; reset
   or replace the card between flights if separate files are required.
   `ao_log.c` and `ao_flight.c` are deliberately not linked.

5. **Non-volatile backup storage** (`ao_storage.c` + `ao_m25.c`). Gated by
   `AO_SLX_USE_STORAGE`, which defaults to 0: no external storage part is
   fitted to the flight article. To enable, run
   `make AO_SLX_USE_STORAGE=1`. The mapped part is an M25-family SPI NOR flash
   on PA3 (SPI1 shared with the SD card); change `AO_M25_SPI_*` in `ao_pins.h`
   to match the fitted device. **Adding this part is a hardware change — recheck
   UKROC mass, CG and stability before flying it.** The on-chip flash is not
   used for logs because the linker script does not reserve a page.
   Note that upstream `ao_storage.c` also registers a command-shell interface;
   in practice this option belongs to the bench build (which links `ao_cmd.c`),
   not to the console-less flight image.

7. **Bench-only USB console** (`Makefile.bench`). Sets
   `AO_SLX_BENCH_CONSOLE=1`, which enables `HAS_USB` in `ao_pins.h` and links
   `ao_usb_stm.c`, `ao_stdio.c` and `ao_cmd.c`. The flight Makefile leaves the
   flag at 0, so the no-op stdio/command stubs in `ao_slx.c` are used instead
   and no USB symbol is present in the flight image. Blue Pill D+ (PA12) has
   a fixed hardware pull-up, hence `HAS_USB_PULLUP 0`.

## Verification

### ARM cross build

An ARM ELF for both images is produced with GCC 15.3.1 from nixpkgs, obtained
via `nix-shell -p gcc-arm-embedded-15`. The nixpkgs `picolibc` is built in ARM
state and is incompatible with the Thumb-only Cortex-M3 objects, so the build
check uses the toolchain-bundled newlib-nano (Thumb) plus a local copy of
`picolibc.ld` for the `altos.ld` memory map and local syscall shims. These are
build-environment-only workarounds outside the firmware tree; production
builds use picolibc as upstream does.

Results (`arm-none-eabi-size`):

| Image | text | data | bss | Flash limit | RAM limit |
| --- | --- | --- | --- | --- | --- |
| Flight | 35,342 B | 100 B | 10,892 B | 58 KB | 20 KB |
| Bench | 39,206 B | 108 B | 12,020 B | 58 KB | 20 KB |

Both ELFs are little-endian ELF32 ARM with a valid Cortex-M3 entry point.

### Host tests

The unchanged guidance core / SDK host tests remain authoritative for the
navigation math:

```sh
make -C ../../sdk test CARGO=/nix/store/c2ii5nkzv440xj9igxsd49i8f5y2vr6f-cargo-1.99.1/bin/cargo
make -C ../../rockets/s-lx ci
```
