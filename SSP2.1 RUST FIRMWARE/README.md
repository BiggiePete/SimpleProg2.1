# SSP2.1 Rust Firmware (`ssp21_rfw`)

CMSIS-DAP v2 + UART-bridge firmware for the **Super Simple Prog SSP2.1**
programmer board (STM32F103C8T6, 8 MHz crystal). The top 20 KB of flash
holds a USB drag-and-drop updater; the app is linked at the base of flash.

Flash both images once through the J2 Tag-Connect header. After that, the
app enumerates as a driverless CMSIS-DAP probe that **probe-rs** (and
OpenOCD, pyOCD, …) can use to program other boards, plus a CDC-ACM COM port
for UART forwarding, and `!programmer update` switches to a removable USB
drive for app updates.

## Features

| Feature | Status |
| --- | --- |
| SWD programming (CMSIS-DAP v2, bulk, 64-byte packets) | ✔ |
| `/RST` control (open-drain, safe against targets holding reset low) | ✔ |
| CDC-ACM serial port ↔ USART2, host baud/parity/stop/data honored | ✔ |
| Driverless on Windows 10+ (MS OS 2.0 / WinUSB), Linux, macOS | ✔ |
| Unique USB serial number from the STM32 factory UID | ✔ |
| USB drag-and-drop updater (MSC, removable drive) | ✔ |
| SWO capture (PA10 wired) | ✘ not implemented |

The protocol core is the vendored
[`rust-dap`](rust-dap/) crate; this crate adds the SSP2.1 board layer
(pin mapping, clocks, USB glue, UART bridge).

## Pin usage

MCU pins used by this firmware (all other pins are left untouched):

| Pin | Net | Function |
| --- | --- | --- |
| PB13 | `/SWCLK` | SWD clock out (PA5 shares this net, held hi-Z) |
| PB14 | `/SWDIO` | SWD data out |
| PB12 | `/SWDIO` | SWD data in (sense, through 100 Ω R8) |
| PB0 | `/RST` | Target reset, open-drain with weak pull-up |
| PA2 | UART TX | USART2 TX → target RX |
| PA3 | UART RX | USART2 RX ← target TX |
| PA9 | LED | Tri-state: hi-Z = off, low = green (COM), high = red (CON). Green is dimmed with a TIM1_CH2 open-drain PWM (`!!led`) |
| PA11/PA12 | USB D−/D+ | USB full-speed device |
| PA15 | `RENUM` | USB D+ pull-up switch (high = attached) |
| PA0 | VCC divider | Target-voltage sense (reserved, unused) |
| PA10 | `/SWO` | Reserved for future SWO capture |

### Target connector J2 (Tag-Connect TC2050, 2×5)

| Pin | Signal | Pin | Signal |
| --- | --- | --- | --- |
| 1 | NC | 2 | `/RST` |
| 3 | `/SWCLK` | 4 | `/SWDIO` |
| 5 | GND | 6 | GND |
| 7 | NC | 8 | NC |
| 9 | NC | 10 | VCC (target reference) |

The target must share ground with the probe and be powered (the probe
measures/senses VCC; it does not power the target).

## Building

Toolchain: any Rust with `thumbv7m-none-eabi` installed
(`rustup target add thumbv7m-none-eabi`).

```console
# app only
cargo build --release

# app + USB updater image
cargo build --release --workspace

# the .bin the updater expects (also checked in at the repo root)
rust-objcopy -O binary \
    target/thumbv7m-none-eabi/release/ssp21_rfw \
    target/thumbv7m-none-eabi/release/ssp21_rfw.bin
```

The app lands at
`target/thumbv7m-none-eabi/release/ssp21_rfw` (~32 KB flash, ~300 B RAM;
linked at `0x0800_0000` with a 42 KB limit). The updater image
(`ssp21_bl`, ~17 KB) is linked at `0x0800_B000` and occupies the top 20 KB
of the C8's 64 KB flash. The 2 KB between the app's 42 KB limit and the
updater base is unused: it is the FAT metadata that the updater keeps in
RAM rather than flash.

## Flashing

The board is programmed through its own J2 header with any SWD probe
(another ST-Link, a CMSIS-DAP probe, …). Flash the updater once, then the
app:

```console
# with probe-rs (chip STM32F103C8Tx)
probe-rs download --chip STM32F103C8Tx \
    target/thumbv7m-none-eabi/release/ssp21_bl
probe-rs download --chip STM32F103C8Tx \
    target/thumbv7m-none-eabi/release/ssp21_rfw

# or with st-flash
st-flash --format elf write target/thumbv7m-none-eabi/release/ssp21_bl
st-flash --format elf write target/thumbv7m-none-eabi/release/ssp21_rfw
```

Use `download` for `ssp21_bl`: its reset vector lives at `0x0800_B000`,
not the base of flash, so `probe-rs run` is only useful for the app.
`cargo run` is configured (`.cargo/config.toml`) to invoke
`probe-rs run --chip STM32F103C8Tx` automatically for the app.

## USB updater (drag-and-drop)

After the updater image has been flashed once, the app can hand over to it:

1. Open the CDC-ACM COM port and type:

   ```text
   !programmer update
   ```

2. The DAP/CDC device disappears and a removable drive named
   `SSP2.1UPD` appears (USB product `SSP2.1 UPDATER`). No driver
   installation is needed.
3. Drag the app image onto the drive:

   ```text
   target/thumbv7m-none-eabi/release/ssp21_rfw.bin
   ```

   (or the `ssp21_rfw.bin` checked in at the root). The updater follows the
   file's FAT chain, writes it at `0x0800_0000` in 1 KB pages, validates the
   app's vector table, and resets.
4. The DAP/CDC device comes back and runs the new app.

The updater's virtual disk is 44 KB (88 × 512 B sectors); four sectors are
FAT metadata, leaving ~42 KB of file capacity. If you unplug/replug while in
updater mode without copying a file, the app boots normally. The updater is
protected from app updates, so a bad app can always be recovered by
reflashing over J2.

> The updater is the safe way to replace the app; the app itself cannot
> erase the flash region it is executing from. A power loss during an
> update can still leave a partial app image, so use J2 for recovery in
> that case.

## Using it with probe-rs

1. Connect J2 of the SSP2.1 to the target board:
   `/SWCLK`→SWCLK, `/SWDIO`→SWDIO, `/RST`→nRESET (optional but
   recommended), GND→GND, VCC→target VDD (3.3 V reference).
2. Plug the SSP2.1 into the host. The green LED turns on when USB
   enumerates.
3. Verify detection:

   ```console
   probe-rs list
   ```

   The probe appears as `CMSIS-DAP` with VID:PID `6666:4444` and a serial
   number derived from the MCU UID. No udev rules or WinUSB driver
   installation is needed (Windows binds WinUSB automatically via the
   MS OS 2.0 descriptor).

4. Program a target:

   ```console
   probe-rs run --chip STM32F103C8Tx firmware.elf
   probe-rs download --chip <your-chip> firmware.bin
   ```

   The default SWJ clock is 1 MHz; raise it with `--speed <kHz>` if your
   wiring allows (bit-banged SWD tops out around 2–4 MHz).

The red LED blinks while USB traffic is in flight, so it doubles as an
activity indicator during flashing.

## Using the UART bridge

The CDC-ACM interface shows up as a normal COM/tty port alongside the
CMSIS-DAP interface. Opening it with any terminal program bridges bytes to
USART2 (PA2=TX, PA3=RX):

- Baud rate, parity, stop bits and data bits set by the host (e.g. PuTTY,
  `tio`, `screen`) are applied to the USART.
- Defaults before the host configures the port: 9600 8N1.
- Target→host data is only forwarded while the host asserts DTR (i.e. the
  port is open); data received while the port is closed is discarded.
- Target→host bytes are pushed to the USB endpoint from the main loop on
  every pass *and* from the rust-dap yield callback, so a long bit-banged
  `TransferBlock` cannot stall the bridge mid-flash. `!programmer diag`
  reports the loop rate, the queue depths and the CDC write counters, which
  tells you at a glance whether bytes are piling up on the device (a slow
  pump) or draining instantly (in which case any lag is on the host side).
- The probe's `[DAP]`/`[SWD]` diagnostic log is **off by default** so the
  port carries only target UART traffic. Type `!!log` + Enter to toggle
  it on (type it again to turn it off); the `!programmer help` command
  lists it with the other port commands.

## Debug notes

- LED states: off (hi-Z) = not enumerated, green = idle, red = USB activity.
  The green level is a TIM1_CH2 PWM in **AF open drain**, so the net is only
  pulled low for the lit fraction of each period and released (hi-Z)
  otherwise — the red LED never glows during green. Default brightness is
  40 %; type `!!led 0` … `!!led 100` on the CDC port to change it live
  (0 = green off, 100 = the original always-on level). Red stays full
  brightness. Solid red = the firmware panicked; an IWDG watchdog (fed every
  main-loop pass, ~1 s budget) then resets the MCU so the probe
  re-enumerates instead of staying dead until a power cycle. Three red
  blinks right after plugging in mean the previous run tripped that
  watchdog (panic or wedge). In the updater image, solid red simply means
  "updater mode"; a red blink means the copied image failed validation and
  the updater is waiting for another file.
- Firmware version is reported through `DAP_Info` as the crate version plus
  the git revision of this repository (`GIT_REV` from `build.rs`).
- SWD pins are driven by direct register access (see `RawPin` in
  `src/main.rs`) for deterministic bit-bang timing; everything else goes
  through `stm32f1xx-hal` 0.11.
