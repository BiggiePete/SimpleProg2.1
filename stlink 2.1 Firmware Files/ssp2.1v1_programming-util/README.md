# ST-Link V2.1 Clone Board Flasher

TUI batch flasher for Jolt Connect DFU bootloader on STM32F103C8 clone boards.

## Setup

1. Install Rust from <https://rustup.rs>
2. Build the release binary:

   ```
   cargo build --release
   ```

   Output: `target\release\stlink-flasher.exe`

3. Place these files in the same folder as the .exe:

   ```
   stlink-flasher.exe
   config.toml
   boot_dfu.bin
   boot_jump.bin
   ```

4. Edit `config.toml` to point to your `st-flash.exe`

## Usage

Run `stlink-flasher.exe`, press the number of boards you want to flash,
then follow the on-screen prompts. For each board:

1. Connect via SWD (SWDIO, SWDCLK, GND, 3.3V)
2. Press ENTER to flash
3. After flashing, run STLinkUpgrade.exe on the board:
   - Click "Open in update mode"
   - Select "STM32 only"
   - Click Upgrade

## SWD Wiring

| Programmer ST-Link | Target Board |
|--------------------|--------------|
| SWDIO              | SWDIO        |
| SWDCLK             | SWDCLK       |
| GND                | GND          |
| 3.3V               | 3.3V         |

## Flash Addresses

- DFU bootloader : 0x801c000
- Jump stub      : 0x8000000
