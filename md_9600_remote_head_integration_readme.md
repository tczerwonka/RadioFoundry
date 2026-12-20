# RadioFoundry — TYT MD-9600 Remote Head (G4EML) Integration

Personal, non-commercial fork integrating the **G4EML OpenMD9600 remote head** hardware into the RadioFoundry firmware for the TYT MD-9600 / Retevis RT90.

## Hardware & Serial Protocol

- **Detection:** At boot (`board_init()` and `md9600_standby_check()`), `PIN_KEY_K4` is sampled with its internal pull-up enabled.
  - **High:** Local front panel (stock MD-9600 behavior).
  - **Low:** Remote head attached; `PB10`/`PB11` are muxed to `USART3` (`AF7`) instead of the local rotary encoder EXTI.
- **UART:** `USART3` at **250,000 baud (8N1)** on `APB1 = 36 MHz` (`BRR = 144`, 0% error).
- **DMA:**
  - `DMA1_Stream1` (Channel 4): Circular 6-byte RX buffer (two 3-byte frames, half-transfer + transfer-complete interrupts).
  - `DMA1_Stream3` (Channel 4): Normal-mode TX buffer (2048 bytes) for display and control packets.

### Packet Summary

| Direction | Command | Payload | Purpose |
| :--- | :--- | :--- | :--- |
| **RX (Head → Radio)** | `'K'` | `b1`, `b2` | Front-panel keys (10-bit `FRONT_KEY_*`), PTT (`b1 & 0x80`), rotary encoder (`b1 & 0x40` / `0x20`) |
| **RX (Head → Radio)** | `'M'` | `row`, `col` | Remote hand-mic keypad matrix |
| **RX (Head → Radio)** | `'G'` | `b1`, `b2` | GPS NMEA stream bytes (`b2` forwarded when `> 0`) |
| **TX (Radio → Head)** | `'C'` | `cmd` | ST7567 LCD command byte |
| **TX (Radio → Head)** | `'D'` | `len`, `data...` | ST7567 LCD data chunk (up to 255 bytes) |
| **TX (Radio → Head)** | `'B'` | `pwm` | Backlight brightness (`0..255`) |
| **TX (Radio → Head)** | `'O'` | `0` | Power down remote head |
| **TX (Radio → Head)** | `'P'` | `0/1` | Remote GPS power control |
| **TX (Radio → Head)** | `'G'` | `0/1` | Remote GPS NMEA stream enable |

## Architecture & Modified Files

- `boards/md9600/remote_head_md9600.h` / `.c` *(new)* — Auto-detection, `USART3` + `DMA1` driver, RX frame parser, and TX packet builder.
- `boards/md9600/board.c` — Runs `md9600_remote_head_detect_init()` in `board_init()` (before `board.display->init()`) and binds `board.gps = &md9600_gps`.
- `boards/md9600/display_md9600.c` — Redirects `st7567_bus_t` (`begin`, `end`, `cmd`, `data`, `reset`) and `md9600_backlight()` to the remote head when active.
- `boards/md9600/input_md9600.c` — Skips local encoder EXTI when active; maps remote `'K'` bits, PTT, encoder deltas, and remote/local hand-mic keypad.
- `boards/md9600/power_md9600.c` — Sends `'O'` power-down in `latch(false)` and polls remote head power key in `md9600_standby_check()`.
- `boards/md9600/gps_md9600.c` & `md9600.h` — Dual-mode `md9600_gps` (`hal_gps_t`) wrapper: delegates to `stm32_gps` locally, or feeds `'G'` bytes into `drivers/gps/gps_rx` → `position_nmea()` when the remote head is active.

## Build & Flash

No `board.mk` changes are required (`BOARD_DIRS` already compiles all `.c` files in `boards/md9600`).

```bash
make BOARD=md9600
```

Flash with the stock firmware image for the AMBE codec:

```bash
PYTHONPATH=tools/rfoundry python3 -m rfoundry flash \
  --board md9600 \
  --stock /path/to/MD9600-REC-D04.03.bin \
  build/md9600/rfoundry_md9600.bin
```