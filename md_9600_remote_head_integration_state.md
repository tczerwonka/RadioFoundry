# Project State — MD-9600 Remote Head Integration

**Last Updated:** 2026-12-19  
**Target:** TYT MD-9600 (`boards/md9600`) + G4EML OpenMD9600 Remote Head  
**Status:** Core UI/Input Working — Verifying Standby Wake-Up & GPS

---

## Completed & Verified

- [x] **Driver (`remote_head_md9600.c/.h`):** `USART3` (250 kbps) + `DMA1` Stream 1 (RX) & Stream 3 (TX) implemented and compiling cleanly.
- [x] **Display & Backlight (`display_md9600.c`):** ST7567 LCD output and backlight control verified working on the remote head.
- [x] **Input (`input_md9600.c`):** Front-panel keys, rotary encoder, PTT, and hand-mic keypad integration verified working.
- [x] **GPS Wrapper (`gps_md9600.c`):** Dual-mode `md9600_gps` (`hal_gps_t`) implemented using `gps_rx` and `position_nmea(s, len, true, now_ms)`; compiles cleanly.

## In Progress / Needs Verification

- [ ] **Standby Wake-Up Fix (`remote_head_md9600.c`):**
  - *Symptom:* Radio powers on from cold DC and powers off via the remote head power button, but does not wake back up from standby without cycling DC power.
  - *Fix Applied / Pending Test:*
    1. Replace `hal_delay_ms(100)` in `md9600_remote_head_detect_init()` with a `hal_delay_us(1000)` loop + `IWDG->KR = 0xAAAAu` feed (since `md9600_standby_check()` runs in `board_early_init()` before SysTick/FreeRTOS start).
    2. Clear `USART3->SR`/`DR` before enabling RX DMA and clear `ORE`/`FE`/`NE` flags in `DMA1_Stream1_IRQHandler`.
- [ ] **Remote Head GPS Verification:**
  - Confirm NMEA bytes and valid sentence counts increment in **Settings → Location → GPS** and the GPS diagnostics screen.
  - Verify toggling GPS off/on sends `'P'` and `'G'` control commands to the remote head.

## Next Steps

1. Apply the standby wake-up fix in `boards/md9600/remote_head_md9600.c`, rebuild, and flash.
2. Test full power-off → standby → power-on cycle from the remote head power button.
3. Verify GPS lock / NMEA diagnostics with the remote head GPS module.