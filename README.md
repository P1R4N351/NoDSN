# NoDSN

**Receive-only, modemless NASA Deep Space Network (DSN) S-Band (`2200–2300 MHz`) residual-carrier PCM/PSK/PM + concatenated `r=1/2 K=7` Viterbi + CCSDS Berlekamp dual-basis `RS(255,223)` receiver on a bare ESP32-S3.**

No external SDR, no mixer/downconverter (uses `esp_sdr` direct PLL / alternate 5/6 LO divider across `1842–2651 MHz`), and zero transmit code linked (`no_tx.cmake` post-build symbol guard).

> **Link-budget honesty:** A bare ESP32-S3 PCB antenna cannot close a live deep-space link from Voyager or Mars. Feed it from an S-Band dish/helix + LNA (no external SDR receiver or mixer required).

## Features

- **Residual-Carrier CW Detector (`dsn_carrier_scan_16m`):** Multi-segment Hann-windowed 1024-pt FFT PSD averaging with parabolic sub-bin Doppler frequency interpolation (detects CW residual carriers down to **`-12 dB`** baseband SNR).
- **Full DSN Concatenated Coding Chain (CCSDS 131.0-B-4):**
  1. 2nd-order residual-carrier PLL (`e^{-j phi_c}`).
  2. Square-wave subcarrier demodulator + integrate-and-dump symbol recovery.
  3. 64-state soft-decision **`r=1/2, K=7` Viterbi** (`G1 = 171_8`, `G2 = 133_8` inverted).
  4. **ASM `0x1ACFFC1D`** sync (tolerates up to 4 bit errors + 180° polarity check).
  5. **CCSDS 255-byte pseudo-randomizer** (`x^8 + x^7 + x^5 + x^3 + 1`, init `0xFF`).
  6. **CCSDS Annex F Berlekamp dual-basis `RS(255, 223)`** (`F(x) = 0x187`, `fcr = 112`, `prim = 11`, `t = 16` byte errors, interleaving depth `I = 1..5` correcting up to **80 consecutive byte burst errors**).
- **Built-in S-Band Spacecraft Catalog:** DSCOVR, SOHO, LRO, ACE, Wind, STEREO-A, Voyager-1, Mars-Odyssey, Voyager-2.

## Verification Results

### Host Test Suite (`cc -std=c11 -O2 -Wall -Wextra -Werror`)
- **CCSDS Annex F Dual-Basis Golden Vector:** exact 12-byte prefix `00 7b af d4 99 e2 36 4d fa 81 55 2e` + full 256-entry bijection verified.
- **`RS(255, 223)` Dual-Basis:** `0, 1, 8, 16` random byte errors corrected verbatim; `17` byte errors rejected (`-1`); depth `I=5` **80-byte contiguous burst error** corrected verbatim.
- **Residual CW Carrier (`-12 dB` baseband SNR):** `det=1`, `offset=124,436 Hz` (true `123,456 Hz`), `snr=16.6 dB`.
- **Full Concatenated PCM/PSK/PM (`m=1.1 rad`, `+15 kHz` CFO, 12-byte post-Viterbi burst error):** `ok=1`, `rs_err=12`, `scid=0x155`, `mcfc=99`, `asm_err=0`, `cfo=14,312 Hz`, `snr=18.0 dB`.
- **Delta #27 Fault Injections:** **5/5 PASS**.

### Xtensa ESP32-S3 Audit (`-Os -DDSN_RX_ONLY -Wall -Wextra -Werror -fstack-usage`)
- Max stack frame: **`608 B`** (`dsn_viterbi`), `288 B` (`dsn_rs255_223_decode_interleaved`), `240 B` (`dsn_rs255_223_decode`), `160 B` (`dsn_rx_pm_16m`).
- Forbidden symbols (`synth` / `encode` / `malloc` / `calloc` / `free`): **NONE**.
- Standalone ESP-IDF v6.1.1 build: `nodsn.bin` **`0x35590` (`218,512 B`)**, `95%` free in 4 MB app partition, `no_tx.cmake` **PASS** (zero TX symbols).

## Build & Run

```bash
source /path/to/esp-idf-v6.1.1/export.sh
idf.py set-target esp32s3
idf.py build
```

Serial CLI commands: `list`, `craft <name>`, `carrier <1842..2651>`, `sweep_dsn`, `pm <MHz> <sc_hz> <sym_hz>`, `status`, `help`.

## License

AGPL-3.0-or-later (matching `esp_sdr` / `NoSBand`).
