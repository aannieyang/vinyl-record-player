# song-id

Pico 2 W listens to the record player through an I2S MEMS microphone (Adafruit
ICS-43434 breakout, or an INMP441) and identifies the song with the
[AudD](https://audd.io) API. Results print over USB serial.

## Wiring (Adafruit ICS-43434 → Pico 2 W)

| ICS-43434 breakout | INMP441 | Pico 2 W              |
|--------------------|---------|-----------------------|
| 3V                 | VDD     | 3V3(OUT) (pin 36)     |
| GND                | GND     | GND (pin 38)          |
| BCLK               | SCK     | GP10 (pin 14)         |
| LRCL               | WS      | GP11 (pin 15)         |
| DOUT               | SD      | GP12 (pin 16)         |
| SEL                | L/R     | GND (left channel)    |

Wire by the label printed next to each pin: the rows above are not in the
board's physical pin order. LRCL must be on GP11, right after BCLK on GP10
(the PIO drives them as a pair).

**Identify button:** a momentary pushbutton between GP14 (pin 19) and GND
(pin 18). No resistor needed: the firmware enables the internal pull-up.

SEL is pulled low on the Adafruit board, so leaving it unconnected also works;
tying it to GND just makes it explicit. Do not use 5 V (VBUS/VSYS).

The mic is clocked at 32 kHz (BCLK 2.048 MHz): the ICS-43434 drops to a noisier
low-power mode below 23 kHz. The firmware filters down to 16 kHz for upload.

## Setup

1. `cp secrets.cmake.example secrets.cmake` and set `WIFI_SSID`, `WIFI_PASSWORD`
   (empty for an open network) and `AUDD_API_TOKEN` (`test` is AudD's demo token,
   good for a few requests a day).
2. Build: `cmake -B build -G Ninja && ninja -C build`, or use the VS Code Pico extension.
3. Hold BOOTSEL, plug in, copy `build/song-id.uf2` to the drive.
4. Open the serial monitor (115200). Press the button (or key `i`) to identify now; `l` toggles the level meter.

## How it decides when to identify

- Music (level above `MUSIC_THRESHOLD_DB`) for 1.5 s after boot or after a
  2.5 s gap between tracks → record 7 s at 16 kHz → upload → print.
- No match: retry in 20 s. Network/API error: retry in 30 s.
- Rechecks every 3 minutes while music plays, in case a gap was missed; prints
  only when the song changes. Each identification is one AudD request.

Use `l` to see the level: tune `MUSIC_THRESHOLD_DB` in `song_id.c` so quiet room
noise reads below it and music above it.

## Notes

- TLS verifies AudD's certificate against GTS Root R4 (`audd_root_ca.h`) and the
  hostname. Certificate dates are not checked (the Pico has no clock). If AudD
  moves to a different CA, uploads fail with a handshake error: update that header.
- Networks with a sign-in/captive page (common on guest Wi-Fi) will block the
  upload. The boot-time connectivity check (DNS + TCP to `CONNECTIVITY_TEST_HOST`)
  prints whether the network actually reaches the internet.
