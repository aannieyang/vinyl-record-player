# song-id

Pico 2 W listens to the record player through an I2S MEMS microphone (Adafruit
ICS-43434 breakout, or an INMP441) and identifies the song with the
[AudD](https://audd.io) API. Results print over USB serial, and the album
cover is fetched from Apple and shown on a VGA monitor.

It runs standalone: any USB power supply will do. The USB serial connection is
only for the log.

## Wiring (Adafruit ICS-43434 → Pico 2 W)

| ICS-43434 breakout | INMP441 | Pico 2 W              |
|--------------------|---------|-----------------------|
| 3V                 | VDD     | 3V3(OUT) (pin 36)     |
| GND                | GND     | GND (pin 38)          |
| BCLK               | SCK     | GP6 (pin 9)           |
| LRCL               | WS      | GP8 (pin 11)          |
| DOUT               | SD      | GP7 (pin 10)          |
| SEL                | L/R     | GND (left channel)    |

Wire by the label printed next to each pin: the rows above are not in the
board's physical pin order. BCLK and LRCL use GP6 and GP8; GP7 between them
stays an input for DOUT.

**Identify button:** a momentary pushbutton between GP12 (pin 16) and GND
(pin 18). No resistor needed: the firmware enables the internal pull-up.

**VGA monitor** (same Pico):

| Pico 2 W        | VGA connector                      |
|-----------------|------------------------------------|
| GP13 (pin 17)   | pin 1 red, through 270-330 ohm     |
| GP14 (pin 19)   | pin 2 green, through 270-330 ohm   |
| GP15 (pin 20)   | pin 3 blue, through 270-330 ohm    |
| GP16 (pin 21)   | pin 13 HSYNC                       |
| GP18 (pin 24)   | pin 14 VSYNC                       |
| GND             | pins 5, 6, 7, 8 and 10             |

Pins 6-8 are the red/green/blue returns: with only pin 5 grounded, single
colors show but any mix of colors goes black.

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
4. Optional: open the serial monitor (115200) for the log. Key `i` identifies
   now, `l` toggles the level meter.

## What you see and do

The screen shows either an animation in the 480x480 middle area or the album
cover there; the 80-pixel bars at the sides are always black.

| State | Screen |
|-------|--------|
| No cover, waiting for music | Slow color plasma drifting across the area |
| No cover, listening (7 s recording) | Plasma speeds up; rings ripple out from the center, stronger the louder the music |
| No cover, identifying (AudD upload, art lookup and download) | Slow plasma with a white scan line sweeping down |
| Song identified | Its album cover, drawn top to bottom as it decodes |
| Cover up, no music for 30 s | Cover cleared, back to the waiting animation |

**Button (GP14):** clears the cover, then identifies right away, so the
listening and identifying animations play and the current song's cover comes
back when found. Presses made while it is busy are ignored. (Key `i` over
serial identifies without clearing.)

**Onboard LED:** blinks fast during every network request (AudD upload, art
lookup, cover download).

If identification fails or no album art is found, the screen keeps whatever it
showed (animation or the previous cover); the serial log says why.

## When it identifies

- Only on request: the button or key `i` → record 7 s at 16 kHz → upload with
  speed corrections until AudD finds a match → print. **One press can use up to
  16 AudD requests**; it stops at the first match or error.
- If nothing louder than `MUSIC_THRESHOLD_DB` is heard, nothing is uploaded.
- No music (level below `MUSIC_THRESHOLD_DB`) for 30 s clears the cover and
  forgets the song, so its cover comes back if it plays again.

Use `l` to see the level: tune `MUSIC_THRESHOLD_DB` in `song_id.c` so quiet room
noise reads below it and music above it.

## Speed correction

AudD does not recognize music whose speed wobbles, and the platter speeds up and
slows down by about 0.75 % once per turn, on top of a small average error. The
firmware undoes this while uploading (`wow.c`). It cannot know the average error
or where in the turn a clip starts, so it tries 2 average speeds x 8 starting
points. The settings (`WOBBLE_PCT`, `TURN_SAMPLES`, `SPEED_TRIES_PCT`,
`PHASE_TRIES_DEG` in `song_id.c`) were measured on this player at 45 RPM; for
33 1/3 RPM records change `TURN_SAMPLES`.

## Album cover

On a new song the firmware asks AudD for the Apple Music match
(`return=apple_music`) and downloads its artwork at 480x480 from
`is1-ssl.mzstatic.com`. If AudD has no Apple Music match, it looks the album up
with the iTunes Search API instead. The JPEG is decoded with
[TJpgDec](http://elm-chan.org/fsw/tjpgd/) (`tjpgd/`) and Floyd-Steinberg
dithered to the 8 VGA colors, centered with black bars at the sides. A new song
from the same album keeps the cover on screen without downloading it again.

To fit in RAM, the JPEG is downloaded into the audio clip buffer (free once the
clip is uploaded), and only the 480x480 middle of the screen is stored.

The system clock runs at 126 MHz for the VGA pixel clock.

## Notes

- The album art hosts are verified against DigiCert Global Root G2
  (`apple_root_ca.h`).
- `TCP_WND` in `lwipopts.h` must hold a full 16 KB TLS record plus overhead:
  at exactly 16384 the cover download stalls and times out.
- TLS verifies AudD's certificate against GTS Root R4 (`audd_root_ca.h`) and the
  hostname. Certificate dates are not checked (the Pico has no clock). If AudD
  moves to a different CA, uploads fail with a handshake error: update that header.
- Networks with a sign-in/captive page (common on guest Wi-Fi) will block the
  upload. The boot-time connectivity check (DNS + TCP to `CONNECTIVITY_TEST_HOST`)
  prints whether the network actually reaches the internet.
