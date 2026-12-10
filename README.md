# ESP32-S2 Mini Synth

A four-voice polyphonic USB MIDI synth with an ST7735 80x160 display and KY-040
rotary encoder. It generates 16-bit stereo audio at 44.1 kHz over I2S to a
MAX98357 amplifier and provides ADSR, delay, chorus, reverb, and distortion.

## How to use this synth

### Play from the controls

- The boot screen displays the Aldyduino logo before opening the synth menu.
- The synth plays a short original melody at startup.
- Rotate the encoder to browse Gate, Note, Octave, Voice, Volume, Effect,
  Attack, Decay, Sustain, Release, Delay, Feedback, and Mix.
- Short-press a setting to enter or exit editing; rotate to change its value.
- On Gate, short-press to start or stop the selected note. This is separate
  from output mute: hold the encoder for 2 seconds to toggle sound output.
- Effects include Off, Delay, Chorus, Reverb, and Drive; Off is selected at
  startup. The screen shows the selected control, nearby controls, current
  note, and waveform preview.
- The selected note, octave, voice, volume, effect, ADSR, delay, mix, feedback,
  and mute settings are saved and restored after reset.

The voice list starts with sampled instruments and effects, followed by
synthesized voices. Every recording in `samples/` has a selectable voice:
piano, marimba, glockenspiel, xylophone, flute, clarinet, saxophone, trumpet,
accordion, violin, cello/strings, bass, guitar, banjo, ukulele, percussion,
laser, gun, and ouch. Glockenspiel and xylophone use the supplied marimba
recording. Sine, square, saw, triangle, organ, sci-fi, bird, helicopter, and
telephone remain synthesized voices. Stereo recordings are mixed to mono;
sampled instruments play at the requested MIDI pitch, and sustained voices
loop.

### Play over USB MIDI

Connect the ESP32-S2 Mini's data-capable USB port to a computer or USB MIDI
host, then select **ESP32-Aldyduino Synth** as a MIDI output in a DAW or
controller software. The board operates as a USB MIDI device, not as a USB host
for a keyboard plugged directly into it. MIDI input is omni-channel and plays
up to four supported notes simultaneously; newer notes take priority if more
than four are held. Supported note numbers are 0-127 (C-1-G9), and note
velocity controls level.

Held MIDI notes are released if the USB connection stops or suspends, preventing
a disconnected controller from leaving the gate stuck on.

Pitch bend spans +/-2 semitones. Supported MIDI mappings:

| MIDI message | Synth control |
| --- | --- |
| Note On / Note Off | Play notes |
| Program Change | Select voice |
| Pitch Bend | Pitch, +/-2 semitones |
| CC 7 | Master volume |
| CC 64 | Sustain pedal |
| CC 1 or CC 91 | Delay mix |
| CC 12 | Delay time |
| CC 13 | Delay feedback |
| CC 70 | Sustain |
| CC 71 | Voice |
| CC 72 | Release |
| CC 73 | Attack |
| CC 75 | Decay |
| CC 120 or CC 123 | Release all MIDI-held notes |

The manual octave selector covers MIDI octaves -1 through 9. ADSR times are in
milliseconds; delay is adjustable up to 500 ms with feedback and wet mix. New
notes use a minimum 12 ms attack; pitch and upward velocity changes glide over
5 ms, while downward velocity changes glide over 12 ms. Note-off preserves
velocity through release.

## How to build and upload

### Requirements

- PlatformIO Core or the PlatformIO IDE extension for Visual Studio Code
- ESP32-S2 Mini connected over USB for upload

### Connect the hardware

Connect the ESP32-S2's I2S BCLK, LRCLK, and data output to the MAX98357
amplifier. Connect the speaker to the MAX98357 speaker outputs; do not connect
the speaker directly to the ESP32. Power the amplifier and speaker within their
module ratings, and connect the amplifier ground to ESP32 ground.

| Part | ESP32-S2 Mini GPIO |
| --- | ---: |
| KY-040 SW | 5 |
| KY-040 DT | 2 |
| KY-040 CLK | 3 |
| Onboard gate LED | 15 |
| TFT BLK (active high) | 40 |
| TFT CS | 38 |
| TFT DC | 36 |
| TFT RES | 34 |
| TFT SDA / MOSI | 21 |
| TFT SCL / SCLK | 17 |
| MAX98357 LRC / LRCLK | 39 |
| MAX98357 BCLK | 37 |
| MAX98357 DIN | 35 |

Connect the encoder and display grounds to ESP32 ground, and power the display
and amplifier according to their module specifications. The display uses
LovyanGFX with DMA-enabled hardware SPI on the specified MOSI and SCLK pins.
The onboard LED on GPIO 15 lights while the note gate is open.

Open this project folder in PlatformIO. The project configuration selects the
`lolin_s2_mini` board, Arduino framework, required libraries, and a 3 MB app
partition for the embedded samples.

Build the firmware:

```sh
pio run
```

Upload it to the connected board (replace `COM12` with the board's port):

```sh
pio run -t upload --upload-port COM12
```

The project is built with PlatformIO, the Arduino framework, and LovyanGFX.
Recordings from `samples/` and the startup logo RGB565 data in
[aldyduino_logo.h](./include/aldyduino_logo.h) are embedded in the firmware.
