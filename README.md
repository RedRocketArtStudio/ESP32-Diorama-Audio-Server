# ESP-NOW Diorama Audio Server (ESP32-S3)

**The sound brain of a living diorama:** a radio with an MP3 playlist, plus sound effects triggered wirelessly by other modules (lamps, door, alarm), all mixed on one ESP32-S3.

▶️ **See it working:** [watch the build videos on YouTube](https://www.youtube.com/@RedRocket_ArtStudio/videos)
<!-- Add a GIF or photo here: ![demo](docs/demo.gif) -->

Built for my retro-futuristic wasteland diorama on the [RedRocket_Art Studio YouTube channel](https://www.youtube.com/@RedRocket_ArtStudio).

## What it does
- 📻 **Radio:** plays up to 128 MP3 tracks from an SD card, next/previous, volume with memory (NVS)
- 🔊 **3-channel mixing:** radio + looping ambience + one-shot sound effects at the same time
- 📡 **ESP-NOW events:** other ESP32 modules send tiny 5-byte messages (lamp on/off, door open/close, alarm), the server plays the right sound
- 💡 **Main light** with a flicker engine (smooth / strong / dense / chaos patterns)
- 🔋 **INA219 power telemetry**
- 🎛️ Buttons: short / long press for track, volume, radio and light

## Hardware
- ESP32-S3 board (16 MB flash, OPI PSRAM)
- I2S amplifier/DAC (DOUT = GPIO5, BCLK = GPIO6, LRC = GPIO7)
- micro SD card module
- INA219 current sensor (optional)
- Speaker, push buttons

## SD card layout
```
/radio/  *.mp3              radio playlist
/sfx/    flicker_loop.WAV   lamp ambience (loop)
         wall_lamp.WAV      lamp on
         lamp_off.WAV       lamp off
         door_start.wav     door moving
         door_end.wav       door stop
         alarm_loop.WAV     alarm (loop)
```
Sound files are not included. Use your own or free ones (for example freesound.org).

## Build
1. Arduino IDE, board **ESP32S3 Dev Module**, Flash 16MB, PSRAM: OPI PSRAM
2. Libraries: ESP8266Audio, Adafruit INA219
3. **Library patch required:** in `ESP8266Audio/src/AudioOutputI2S.cpp`, inside `AudioOutputI2S::begin()` in the `i2s_chan_config_t` block, add `chan_cfg.auto_clear = true;` (prevents a repeating buzz on buffer underrun)
4. Open `Audio_Server_Stage5.ino`, flash

## Works together with
- [Lamps & Door Module](https://github.com/RedRocketArtStudio/ESP32-Diorama-Lights-and-Door): sends lamp and door events
- [Retro Terminal Gen2](https://github.com/RedRocketArtStudio/ESP32-Retro-Terminal-AMOLED): central control screen

## 📘 Want to build the whole thing?
This repo is the firmware. The **full step-by-step build guide** (wiring diagrams, parts, assembly, debugging, how all modules talk to each other) is on Patreon, and **chapter 1 is free**:
👉 https://www.patreon.com/RedRocket_ArtStudio

Questions and builds: join the Discord (link on Patreon).

## License
Code: MIT. Inspired by retro-futuristic wasteland games; not affiliated with or endorsed by any game publisher.
