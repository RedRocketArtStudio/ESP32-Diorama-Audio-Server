// ============================================================
// FALLOUT DIORAMA — RADIO MODULE
// Firmware: Stage 5 v5.1.2 Frozen Audio Server
//
// Board profile in Arduino IDE:
//   ESP32S3 Dev Module
//   Flash: 16MB | PSRAM: OPI PSRAM
//
// Controls:
//   D8 short press -> Main light OFF -> FLICKERING -> ON -> OFF
//   D9 short press -> Radio + backlight ON/OFF
//   D6 short press -> Next track
//   D6 long press  -> Volume +5%
//   D7 short press -> Previous track
//   D7 long press  -> Volume -5%
//
// IMPORTANT — Library patch required:
//   ESP8266Audio / src / AudioOutputI2S.cpp -> AudioOutputI2S::begin()
//   Add inside i2s_chan_config_t block:
//     chan_cfg.auto_clear = true;
//   This prevents I2S DMA from replaying the last buffer on underrun.
//
// SD card structure:
//   /radio/   *.mp3            — radio playlist (up to 128 tracks, sorted)
//   /sfx/
//     flicker_loop.WAV         — tripod lamp ambience (looping)
//     wall_lamp.WAV            — wall lamp ON sound (one-shot)
//     lamp_off.WAV             — wall lamp OFF sound (one-shot)
//    door_start.wav           — door movement start/continuous sound
//    door_end.wav             — door movement end/stop impact sound
//     alarm_loop.WAV           — vault alarm (looping)
//     [volume beep embedded in firmware — no SD file needed]
//
// ── WIRE CONTRACT ────────────────────────────────────────────
//   WireEventMsg (5 bytes, packed) — must stay in sync with Wall Lamp TX:
//     version = ESPNOW_MSG_VERSION (1)
//     source  = SRC_WALL_LAMP (2)
//     action  = ACT_ON (1) | ACT_OFF (2)
//     payload = LampMode byte  (WARM=0, ALARM=1, OFF=2)
//     seq     = 0..255 rolling — receiver dedup
//
// Dual-plane architecture:
//   V2 = state and control plane between Terminal and modules.
//   V1 = event plane from modules to Audio Server for SFX.
//   V1 is intentionally retained and is not scheduled for removal in Stage 5.
//
// ── REVISION HISTORY ────────────────────────────────────────
// v1.0 – v1.3 (Stage 1): Initial baseline. SD card MP3 playback,
//         NVS volume management, basic button matrix, main light control,
//         master I2S audio chain, and early radio/SFX integration.
//
// v1.4 (Stage 2 Baseline):
//         Added INA219 telemetry, SmartButton debounce/short-long press logic,
//         and Hybrid Flicker Engine with SMOOTH / STRONG / DENSE / CHAOS patterns.
//         FIX: version string mismatch corrected
//         FIX: restartFlickerSfxLoop() now resets visual state to prevent
//              blinkIdx/startMs drift across loop iterations
//         FIX: EMERGENCY_OFF now restores saved radio/light/volume state
//         REMOVED: unused SFXDIR constant
//         REMOVED: stale stopAudio() architecture comments
//         TUNING: FLICKER_DEBUG_MS raised 120 -> 500 ms to reduce serial spam
//
// v2.0 (Stage 2.5):
//         Event Engine introduced. Audio routing decoupled from light renderer.
//         Added EventSource / EventAction / EventKind, declarative EVENT_MAP,
//         WorldState, SfxRuntime, local event injection, ambient loop resolver,
//         and idempotent applyResolvedAudio().
//         Added AudioOutputReactive for amplitude-driven flicker behavior.
//         FIX: sfxFinished detection restored by polling sfxWav->isRunning()
//         FIX: SFX pump moved outside FLICKERING guard so non-flicker SFX
//              sources are serviced correctly
//
// v2.1 (Stage 2.5 Patches):
//         FIX: pending one-shot pointer replaced by FIFO queue
//         FIX: deferred NVS volume save added to reduce flash wear
//         FIX: WAV loop restart optimized via seek(0) instead of reopen
//         FIX: volume boundary actions now report min/max feedback
//         FIX: generalized loop restart path for persistent SFX sources
//
// v3.0  Stage 3 — ESP-NOW Transport Layer
//         FIX-S1: esp_wifi API + explicit Wi-Fi channel set
//         FIX-S2: xQueueSend (not FromISR) in recv callback
// v3.1  FIX-S3/S4: broadcast MAC -> unicast skeleton; version+source filter
// v3.2  FIX-S5: 12s watchdog; FIX-S6: SFX file-existence check
// v3.3  FIX-U1/U3/U6/U7: lamp_off entry; isEmergencyMode; priority guard;
//         wallLampActive removed
// v3.4  FIX-V1/P1/P3/P6: per-source gain; payload filter; atomic SD close;
//         payloadInit reset
// v3.5  Stage 3.5 Baseline
//         FIX-B2: applyResolvedAudio() backoff tracks lastFailedIdx only on failure
//         FIX-Q1: ONE_SHOT_QUEUE_SIZE raised 4 -> 6
// v3.6  Stage 3.6 Baseline
//         CHANGE-V1: quantizeVolume() on NVS load + on button press;
//                    setVolume()/setSfxVolume() early-return when unchanged
//         CHANGE-V2: lamp_off.WAV and wall_lamp.WAV share sfxVolumes[SRC_WALL_LAMP]
//         CHANGE-D1: EVENT_MAP — SRC_DOOR + ACT_CLOSE -> heavy_door_close.WAV
//         CHANGE-U1: UI Beep — separate mixer channel (uiStub) for volume.WAV
//         CHANGE-L1: NVS SFX-save log prints source name via SRC_NAMES[]
//         FIX-C1:   forward declarations added after includes
//         FIX-C2:   UI Beep globals moved to Section 4
//         FIX-C3:   dead FIX-V2 comment removed
//         FIX-C4:   FW_VERSION corrected to Stage 3.6 Baseline
//         FIX-C5:   ingestEvent() ALARM->OFF/WARM log now reports whether
//                   radio was restored or stayed OFF
//
// v3.9.4  CRIT patch (audit 2026-05-04)
//         CRIT-1: FW_VERSION corrected from stale Stage 3.5 string
//         CRIT-2: dead FIX-V2 comment removed
//         CRIT-3: phantom LAMP_OFF Serial.print removed
//         CRIT-4: ALARM->OFF and ALARM->WARM now guard setRadio(true)
//                 behind preEmergencyState.wasRadioOn
//         CRIT-5: uiStub = mixer->NewInput() moved inside if(mixer) block
//         CRIT-6: UI_BEEP_FILE added to sfxCheck[] in setup()
//         ARCH-4: heap monitor warns below 20 KB free
//         ARCH-6: startUiBeep() clears uiBeepPending on file-open failure
//
// v3.9.5  ARCH patch (audit 2026-05-04)
//         ARCH-1: MIXER_SAMPLES raised 32 -> 256 to reduce underrun risk
//         ARCH-3: preEmergencyState.trackIndex validated before radio restore
// ============================================================
//
// v3.9.8  Stable patch (audit 2026-05-05)
//   UI-1: UI beep migrated from AudioFileSourceSD to AudioFileSourcePROGMEM
//         volume.WAV no longer required on SD card
//   UI-2: Added #include "AudioFileSourcePROGMEM.h" and #include "ui_beep_wav.h"
//   UI-3: uiFile type: AudioFileSourceSD* -> AudioFileSourcePROGMEM*
//   UI-4: startUiBeep() — SD open/close removed; restart via seek(0, SEEK_SET)
//   UI-5: serviceUiBeep() stop path — seek(0) replaces file close
//   UI-6: sfxCheck[] — /sfx/volume.WAV removed (not SD-backed)
//   UI-7: FW_VERSION and header updated to Stage 3 v3.9.8 Stable

// v4.0.0 Stage 1 — Door Transport (audit 2026-05-30)
// D-T1: RemoteDoorState добавлен в DioramaTypes.h
// D-T2: Комментарий поля source в WireEventMsg обновлён
// D-S1: ESPNOW_SRC_DOOR / ACT_OPEN / ACT_CLOSE + static_assert guards
// D-S2: DOOR_MAC placeholder
// D-S3: doorRemote глобал
// D-S4: forward decl handleDoorRx в Секции 6
// D-S5: onEspNowRecv() — per-source overflow accounting
// D-S6: handleDoorRx() — seq dedup, action validation, event injection
// D-S7: pumpEspNowRx() — budget limit 4/tick, door watchdog, dual overflow log
// D-S8: revision history + FW_VERSION

// v4.1.0 Stage 2 — Door Two-File SFX Sequence - 2026-07-14
// D2-C1: Corrected legacy v1 door wire actions to OPEN=3, CLOSE=4,
//        OPENED=5, CLOSED=6 and STOPPED=7, matching Lamps/Door v4.4.0.
// D2-C2: Separated door wire-action constants from internal EventAction values.
// D2-A1: Replaced direction-specific heavy_door WAV files with common
//        /sfx/door_start.wav and /sfx/door_end.wav.
// D2-A2: OPEN/CLOSE immediately start door_start.wav on the existing SFX channel.
// D2-A3: OPENED/CLOSED/STOPPED immediately interrupt the active door sound and
//        start door_end.wav on the same SFX channel.
// D2-A4: Added minimal door-audio ownership flag; no extra decoder, mixer input,
//        queue, task or persistent loop was added.
// D2-A5: door_start.wav is intentionally a long one-shot and is expected to
//        exceed maximum physical travel time. Limit/STOP events terminate it.
// D2-P1: Alarm retains priority 4: entering ALARM cancels active door audio;
//        door audio is suppressed while ALARM is active and is not resumed later.
// D2-R1: Preserved radio MP3, wall-lamp ON/OFF SFX, tripod persistent flicker,
//        alarm loop/restore, UI beep, mixer, volume/NVS and INA219 behavior.
// v5-P1 - Stage 5 Protocol Contract Integration
// - Added the frozen app_espnow_protocol.h contract.
// - Removed the duplicate local WireEventMsg definition.
// - Added compile-time checks for legacy and V2 packet layouts.
// - Preserved the existing legacy Lamps/Doors receive path.
// - Preserved local-only Tripod control.
// - No V2 command processing or RadioStatusMsg transmission is enabled yet.
// - Preserved radio, SFX, alarm, door audio, UI beep, SD, NVS and INA219 behavior.
// v5-P2 - Stage 5 Dual-Protocol RX Foundation
// - Added audio_server_espnow_link.h as the ESP-NOW transport owner.
// - Moved Wi-Fi channel setup, ESP-NOW initialization and RX callback out of
//   the main sketch.
// - Added separate fixed-size queues for legacy 5-byte events and V2 8-byte
//   commands.
// - Preserved the existing legacy Lamps/Doors event processing path.
// - Added validation-only V2 command draining; commands are not executed yet.
// - Added transport counters for queued, dropped and bad-length packets.
// - Preserved local-only Tripod control and all existing audio behavior.
// v5-P2.1 - Stage 5 Shared RX Packet Classification
// - Recognized the valid 12-byte LampsDoorsStatusMsg broadcast.
// - Added a separate observed-status diagnostic counter.
// - Stopped classifying shared Lamps/Doors V2 status packets as bad length.
// - Did not process V2 status or change the legacy SFX behavior.
// - Preserved local-only Tripod control and all existing audio behavior.
// v5-P3 - Stage 5 Bidirectional Radio Control
// - Added V2 Radio command execution in loop context.
// - Added fixed-size duplicate command history with idle reset.
// - Added RadioStatusMsg broadcast on state change and one-second heartbeat.
// - Added status reflection for local and remote Radio actions.
// - Added confirmed Radio and SFX volume telemetry.
// - Preserved legacy Lamps/Doors SFX and local-only Tripod control.
// - Preserved frozen packet layouts: 5, 8, 12 and 17 bytes.
// v5-P3.1 - Stage 5 Frozen Audio Server
// - Reported the real local Tripod state through RadioStatusMsg.
// - Set TRIPOD_KNOWN because Audio Server owns the local Tripod state.
// - Set TRIPOD_ON for local FLICKERING and ON modes; cleared it for OFF.
// - Preserved local-only physical Tripod mode control.
// - Allowed remote Tripod SFX volume adjustment as an Audio Server setting.
// - Added no remote Tripod light-mode command.
// - Documented the dual-plane model: V2 state/control and V1 audio events.
// - Preserved the frozen packet layouts: 5, 8, 12 and 17 bytes.
// - Preserved bidirectional Radio control and legacy Lamps/Doors SFX.
// v5.1-P3.2 - Stage 5 INA219 Status Telemetry
// - Added non-blocking five-second INA219 sampling.
// - Published valid bus voltage and current in RadioStatusMsg.
// - Preserved battery percentage as unknown without a validated SoC model.
// - Preserved frozen packet layouts and dual-plane protocol architecture.
// - Preserved Radio, Tripod and legacy Lamps/Doors audio behavior.
// v5.1.0 - Stage 5 Frozen Audio Server
// - Finalized the permanent dual-plane architecture.
// - Kept V2 as the Terminal state/control plane.
// - Kept V1 as the module-to-Audio-Server SFX event plane.
// - Added INA219 voltage/current telemetry through RadioStatusMsg.
// - Kept module battery percentage unknown for Terminal-side calculation.
// - Added a minimum-valid INA219 bus-voltage guard.
// - Preserved local-only physical Tripod control and remote Tripod SFX volume.
// - Preserved bidirectional Radio control and legacy Lamps/Doors SFX.
// - Preserved frozen packet layouts: 5, 8, 12 and 17 bytes.
// v5.1.0-CAL1 - Temporary Battery Calibration Logger
// - Added one-minute CSV logging to /battery_test.csv.
// - Logged voltage, current, discharged mAh, Radio, Tripod and Alarm state.
// - Flushed each record to preserve final samples during battery shutdown.
// - Kept the logger behind BATTERY_CALIBRATION_LOGGER_ENABLED.
// - Preserved all protocol layouts and runtime ownership.

// v5.1.1 - Battery SOC Telemetry
// - Added empirical SOC estimation for the installed generic 18650 cell.
// - Added integer EMA filtering of measured battery-line voltage.
// - Added linear interpolation across measured voltage/SOC anchors.
// - Set BATTERY_VALID and transmitted batteryPercent when SOC is valid.
// - Documented 36,420 s runtime, 1,278.621 mAh usable capacity and 126.4 mA
//   average battery-line current from the characterization run.
// - Excluded post-depletion restart samples from the SOC curve.
// - Preserved frozen RadioStatusMsg size and all Radio/SFX behavior.

#include <Arduino.h>
#include <math.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <atomic>
#include <SPI.h>
#include <SD.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include "AudioFileSourceSD.h"
#include "AudioFileSourceBuffer.h"
#include "AudioGeneratorMP3.h"
#include "AudioGeneratorWAV.h"
#include "AudioOutputI2S.h"
#include "AudioOutputMixer.h"
#include "AudioOutput.h"
#include "app_espnow_protocol.h"
#include "DioramaTypes.h"
#include "audio_server_espnow_link.h"
#include "AudioFileSourcePROGMEM.h"
#include "ui_beep_wav.h"

// ============================================================
// SECTION 1 — PIN DEFINITIONS
// Verified against N16R8 official pinout
// ============================================================

#define PIN_SPI_SCK         48  // D13
#define PIN_SPI_MISO        47  // D12
#define PIN_SPI_MOSI        38  // D11
#define PIN_SPI_CS          21  // D10

#define PIN_I2S_DOUT         5  // D2
#define PIN_I2S_BCLK         6  // D3
#define PIN_I2S_LRC          7  // D4

#define PIN_LED_MAIN         8  // D5 -> MOSFET PWM
#define PIN_LED_RADIO        1  // A0 -> Radio backlight

#define PIN_BTN_NEXT_VOLUP   9  // D6
#define PIN_BTN_PREV_VOLDN  10  // D7
#define PIN_BTN_LIGHT       17  // D8
#define PIN_BTN_RADIO       18  // D9

#define PIN_I2C_SDA         11  // A4 SDA
#define PIN_I2C_SCL         12  // A5 SCL

// ============================================================
// SECTION 2 — CONFIGURATION
// ============================================================

static const uint32_t PWM_FREQ_HZ        = 12000;
static const uint8_t  PWM_RES_BITS       = 8;
static const uint8_t  PWM_DUTY_OFF       = 0;
static const uint8_t  PWM_DUTY_ON        = 255;

static const size_t   AUDIO_BUFFER_SIZE  = 4096;
static const float    DEFAULT_VOLUME     = 0.50f;
static const float    VOLUME_STEP        = 0.05f;

static const uint32_t DEBOUNCE_MS        = 40;
static const uint32_t LONG_PRESS_MS      = 500;

static const char*    RADIO_DIR          = "/radio";
static const char*    SFX_FILE           = "/sfx/flicker_loop.WAV";
static const size_t   MAX_TRACKS         = 128;
static const uint32_t INA_INTERVAL_MS    = 60000;

// ---- Temporary battery calibration logger ----
#define BATTERY_CALIBRATION_LOGGER_ENABLED 0

static const char* BATTERY_LOG_FILE = "/battery_test.csv";
static const uint32_t BATTERY_LOG_INTERVAL_MS = 60000UL;


// ---- Mixer / SFX ----
static const int      MIXER_SAMPLES      = 256;

// ---- Flicker timing ----
static const uint32_t TRACK_LEN_MS       = 30000UL;
static const uint32_t PATTERN_STEP_MS    = 12;
static const uint32_t FLICKER_DEBUG_MS   = 500;

// ---- Brightness ----
const    uint8_t BASE_PWM                = 255;
static const uint8_t MIN_PWM             = 0;
static const uint8_t GLOBAL_BRIGHTNESS   = 100;

// ---- Zone dim multipliers ----
static const uint8_t ZONE_MUL_A         = 45;
static const uint8_t ZONE_MUL_B         = 40;
static const uint8_t ZONE_MUL_D         = 55;

// ---- Blink event timing ----
static const uint16_t PRE_DIP_MS        = 60;
static const uint16_t BLINK_MS          = 80;
static const uint16_t POST_DIP_MS       = 60;
static const uint8_t  DIP_MIN_L         = 10;
static const uint8_t  DIP_MAX_L         = 40;

// ---- Audio reactive tuning ----
static const uint32_t AMP_THRESHOLD     = 1200;
static const uint32_t AMP_MAX           = 12000;

// ---- Attack / release smoothing ----
static const float    ATTACK_ALPHA      = 0.55f;
static const float    RELEASE_ALPHA     = 0.10f;

// ---- Forced dip hold ----
static const uint32_t DIP_HOLD_MS       = 70;

// ── Stage 3: ESP-NOW transport constants ─────────────────────
static const uint8_t  ESPNOW_MSG_VERSION   = 1;
static const uint8_t  ESPNOW_SRC_WALLLAMP  = 2;   // == SRC_WALL_LAMP
static const uint8_t  ESPNOW_ACT_ON        = 1;   // == ACT_ON
static const uint8_t  ESPNOW_ACT_OFF       = 2;   // == ACT_OFF

// Compile-time wire-contract sync guards
static_assert((uint8_t)SRC_WALL_LAMP == ESPNOW_SRC_WALLLAMP,
              "SRC_WALL_LAMP vs ESPNOW_SRC_WALLLAMP drift!");
static_assert((uint8_t)ACT_ON  == ESPNOW_ACT_ON,  "ACT_ON drift!");
static_assert((uint8_t)ACT_OFF == ESPNOW_ACT_OFF, "ACT_OFF drift!");

static_assert(ESPNOW_MSG_VERSION == ROBCO_PROTO_VERSION_LEGACY,
              "Legacy protocol version drift!");

static_assert(ESPNOW_SRC_WALLLAMP == ROBCO_SRC_WALLLAMP,
              "Wall lamp source drift!");

static_assert(sizeof(WireEventMsg) == 5,
              "Legacy WireEventMsg layout drift!");

static_assert(sizeof(CommandMsg) == 8,
              "V2 CommandMsg layout drift!");

static_assert(sizeof(LampsDoorsStatusMsg) == 12,
              "V2 LampsDoorsStatusMsg layout drift!");

static_assert(sizeof(RadioStatusMsg) == 17,
              "V2 RadioStatusMsg layout drift!");

// ── Stage 2: Door v1 wire transport constants ────────────────
// These values belong to the packed legacy WireEventMsg contract from
// Lamps/Door v4.4.0. They are deliberately separate from internal EventAction.
static const uint8_t ESPNOW_SRC_DOOR           = 3U;
static const uint8_t ESPNOW_DOOR_ACT_OPEN      = 3U;
static const uint8_t ESPNOW_DOOR_ACT_CLOSE     = 4U;
static const uint8_t ESPNOW_DOOR_ACT_OPENED    = 5U;
static const uint8_t ESPNOW_DOOR_ACT_CLOSED    = 6U;
static const uint8_t ESPNOW_DOOR_ACT_STOPPED   = 7U;

static_assert((uint8_t)SRC_DOOR == ESPNOW_SRC_DOOR,
              "SRC_DOOR internal mapping drift!");

static_assert(ESPNOW_SRC_DOOR == ROBCO_SRC_DOOR,
              "Door wire source drift!");
static_assert(ESPNOW_DOOR_ACT_OPEN == 3U, "DOOR_ACT_OPEN wire drift!");
static_assert(ESPNOW_DOOR_ACT_CLOSE == 4U, "DOOR_ACT_CLOSE wire drift!");
static_assert(ESPNOW_DOOR_ACT_OPENED == 5U, "DOOR_ACT_OPENED wire drift!");
static_assert(ESPNOW_DOOR_ACT_CLOSED == 6U, "DOOR_ACT_CLOSED wire drift!");
static_assert(ESPNOW_DOOR_ACT_STOPPED == 7U, "DOOR_ACT_STOPPED wire drift!");

static const uint32_t DOOR_TIMEOUT_MS = 12000;
// Common ESP-NOW transport configuration.
// Keep these constants outside the door wire-action block because they are
// shared by the wall-lamp watchdog and the common RX queue.
static const uint32_t WALL_LAMP_TIMEOUT_MS = 12000;


// Common two-file door sound model. Direction does not affect the sound.
static const char* DOOR_START_FILE = "/sfx/door_start.wav";
static const char* DOOR_END_FILE   = "/sfx/door_end.wav";

// Wall Lamp MAC (from bring-up log: 3C:0F:02:E0:8F:AC)
// Broadcast bring-up: keep commented.
// Production unicast: uncomment + uncomment MAC check in pumpEspNowRx().
// static const uint8_t WALL_LAMP_MAC[6] = {0x3C,0x0F,0x02,0xE0,0x8F,0xAC};
// Door controller MAC (fill in after bring-up):
// static const uint8_t DOOR_MAC[6] = {0x00,0x00,0x00,0x00,0x00,0x00};


// ── Wall Lamp v2.6 payload constants ─────────────────────────
// payload byte in WireEventMsg encodes LampMode from lamp firmware:
//   LAMP_PAYLOAD_WARM  = 0  -> MODE_WARM,  ACT_ON
//   LAMP_PAYLOAD_ALARM = 1  -> MODE_ALARM, ACT_ON
//   LAMP_PAYLOAD_OFF   = 2  -> MODE_OFF,   ACT_OFF  (real button press)
// Watchdog timeout path emits ACT_OFF with payload=0 (NOT 2) —
// ingestEvent() checks payload==LAMP_PAYLOAD_OFF before queuing lamp_off.WAV.
static const uint8_t LAMP_PAYLOAD_WARM  = 0;
static const uint8_t LAMP_PAYLOAD_ALARM = 1;
static const uint8_t LAMP_PAYLOAD_OFF   = 2;

// ── EVENT_MAP ────────────────────────────────────────────────
// CHANGE-V2: lamp_off.WAV and wall_lamp.WAV share sfxVolumes[SRC_WALL_LAMP].
// No separate volume slot or NVS key.
static const EventMapEntry EVENT_MAP[] = {
  { SRC_TRIPOD,    ACT_ON,    EVT_PERSISTENT, "/sfx/flicker_loop.WAV",     true,  1 },
  { SRC_WALL_LAMP, ACT_ON,    EVT_ONESHOT,    "/sfx/wall_lamp.WAV",        false, 2 },  // FIX-U1
  { SRC_WALL_LAMP, ACT_OFF,   EVT_ONESHOT,    "/sfx/lamp_off.WAV",         false, 2 },  // NEW-L1
  { SRC_DOOR,      ACT_TRIGGER, EVT_ONESHOT,    DOOR_START_FILE,           false, 3 },
  { SRC_DOOR,      ACT_OFF,     EVT_ONESHOT,    DOOR_END_FILE,             false, 3 },
  { SRC_ALARM,     ACT_ON,    EVT_PERSISTENT, "/sfx/alarm_loop.WAV",       true,  4 },
};
static const uint8_t EVENT_MAP_SIZE = sizeof(EVENT_MAP) / sizeof(EVENT_MAP[0]);

// ============================================================
// SECTION 4 — GLOBAL STATE
// ============================================================

class SmartButton {
public:
  explicit SmartButton(uint8_t pinNumber) : pin(pinNumber) {}

  void begin() {
    pinMode(pin, INPUT_PULLUP);
    lastRawState = digitalRead(pin);
    stableState  = lastRawState;
  }

  void update() {
    shortPressEvent = false;
    longPressEvent  = false;
    unsigned long now = millis();
    bool rawState = digitalRead(pin);

    if (rawState != lastRawState) { lastDebounceTime = now; lastRawState = rawState; }
    if ((now - lastDebounceTime) < DEBOUNCE_MS) return;

    if (rawState != stableState) {
      stableState = rawState;
      if (stableState == LOW) { pressStartTime = now; longAlreadyTriggered = false; }
      else if (!longAlreadyTriggered) shortPressEvent = true;
    }

    if (stableState == LOW && !longAlreadyTriggered &&
        (now - pressStartTime) >= LONG_PRESS_MS) {
      longAlreadyTriggered = true;
      longPressEvent = true;
    }
  }

  bool wasShortPressed() const { return shortPressEvent; }
  bool wasLongPressed()  const { return longPressEvent;  }

private:
  uint8_t       pin;
  bool          lastRawState       = HIGH;
  bool          stableState        = HIGH;
  bool          shortPressEvent    = false;
  bool          longPressEvent     = false;
  bool          longAlreadyTriggered = false;
  unsigned long lastDebounceTime   = 0;
  unsigned long pressStartTime     = 0;
};

// ---------------------------------------------------------------------------
// AudioOutputReactive — thin wrapper that captures amplitude from SFX stream.
// ---------------------------------------------------------------------------
class AudioOutputReactive : public AudioOutput {
public:
  explicit AudioOutputReactive(AudioOutput* targetOutput) : target(targetOutput) {}

  bool begin()              override { return target ? target->begin()             : false; }
  bool stop()               override { return target ? target->stop()              : false; }
  bool SetRate(int hz)      override { return target ? target->SetRate(hz)         : false; }
  bool SetChannels(int ch)  override { return target ? target->SetChannels(ch)     : false; }
  bool SetGain(float f)     override { return target ? target->SetGain(f)          : false; }

  bool ConsumeSample(int16_t sample[2]) override {
    if (!target) return false;
    uint32_t amp = (uint32_t)((abs((int32_t)sample[0]) + abs((int32_t)sample[1])) / 2);
    sampleSum  += amp;
    sampleCount += 1;
    if (sampleCount >= 400) {
      lastAvgAmp  = sampleSum / sampleCount;
      sampleSum   = 0;
      sampleCount = 0;
    }
    return target->ConsumeSample(sample);
  }

  uint32_t getAverageAmplitude() const { return lastAvgAmp; }
  void resetAmplitude() { lastAvgAmp = 0; sampleSum = 0; sampleCount = 0; }

private:
  AudioOutput* target      = nullptr;
  uint32_t     sampleSum   = 0;
  uint32_t     sampleCount = 0;
  uint32_t     lastAvgAmp  = 0;
};

// ---- Button instances ----
SmartButton btnNextVolUp(PIN_BTN_NEXT_VOLUP);
SmartButton btnPrevVolDn(PIN_BTN_PREV_VOLDN);
SmartButton btnLight(PIN_BTN_LIGHT);
SmartButton btnRadio(PIN_BTN_RADIO);

// Deferred NVS volume save globals
Preferences  nvsMemory;
bool         volumeDirty          = false;
uint32_t     lastVolumeChangeMs   = 0;
static const uint32_t VOLUME_SAVE_DELAY_MS = 5000;

bool         isMainLightOn        = false;
bool         isRadioOn            = false;
bool         isEmergencyMode      = false;  // FIX-U3
float        currentVolume        = DEFAULT_VOLUME;

// ── Live Mixing Console: per-source SFX volumes ─────────────
static const uint8_t SRC_COUNT = 5;  // SRC_NONE(0)..SRC_ALARM(4)
float    sfxVolumes[SRC_COUNT]   = {0.25f, 0.25f, 0.25f, 0.25f, 0.25f};
bool     sfxVolDirty[SRC_COUNT]  = {false, false, false, false, false};
uint32_t sfxVolChangeMs[SRC_COUNT] = {0, 0, 0, 0, 0};
// CHANGE-V2: lamp_off.WAV and wall_lamp.WAV share sfxVolumes[SRC_WALL_LAMP].
// No separate volume slot or NVS key.

LightMode currentLightMode = LightMode::OFF;

RadioSnapshot preEmergencyState;
FlickerEngine flickerEngine;

String   playlist[MAX_TRACKS];
size_t   playlistCount   = 0;
int      currentTrackIndex = 0;

// ---- Audio master chain ----
AudioOutputI2S*   audioOut    = nullptr;
AudioOutputMixer* mixer       = nullptr;

// ---- Radio MP3 ----
AudioGeneratorMP3*    mp3         = nullptr;
AudioFileSourceSD*    audioFile   = nullptr;
AudioFileSourceBuffer* audioBuffer = nullptr;
AudioOutputMixerStub* radioStub   = nullptr;

// ---- Flicker SFX WAV ----
AudioGeneratorWAV*    sfxWav      = nullptr;
AudioFileSourceSD*    sfxFile     = nullptr;
AudioOutputMixerStub* sfxStub     = nullptr;
AudioOutputReactive*  reactiveOut = nullptr;

// ---- UI Beep (separate mixer channel; fixed gain) ----        // FIX-C2: moved to Sec4
AudioGeneratorWAV* uiWav = nullptr;
AudioFileSourcePROGMEM* uiFile = nullptr;
AudioOutputMixerStub* uiStub = nullptr;
bool uiBeepPending = false;
uint32_t uiBeepLastMs = 0;
static const uint32_t UI_BEEP_COOLDOWN_MS = 250;
static const float UI_BEEP_GAIN = 0.22f;

// ---------------------------------------------------------------------------
// Audio Server battery characterization and SOC model
// ---------------------------------------------------------------------------
// Cell under test:
// - Generic Chinese 18650 Li-ion cell; printed/rated capacity was not trusted.
// - Calibration applies only to this physical cell and current power path.
//
// Measurement method:
// - INA219 was installed in the battery supply path before downstream loads.
// - Samples were recorded every 60 seconds.
// - Recorded fields: elapsed time, battery-line voltage/current, integrated
//   consumed capacity, Radio state, Tripod mode and Alarm state.
// - Main run duration: 36,420 seconds (10 h 07 min).
// - Integrated useful capacity: 1,278.621 mAh.
// - Average battery-line current: approximately 126.4 mA.
// - Main run started at 4,040 mV under load.
// - Data below 3,000 mV was treated as empty. Two post-depletion restart runs
//   were excluded because voltage briefly recovered and immediately collapsed.
//
// Load profile:
// - Early run: Radio active; observed current mainly 129-141 mA.
// - Later run: Radio off; observed current mainly 113-130 mA.
// - Tripod modes during the run: OFF, FLICKERING and ON.
// - Alarm was inactive.
//
// Model behavior:
// - Voltage is filtered with an integer EMA (1/8 new sample).
// - Percentage is obtained by linear interpolation between empirical anchors.
// - The table uses voltage measured under the tested operating load.
// - >=4040 mV is clamped to 100%; <=3000 mV is clamped to 0%.
// - This estimate is most useful in the middle range and less precise near full.
// - Recalibrate after changing the cell, charger, converters, INA219 position,
//   wiring or representative load profile.
// ---------------------------------------------------------------------------
struct AudioBatterySocPoint {
  uint16_t voltageMv;
  uint8_t percent;
};

static const AudioBatterySocPoint AUDIO_BATTERY_SOC_TABLE[] = {
  { 4040U, 100U },
  { 3976U,  90U },
  { 3952U,  80U },
  { 3908U,  70U },
  { 3860U,  60U },
  { 3824U,  50U },
  { 3788U,  40U },
  { 3736U,  30U },
  { 3652U,  20U },
  { 3520U,  10U },
  { 3356U,   5U },
  { 3124U,   2U },
  { 3000U,   0U }
};

static const size_t AUDIO_BATTERY_SOC_POINT_COUNT =
    sizeof(AUDIO_BATTERY_SOC_TABLE) / sizeof(AUDIO_BATTERY_SOC_TABLE[0]);

static_assert(AUDIO_BATTERY_SOC_POINT_COUNT >= 2U,
              "Battery SOC table requires at least two points");

// ---- INA219 ----
Adafruit_INA219 ina219;
bool     inaAvailable       = false;
bool     inaTelemetryValid  = false;
bool     audioBatterySocValid = false;
uint32_t inaLastSampleMs    = 0;
uint32_t inaLastPrintMs     = 0;
uint16_t inaBusVoltageMv    = 0;
int16_t  inaCurrentMa       = 0;
uint32_t audioBatteryFilteredMvQ3 = 0U;
uint16_t audioBatteryFilteredMv = 0U;
uint8_t  audioBatteryPercent = ROBCO_BATTERY_PERCENT_UNKNOWN;

static const uint32_t INA_SAMPLE_INTERVAL_MS = 5000UL;
static const float INA_MIN_VALID_BUS_V = 1.0f;

#if BATTERY_CALIBRATION_LOGGER_ENABLED
File batteryLogFile;
bool batteryLogReady = false;
uint32_t batteryLogStartMs = 0U;
uint32_t batteryLogLastWriteMs = 0U;
uint32_t batteryIntegrationLastMs = 0U;
double batteryConsumedMah = 0.0;
#endif

// ---- Stage 2.5 global state ----
WorldState  worldState;
SfxRuntime  currentSfx;
bool        sfxFinished = false;

// FIX-Q1: FIFO one-shot ring queue (was 4)
static const uint8_t ONE_SHOT_QUEUE_SIZE = 6;
uint8_t oneShotQueue[ONE_SHOT_QUEUE_SIZE];
uint8_t oneShotHead  = 0;
uint8_t oneShotTail  = 0;
uint8_t oneShotCount = 0;

// ── Stage 3 global state ──────────────────────────────────────
bool                 espNowReady   = false;
RemoteWallLampState  wallLampRemote;
RemoteDoorState     doorRemote;

// True only while door_start.wav owns the existing SFX channel.
// No extra mixer channel or decoder is used.
static bool gDoorAudioMoving = false;

// ============================================================
// ARTISTIC PATTERN DATA
// ============================================================

static const uint32_t blinks[] = {
  6040, 6180, 7080, 7210, 8080, 8180,
  14080,
  20120, 21020, 21150, 22020, 23160
};
static const uint8_t BLINK_CNT = sizeof(blinks) / sizeof(blinks[0]);

struct Slice { uint32_t t0; uint32_t t1; uint8_t mode; };

static const Slice slices[] = {
  {     0,  2000, 1 }, {  2000,  6000, 0 },
  {  6000,  9000, 1 }, {  9000, 14000, 0 },
  { 14000, 14120, 2 }, { 15000, 16000, 3 },
  { 20000, 22130, 1 }, { 22130, 23010, 2 },
  { 23010, 24070, 1 }, { 24070, 25000, 2 },
  { 25000, 30000, 0 }
};
static const uint8_t SLICE_CNT = sizeof(slices) / sizeof(slices[0]);

// ============================================================
// SECTION 5 — HELPERS
// ============================================================

bool endsWithMp3IgnoreCase(const String& name) {
  String s = name; s.toLowerCase(); return s.endsWith(".mp3");
}

void sortPlaylist() {
  for (size_t i = 1; i < playlistCount; i++) {
    String key = playlist[i]; int j = (int)i - 1;
    while (j >= 0 && playlist[j] > key) { playlist[j+1] = playlist[j]; j--; }
    playlist[j+1] = key;
  }
}

void printPlaylist() {
  Serial.print("[AUDIO] Tracks loaded: "); Serial.println(playlistCount);
  for (size_t i = 0; i < playlistCount; i++) {
    Serial.print(" ["); Serial.print(i); Serial.print("] ");
    Serial.println(playlist[i]);
  }
}

static uint8_t audioBatteryPercentFromVoltage(uint16_t voltageMv) {
  if (voltageMv >= AUDIO_BATTERY_SOC_TABLE[0].voltageMv) {
    return AUDIO_BATTERY_SOC_TABLE[0].percent;
  }

  const size_t last = AUDIO_BATTERY_SOC_POINT_COUNT - 1U;
  if (voltageMv <= AUDIO_BATTERY_SOC_TABLE[last].voltageMv) {
    return AUDIO_BATTERY_SOC_TABLE[last].percent;
  }

  for (size_t i = 0U; i < last; ++i) {
    const AudioBatterySocPoint& high = AUDIO_BATTERY_SOC_TABLE[i];
    const AudioBatterySocPoint& low = AUDIO_BATTERY_SOC_TABLE[i + 1U];

    if (voltageMv <= high.voltageMv && voltageMv >= low.voltageMv) {
      const uint32_t voltageSpan =
          (uint32_t)high.voltageMv - (uint32_t)low.voltageMv;
      const uint32_t percentSpan =
          (uint32_t)high.percent - (uint32_t)low.percent;
      const uint32_t voltageAboveLow =
          (uint32_t)voltageMv - (uint32_t)low.voltageMv;

      if (voltageSpan == 0U) return low.percent;

      const uint32_t interpolated =
          (uint32_t)low.percent +
          ((voltageAboveLow * percentSpan + voltageSpan / 2U) / voltageSpan);

      return (uint8_t)constrain((int)interpolated, 0, 100);
    }
  }

  return ROBCO_BATTERY_PERCENT_UNKNOWN;
}

void serviceInaTelemetry();

void serviceInaTelemetry() {
  if (!inaAvailable) {
    inaTelemetryValid = false;
    audioBatterySocValid = false;
    audioBatteryPercent = ROBCO_BATTERY_PERCENT_UNKNOWN;
    return;
  }

  const uint32_t now = millis();
  if (inaLastSampleMs != 0U &&
      (uint32_t)(now - inaLastSampleMs) < INA_SAMPLE_INTERVAL_MS) {
    return;
  }
  inaLastSampleMs = now;

  const float busV = ina219.getBusVoltage_V();
  const float currentMa = ina219.getCurrent_mA();

  if (!isfinite(busV) ||
      !isfinite(currentMa) ||
      busV < INA_MIN_VALID_BUS_V) {
    inaTelemetryValid = false;
    audioBatterySocValid = false;
    inaBusVoltageMv = 0U;
    inaCurrentMa = 0;
    audioBatteryFilteredMvQ3 = 0U;
    audioBatteryFilteredMv = 0U;
    audioBatteryPercent = ROBCO_BATTERY_PERCENT_UNKNOWN;
    return;
  }

  const long busMv = lroundf(busV * 1000.0f);
  const long currentRounded = lroundf(currentMa);

  inaBusVoltageMv = (uint16_t)constrain(busMv, 0L, 65535L);
  inaCurrentMa = (int16_t)constrain(currentRounded, -32768L, 32767L);
  inaTelemetryValid = true;

  if (audioBatteryFilteredMvQ3 == 0U) {
    audioBatteryFilteredMvQ3 = (uint32_t)inaBusVoltageMv * 8U;
  } else {
    audioBatteryFilteredMvQ3 =
        (audioBatteryFilteredMvQ3 * 7U +
         (uint32_t)inaBusVoltageMv * 8U + 4U) / 8U;
  }

  audioBatteryFilteredMv =
      (uint16_t)((audioBatteryFilteredMvQ3 + 4U) / 8U);
  audioBatteryPercent =
      audioBatteryPercentFromVoltage(audioBatteryFilteredMv);
  audioBatterySocValid =
      (audioBatteryPercent != ROBCO_BATTERY_PERCENT_UNKNOWN);

  if (inaLastPrintMs == 0U ||
      (uint32_t)(now - inaLastPrintMs) >= INA_INTERVAL_MS) {
    inaLastPrintMs = now;
    Serial.print("[INA] Bus: ");
    Serial.print(busV, 3);
    Serial.print(" V | Cur: ");
    Serial.print(currentMa, 1);
    Serial.print(" mA | Filtered: ");
    Serial.print(audioBatteryFilteredMv);
    Serial.print(" mV | Battery: ");
    if (audioBatterySocValid) {
      Serial.print(audioBatteryPercent);
      Serial.println("%");
    } else {
      Serial.println("UNKNOWN");
    }
  }
}

#if BATTERY_CALIBRATION_LOGGER_ENABLED

static const char* batteryTripodModeLabel() {
  switch (currentLightMode) {
    case LightMode::OFF:        return "OFF";
    case LightMode::FLICKERING: return "FLICKERING";
    case LightMode::ON:         return "ON";
    default:                    return "UNKNOWN";
  }
}

bool beginBatteryCalibrationLog() {
  if (batteryLogFile) {
    batteryLogFile.close();
  }

  const bool fileExists = SD.exists(BATTERY_LOG_FILE);
  batteryLogFile = SD.open(BATTERY_LOG_FILE, FILE_APPEND);
  if (!batteryLogFile) {
    batteryLogReady = false;
    Serial.println("[BATLOG] ERROR: Cannot open /battery_test.csv");
    return false;
  }

  if (!fileExists || batteryLogFile.size() == 0U) {
    batteryLogFile.println(
      "elapsed_s,voltage_mV,current_mA,consumed_mAh,radio_on,tripod_mode,alarm_active"
    );
    batteryLogFile.flush();
  }

  batteryLogStartMs = millis();
  batteryLogLastWriteMs = 0U;
  batteryIntegrationLastMs = batteryLogStartMs;
  batteryConsumedMah = 0.0;
  batteryLogReady = true;

  Serial.println("[BATLOG] Battery calibration log started: /battery_test.csv");
  return true;
}


void serviceBatteryCalibrationLog() {
  if (!batteryLogReady || !batteryLogFile) return;

  const uint32_t now = millis();

  if (batteryIntegrationLastMs == 0U) {
    batteryIntegrationLastMs = now;
  }

  const uint32_t integrationDeltaMs =
      (uint32_t)(now - batteryIntegrationLastMs);

  if (integrationDeltaMs > 0U) {
    batteryIntegrationLastMs = now;

    if (inaTelemetryValid && inaCurrentMa > 0) {
      batteryConsumedMah +=
          (double)inaCurrentMa * (double)integrationDeltaMs / 3600000.0;
    }
  }

  if (batteryLogLastWriteMs != 0U &&
      (uint32_t)(now - batteryLogLastWriteMs) < BATTERY_LOG_INTERVAL_MS) {
    return;
  }
  batteryLogLastWriteMs = now;

  if (!inaTelemetryValid) {
    Serial.println("[BATLOG] Sample skipped: INA219 telemetry invalid");
    return;
  }

  const uint32_t elapsedSeconds =
      (uint32_t)(now - batteryLogStartMs) / 1000UL;

  batteryLogFile.print(elapsedSeconds);
  batteryLogFile.print(',');
  batteryLogFile.print(inaBusVoltageMv);
  batteryLogFile.print(',');
  batteryLogFile.print(inaCurrentMa);
  batteryLogFile.print(',');
  batteryLogFile.print(batteryConsumedMah, 3);
  batteryLogFile.print(',');
  batteryLogFile.print(isRadioOn ? 1 : 0);
  batteryLogFile.print(',');
  batteryLogFile.print(batteryTripodModeLabel());
  batteryLogFile.print(',');
  batteryLogFile.println(isEmergencyMode ? 1 : 0);

  // One flush per minute protects the final discharge samples if power drops.
  batteryLogFile.flush();

  Serial.print("[BATLOG] t=");
  Serial.print(elapsedSeconds);
  Serial.print("s V=");
  Serial.print(inaBusVoltageMv);
  Serial.print("mV I=");
  Serial.print(inaCurrentMa);
  Serial.print("mA used=");
  Serial.print(batteryConsumedMah, 3);
  Serial.println("mAh");
}

#endif

inline uint8_t rnd8(uint8_t a, uint8_t b) {
  if (b <= a) return a;
  return (uint8_t)(a + random((int32_t)(b - a) + 1));
}
inline uint8_t scaleGlobal(uint8_t value) {
  uint16_t s = (uint16_t)value * GLOBAL_BRIGHTNESS / 100;
  return (s > 255) ? 255 : (uint8_t)s;
}
inline uint8_t getZoneMul(uint32_t t) {
  if (t < 2000) return ZONE_MUL_A;
  if (t >= 6000 && t < 9000)  return ZONE_MUL_B;
  if (t >= 20000 && t < 25000) return ZONE_MUL_D;
  return 100;
}
inline uint8_t applyZone(uint8_t value, uint32_t t) {
  uint16_t s = (uint16_t)scaleGlobal(value) * getZoneMul(t) / 100;
  return (s > 255) ? 255 : (uint8_t)s;
}
inline uint8_t baseWithDrop(uint8_t dropMin, uint8_t dropMax) {
  uint8_t  drop  = rnd8(dropMin, dropMax);
  uint16_t level = (uint16_t)BASE_PWM * (100 - drop) / 100;
  return (level > 255) ? 255 : (uint8_t)level;
}

void resetFlickerVisualState() {
  flickerEngine.running          = true;
  flickerEngine.startMs          = millis();
  flickerEngine.blinkIdx         = 0;
  flickerEngine.forcedDipUntilMs = 0;
  flickerEngine.forcedDipPwm     = BASE_PWM;
  flickerEngine.smoothedPwm      = (float)BASE_PWM;
  flickerEngine.currentPwm       = BASE_PWM;
  flickerEngine.lastDebugMs      = 0;
  flickerEngine.lastPatternStepMs = 0;
  flickerEngine.cachedPatternPwm = BASE_PWM;
  flickerEngine.patternPrimed    = false;
}

// ============================================================
// SECTION 6 — LIGHT CONTROL
// ============================================================

// FIX-C1: Forward declarations
bool    startFlickerSfx();
void    stopFlickerSfx();
bool    restartCurrentSfxLoop();
uint8_t computeHybridPwm();
void    emitLocalEvent(EventSource src, EventAction act, uint8_t payload = 0);
static void handleDoorRx(const RxEnvelope& env);  // D-S5

void applyLightMode(LightMode newMode) {
  currentLightMode = newMode;
  isMainLightOn    = (newMode != LightMode::OFF);

  switch (currentLightMode) {
    case LightMode::OFF:
      flickerEngine.running = false;
      ledcWrite(PIN_LED_MAIN, PWM_DUTY_OFF);
      emitLocalEvent(SRC_TRIPOD, ACT_OFF);
      Serial.println("[LIGHT] Mode: OFF");
      break;
    case LightMode::FLICKERING:
      Serial.println("[LIGHT] Mode: FLICKERING");
      resetFlickerVisualState();
      if (reactiveOut) reactiveOut->resetAmplitude();
      emitLocalEvent(SRC_TRIPOD, ACT_ON);
      break;
    case LightMode::ON:
      flickerEngine.running = false;
      ledcWrite(PIN_LED_MAIN, scaleGlobal(PWM_DUTY_ON));
      emitLocalEvent(SRC_TRIPOD, ACT_OFF);
      Serial.println("[LIGHT] Mode: ON");
      break;
  }
}

void cycleLightMode() {
  switch (currentLightMode) {
    case LightMode::OFF:       applyLightMode(LightMode::FLICKERING); break;
    case LightMode::FLICKERING: applyLightMode(LightMode::ON);        break;
    case LightMode::ON:        applyLightMode(LightMode::OFF);        break;
  }
}

void setMainLight(bool on)       { applyLightMode(on ? LightMode::ON : LightMode::OFF); }
void setRadioBacklight(bool on)  { digitalWrite(PIN_LED_RADIO, on ? HIGH : LOW); }

void serviceInaTelemetry();
#if BATTERY_CALIBRATION_LOGGER_ENABLED
bool beginBatteryCalibrationLog();
void serviceBatteryCalibrationLog();
#endif

//Added for dooe control in 4.1.0
uint8_t findEventMapIdx(EventSource src, EventAction act);
static bool startDoorSfxFile(const char* path, bool movingPhase);
static void startDoorAudioSequence();
static void finishDoorAudioSequence(const char* reason);
static void cancelDoorAudioForAlarm();
static void handleDoorTransportEvent(uint8_t wireAction);

// ============================================================
// SECTION 7 — AUDIO CONTROL
// ============================================================

void stopAudio() {
  if (mp3  && mp3->isRunning())  mp3->stop();
  if (radioStub) radioStub->stop();
  if (audioBuffer) { delete audioBuffer; audioBuffer = nullptr; }
  if (audioFile)   { audioFile->close(); delete audioFile; audioFile = nullptr; }
}

void stopFlickerSfx() {
  if (sfxWav && sfxWav->isRunning()) sfxWav->stop();
  if (sfxStub) sfxStub->stop();
  if (sfxFile && sfxFile->isOpen()) sfxFile->close();
  if (reactiveOut) reactiveOut->resetAmplitude();
  flickerEngine.forcedDipUntilMs = 0;
  flickerEngine.forcedDipPwm     = BASE_PWM;
}

// ---- UI Beep helpers (does NOT interrupt current SFX) ----

static inline void triggerUiBeep() {
  const uint32_t now = millis();
  if ((now - uiBeepLastMs) < UI_BEEP_COOLDOWN_MS) return;
  uiBeepPending = true;
}

static void startUiBeep() {
  if (!uiWav || !uiStub) return;
  if (uiWav->isRunning()) return;

  if (uiFile) { delete uiFile; uiFile = nullptr; }
  uiFile = new AudioFileSourcePROGMEM(ui_beep_data, ui_beep_data_len);
  if (!uiFile) {
    Serial.println("[UI]  PROGMEM beep alloc failed.");
    uiBeepPending = false;
    return;
  }

  uiStub->SetGain(UI_BEEP_GAIN);
  if (!uiWav->begin(uiFile, uiStub)) {
    Serial.println("[UI] Beep decoder failed.");
    delete uiFile;
    uiFile = nullptr;
    uiBeepPending = false;
    return;
  }

  uiBeepLastMs = millis();
}

static void serviceUiBeep() {
  if (!uiWav || !uiStub) { uiBeepPending = false; return; }
  if (uiBeepPending && !uiWav->isRunning()) {
    uiBeepPending = false;
    startUiBeep();
  }

  if (uiWav->isRunning()) {
    if (!uiWav->loop()) {
      uiWav->stop();
      if (uiFile) { delete uiFile; uiFile = nullptr; }
    }
  }
}

// CHANGE-V1: quantizeVolume() called on NVS load (setup) AND on button press.
// setVolume() / setSfxVolume() early-return when quantized value unchanged.
void setVolume(float newVolume) {
  float clamped = constrain(newVolume, 0.0f, 1.0f);

  if (newVolume < 0.0f && fabsf(currentVolume) < 0.001f) {
    Serial.println("[AUDIO] Volume already at minimum (0%).");
    return;
  }
  if (newVolume > 1.0f && fabsf(currentVolume - 1.0f) < 0.001f) {
    Serial.println("[AUDIO] Volume already at maximum (100%).");
    return;
  }

  newVolume = quantizeVolume(clamped, VOLUME_STEP);
  if (fabsf(newVolume - currentVolume) < 0.001f) return;

  currentVolume = newVolume;
  if (radioStub) radioStub->SetGain(currentVolume);

  volumeDirty        = true;
  lastVolumeChangeMs = millis();
  Serial.print("[AUDIO] Volume: "); Serial.print(pct(currentVolume)); Serial.println("%");
  triggerUiBeep();
}

void setSfxVolume(EventSource src, float newVolume) {
  if (src == SRC_NONE || (uint8_t)src >= SRC_COUNT) return;
  float clamped = constrain(newVolume, 0.0f, 1.0f);

  if (newVolume < 0.0f && fabsf(sfxVolumes[src]) < 0.001f) {
    Serial.println("[SFX] Volume already at minimum (0%).");
    return;
  }
  if (newVolume > 1.0f && fabsf(sfxVolumes[src] - 1.0f) < 0.001f) {
    Serial.println("[SFX] Volume already at maximum (100%).");
    return;
  }

  float q = quantizeVolume(clamped, VOLUME_STEP);
  if (fabsf(q - sfxVolumes[src]) < 0.001f) return;
  sfxVolumes[src]   = q;
  sfxVolDirty[src]  = true;
  sfxVolChangeMs[src] = millis();

  if (currentSfx.active && currentSfx.mapIndex != SFX_IDX_NONE) {
    const EventMapEntry& cur = EVENT_MAP[currentSfx.mapIndex];
    if (cur.source == src && sfxStub) sfxStub->SetGain(sfxVolumes[src]);
  }

  Serial.print("[SFX] "); Serial.print(srcName(src));
  Serial.print(" vol: "); Serial.print(pct(sfxVolumes[src])); Serial.println("%");
  triggerUiBeep();
}

bool tryStartTrack(int index) {
  if (!mp3 || !radioStub) return false;
  if (playlistCount == 0 || index < 0 || index >= (int)playlistCount) return false;

  stopAudio();
  currentTrackIndex = index;

  audioFile = new AudioFileSourceSD(playlist[currentTrackIndex].c_str());
  if (!audioFile || !audioFile->isOpen()) {
    Serial.print("[ERROR] Cannot open track: "); Serial.println(playlist[currentTrackIndex]);
    if (audioFile) { delete audioFile; audioFile = nullptr; }
    return false;
  }
  audioBuffer = new AudioFileSourceBuffer(audioFile, AUDIO_BUFFER_SIZE);
  if (!audioBuffer) {
    Serial.println("[ERROR] Failed to allocate audio buffer."); stopAudio(); return false;
  }
  if (!mp3->begin(audioBuffer, radioStub)) {
    Serial.println("[ERROR] MP3 decoder failed to start."); stopAudio(); return false;
  }
  Serial.print("[AUDIO] Playing ["); Serial.print(currentTrackIndex + 1);
  Serial.print("/"); Serial.print(playlistCount); Serial.print("] ");
  Serial.println(playlist[currentTrackIndex]);
  return true;
}

bool startTrackWithFallback(int preferredIndex) {
  if (playlistCount == 0) return false;
  preferredIndex = constrain(preferredIndex, 0, (int)playlistCount - 1);
  for (size_t offset = 0; offset < playlistCount; offset++) {
    int idx = (preferredIndex + (int)offset) % (int)playlistCount;
    if (tryStartTrack(idx)) return true;
  }
  Serial.println("[ERROR] No playable tracks found."); return false;
}

bool playNextTrack() {
  if (playlistCount == 0) return false;
  return startTrackWithFallback((currentTrackIndex + 1) % (int)playlistCount);
}
bool playPreviousTrack() {
  if (playlistCount == 0) return false;
  int prev = currentTrackIndex - 1;
  if (prev < 0) prev = (int)playlistCount - 1;
  return startTrackWithFallback(prev);
}

bool startFlickerSfx() {
  if (!sfxWav || !reactiveOut || !sfxStub) {
    Serial.println("[ERROR] Flicker SFX pipeline not initialized."); return false;
  }
  if (sfxWav->isRunning()) sfxWav->stop();
  sfxStub->stop();

  if (!sfxFile) { sfxFile = new AudioFileSourceSD(); }
  if (!sfxFile) { Serial.println("[ERROR] sfxFile alloc failed."); return false; }
  if (sfxFile->isOpen()) sfxFile->close();
  if (!sfxFile->open(SFX_FILE)) {
    Serial.print("[ERROR] Cannot open SFX file: "); Serial.println(SFX_FILE); return false;
  }
  reactiveOut->resetAmplitude();
  if (sfxStub) sfxStub->SetGain(sfxVolumes[SRC_TRIPOD]);  // FIX-V1

  if (!sfxWav->begin(sfxFile, reactiveOut)) {
    Serial.println("[ERROR] WAV decoder failed to start."); sfxFile->close(); sfxStub->stop(); return false;
  }
  resetFlickerVisualState();
  Serial.println("[SFX] Flicker SFX started."); return true;
}

// FIX3+FIX4: Universal seek-based loop restart for ALL persistent SFX sources.
bool restartCurrentSfxLoop() {
  if (!sfxWav || !sfxFile || !sfxFile->isOpen()) return false;
  sfxWav->stop();
  if (sfxStub) sfxStub->stop();
  if (!sfxFile->seek(0, SEEK_SET)) {
    Serial.println("[WARNING] SFX seek(0) failed — will reopen via startSfxChannel."); return false;
  }
  if (reactiveOut) reactiveOut->resetAmplitude();
  if (!sfxWav->begin(sfxFile, reactiveOut)) {
    Serial.println("[WARNING] SFX restart after seek failed — will reopen."); return false;
  }
  if (currentSfx.mapIndex != SFX_IDX_NONE &&
      EVENT_MAP[currentSfx.mapIndex].source == SRC_TRIPOD) resetFlickerVisualState();
  Serial.println("[SFX] Loop restarted via seek."); return true;
}

bool loadRadioPlaylist(const char* dirPath) {
  playlistCount = 0;
  File dir = SD.open(dirPath);
  if (!dir || !dir.isDirectory()) {
    Serial.print("[ERROR] Cannot open dir: "); Serial.println(dirPath);
    if (dir) dir.close(); return false;
  }
  File entry = dir.openNextFile();
  while (entry) {
    if (!entry.isDirectory()) {
      String fileName = String(entry.name());
      if (!fileName.startsWith("._") && !fileName.startsWith(".")) {
        if (endsWithMp3IgnoreCase(fileName) && playlistCount < MAX_TRACKS) {
          String fullPath = String(dirPath);
          if (!fullPath.endsWith("/")) fullPath += "/";
          fullPath += fileName;
          playlist[playlistCount++] = fullPath;
        }
      }
    }
    entry.close(); entry = dir.openNextFile();
  }
  dir.close();
  if (playlistCount == 0) { Serial.println("[WARNING] No MP3 files found."); return false; }
  sortPlaylist(); printPlaylist(); return true;
}

// ---- Stage 2.5 SFX channel wrappers ----

void stopSfxChannel() { stopFlickerSfx(); currentSfx = SfxRuntime(); }

void startSfxChannel(uint8_t mapIdx) {
  if (mapIdx == SFX_IDX_NONE) return;
  const EventMapEntry& e = EVENT_MAP[mapIdx];
  stopSfxChannel();

  bool ok = false;
  if (e.source == SRC_TRIPOD) {
    ok = startFlickerSfx();
  } else {
    if (!sfxWav || !reactiveOut) { Serial.println("[ERROR] SFX pipeline not ready."); return; }
    if (sfxWav->isRunning()) sfxWav->stop();
    if (sfxStub) sfxStub->stop();
    if (!sfxFile) { sfxFile = new AudioFileSourceSD(); }
    if (!sfxFile) { Serial.println("[ERROR] sfxFile alloc failed (OOM)."); return; }
    if (sfxFile->isOpen()) sfxFile->close();
    if (!sfxFile->open(e.sfxFile)) {
      Serial.print("[ERROR] Cannot open SFX: "); Serial.println(e.sfxFile); return;
    }
    reactiveOut->resetAmplitude();
    // FIX-V1: per-entry gain; CHANGE-V2: lamp_off shares SRC_WALL_LAMP volume
    float gain = (((uint8_t)e.source < SRC_COUNT) ? sfxVolumes[e.source] : sfxVolumes[SRC_TRIPOD]);
    if (sfxStub) sfxStub->SetGain(gain);
    if (!sfxWav->begin(sfxFile, reactiveOut)) {
      Serial.println("[ERROR] WAV decoder failed."); sfxFile->close(); return;
    }
    ok = true;
    Serial.print("[SFX] Started: "); Serial.println(e.sfxFile);
  }
  if (ok) {
    currentSfx.active   = true;
    currentSfx.isLoop   = e.sfxLoop;
    currentSfx.isOneShot = (e.kind == EVT_ONESHOT);
    currentSfx.mapIndex = mapIdx;
    currentSfx.priority = e.priority;
  }
}

static bool startDoorSfxFile(const char* path, bool movingPhase) {
  if (path == nullptr || !sfxWav || !reactiveOut || !sfxStub) {
    Serial.println("[DOOR SFX] Pipeline not ready.");
    gDoorAudioMoving = false;
    return false;
  }

  // Door uses the existing single SFX channel. Immediate stop is required so
  // door_end.wav never waits behind door_start.wav.
  stopSfxChannel();

  if (!sfxFile) sfxFile = new AudioFileSourceSD();
  if (!sfxFile) {
    Serial.println("[DOOR SFX] sfxFile allocation failed.");
    gDoorAudioMoving = false;
    return false;
  }
  if (sfxFile->isOpen()) sfxFile->close();
  if (!sfxFile->open(path)) {
    Serial.print("[DOOR SFX] Cannot open: ");
    Serial.println(path);
    gDoorAudioMoving = false;
    return false;
  }

  reactiveOut->resetAmplitude();
  sfxStub->SetGain(sfxVolumes[SRC_DOOR]);
  if (!sfxWav->begin(sfxFile, reactiveOut)) {
    Serial.print("[DOOR SFX] WAV decoder failed: ");
    Serial.println(path);
    sfxFile->close();
    sfxStub->stop();
    gDoorAudioMoving = false;
    return false;
  }

  const uint8_t mapIdx = findEventMapIdx(
    SRC_DOOR,
    movingPhase ? ACT_TRIGGER : ACT_OFF
  );
  if (mapIdx == SFX_IDX_NONE) {
    Serial.println("[DOOR SFX] EVENT_MAP entry missing.");
    sfxWav->stop();
    sfxFile->close();
    sfxStub->stop();
    gDoorAudioMoving = false;
    return false;
  }

  currentSfx.active = true;
  currentSfx.isLoop = false;
  currentSfx.isOneShot = true;
  currentSfx.mapIndex = mapIdx;
  currentSfx.priority = 3U;
  gDoorAudioMoving = movingPhase;

  Serial.print("[DOOR SFX] Started: ");
  Serial.println(path);
  return true;
}

static void startDoorAudioSequence() {
  if (worldState.alarmActive || isEmergencyMode) {
    Serial.println("[DOOR SFX] Start suppressed: alarm active.");
    gDoorAudioMoving = false;
    return;
  }

  startDoorSfxFile(DOOR_START_FILE, true);
}

static void finishDoorAudioSequence(const char* reason) {
  if (worldState.alarmActive || isEmergencyMode) {
    // An end event received during alarm must not interrupt alarm_loop.wav.
    gDoorAudioMoving = false;
    Serial.println("[DOOR SFX] End suppressed: alarm active.");
    return;
  }

  Serial.print("[DOOR SFX] Finish event: ");
  Serial.println(reason ? reason : "UNKNOWN");

  // Intentionally start end sound even if start sound already ended. The
  // transport event is the source of truth for physical stop/impact.
  startDoorSfxFile(DOOR_END_FILE, false);
}

static void cancelDoorAudioForAlarm() {
  if (!gDoorAudioMoving &&
      !(currentSfx.active && currentSfx.mapIndex != SFX_IDX_NONE &&
        EVENT_MAP[currentSfx.mapIndex].source == SRC_DOOR)) {
    return;
  }

  stopSfxChannel();
  gDoorAudioMoving = false;
  Serial.println("[DOOR SFX] Cancelled by alarm priority.");
}

static void handleDoorTransportEvent(uint8_t wireAction) {
  switch (wireAction) {
    case ESPNOW_DOOR_ACT_OPEN:
      Serial.println("[DOOR] OPEN -> door_start.wav");
      startDoorAudioSequence();
      return;

    case ESPNOW_DOOR_ACT_CLOSE:
      Serial.println("[DOOR] CLOSE -> door_start.wav");
      startDoorAudioSequence();
      return;

    case ESPNOW_DOOR_ACT_OPENED:
      finishDoorAudioSequence("OPENED");
      return;

    case ESPNOW_DOOR_ACT_CLOSED:
      finishDoorAudioSequence("CLOSED");
      return;

    case ESPNOW_DOOR_ACT_STOPPED:
      finishDoorAudioSequence("STOPPED");
      return;

    default:
      return;
  }
}


// ============================================================
// SECTION 4.5 — STAGE 2.5: EVENT ENGINE
// ============================================================

void enqueueOneShot(uint8_t idx) {
  if (idx == SFX_IDX_NONE) return;
  if (oneShotCount >= ONE_SHOT_QUEUE_SIZE) {
    Serial.println("[WARNING] One-shot queue full — dropping oldest.");
    oneShotHead = (oneShotHead + 1) % ONE_SHOT_QUEUE_SIZE; oneShotCount--;
  }
  oneShotQueue[oneShotTail] = idx;
  oneShotTail = (oneShotTail + 1) % ONE_SHOT_QUEUE_SIZE;
  oneShotCount++;
}

bool dequeueOneShot(uint8_t& idx) {
  if (oneShotCount == 0) return false;
  idx = oneShotQueue[oneShotHead];
  oneShotHead = (oneShotHead + 1) % ONE_SHOT_QUEUE_SIZE;
  oneShotCount--;
  return true;
}

uint8_t findEventMapIdx(EventSource src, EventAction act) {
  for (uint8_t i = 0; i < EVENT_MAP_SIZE; i++)
    if (EVENT_MAP[i].source == src && EVENT_MAP[i].action == act) return i;
  return SFX_IDX_NONE;
}

void ingestEvent(const DioramaEventMsg& msg) {

  if (msg.source == SRC_WALL_LAMP) {

    if (msg.action == ACT_ON) {

      if (msg.payload == LAMP_PAYLOAD_WARM) {
        // ── ALARM → WARM ─────────────────────────────────────
        bool wasAlarm = worldState.alarmActive;
        if (wasAlarm) {
          worldState.alarmActive = false;
          isEmergencyMode        = false;
          stopSfxChannel();
          // CRIT-4: restore radio only if it was ON before alarm
          if (preEmergencyState.wasRadioOn) {
            if (playlistCount > 0) {
              currentTrackIndex = constrain(preEmergencyState.trackIndex, 0, (int)playlistCount - 1);
              setRadio(true);
              Serial.println("[ALARM] -> [WARM]. Alarm cleared, radio restored.");
            } else {
              Serial.println("[ALARM] -> [WARM]. Alarm cleared, playlist empty, radio stays OFF.");
            }
          } else {
            Serial.println("[ALARM] -> [WARM]. Alarm cleared, radio stays OFF.");
          }
        }
        uint8_t idx = findEventMapIdx(SRC_WALL_LAMP, ACT_ON);
        enqueueOneShot(idx);
        Serial.println("[WALLLAMP] WARM -> wall_lamp.WAV queued.");

      } else if (msg.payload == LAMP_PAYLOAD_ALARM) {
        // ── → ALARM ──────────────────────────────────────────
        if (!worldState.alarmActive) {
          cancelDoorAudioForAlarm();
          preEmergencyState = RadioSnapshot{ isRadioOn, currentTrackIndex };
          isEmergencyMode   = true;
          if (isRadioOn) setRadio(false);
          worldState.alarmActive = true;
          Serial.println("[ALARM] ON — radio muted, snapshot saved.");
        }
      }

    } else {  // ACT_OFF

      // ── ALARM → OFF  (or watchdog / normal OFF) ───────────
      bool wasAlarm = worldState.alarmActive;
      if (wasAlarm) {
        worldState.alarmActive = false;
        isEmergencyMode        = false;
        stopSfxChannel();
        // CRIT-4: restore radio only if it was ON before alarm
        if (preEmergencyState.wasRadioOn) {
          if (playlistCount > 0) {
            currentTrackIndex = constrain(preEmergencyState.trackIndex, 0, (int)playlistCount - 1);
            setRadio(true);
            Serial.println("[ALARM] -> [OFF]. Alarm cleared, radio restored.");
          } else {
            Serial.println("[ALARM] -> [OFF]. Alarm cleared, playlist empty, radio stays OFF.");
          }
        } else {
          Serial.println("[ALARM] -> [OFF]. Alarm cleared, radio stays OFF.");
        }
      }

      // Queue lamp_off.WAV only on real button OFF press (not watchdog timeout)
      if (msg.payload == LAMP_PAYLOAD_OFF && !wasAlarm) {
        uint8_t idx = findEventMapIdx(SRC_WALL_LAMP, ACT_OFF);
        enqueueOneShot(idx);
        Serial.println("[WALLLAMP] OFF -> lamp_off.WAV queued.");
      }
    }
    return;
  }

  // ── All other sources ────────────────────────────────────
  uint8_t idx = findEventMapIdx(msg.source, msg.action);
  if (idx != SFX_IDX_NONE && EVENT_MAP[idx].kind == EVT_ONESHOT) {
    enqueueOneShot(idx); return;
  }

  switch (msg.source) {
    case SRC_TRIPOD: worldState.tripodActive = (msg.action == ACT_ON); break;
    case SRC_ALARM:
      if (msg.action == ACT_ON) cancelDoorAudioForAlarm();
      worldState.alarmActive = (msg.action == ACT_ON);
      break;
    default: break;
  }
}

void emitLocalEvent(EventSource src, EventAction act, uint8_t payload) {
  DioramaEventMsg msg{ src, act, payload };
  ingestEvent(msg);
}

uint8_t resolveAmbientLoop() {
  uint8_t bestIdx  = SFX_IDX_NONE;
  uint8_t bestPrio = 0;
  auto tryEntry = [&](EventSource src, EventAction act) {
    uint8_t i = findEventMapIdx(src, act);
    if (i == SFX_IDX_NONE) return;
    if (EVENT_MAP[i].priority > bestPrio) { bestPrio = EVENT_MAP[i].priority; bestIdx = i; }
  };
  if (worldState.tripodActive) tryEntry(SRC_TRIPOD, ACT_ON);
  // FIX-U7: wallLampActive removed — wall lamp is one-shot, not ambient
  if (worldState.alarmActive)  tryEntry(SRC_ALARM,  ACT_ON);
  return bestIdx;
}

void applyResolvedAudio() {
  if (currentSfx.active && currentSfx.isOneShot) return;

  uint8_t oneShotIdx = SFX_IDX_NONE;
  if (dequeueOneShot(oneShotIdx)) {
    // FIX-U6: Do not interrupt high-priority persistent SFX (alarm, prio=4)
    // with lower-or-equal-priority one-shot (wall lamp, prio=2).
    if (currentSfx.active && !currentSfx.isOneShot &&
        currentSfx.priority >= EVENT_MAP[oneShotIdx].priority) {
      enqueueOneShot(oneShotIdx);  // defer — retry after alarm clears
    } else {
      stopSfxChannel();
      startSfxChannel(oneShotIdx);
    }
    return;
  }

  uint8_t desired = resolveAmbientLoop();

  if (desired == SFX_IDX_NONE) {
    if (currentSfx.active && currentSfx.isLoop) stopSfxChannel();
    return;
  }
  if (currentSfx.active && currentSfx.isLoop && currentSfx.mapIndex == desired) return;

  // FIX-B2 (v3.6 real fix): 2-second retry backoff tracked only on failed starts.
  static uint32_t lastFailMs     = 0;
  static uint8_t  lastFailedIdx  = SFX_IDX_NONE;
  const  uint32_t now            = millis();

  if (desired == lastFailedIdx && (now - lastFailMs) < 2000) return;

  stopSfxChannel();
  startSfxChannel(desired);

  if (currentSfx.active && currentSfx.mapIndex == desired) {
    // Success — clear throttle
    lastFailedIdx = SFX_IDX_NONE;
    lastFailMs    = 0;
  } else {
    // Failure — arm 2s throttle
    lastFailedIdx = desired;
    lastFailMs    = now;
    Serial.print("[SFX] Start failed idx="); Serial.print(desired);
    Serial.println(" — retry in 2s.");
  }
}

// ============================================================
// HYBRID FLICKER ENGINE (unchanged from v1.4)
// ============================================================

uint8_t patSmooth(uint32_t t) {
  int32_t j = (int32_t)BASE_PWM + (int32_t)rnd8(0,16) - 8;
  if (random(0, 20) == 0) j = rnd8((uint8_t)(BASE_PWM * 0.70f), (uint8_t)(BASE_PWM * 0.85f));
  return applyZone((uint8_t)constrain(j, 0, 255), t);
}
uint8_t patStrong(uint32_t t) {
  if (random(0, 5) == 0) return applyZone(rnd8(5, 40), t);
  int32_t j = (int32_t)baseWithDrop(25, 40) + (int32_t)rnd8(0, 110) - 80;
  return applyZone((uint8_t)constrain(j, 0, 255), t);
}
uint8_t patDense(uint32_t t) {
  if (random(0, 4) == 0) return applyZone(rnd8(0, 30), t);
  int32_t j = (int32_t)baseWithDrop(30, 45) + (int32_t)rnd8(0, 105) - 90;
  return applyZone((uint8_t)constrain(j, 0, 255), t);
}
uint8_t patChaos(uint32_t t) {
  if (random(0, 3) == 0) return applyZone(0, t);
  return applyZone(rnd8(0, baseWithDrop(40, 55)), t);
}

uint8_t getPatternPwmRaw(uint32_t t) {
  if (flickerEngine.blinkIdx < BLINK_CNT) {
    const uint32_t bt = blinks[flickerEngine.blinkIdx];
    if (t >= bt - PRE_DIP_MS  && t < bt)                         return applyZone(rnd8(DIP_MIN_L, DIP_MAX_L), t);
    if (t >= bt                && t < bt + BLINK_MS)              return 0;
    if (t >= bt + BLINK_MS    && t < bt + BLINK_MS + POST_DIP_MS) return applyZone(rnd8(DIP_MIN_L, DIP_MAX_L), t);
    if (t >= bt + BLINK_MS + POST_DIP_MS) flickerEngine.blinkIdx++;
  }
  uint8_t mode = 0;
  for (uint8_t i = 0; i < SLICE_CNT; i++)
    if (t >= slices[i].t0 && t < slices[i].t1) { mode = slices[i].mode; break; }
  switch (mode) {
    case 1: return patStrong(t);
    case 2: return patDense(t);
    case 3: return patChaos(t);
    default: return patSmooth(t);
  }
}

uint8_t getPatternPwmStepped(uint32_t now, uint32_t t) {
  if (!flickerEngine.patternPrimed || (now - flickerEngine.lastPatternStepMs) >= PATTERN_STEP_MS) {
    flickerEngine.cachedPatternPwm  = getPatternPwmRaw(t);
    flickerEngine.lastPatternStepMs = now;
    flickerEngine.patternPrimed     = true;
  }
  return flickerEngine.cachedPatternPwm;
}

uint8_t getAudioReactivePwm() {
  const uint32_t amp = reactiveOut ? reactiveOut->getAverageAmplitude() : 0;
  if (amp <= AMP_THRESHOLD) return BASE_PWM;
  long mapped = map((long)amp, (long)AMP_THRESHOLD, (long)AMP_MAX, (long)BASE_PWM, (long)MIN_PWM);
  return (uint8_t)constrain(mapped, (long)MIN_PWM, (long)BASE_PWM);
}

uint8_t computeHybridPwm() {
  const uint32_t now = millis();
  const uint32_t t   = (now - flickerEngine.startMs) % TRACK_LEN_MS;

  const uint8_t patPwm = getPatternPwmStepped(now, t);
  uint8_t audioPwm = getAudioReactivePwm();

  if (audioPwm < 170) { flickerEngine.forcedDipUntilMs = now + DIP_HOLD_MS; flickerEngine.forcedDipPwm = audioPwm; }
  if (now < flickerEngine.forcedDipUntilMs && flickerEngine.forcedDipPwm < audioPwm) audioPwm = flickerEngine.forcedDipPwm;

  const uint8_t hybridTarget = min(patPwm, audioPwm);
  const float alpha = (hybridTarget < flickerEngine.smoothedPwm) ? ATTACK_ALPHA : RELEASE_ALPHA;
  flickerEngine.smoothedPwm += alpha * ((float)hybridTarget - flickerEngine.smoothedPwm);
  flickerEngine.smoothedPwm  = constrain(flickerEngine.smoothedPwm, 0.0f, 255.0f);
  flickerEngine.currentPwm   = (uint8_t)flickerEngine.smoothedPwm;

  return flickerEngine.currentPwm;
}

// ============================================================
// SECTION 8 — RADIO STATE
// ============================================================

void setRadio(bool on) {
  if (on == isRadioOn) return;
  isRadioOn = on;

  if (isRadioOn) {
    Serial.println("[RADIO] ON");
    setRadioBacklight(true);
    if (playlistCount == 0) {
      Serial.println("[WARNING] Playlist empty. Radio cannot start.");
      isRadioOn = false; setRadioBacklight(false); return;
    }
    if (!startTrackWithFallback(currentTrackIndex)) {
      Serial.println("[ERROR] Playback failed."); isRadioOn = false; setRadioBacklight(false);
    }
  } else {
    Serial.println("[RADIO] OFF");
    stopAudio(); setRadioBacklight(false);
  }
}

// ============================================================
// SECTION 9 — STAGE 3: ESP-NOW TRANSPORT LAYER
// ============================================================

bool initEspNow() {
  return audio_server_espnow_begin();
}

// Stage 1: Door RX handler.
// Door sends only ACT_OPEN / ACT_CLOSE — no payload semantics.
static void handleDoorRx(const RxEnvelope& env) {
  switch (env.msg.action) {
    case ESPNOW_DOOR_ACT_OPEN:
    case ESPNOW_DOOR_ACT_CLOSE:
    case ESPNOW_DOOR_ACT_OPENED:
    case ESPNOW_DOOR_ACT_CLOSED:
    case ESPNOW_DOOR_ACT_STOPPED:
      break;
    default:
      return;
  }

  doorRemote.online = true;
  doorRemote.lastSeenMs = millis();

  if (doorRemote.seqInit && env.msg.seq == doorRemote.lastSeq) {
    doorRemote.cntRxDup++;
    return;
  }

  doorRemote.seqInit = true;
  doorRemote.lastSeq = env.msg.seq;
  doorRemote.cntRxOk++;

  handleDoorTransportEvent(env.msg.action);

  const char* actionName = "UNKNOWN";
  switch (env.msg.action) {
    case ESPNOW_DOOR_ACT_OPEN: actionName = "OPEN"; break;
    case ESPNOW_DOOR_ACT_CLOSE: actionName = "CLOSE"; break;
    case ESPNOW_DOOR_ACT_OPENED: actionName = "OPENED"; break;
    case ESPNOW_DOOR_ACT_CLOSED: actionName = "CLOSED"; break;
    case ESPNOW_DOOR_ACT_STOPPED: actionName = "STOPPED"; break;
    default: break;
  }

  Serial.printf(
    "[ESPNOW] DOOR %-7s seq=%u ok=%lu dup=%lu\n",
    actionName,
    env.msg.seq,
    doorRemote.cntRxOk,
    doorRemote.cntRxDup
  );
}

void pumpEspNowRx() {
    if (!espNowReady) return;

    // ── Watchdog: Wall Lamp ───────────────────────────────────
    if (wallLampRemote.online &&
        (millis() - wallLampRemote.lastSeenMs) > WALL_LAMP_TIMEOUT_MS) {
        wallLampRemote.online      = false;
        wallLampRemote.payloadInit = false;
        wallLampRemote.lastPayload = 0;
        wallLampRemote.cntRxTimeout++;
        Serial.printf("[ESPNOW] Wall lamp timeout. Total: %lu\n",
                      wallLampRemote.cntRxTimeout);
        if (wallLampRemote.active) {
            wallLampRemote.active = false;
            // payload=0 (не LAMP_PAYLOAD_OFF=2) → ingestEvent пропустит lamp_off.WAV
            emitLocalEvent(SRC_WALL_LAMP, ACT_OFF, 0);
            Serial.println("[ESPNOW] Forced ACT_OFF — wall lamp audio stopped (silent).");
        }
    }

    // ── Watchdog: Door ────────────────────────────────────────
    if (doorRemote.online &&
        (millis() - doorRemote.lastSeenMs) > DOOR_TIMEOUT_MS) {
        doorRemote.online = false;
        doorRemote.cntRxTimeout++;
        Serial.printf("[ESPNOW] Door timeout. Total: %lu\n",
                      doorRemote.cntRxTimeout);
        // The legacy Door stream is event-only; no synthetic timeout event is emitted
    }

    // ── Лог переполнения очереди ──────────────────────────────
    uint32_t ovfLamp = wallLampRemote.cntQueueFull.exchange(
                           0, std::memory_order_relaxed);
    uint32_t ovfDoor = doorRemote.cntQueueFull.exchange(
                           0, std::memory_order_relaxed);
    if (ovfLamp) Serial.printf("[ESPNOW] WARNING: WALL_LAMP RX overflow x%lu\n", ovfLamp);
    if (ovfDoor) Serial.printf("[ESPNOW] WARNING: DOOR RX overflow x%lu\n",     ovfDoor);

    // ── Дренаж RX очереди (budget: макс. 4 пакета за тик) ────
    AudioServerLegacyRxItem env{};
    uint8_t budget = 4;
     while (budget-- && audio_server_espnow_take_legacy(env)) {

        // 1. Protocol version validation
        if (env.msg.version != ESPNOW_MSG_VERSION) {
            wallLampRemote.cntRxBadVer++;
            continue;
        }

        // 2. Route by source
        if (env.msg.source == ESPNOW_SRC_WALLLAMP) {
            const bool isOn  = (env.msg.action == ESPNOW_ACT_ON);
            const bool isOff = (env.msg.action == ESPNOW_ACT_OFF);
            if (!isOn && !isOff) continue;  // unknown action → drop

            // 3. MAC allowlist (uncomment for production):
            // if (memcmp(env.mac, WALL_LAMP_MAC, 6) != 0) continue;

            // 4. Liveness
            wallLampRemote.online      = true;
            wallLampRemote.lastSeenMs  = millis();

            // 5. Дедупликация по seq
            if (wallLampRemote.seqInit &&
                env.msg.seq == wallLampRemote.lastSeq) {
                wallLampRemote.cntRxDup++;
                continue;
            }
            wallLampRemote.seqInit = true;
            wallLampRemote.lastSeq = env.msg.seq;
            wallLampRemote.cntRxOk++;

            // 6. State-change + payload-aware filter
            const bool payloadChanged =
                isOn && (!wallLampRemote.payloadInit ||
                         env.msg.payload != wallLampRemote.lastPayload);
            if (!payloadChanged && (isOn == wallLampRemote.active)) continue;

            // 7. Commit state and inject event
            wallLampRemote.active = isOn;
            if (isOn) {
                wallLampRemote.lastPayload = env.msg.payload;
                wallLampRemote.payloadInit = true;
            }
            emitLocalEvent(SRC_WALL_LAMP,
                           isOn ? ACT_ON : ACT_OFF,
                           env.msg.payload);
            Serial.printf("[ESPNOW] LAMP seq=%u %s mode=%u ok=%lu dup=%lu badVer=%lu\n",
                          env.msg.seq, isOn ? "ON" : "OFF", env.msg.payload,
                          wallLampRemote.cntRxOk, wallLampRemote.cntRxDup,
                          wallLampRemote.cntRxBadVer);
            continue;
        }

        if (env.msg.source == ESPNOW_SRC_DOOR) {
            // MAC allowlist (uncomment for production):
            // if (memcmp(env.mac, DOOR_MAC, 6) != 0) continue;

            RxEnvelope doorEnv{};
            memcpy(doorEnv.mac, env.mac, sizeof(doorEnv.mac));
            doorEnv.msg = env.msg;
            handleDoorRx(doorEnv);
            continue;
        }

        // Unknown source is ignored
    }
}

static uint8_t audioServerPercent(float value) {
  return (uint8_t)constrain((int)lroundf(value * 100.0f), 0, 100);
}

static bool audioServerApplySfxVolume(uint8_t slot, uint8_t percent) {
  EventSource source = SRC_NONE;

  switch (slot) {
    case ROBCO_SFX_SLOT_TRIPOD:
      source = SRC_TRIPOD;
      break;

    case ROBCO_SFX_SLOT_WALL_LAMP:
      source = SRC_WALL_LAMP;
      break;

    case ROBCO_SFX_SLOT_DOOR:
      source = SRC_DOOR;
      break;

    case ROBCO_SFX_SLOT_ALARM:
      source = SRC_ALARM;
      break;

    default:
      return false;
  }

  setSfxVolume(
      source,
      (float)robco_clamp_percent(percent) / 100.0f
  );

  return true;
}

static bool audioServerExecuteCommand(const CommandMsg& command) {
  switch (command.commandId) {
    case ROBCO_CMD_RADIO_PREV:
      if (isEmergencyMode || !isRadioOn) return false;
      return playPreviousTrack();

    case ROBCO_CMD_RADIO_PLAY:
      if (isEmergencyMode) return false;
      setRadio(true);
      return isRadioOn;

    case ROBCO_CMD_RADIO_STOP:
      setRadio(false);
      return !isRadioOn;

    case ROBCO_CMD_RADIO_NEXT:
      if (isEmergencyMode || !isRadioOn) return false;
      return playNextTrack();

    case ROBCO_CMD_RADIO_SET_VOLUME:
      setVolume((float)robco_clamp_percent(command.arg0) / 100.0f);
      return true;

    case ROBCO_CMD_RADIO_SET_SFX_VOL:
      return audioServerApplySfxVolume(command.arg0, command.arg1);

    case ROBCO_CMD_GET_STATUS:
      return true;

    default:
      return false;
  }
}

void pumpEspNowV2Commands() {
  if (!espNowReady) return;

  AudioServerCommandRxItem item{};
  uint8_t budget = 4U;

  while (budget-- && audio_server_espnow_take_command(item)) {
    const CommandMsg& command = item.message;

    const bool envelopeValid =
        command.version == ROBCO_PROTO_VERSION_V2 &&
        command.msgType == ROBCO_MSG_COMMAND &&
        command.source == ROBCO_SRC_TERMINAL;

    const bool targetValid =
        command.target == ROBCO_TARGET_RADIO ||
        command.target == ROBCO_TARGET_AUDIO_SERVER;

    if (!envelopeValid || !targetValid) {
      audio_server_espnow_record_command_rejected();
      Serial.println("[ESPNOW V2] Rejected malformed or wrong-target command.");
      continue;
    }

    if (!audio_server_espnow_accept_command_seq(command.seq)) {
      Serial.print("[ESPNOW V2] Duplicate command ignored. seq=");
      Serial.println(command.seq);
      continue;
    }

    const bool executed = audioServerExecuteCommand(command);
    if (!executed) audio_server_espnow_record_command_rejected();

    Serial.print("[ESPNOW V2] ");
    Serial.print(executed ? "EXECUTED " : "REJECTED ");
    Serial.print(robco_command_label(command.target, command.commandId));
    Serial.print(" arg0="); Serial.print(command.arg0);
    Serial.print(" arg1="); Serial.print(command.arg1);
    Serial.print(" seq="); Serial.println(command.seq);

    audio_server_espnow_mark_status_dirty();
  }
}

static RadioStatusMsg audioServerBuildRadioStatus() {
  RadioStatusMsg status{};
  status.version = ROBCO_PROTO_VERSION_V2;
  status.source = ROBCO_SRC_AUDIO_SERVER;
  status.msgType = ROBCO_MSG_RADIO_STATUS;

  const bool playing = isRadioOn && mp3 && mp3->isRunning();
  uint8_t radioState = ROBCO_RADIO_STATE_STOPPED;
  if (isRadioOn && !playing) radioState = ROBCO_RADIO_STATE_ERROR;
  if (playing) radioState = ROBCO_RADIO_STATE_PLAYING;

  status.stateFlags = radioState;
  if (playing) status.stateFlags |= ROBCO_RADIO_FLAG_PLAYING;
  if (currentSfx.active) status.stateFlags |= ROBCO_RADIO_FLAG_SFX_ACTIVE;

  // Tripod control remains local-only, but its real local state is reported.
  status.stateFlags |= ROBCO_RADIO_FLAG_TRIPOD_KNOWN;
  if (currentLightMode != LightMode::OFF) {
    status.stateFlags |= ROBCO_RADIO_FLAG_TRIPOD_ON;
  }

  status.radioVolume = audioServerPercent(currentVolume);
  status.trackIndex = playlistCount > 0
      ? (uint8_t)constrain(currentTrackIndex + 1, 1, 255)
      : ROBCO_TRACK_INDEX_NONE;

  status.sfxVolume[ROBCO_SFX_SLOT_TRIPOD] =
      audioServerPercent(sfxVolumes[SRC_TRIPOD]);
  status.sfxVolume[ROBCO_SFX_SLOT_WALL_LAMP] =
      audioServerPercent(sfxVolumes[SRC_WALL_LAMP]);
  status.sfxVolume[ROBCO_SFX_SLOT_DOOR] =
      audioServerPercent(sfxVolumes[SRC_DOOR]);
  status.sfxVolume[ROBCO_SFX_SLOT_ALARM] =
      audioServerPercent(sfxVolumes[SRC_ALARM]);

  status.flags = ROBCO_STATUS_FLAG_VALID;
  status.batteryPercent = ROBCO_BATTERY_PERCENT_UNKNOWN;

  if (inaTelemetryValid) {
    status.flags |= ROBCO_STATUS_FLAG_INA219_VALID;
    status.busVoltageMv = inaBusVoltageMv;
    status.currentMa = inaCurrentMa;

    if (audioBatterySocValid) {
      status.flags |= ROBCO_STATUS_FLAG_BATTERY_VALID;
      status.batteryPercent = audioBatteryPercent;
    }
  } else {
    status.busVoltageMv = 0U;
    status.currentMa = 0;
  }

  status.seq = 0U;
  return status;
}

void serviceEspNowRadioStatus() {
  if (!espNowReady) return;
  const RadioStatusMsg status = audioServerBuildRadioStatus();
  audio_server_espnow_service_status(status);
}

// ============================================================
// SECTION 10 — SETUP
// ============================================================

static const char* FW_VERSION =
    "Stage 5 v5.1.2 Frozen Audio Server";

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("==========================================");
  Serial.println(" FALLOUT DIORAMA - RADIO MODULE");
  Serial.print(" Firmware: "); Serial.println(FW_VERSION);
  Serial.println("[UI]  Volume beep: PROGMEM (AudioFileSourcePROGMEM, no SD required).");
  Serial.println("==========================================");

  randomSeed(micros());

  // ESP-NOW init EARLY (before SD / playlist / audio allocations)
  Serial.println("[ESPNOW] Initializing early (before SD/audio)...");
  espNowReady = initEspNow();

  nvsMemory.begin("radio_cfg", false);
  // CHANGE-V1: quantizeVolume() on NVS load
  currentVolume = quantizeVolume(nvsMemory.getFloat("vol", DEFAULT_VOLUME), VOLUME_STEP);
  for (uint8_t i = 1; i < SRC_COUNT; i++) {
    char key[8]; snprintf(key, sizeof(key), "sfx_%d", i);
    sfxVolumes[i]    = quantizeVolume(nvsMemory.getFloat(key, 0.25f), VOLUME_STEP);
    sfxVolDirty[i]   = false;
    sfxVolChangeMs[i] = 0;
  }
  // CRIT-2/3: dead LAMP_OFF / sfx_lo print removed. CHANGE-V2 in effect.
  Serial.println("[SFX] Loaded volumes:");
  for (uint8_t i = 1; i < SRC_COUNT; i++) {
    Serial.print("  "); Serial.print(SRC_NAMES[i]);
    Serial.print(": "); Serial.print(pct(sfxVolumes[i])); Serial.println("%");
  }
  Serial.print("[SYSTEM] Saved volume: "); Serial.print(pct(currentVolume)); Serial.println("%");

  audioLogger = &Serial;

  btnNextVolUp.begin(); btnPrevVolDn.begin();
  btnLight.begin();     btnRadio.begin();

  pinMode(PIN_LED_RADIO, OUTPUT);
  digitalWrite(PIN_LED_RADIO, LOW);

  if (!ledcAttach(PIN_LED_MAIN, PWM_FREQ_HZ, PWM_RES_BITS))
    Serial.println("[ERROR] LEDC attach failed.");
  ledcWrite(PIN_LED_MAIN, PWM_DUTY_OFF);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  if (ina219.begin()) {
    ina219.setCalibration_32V_1A();
    inaAvailable = true;
    Serial.println("[INA] Sensor OK — 32V/1A calibration.");
    serviceInaTelemetry();
  } else {
    inaAvailable = false;
    inaTelemetryValid = false;
    audioBatterySocValid = false;
    audioBatteryFilteredMvQ3 = 0U;
    audioBatteryFilteredMv = 0U;
    audioBatteryPercent = ROBCO_BATTERY_PERCENT_UNKNOWN;
    Serial.println("[WARNING] INA219 not found.");
  }


  SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS);
  if (!SD.begin(PIN_SPI_CS)) {
    Serial.println("[ERROR] SD card mount failed.");
  } else {
    Serial.println("[SYSTEM] SD card OK.");
    loadRadioPlaylist(RADIO_DIR);

    // FIX-S6: Check ALL SFX files at startup
    Serial.print("[SYSTEM] SFX "); Serial.print(SFX_FILE);
    Serial.println(SD.exists(SFX_FILE) ? " — found." : " — NOT FOUND!");

    static const char* sfxCheck[] = {
      "/sfx/wall_lamp.WAV",
      "/sfx/lamp_off.WAV",
      "/sfx/door_start.wav",
      "/sfx/door_end.wav",
      "/sfx/alarm_loop.WAV"
    };
    for (const char* f : sfxCheck) {
      Serial.print("[SYSTEM] SFX "); Serial.print(f);
      Serial.println(SD.exists(f) ? " — found." : " — NOT FOUND!");
    }
    #if BATTERY_CALIBRATION_LOGGER_ENABLED
    beginBatteryCalibrationLog();
    #endif
  }

  // ── Audio chain ───────────────────────────────────────────
  audioOut = new AudioOutputI2S();
  if (audioOut) {
    audioOut->SetPinout(PIN_I2S_BCLK, PIN_I2S_LRC, PIN_I2S_DOUT);
    audioOut->SetGain(1.0f);

    mixer = new AudioOutputMixer(MIXER_SAMPLES, audioOut);
    if (mixer) {
      radioStub = mixer->NewInput();
      if (radioStub) radioStub->SetGain(currentVolume);
      else Serial.println("[ERROR] radioStub allocation failed.");

      sfxStub = mixer->NewInput();
      if (sfxStub) sfxStub->SetGain(sfxVolumes[SRC_TRIPOD]);
      else Serial.println("[ERROR] sfxStub allocation failed.");

      // CRIT-5: uiStub allocation inside if(mixer) — was outside, risking NULL deref
      uiStub = mixer->NewInput();
      if (uiStub) uiStub->SetGain(UI_BEEP_GAIN);
      else Serial.println("[ERROR] uiStub allocation failed.");

    } else { Serial.println("[ERROR] AudioOutputMixer allocation failed."); }
  } else { Serial.println("[ERROR] AudioOutputI2S allocation failed."); }

  if (sfxStub) {
    reactiveOut = new AudioOutputReactive(sfxStub);
    if (!reactiveOut) Serial.println("[ERROR] AudioOutputReactive allocation failed.");
  }

  mp3    = new AudioGeneratorMP3();
  sfxWav = new AudioGeneratorWAV();
  uiWav  = new AudioGeneratorWAV();
  Serial.print("[UI]  PROGMEM beep size: "); Serial.print(ui_beep_data_len); Serial.println(" bytes loaded.");

  if (!mp3)    Serial.println("[ERROR] AudioGeneratorMP3 allocation failed.");
  if (!sfxWav) Serial.println("[ERROR] AudioGeneratorWAV (sfx) allocation failed.");
  if (!uiWav)  Serial.println("[ERROR] AudioGeneratorWAV (ui) allocation failed.");

  setMainLight(false);
  setRadio(false);

  Serial.println("[SYSTEM] Boot complete. All outputs OFF.");
  Serial.println("[SYSTEM] D8=Light cycle | D9=Radio | D6=Next/Vol+ | D7=Prev/Vol-");
  if (espNowReady)
    Serial.println(
      "[ESPNOW] Dual-plane transport active: V2 state/control + V1 audio events."
    );
  else
    Serial.println("[ESPNOW] WARNING: Transport failed — remote events disabled.");
}

// ============================================================
// SECTION 11 — LOOP
// ============================================================

void loop() {

  // 1. Button input
  btnNextVolUp.update(); btnPrevVolDn.update();
  btnLight.update();     btnRadio.update();

  // 2. Button dispatch
  if (btnLight.wasShortPressed()) cycleLightMode();
  if (btnRadio.wasShortPressed()) { if (!isEmergencyMode) setRadio(!isRadioOn); }

  if (isRadioOn && !isEmergencyMode) {
    // Context A: Radio ON — control radio volume
    if      (btnNextVolUp.wasShortPressed()) playNextTrack();
    else if (btnNextVolUp.wasLongPressed())  setVolume(currentVolume + VOLUME_STEP);
    if      (btnPrevVolDn.wasShortPressed()) playPreviousTrack();
    else if (btnPrevVolDn.wasLongPressed())  setVolume(currentVolume - VOLUME_STEP);

  } else if (!isRadioOn && currentSfx.active && currentSfx.mapIndex != SFX_IDX_NONE) {
    // Context B: Radio OFF + SFX playing — control that source's volume
    const EventMapEntry& cEntry  = EVENT_MAP[currentSfx.mapIndex];
    EventSource          activeSrc = cEntry.source;
    if (btnNextVolUp.wasLongPressed()) setSfxVolume(activeSrc, sfxVolumes[activeSrc] + VOLUME_STEP);
    if (btnPrevVolDn.wasLongPressed()) setSfxVolume(activeSrc, sfxVolumes[activeSrc] - VOLUME_STEP);

  } else if (!isRadioOn && !currentSfx.active && !isEmergencyMode) {
    // Context C: Radio OFF + no SFX + not in alarm — pre-configure wall lamp volume
    if (btnNextVolUp.wasLongPressed()) setSfxVolume(SRC_WALL_LAMP, sfxVolumes[SRC_WALL_LAMP] + VOLUME_STEP);
    if (btnPrevVolDn.wasLongPressed()) setSfxVolume(SRC_WALL_LAMP, sfxVolumes[SRC_WALL_LAMP] - VOLUME_STEP);
  }

  // 3. MP3 radio service loop
  if (isRadioOn && mp3 && mp3->isRunning()) {
    if (!mp3->loop()) {
      Serial.println("[AUDIO] Track finished — auto-advancing.");
      if (!playNextTrack()) { Serial.println("[ERROR] No next track. Radio OFF."); setRadio(false); }
    }
  }

  // 4. SFX pump
  if (sfxWav && sfxWav->isRunning()) { if (!sfxWav->loop()) sfxFinished = true; }

  // 4b. UI beep pump (separate channel)
  serviceUiBeep();

  // 5. Flicker visual renderer
  if (currentLightMode == LightMode::FLICKERING && flickerEngine.running)
    ledcWrite(PIN_LED_MAIN, computeHybridPwm());

  // 6. Seek-based loop restart or channel release
  if (sfxFinished) {
    sfxFinished = false;

    // door_start.wav is intentionally a finite one-shot longer than normal
    // travel. If it ends early, movement remains mechanically active but the
    // audio channel is released. OPENED/CLOSED/STOPPED will still start
    // door_end.wav immediately when received.
    if (currentSfx.active && currentSfx.mapIndex != SFX_IDX_NONE &&
        EVENT_MAP[currentSfx.mapIndex].source == SRC_DOOR) {
      bool wasMovingSound = gDoorAudioMoving;
      stopSfxChannel();
      if (wasMovingSound) {
        gDoorAudioMoving = true;
        Serial.println("[DOOR SFX] door_start.wav ended before transport end event.");
      } else {
        gDoorAudioMoving = false;
        Serial.println("[DOOR SFX] door_end.wav completed.");
      }
    } else {
      bool restarted = false;
      if (currentSfx.active && currentSfx.isLoop) {
        restarted = restartCurrentSfxLoop();
      }
      if (!restarted) stopSfxChannel();
    }
  }

  // 7. Stage 2.5: Sound Engine — resolve WorldState -> SFX
   // Door start/end sound owns the existing SFX channel. Generic one-shots and
  // ambient resolution resume after door_end completes. Alarm is handled by
  // explicit priority cancellation when ALARM is entered.
  const bool doorOwnsSfxChannel =
    currentSfx.active && currentSfx.mapIndex != SFX_IDX_NONE &&
    EVENT_MAP[currentSfx.mapIndex].source == SRC_DOOR;
  if (!doorOwnsSfxChannel) applyResolvedAudio();

  // 8. Deferred NVS volume save
  if (volumeDirty && (millis() - lastVolumeChangeMs >= VOLUME_SAVE_DELAY_MS)) {
    nvsMemory.putFloat("vol", currentVolume);
    volumeDirty = false;
    Serial.println("[AUDIO] Volume saved to NVS.");
  }
  // CHANGE-L1: per-source SFX volume save with SRC_NAMES
  for (uint8_t i = 1; i < SRC_COUNT; i++) {
    if (sfxVolDirty[i] && (millis() - sfxVolChangeMs[i] >= VOLUME_SAVE_DELAY_MS)) {
      char key[8]; snprintf(key, sizeof(key), "sfx_%d", i);
      nvsMemory.putFloat(key, sfxVolumes[i]);
      sfxVolDirty[i] = false;
      Serial.print("[SFX] Saved "); Serial.print(SRC_NAMES[i]); Serial.println(" volume to NVS.");
    }
  }

  // 9. Local telemetry, calibration logger and ESP-NOW services
  serviceInaTelemetry();

#if BATTERY_CALIBRATION_LOGGER_ENABLED
  serviceBatteryCalibrationLog();
#endif

  pumpEspNowRx();
  pumpEspNowV2Commands();
  serviceEspNowRadioStatus();


  // 10. Heap monitor (fires every 30s)
  static uint32_t lastHeapMs = 0;
  if (millis() - lastHeapMs > 30000) {
    lastHeapMs = millis();
    uint32_t freeHeap = ESP.getFreeHeap();
    Serial.print("[MEM] Free: "); Serial.print(freeHeap);
    Serial.print(" | MinEver: "); Serial.println(ESP.getMinFreeHeap());
    // ARCH-4: warn on critically low heap
    if (freeHeap < 20000) Serial.println("[MEM] WARNING: Low heap < 20KB!");
    const AudioServerEspNowStats& espStats = audio_server_espnow_stats();
    Serial.print("[ESPNOW] Legacy queued=");
    Serial.print(espStats.rxLegacyQueued.load(std::memory_order_relaxed));
    Serial.print(" dropped=");
    Serial.print(espStats.rxLegacyDropped.load(std::memory_order_relaxed));
    Serial.print(" | V2 queued=");
    Serial.print(espStats.rxCommandQueued.load(std::memory_order_relaxed));
    Serial.print(" dropped=");
    Serial.print(espStats.rxCommandDropped.load(std::memory_order_relaxed));
    Serial.print(" accepted=");
    Serial.print(espStats.rxCommandAccepted.load(std::memory_order_relaxed));
    Serial.print(" duplicate=");
    Serial.print(espStats.rxCommandDuplicate.load(std::memory_order_relaxed));
    Serial.print(" rejected=");
    Serial.println(espStats.rxCommandRejected.load(std::memory_order_relaxed));

    Serial.print("[ESPNOW] LD status observed=");
    Serial.print(espStats.rxLampsDoorsStatusObserved.load(
        std::memory_order_relaxed));
    Serial.print(" badLength=");
    Serial.print(espStats.rxBadLength.load(std::memory_order_relaxed));
    Serial.print(" | Status accepted=");
    Serial.print(espStats.txStatusAccepted.load(std::memory_order_relaxed));
    Serial.print(" delivered=");
    Serial.print(espStats.txStatusDelivered.load(std::memory_order_relaxed));
    Serial.print(" apiFail=");
    Serial.print(espStats.txStatusApiFailed.load(std::memory_order_relaxed));
    Serial.print(" deliveryFail=");
    Serial.println(espStats.txStatusDeliveryFailed.load(
        std::memory_order_relaxed));

  }
}