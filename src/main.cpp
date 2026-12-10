#include <Arduino.h>
#include "SynthDisplay.hpp"
#include <driver/i2s_std.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <USB.h>
#include <USBMIDI.h>
#include <Preferences.h>
#include "aldyduino_logo.h"
#include <math.h>

namespace {

constexpr uint8_t PIN_ENCODER_SW = 5;
constexpr uint8_t PIN_ENCODER_DT = 2;
constexpr uint8_t PIN_ENCODER_CLK = 3;
constexpr uint8_t PIN_GATE_LED = 15;

constexpr uint8_t PIN_TFT_BL = 40;
constexpr uint8_t TFT_BACKLIGHT_ON = HIGH;

constexpr gpio_num_t PIN_I2S_LRCLK = GPIO_NUM_39;
constexpr gpio_num_t PIN_I2S_BCLK = GPIO_NUM_37;
constexpr gpio_num_t PIN_I2S_DOUT = GPIO_NUM_35;

constexpr uint32_t SAMPLE_RATE = 44100;
constexpr uint8_t MIDI_MIN_NOTE = 0;
constexpr uint8_t MIDI_MAX_NOTE = 127;
constexpr uint8_t MAX_POLYPHONY = 4;
constexpr uint32_t LOOP_GAIN_BAND_COUNT = 32;
constexpr int8_t MIN_OCTAVE = -1;
constexpr int8_t MAX_OCTAVE = 9;
constexpr size_t AUDIO_BLOCK_SIZE = 64;
constexpr uint8_t I2S_DMA_DESCRIPTOR_COUNT = 4;
constexpr size_t DELAY_BUFFER_SAMPLES = SAMPLE_RATE / 2;
constexpr uint32_t LONG_PRESS_MS = 2000;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 30;
constexpr uint32_t DISPLAY_REFRESH_INTERVAL_MS = 30;
constexpr uint32_t BOOT_SPLASH_DURATION_MS = 1800;
constexpr uint32_t STARTUP_AUDIO_SETTLE_MS = 500;
constexpr uint32_t CONFIG_SAVE_DELAY_MS = 750;
constexpr uint32_t MIN_NOTE_RAMP_SAMPLES = (SAMPLE_RATE * 12) / 1000;
constexpr uint8_t DEFAULT_VOLUME_PERCENT = 72;
constexpr uint32_t NOTE_GLIDE_SAMPLES = (SAMPLE_RATE * 5) / 1000;
constexpr uint32_t VELOCITY_DOWN_RAMP_SAMPLES = MIN_NOTE_RAMP_SAMPLES;
constexpr uint32_t BIRD_MOD_PHASE_STEP =
    static_cast<uint32_t>((7ULL << 32) / SAMPLE_RATE);
constexpr uint32_t CHOP_MOD_PHASE_STEP =
    static_cast<uint32_t>((18ULL << 32) / SAMPLE_RATE);
constexpr uint16_t UI_BACKGROUND = 0x0841;
constexpr uint16_t UI_PANEL = 0x10A3;
constexpr uint16_t UI_ACCENT = 0x07FF;
constexpr uint16_t UI_MUTED = 0x7BEF;
constexpr uint16_t UI_GREEN = 0x07E0;
constexpr uint16_t UI_RED = 0xF800;

constexpr int8_t ENCODER_TRANSITIONS[16] = {
    0, -1, 1, 0,
    1, 0, 0, -1,
    -1, 0, 0, 1,
    0, 1, -1, 0
};

const char *const NOTE_NAMES[] = {
    "C", "C#", "D", "D#", "E", "F",
    "F#", "G", "G#", "A", "A#", "B"
};
constexpr uint16_t NOTE_FREQUENCIES[] = {
    262, 277, 294, 311, 330, 349,
    370, 392, 415, 440, 466, 494
};
const char *const WAVE_NAMES[] = {
    "PNO", "MARB", "GLOK", "XYLO", "FLUT", "CLAR", "SAX", "TRPT",
    "ACRD", "VIOL", "STRG", "BASS", "GTR", "BANJO", "UKU", "PERC",
    "LASR", "GUN", "OUCH", "SIN", "SQR", "SAW", "TRI", "ORG",
    "SCIFI", "BIRD", "HELI", "TEL"
};
const char *const EFFECT_NAMES[] = {
    "OFF", "DELAY", "CHORUS", "REVERB", "DRIVE"
};

enum class Waveform : uint8_t {
  Piano,
  Marimba,
  Glockenspiel,
  Xylophone,
  Flute,
  Clarinet,
  Saxophone,
  Trumpet,
  Accordion,
  Violin,
  Strings,
  Bass,
  Guitar,
  Banjo,
  Ukulele,
  Percussion,
  Laser,
  Gun,
  Ouch,
  Sine,
  Square,
  Saw,
  Triangle,
  Organ,
  SciFi,
  Bird,
  Helicopter,
  Telephone,
  Count
};
constexpr uint8_t WAVEFORM_COUNT = static_cast<uint8_t>(Waveform::Count);
constexpr uint8_t LEGACY_WAVEFORM_COUNT = 23;

struct InstrumentSample {
  const int16_t *data;
  uint32_t frameCount;
  uint32_t sampleRate;
  uint8_t rootMidiNote;
  uint8_t channelCount;
  bool loop;
  uint32_t loopStartFrame;
  uint32_t loopEndFrame;

  InstrumentSample(const int16_t *sampleData, uint32_t frames,
                   uint32_t rate, uint8_t rootNote, uint8_t channels,
                   bool loopEnabled, uint32_t loopStart = 0,
                   uint32_t loopEnd = 0)
      : data(sampleData),
        frameCount(frames),
        sampleRate(rate),
        rootMidiNote(rootNote),
        channelCount(channels),
        loop(loopEnabled),
        loopStartFrame(loopStart),
        loopEndFrame(loopEnd) {}
};

extern "C" {
extern const int16_t sample_accordion[];
extern const int16_t sample_bass[];
extern const int16_t sample_banjo[];
extern const int16_t sample_cello[];
extern const int16_t sample_clarinet[];
extern const int16_t sample_flute[];
extern const int16_t sample_gun[];
extern const int16_t sample_guitar[];
extern const int16_t sample_laser[];
extern const int16_t sample_marimba[];
extern const int16_t sample_ouch[];
extern const int16_t sample_piano[];
extern const int16_t sample_percussion[];
extern const int16_t sample_saxophone[];
extern const int16_t sample_trumpet[];
extern const int16_t sample_ukulele[];
extern const int16_t sample_violin[];
}

enum class EffectMode : uint8_t {
  Off,
  Delay,
  Chorus,
  Reverb,
  Distortion
};

enum class MenuItem : uint8_t {
  Gate,
  Note,
  Octave,
  Wave,
  Volume,
  Effect,
  Attack,
  Decay,
  Sustain,
  Release,
  Delay,
  Feedback,
  Mix,
  Count
};

enum class EnvelopeStage : uint8_t {
  Off,
  Attack,
  Decay,
  Sustain,
  Release
};

struct ActiveNote {
  uint8_t midiNote;
  uint8_t velocity;
  uint32_t order;
};

struct SynthSettings {
  uint8_t noteIndex = 0;
  int8_t octave = 4;
  Waveform waveform = Waveform::Piano;
  EffectMode effect = EffectMode::Off;
  uint16_t attackMs = 100;
  uint16_t decayMs = 180;
  uint8_t sustainPercent = 65;
  uint16_t releaseMs = 260;
  uint16_t delayMs = 220;
  uint8_t feedbackPercent = 35;
  uint8_t mixPercent = 35;
  uint8_t volumePercent = DEFAULT_VOLUME_PERCENT;
  uint8_t velocity = 127;
  int16_t pitchBend = 0;
  bool outputEnabled = true;
  bool gate = false;
  uint32_t triggerId = 0;
  uint8_t activeNoteCount = 0;
  ActiveNote activeNotes[MAX_POLYPHONY] = {};
};

struct MelodyNote {
  uint8_t noteIndex;
  int8_t octave;
  uint16_t durationMs;
};

constexpr MelodyNote STARTUP_MELODY[] = {
    {0, 4, 170}, {4, 4, 170}, {7, 4, 170}, {4, 4, 170},
    {9, 4, 170}, {7, 4, 170}, {4, 4, 170}, {2, 4, 170},
    {0, 4, 340}
};

SynthDisplay tft;
USBMIDI usbMidi("ESP32-Aldyduino Synth");
Preferences preferences;

SynthSettings settings;
portMUX_TYPE settingsMux = portMUX_INITIALIZER_UNLOCKED;
i2s_chan_handle_t audioTxHandle = nullptr;
TaskHandle_t audioTaskHandle = nullptr;
bool audioReady = false;
bool usbMidiReady = false;
bool preferencesReady = false;
bool configurationDirty = false;
uint32_t configurationSaveDeadline = 0;
bool bootSplashActive = false;
uint32_t bootSplashDeadline = 0;
uint32_t lastDisplayRefresh = 0;

MenuItem selectedItem = MenuItem::Gate;
bool editing = false;
bool displayDirty = true;
bool midiNoteDisplayDirty = false;
bool midiValueDisplayDirty = false;
uint8_t noteIndex = 0;
int8_t octave = 4;
Waveform waveform = Waveform::Piano;
EffectMode effectMode = EffectMode::Off;
uint16_t attackMs = 100;
uint16_t decayMs = 180;
uint8_t sustainPercent = 65;
uint16_t releaseMs = 260;
uint16_t delayMs = 220;
uint8_t feedbackPercent = 35;
uint8_t mixPercent = 35;
uint8_t volumePercent = DEFAULT_VOLUME_PERCENT;
bool outputEnabled = true;
bool manualGate = false;
bool midiGate = false;
uint8_t midiNotePresses[128] = {};
uint8_t midiKeyPresses[128] = {};
uint8_t midiNoteVelocities[128] = {};
uint32_t midiNoteOrder[128] = {};
uint32_t nextMidiOrder = 0;
bool midiSustainPedal = false;
int16_t pitchBend = 0;
volatile bool midiTransportLost = false;

void markMidiDisplayDirty() {
  midiNoteDisplayDirty = true;
  if (selectedItem == MenuItem::Gate || selectedItem == MenuItem::Note ||
      selectedItem == MenuItem::Octave) {
    midiValueDisplayDirty = true;
  }
}

void onMidiTransportLost(void *, esp_event_base_t, int32_t, void *) {
  midiTransportLost = true;
}

uint8_t encoderState = 0;
int8_t encoderAccumulator = 0;
bool buttonPressed = false;
bool longPressHandled = false;
uint32_t buttonDownAt = 0;
uint32_t lastButtonChangeAt = 0;

int8_t sineTable[256];
int16_t delayBuffer[DELAY_BUFFER_SAMPLES] = {};
bool melodyPlaying = true;
bool melodyNoteActive = false;
uint8_t melodyIndex = 0;
uint32_t melodyDeadline = 0;

void reportAudioError(const char *operation, esp_err_t error) {
  Serial.printf("%s failed: %s\n", operation, esp_err_to_name(error));
}

Waveform waveformFromLegacyIndex(uint8_t index) {
  static const Waveform legacyOrder[LEGACY_WAVEFORM_COUNT] = {
      Waveform::Sine,       Waveform::Square,     Waveform::Saw,
      Waveform::Triangle,   Waveform::Organ,      Waveform::Flute,
      Waveform::Piano,      Waveform::Glockenspiel,
      Waveform::Xylophone,  Waveform::Strings,    Waveform::Bass,
      Waveform::Trumpet,    Waveform::Accordion,  Waveform::SciFi,
      Waveform::Banjo,      Waveform::Helicopter, Waveform::Bird,
      Waveform::Telephone,  Waveform::Clarinet,   Waveform::Guitar,
      Waveform::Saxophone,  Waveform::Ukulele,    Waveform::Violin};
  return index < LEGACY_WAVEFORM_COUNT ? legacyOrder[index]
                                       : Waveform::Piano;
}

void loadConfiguration() {
  if (!preferences.begin("aldy-synth", false)) {
    Serial.println("Failed to open synth settings in NVS");
    return;
  }
  preferencesReady = true;

  const uint8_t storedNote = preferences.getUChar("note", noteIndex);
  if (storedNote < 12) {
    noteIndex = storedNote;
  }

  const int8_t storedOctave = preferences.getChar("octave", octave);
  if (storedOctave >= MIN_OCTAVE && storedOctave <= MAX_OCTAVE) {
    octave = storedOctave;
  }

  if (preferences.isKey("wave2")) {
    const uint8_t storedWaveform = preferences.getUChar(
        "wave2", static_cast<uint8_t>(waveform));
    if (storedWaveform < WAVEFORM_COUNT) {
      waveform = static_cast<Waveform>(storedWaveform);
    }
  } else if (preferences.isKey("wave")) {
    waveform = waveformFromLegacyIndex(preferences.getUChar("wave", 0));
    if (preferences.putUChar("wave2", static_cast<uint8_t>(waveform)) == 0) {
      Serial.println("Failed to migrate saved voice selection to NVS");
    }
  }

  const uint8_t storedEffect =
      preferences.getUChar("effect", static_cast<uint8_t>(effectMode));
  if (storedEffect <= static_cast<uint8_t>(EffectMode::Distortion)) {
    effectMode = static_cast<EffectMode>(storedEffect);
  }

  const uint16_t storedAttack = preferences.getUShort("attack", attackMs);
  if (storedAttack <= 2000) {
    attackMs = storedAttack;
  }
  const uint16_t storedDecay = preferences.getUShort("decay", decayMs);
  if (storedDecay <= 2000) {
    decayMs = storedDecay;
  }
  const uint8_t storedSustain =
      preferences.getUChar("sustain", sustainPercent);
  if (storedSustain <= 100) {
    sustainPercent = storedSustain;
  }
  const uint16_t storedRelease = preferences.getUShort("release", releaseMs);
  if (storedRelease <= 3000) {
    releaseMs = storedRelease;
  }
  const uint16_t storedDelay = preferences.getUShort("delay", delayMs);
  if (storedDelay <= 500) {
    delayMs = storedDelay;
  }
  const uint8_t storedFeedback =
      preferences.getUChar("feedback", feedbackPercent);
  if (storedFeedback <= 80) {
    feedbackPercent = storedFeedback;
  }
  const uint8_t storedMix = preferences.getUChar("mix", mixPercent);
  if (storedMix <= 100) {
    mixPercent = storedMix;
  }
  const uint8_t storedVolume =
      preferences.getUChar("volume", volumePercent);
  if (storedVolume <= 100) {
    volumePercent = storedVolume;
  }
  outputEnabled = preferences.getBool("output", outputEnabled);
}

void saveConfiguration() {
  if (!preferencesReady || !configurationDirty) {
    return;
  }

  bool saved = true;
  saved = (preferences.putUChar("note", noteIndex) > 0) && saved;
  saved = (preferences.putChar("octave", octave) > 0) && saved;
  saved = (preferences.putUChar("wave2", static_cast<uint8_t>(waveform)) > 0) &&
          saved;
  saved = (preferences.putUChar("effect", static_cast<uint8_t>(effectMode)) > 0) &&
          saved;
  saved = (preferences.putUShort("attack", attackMs) > 0) && saved;
  saved = (preferences.putUShort("decay", decayMs) > 0) && saved;
  saved = (preferences.putUChar("sustain", sustainPercent) > 0) && saved;
  saved = (preferences.putUShort("release", releaseMs) > 0) && saved;
  saved = (preferences.putUShort("delay", delayMs) > 0) && saved;
  saved = (preferences.putUChar("feedback", feedbackPercent) > 0) && saved;
  saved = (preferences.putUChar("mix", mixPercent) > 0) && saved;
  saved = (preferences.putUChar("volume", volumePercent) > 0) && saved;
  saved = (preferences.putBool("output", outputEnabled) > 0) && saved;

  if (saved) {
    configurationDirty = false;
  } else {
    Serial.println("Failed to save synth settings to NVS");
    configurationSaveDeadline = millis() + 5000;
  }
}

void markConfigurationDirty() {
  if (preferencesReady) {
    configurationDirty = true;
    configurationSaveDeadline = millis() + CONFIG_SAVE_DELAY_MS;
  }
}

void saveConfigurationWhenDue(uint32_t now) {
  if (configurationDirty &&
      static_cast<int32_t>(now - configurationSaveDeadline) >= 0) {
    saveConfiguration();
  }
}

uint32_t currentFrequencyHz(const SynthSettings &state) {
  uint32_t frequency = NOTE_FREQUENCIES[state.noteIndex];
  if (state.octave >= 4) {
    frequency <<= (state.octave - 4);
  } else {
    frequency >>= (4 - state.octave);
  }
  const float bendSemitones = (static_cast<float>(state.pitchBend) / 8192.0f) * 2.0f;
  return static_cast<uint32_t>(
      frequency * powf(2.0f, bendSemitones / 12.0f));
}

int32_t softLimitAudio(int32_t value, int32_t threshold, int32_t ceiling) {
  const int32_t magnitude = value < 0 ? -value : value;
  if (magnitude <= threshold) {
    return value;
  }
  const int32_t range = ceiling - threshold;
  const int32_t excess = magnitude - threshold;
  const int32_t limited =
      threshold + (excess * range) / (excess + range);
  return value < 0 ? -limited : limited;
}

int16_t waveformSample(Waveform selectedWave, uint32_t phase,
                       uint32_t modulationPhase = 0) {
  const uint8_t index = static_cast<uint8_t>(phase >> 24);
  const uint8_t modulationIndex =
      static_cast<uint8_t>(modulationPhase >> 24);
  const int16_t fundamental = sineTable[index];
  switch (selectedWave) {
    case Waveform::Sine:
      return fundamental;
    case Waveform::Square:
      return (phase & 0x80000000UL) ? 100 : -100;
    case Waveform::Saw:
      return static_cast<int16_t>(index) - 128;
    case Waveform::Triangle:
      return index < 128
                 ? -127 + static_cast<int16_t>(index) * 2
                 : 127 - (static_cast<int16_t>(index) - 128) * 2;
    case Waveform::Organ:
      return static_cast<int16_t>(
          (static_cast<int16_t>(sineTable[index]) * 2 +
           sineTable[static_cast<uint8_t>(index * 2)] +
           sineTable[static_cast<uint8_t>(index * 3)]) / 4);
    case Waveform::SciFi:
      return static_cast<int16_t>(
          (static_cast<int32_t>(fundamental) *
           sineTable[modulationIndex]) / 127);
    case Waveform::Helicopter: {
      const int16_t chop = sineTable[modulationIndex] > -20 ? 127 : 24;
      return static_cast<int16_t>(
          (static_cast<int16_t>(index) - 128) * chop / 127);
    }
    case Waveform::Bird:
      return fundamental;
    case Waveform::Telephone: {
      const int16_t ring = sineTable[modulationIndex] > -15 ? 127 : 12;
      return static_cast<int16_t>(
          (fundamental * 4 +
           sineTable[static_cast<uint8_t>(index * 2)] * 3) * ring / 889);
    }
    case Waveform::Flute:
    case Waveform::Piano:
    case Waveform::Marimba:
    case Waveform::Glockenspiel:
    case Waveform::Xylophone:
    case Waveform::Strings:
    case Waveform::Bass:
    case Waveform::Trumpet:
    case Waveform::Accordion:
    case Waveform::Banjo:
    case Waveform::Clarinet:
    case Waveform::Guitar:
    case Waveform::Saxophone:
    case Waveform::Ukulele:
    case Waveform::Violin:
    case Waveform::Percussion:
    case Waveform::Laser:
    case Waveform::Gun:
    case Waveform::Ouch:
      return 0;
    case Waveform::Count:
      break;
  }
  return 0;
}

const InstrumentSample *instrumentSample(Waveform selectedWave) {
  static const InstrumentSample accordion = {
      sample_accordion, 18237, 32000, 60, 1, true, 9091, 18229};
  static const InstrumentSample bass = {
      sample_bass, 31969, 32000, 72, 1, true, 15925, 31961};
  static const InstrumentSample banjo = {
      sample_banjo, 21759, 32000, 88, 1, false};
  static const InstrumentSample cello = {
      sample_cello, 27388, 32000, 72, 1, true, 9113, 12313};
  static const InstrumentSample clarinet = {
      sample_clarinet, 12037, 32000, 60, 1, true, 5190, 12029};
  static const InstrumentSample flute = {
      sample_flute, 22486, 32000, 60, 1, true, 11120, 22478};
  static const InstrumentSample gun = {
      sample_gun, 60968, 44100, 60, 2, false};
  static const InstrumentSample guitar = {
      sample_guitar, 32150, 32000, 60, 1, false};
  static const InstrumentSample laser = {
      sample_laser, 40675, 44100, 60, 2, false};
  static const InstrumentSample marimba = {
      sample_marimba, 17930, 32000, 60, 1, false};
  static const InstrumentSample ouch = {
      sample_ouch, 12984, 44100, 60, 1, false};
  static const InstrumentSample piano = {
      sample_piano, 40381, 44100, 60, 2, false};
  static const InstrumentSample percussion = {
      sample_percussion, 7723, 44100, 60, 2, false};
  static const InstrumentSample saxophone = {
      sample_saxophone, 15914, 32000, 60, 1, true, 7758, 15906};
  static const InstrumentSample trumpet = {
      sample_trumpet, 7230, 32000, 79, 1, true, 7102, 7225};
  static const InstrumentSample ukulele = {
      sample_ukulele, 30361, 32000, 60, 1, false};
  static const InstrumentSample violin = {
      sample_violin, 31956, 32000, 60, 1, true, 24772, 31950};

  switch (selectedWave) {
    case Waveform::Piano:
      return &piano;
    case Waveform::Marimba:
    case Waveform::Glockenspiel:
    case Waveform::Xylophone:
      return &marimba;
    case Waveform::Flute:
      return &flute;
    case Waveform::Clarinet:
      return &clarinet;
    case Waveform::Saxophone:
      return &saxophone;
    case Waveform::Trumpet:
      return &trumpet;
    case Waveform::Accordion:
      return &accordion;
    case Waveform::Violin:
      return &violin;
    case Waveform::Strings:
      return &cello;
    case Waveform::Bass:
      return &bass;
    case Waveform::Guitar:
      return &guitar;
    case Waveform::Banjo:
      return &banjo;
    case Waveform::Ukulele:
      return &ukulele;
    case Waveform::Percussion:
      return &percussion;
    case Waveform::Laser:
      return &laser;
    case Waveform::Gun:
      return &gun;
    case Waveform::Ouch:
      return &ouch;
    default:
      return nullptr;
  }
}

uint32_t midiNoteFrequency(uint8_t midiNote) {
  SynthSettings rootSettings;
  rootSettings.noteIndex = midiNote % 12;
  rootSettings.octave = static_cast<int8_t>(midiNote / 12) - 1;
  return currentFrequencyHz(rootSettings);
}

int16_t sampleFrameValue(const InstrumentSample &sample, uint32_t frame) {
  const uint32_t sampleIndex = frame * sample.channelCount;
  int32_t channelSum = 0;
  for (uint8_t channel = 0; channel < sample.channelCount; ++channel) {
    channelSum += sample.data[sampleIndex + channel];
  }
  return static_cast<int16_t>(channelSum / sample.channelCount);
}

int16_t interpolatedSample(const InstrumentSample &sample,
                           uint64_t positionQ16) {
  const uint32_t index = static_cast<uint32_t>(positionQ16 >> 16);
  if (index >= sample.frameCount) {
    return 0;
  }
  const uint32_t nextIndex =
      index + 1 < sample.frameCount ? index + 1 : index;
  const uint32_t fraction = static_cast<uint32_t>(positionQ16 & 0xFFFF);
  const int32_t first = sampleFrameValue(sample, index);
  const int32_t second = sampleFrameValue(sample, nextIndex);
  return static_cast<int16_t>(
      first + (static_cast<int64_t>(second - first) * fraction) / 65536);
}

int32_t normalizedLoopSample(int32_t value, uint64_t positionQ16,
                             uint32_t loopStartFrame,
                             uint32_t loopEndFrame,
                             const uint16_t *loopGainQ15,
                             uint32_t loopGainPositionScaleQ32) {
  if (loopGainQ15 == nullptr || loopGainPositionScaleQ32 == 0) {
    return value;
  }

  const uint64_t loopStartQ16 =
      static_cast<uint64_t>(loopStartFrame) << 16;
  const uint64_t loopEndQ16 = static_cast<uint64_t>(loopEndFrame) << 16;
  if (positionQ16 < loopStartQ16 || positionQ16 >= loopEndQ16) {
    return value;
  }
  const uint64_t bandPositionQ16 =
      ((positionQ16 - loopStartQ16) * loopGainPositionScaleQ32) >> 32;
  uint32_t band = static_cast<uint32_t>(bandPositionQ16 >> 16);
  if (band >= LOOP_GAIN_BAND_COUNT) {
    band = LOOP_GAIN_BAND_COUNT - 1;
  }
  const uint32_t nextBand = (band + 1) % LOOP_GAIN_BAND_COUNT;
  const uint32_t fraction = static_cast<uint32_t>(bandPositionQ16 & 0xFFFF);
  const int32_t gainDifference =
      static_cast<int32_t>(loopGainQ15[nextBand]) - loopGainQ15[band];
  const int32_t gainQ15 =
      loopGainQ15[band] +
      static_cast<int32_t>((static_cast<int64_t>(gainDifference) *
                            fraction) >>
                           16);
  const int64_t normalizedValue =
      (static_cast<int64_t>(value) * gainQ15) >> 15;
  if (normalizedValue > INT16_MAX) {
    return INT16_MAX;
  }
  if (normalizedValue < INT16_MIN) {
    return INT16_MIN;
  }
  return static_cast<int32_t>(normalizedValue);
}

int16_t sampleInstrument(const InstrumentSample &sample,
                         uint64_t &positionQ16, bool sustainLoop,
                         uint32_t fadeFrames,
                         uint32_t fadeReciprocalQ32,
                         const uint16_t *loopGainQ15,
                         uint32_t loopGainPositionScaleQ32) {
  constexpr uint32_t TAGGED_LOOP_CROSSFADE_FRAMES = 32;
  constexpr uint32_t DEFAULT_LOOP_CROSSFADE_FRAMES = 320;
  const bool hasTaggedLoop = sample.loopStartFrame < sample.loopEndFrame;
  const uint32_t loopStart =
      hasTaggedLoop ? sample.loopStartFrame : sample.frameCount / 5;
  const uint32_t loopEnd =
      hasTaggedLoop ? sample.loopEndFrame : (sample.frameCount * 4) / 5;
  const uint32_t loopLength = loopEnd - loopStart;
  const uint32_t maxCrossfadeFrames =
      hasTaggedLoop ? TAGGED_LOOP_CROSSFADE_FRAMES
                    : DEFAULT_LOOP_CROSSFADE_FRAMES;
  const uint32_t crossfadeFrames =
      hasTaggedLoop
          ? (loopLength > 512 ? TAGGED_LOOP_CROSSFADE_FRAMES : 0)
          : (loopLength > maxCrossfadeFrames * 2
                 ? maxCrossfadeFrames
                 : loopLength / 4);
  const bool loop = sustainLoop && sample.loop;
  const uint64_t loopEndQ16 = static_cast<uint64_t>(loopEnd) << 16;

  if (loop && positionQ16 >= loopEndQ16) {
    const uint32_t loopLength = loopEnd - loopStart - crossfadeFrames;
    const uint64_t loopLengthQ16 = static_cast<uint64_t>(loopLength) << 16;
    positionQ16 =
        (static_cast<uint64_t>(loopStart + crossfadeFrames) << 16) +
        ((positionQ16 - loopEndQ16) % loopLengthQ16);
  }

  if (positionQ16 >= (static_cast<uint64_t>(sample.frameCount) << 16)) {
    return 0;
  }

  if (loop && crossfadeFrames > 0) {
    const uint32_t index = static_cast<uint32_t>(positionQ16 >> 16);
    const uint32_t crossfadeStart = loopEnd - crossfadeFrames;
    if (index >= crossfadeStart) {
      const uint32_t blendPosition = index - crossfadeStart;
      const uint64_t headPosition =
          (static_cast<uint64_t>(loopStart + blendPosition) << 16) |
          (positionQ16 & 0xFFFF);
      const int32_t tailValue = normalizedLoopSample(
          interpolatedSample(sample, positionQ16), positionQ16, loopStart,
          loopEnd,
          loopGainQ15, loopGainPositionScaleQ32);
      const int32_t headValue = normalizedLoopSample(
          interpolatedSample(sample, headPosition), headPosition, loopStart,
          loopEnd,
          loopGainQ15, loopGainPositionScaleQ32);
      const uint32_t blendDenominator =
          crossfadeFrames > 1 ? crossfadeFrames - 1 : 1;
      const uint32_t blend =
          (blendPosition * 65536UL) / blendDenominator;
      return static_cast<int16_t>(
          tailValue + (static_cast<int64_t>(headValue - tailValue) *
                       blend) / 65536);
    }
  }

  int32_t value = interpolatedSample(sample, positionQ16);
  if (loop) {
    value = normalizedLoopSample(value, positionQ16, loopStart, loopEnd,
                                 loopGainQ15,
                                 loopGainPositionScaleQ32);
  }
  if (!loop && fadeFrames > 0) {
    const uint32_t fadeStart = sample.frameCount - fadeFrames;
    const uint64_t fadeStartQ16 = static_cast<uint64_t>(fadeStart) << 16;
    if (positionQ16 >= fadeStartQ16) {
      const uint64_t fadeEndQ16 =
          static_cast<uint64_t>(sample.frameCount) << 16;
      const uint64_t fadeRemainingQ16 = fadeEndQ16 - positionQ16;
      uint64_t gainQ16 =
          (fadeRemainingQ16 * fadeReciprocalQ32) >> 32;
      if (gainQ16 > 65536) {
        gainQ16 = 65536;
      }
      value = static_cast<int32_t>(
          (static_cast<int64_t>(value) * gainQ16) >> 16);
    }
  }
  return static_cast<int16_t>(value);
}

uint32_t samplesForMs(uint16_t milliseconds) {
  const uint32_t count = (static_cast<uint32_t>(milliseconds) * SAMPLE_RATE) / 1000;
  return count > 0 ? count : 1;
}

void audioTask(void *) {
  struct AudioVoice {
    bool assigned = false;
    bool gate = false;
    uint8_t midiNote = 0;
    uint8_t velocity = 127;
    uint32_t order = 0;
    uint32_t phase = 0;
    uint32_t phaseStep = 0;
    uint32_t glideStartPhaseStep = 0;
    uint32_t glideTargetPhaseStep = 0;
    uint32_t glideProgress = NOTE_GLIDE_SAMPLES;
    int32_t velocityQ8 = 127 * 256;
    uint64_t samplePositionQ16 = 0;
    uint32_t stageSamples = 0;
    uint8_t envelope = 0;
    uint8_t attackStart = 0;
    uint8_t releaseStart = 0;
    uint32_t activeAttackSamples = MIN_NOTE_RAMP_SAMPLES;
    EnvelopeStage stage = EnvelopeStage::Off;
  };

  AudioVoice voices[MAX_POLYPHONY] = {};
  uint32_t chorusPhase = 0;
  uint32_t timbreModulationPhase = 0;
  uint16_t sampleLoopGainQ15[LOOP_GAIN_BAND_COUNT] = {};
  uint32_t sampleLoopGainPositionScaleQ32 = 0;
  size_t delayWriteIndex = 0;
  EffectMode observedEffect = EffectMode::Off;
  Waveform observedWaveform = Waveform::Sine;
  bool previouslyEnabled = true;
  int16_t samples[AUDIO_BLOCK_SIZE * 2];
  static const uint16_t polyphonyGainQ15[MAX_POLYPHONY + 1] = {
      0, 32768, 23170, 18919, 16384};

  for (;;) {
    SynthSettings state;
    portENTER_CRITICAL(&settingsMux);
    state = settings;
    portEXIT_CRITICAL(&settingsMux);

    if (state.effect != observedEffect) {
      memset(delayBuffer, 0, sizeof(delayBuffer));
      delayWriteIndex = 0;
      chorusPhase = 0;
      observedEffect = state.effect;
    }

    const InstrumentSample *selectedSample =
        instrumentSample(state.waveform);
    uint32_t sampleStepScale = 0;
    if (selectedSample != nullptr) {
      const uint32_t sampleRootFrequency =
          midiNoteFrequency(selectedSample->rootMidiNote);
      sampleStepScale = static_cast<uint32_t>(
          (static_cast<uint64_t>(selectedSample->sampleRate) * 65536ULL) /
          sampleRootFrequency);
    }
    if (state.waveform != observedWaveform) {
      observedWaveform = state.waveform;
      timbreModulationPhase = 0;
      sampleLoopGainPositionScaleQ32 = 0;
      for (uint8_t voice = 0; voice < MAX_POLYPHONY; ++voice) {
        voices[voice].samplePositionQ16 = 0;
      }
      if (selectedSample != nullptr && selectedSample->loop &&
          selectedSample->loopStartFrame < selectedSample->loopEndFrame) {
        const uint32_t loopLength =
            selectedSample->loopEndFrame - selectedSample->loopStartFrame;
        if (loopLength > 512) {
          uint64_t totalAbsoluteLevel = 0;
          uint32_t bandAbsoluteLevel[LOOP_GAIN_BAND_COUNT] = {};
          uint32_t bandPeak[LOOP_GAIN_BAND_COUNT] = {};

          for (uint32_t frame = selectedSample->loopStartFrame;
               frame < selectedSample->loopEndFrame; ++frame) {
            const int32_t value = sampleFrameValue(*selectedSample, frame);
            totalAbsoluteLevel += value < 0 ? -value : value;
          }
          const uint32_t targetAbsoluteLevel =
              static_cast<uint32_t>(totalAbsoluteLevel / loopLength);

          for (uint32_t band = 0; band < LOOP_GAIN_BAND_COUNT; ++band) {
            const uint32_t bandStart =
                selectedSample->loopStartFrame +
                (static_cast<uint64_t>(loopLength) * band) /
                    LOOP_GAIN_BAND_COUNT;
            const uint32_t bandEnd =
                selectedSample->loopStartFrame +
                (static_cast<uint64_t>(loopLength) * (band + 1)) /
                    LOOP_GAIN_BAND_COUNT;
            uint64_t bandLevelSum = 0;
            uint32_t bandLevelPeak = 0;
            for (uint32_t frame = bandStart; frame < bandEnd; ++frame) {
              const int32_t value = sampleFrameValue(*selectedSample, frame);
              const uint32_t absoluteValue =
                  static_cast<uint32_t>(value < 0 ? -value : value);
              bandLevelSum += absoluteValue;
              if (absoluteValue > bandLevelPeak) {
                bandLevelPeak = absoluteValue;
              }
            }
            const uint32_t bandFrameCount = bandEnd - bandStart;
            bandAbsoluteLevel[band] = static_cast<uint32_t>(
                bandLevelSum / (bandFrameCount > 0 ? bandFrameCount : 1));
            bandPeak[band] = bandLevelPeak;
          }

          for (uint32_t band = 0; band < LOOP_GAIN_BAND_COUNT; ++band) {
            const uint32_t level =
                bandAbsoluteLevel[band] > 0 ? bandAbsoluteLevel[band] : 1;
            uint32_t gainQ15 = static_cast<uint32_t>(
                (static_cast<uint64_t>(targetAbsoluteLevel) << 15) / level);
            if (gainQ15 < 8192) {
              gainQ15 = 8192;
            }
            if (gainQ15 > 49152) {
              gainQ15 = 49152;
            }

            const uint32_t previousBand =
                (band + LOOP_GAIN_BAND_COUNT - 1) %
                LOOP_GAIN_BAND_COUNT;
            const uint32_t nextBand = (band + 1) % LOOP_GAIN_BAND_COUNT;
            const uint32_t previousPeak =
                bandPeak[previousBand] > bandPeak[band]
                    ? bandPeak[previousBand]
                    : bandPeak[band];
            const uint32_t nextPeak =
                bandPeak[band] > bandPeak[nextBand]
                    ? bandPeak[band]
                    : bandPeak[nextBand];
            const uint32_t previousSafeGain =
                previousPeak > 0 ? (32767UL << 15) / previousPeak : 49152;
            const uint32_t nextSafeGain =
                nextPeak > 0 ? (32767UL << 15) / nextPeak : 49152;
            const uint32_t safeGain =
                previousSafeGain < nextSafeGain ? previousSafeGain
                                                : nextSafeGain;
            if (gainQ15 > safeGain) {
              gainQ15 = safeGain;
            }
            sampleLoopGainQ15[band] = static_cast<uint16_t>(gainQ15);
          }
          sampleLoopGainPositionScaleQ32 = static_cast<uint32_t>(
              (static_cast<uint64_t>(LOOP_GAIN_BAND_COUNT) << 32) /
              loopLength);
        }
      }
    }

    const uint32_t configuredAttackSamples = samplesForMs(state.attackMs);
    const uint32_t attackSamples =
        configuredAttackSamples > MIN_NOTE_RAMP_SAMPLES
            ? configuredAttackSamples
            : MIN_NOTE_RAMP_SAMPLES;
    const uint32_t decaySamples = samplesForMs(state.decayMs);
    const uint32_t configuredReleaseSamples = samplesForMs(state.releaseMs);
    const uint32_t releaseSamples =
        configuredReleaseSamples > MIN_NOTE_RAMP_SAMPLES
            ? configuredReleaseSamples
            : MIN_NOTE_RAMP_SAMPLES;
    const uint8_t sustainLevel =
        static_cast<uint8_t>((static_cast<uint16_t>(state.sustainPercent) * 255) / 100);
    const size_t configuredDelaySamples =
        (static_cast<size_t>(state.delayMs) * SAMPLE_RATE) / 1000;
    const size_t chorusBaseSamples = (SAMPLE_RATE * 18UL) / 1000;
    const size_t chorusDepthSamples = (SAMPLE_RATE * 7UL) / 1000;
    const uint32_t chorusPhaseStep =
        static_cast<uint32_t>((1ULL << 32) / (SAMPLE_RATE * 4ULL));

    if (state.outputEnabled) {
      for (uint8_t voiceIndex = 0; voiceIndex < MAX_POLYPHONY;
           ++voiceIndex) {
        AudioVoice &voice = voices[voiceIndex];
        if (!voice.assigned || !voice.gate) {
          continue;
        }
        bool stillHeld = false;
        for (uint8_t noteIndex = 0; noteIndex < state.activeNoteCount;
             ++noteIndex) {
          const ActiveNote &note = state.activeNotes[noteIndex];
          if (voice.midiNote == note.midiNote && voice.order == note.order) {
            stillHeld = true;
            break;
          }
        }
        if (!stillHeld) {
          voice.gate = false;
          if (voice.stage != EnvelopeStage::Off &&
              voice.stage != EnvelopeStage::Release) {
            voice.stage = EnvelopeStage::Release;
            voice.stageSamples = 0;
            voice.releaseStart = voice.envelope;
          }
        }
      }

      for (uint8_t noteIndex = 0; noteIndex < state.activeNoteCount;
           ++noteIndex) {
        const ActiveNote &note = state.activeNotes[noteIndex];
        int8_t matchedVoice = -1;
        for (uint8_t voiceIndex = 0; voiceIndex < MAX_POLYPHONY;
             ++voiceIndex) {
          const AudioVoice &voice = voices[voiceIndex];
          if (voice.assigned && voice.midiNote == note.midiNote &&
              voice.order == note.order) {
            matchedVoice = static_cast<int8_t>(voiceIndex);
            break;
          }
        }

        if (matchedVoice >= 0) {
          AudioVoice &voice = voices[matchedVoice];
          if (!voice.gate) {
            voice.gate = true;
            voice.samplePositionQ16 = 0;
            voice.phase = 0;
            voice.attackStart = voice.envelope;
            voice.activeAttackSamples = attackSamples;
            voice.stage = EnvelopeStage::Attack;
            voice.stageSamples = 0;
          }
          voice.velocity = note.velocity;
          voice.velocityQ8 = static_cast<int32_t>(note.velocity) * 256;
          continue;
        }

        int8_t allocation = -1;
        for (uint8_t voiceIndex = 0; voiceIndex < MAX_POLYPHONY;
             ++voiceIndex) {
          if (!voices[voiceIndex].assigned ||
              voices[voiceIndex].stage == EnvelopeStage::Off) {
            allocation = static_cast<int8_t>(voiceIndex);
            break;
          }
        }
        if (allocation < 0) {
          for (uint8_t voiceIndex = 0; voiceIndex < MAX_POLYPHONY;
               ++voiceIndex) {
            if (!voices[voiceIndex].gate) {
              allocation = static_cast<int8_t>(voiceIndex);
              break;
            }
          }
        }
        if (allocation < 0) {
          allocation = 0;
          for (uint8_t voiceIndex = 1; voiceIndex < MAX_POLYPHONY;
               ++voiceIndex) {
            if (voices[voiceIndex].envelope <
                voices[allocation].envelope) {
              allocation = static_cast<int8_t>(voiceIndex);
            }
          }
        }

        AudioVoice &voice = voices[allocation];
        const uint8_t previousEnvelope = voice.envelope;
        voice.assigned = true;
        voice.gate = true;
        voice.midiNote = note.midiNote;
        voice.velocity = note.velocity;
        voice.order = note.order;
        voice.phase = 0;
        voice.phaseStep = 0;
        voice.glideStartPhaseStep = 0;
        voice.glideTargetPhaseStep = 0;
        voice.glideProgress = NOTE_GLIDE_SAMPLES;
        voice.velocityQ8 = static_cast<int32_t>(note.velocity) * 256;
        voice.samplePositionQ16 = 0;
        voice.stageSamples = 0;
        voice.envelope = previousEnvelope;
        voice.attackStart = previousEnvelope;
        voice.releaseStart = 0;
        voice.activeAttackSamples = attackSamples;
        voice.stage = EnvelopeStage::Attack;
      }
    }

    uint32_t sampleFadeFrames[MAX_POLYPHONY] = {};
    uint32_t sampleFadeReciprocalQ32[MAX_POLYPHONY] = {};
    for (uint8_t voiceIndex = 0; voiceIndex < MAX_POLYPHONY;
         ++voiceIndex) {
      AudioVoice &voice = voices[voiceIndex];
      if (!voice.assigned || voice.stage == EnvelopeStage::Off) {
        continue;
      }
      SynthSettings noteSettings = state;
      noteSettings.noteIndex = voice.midiNote % 12;
      noteSettings.octave =
          static_cast<int8_t>(voice.midiNote / 12) - 1;
      const uint32_t frequency = currentFrequencyHz(noteSettings);
      const uint32_t targetPhaseStep = static_cast<uint32_t>(
          (static_cast<uint64_t>(frequency) << 32) / SAMPLE_RATE);
      if (targetPhaseStep != voice.glideTargetPhaseStep) {
        if (voice.phaseStep == 0) {
          voice.phaseStep = targetPhaseStep;
          voice.glideStartPhaseStep = targetPhaseStep;
          voice.glideTargetPhaseStep = targetPhaseStep;
          voice.glideProgress = NOTE_GLIDE_SAMPLES;
        } else {
          voice.glideStartPhaseStep = voice.phaseStep;
          voice.glideTargetPhaseStep = targetPhaseStep;
          voice.glideProgress = 0;
        }
      }

      if (selectedSample != nullptr && !selectedSample->loop) {
        constexpr uint32_t ONE_SHOT_FADE_SAMPLES =
            (SAMPLE_RATE * 100) / 1000;
        const uint64_t targetSampleStepQ16 =
            (static_cast<uint64_t>(targetPhaseStep) * sampleStepScale) >> 32;
        const uint64_t requestedFadeFramesQ16 =
            targetSampleStepQ16 * ONE_SHOT_FADE_SAMPLES;
        sampleFadeFrames[voiceIndex] =
            static_cast<uint32_t>((requestedFadeFramesQ16 + 0xFFFF) >> 16);
        if (sampleFadeFrames[voiceIndex] < 64) {
          sampleFadeFrames[voiceIndex] = 64;
        }
        const uint32_t maximumFadeFrames = selectedSample->frameCount / 2;
        if (sampleFadeFrames[voiceIndex] > maximumFadeFrames) {
          sampleFadeFrames[voiceIndex] = maximumFadeFrames;
        }
        if (sampleFadeFrames[voiceIndex] > 0) {
          sampleFadeReciprocalQ32[voiceIndex] = static_cast<uint32_t>(
              (1ULL << 32) / sampleFadeFrames[voiceIndex]);
        }
      }
    }

    if (!state.outputEnabled) {
      if (previouslyEnabled) {
        memset(delayBuffer, 0, sizeof(delayBuffer));
        delayWriteIndex = 0;
        for (uint8_t voiceIndex = 0; voiceIndex < MAX_POLYPHONY;
             ++voiceIndex) {
          voices[voiceIndex].assigned = false;
          voices[voiceIndex].gate = false;
          voices[voiceIndex].stage = EnvelopeStage::Off;
          voices[voiceIndex].envelope = 0;
          voices[voiceIndex].samplePositionQ16 = 0;
        }
      }
      previouslyEnabled = false;
      memset(samples, 0, sizeof(samples));
    } else {
      previouslyEnabled = true;

      for (size_t i = 0; i < AUDIO_BLOCK_SIZE; ++i) {
        int32_t dryMix = 0;
        uint8_t heldVoiceCount = 0;
        const uint32_t modulationStep =
            state.waveform == Waveform::Bird
                ? BIRD_MOD_PHASE_STEP
                : CHOP_MOD_PHASE_STEP;
        for (uint8_t voiceIndex = 0; voiceIndex < MAX_POLYPHONY;
             ++voiceIndex) {
          AudioVoice &voice = voices[voiceIndex];
          if (!voice.assigned || voice.stage == EnvelopeStage::Off) {
            voice.assigned = false;
            continue;
          }

          switch (voice.stage) {
            case EnvelopeStage::Off:
              voice.envelope = 0;
              voice.assigned = false;
              continue;
            case EnvelopeStage::Attack:
              ++voice.stageSamples;
              voice.envelope = static_cast<uint8_t>(
                  voice.attackStart +
                  ((255 - voice.attackStart) * voice.stageSamples) /
                      voice.activeAttackSamples);
              if (voice.stageSamples >= voice.activeAttackSamples) {
                voice.envelope = 255;
                voice.attackStart = 0;
                voice.stageSamples = 0;
                voice.stage = EnvelopeStage::Decay;
              }
              break;
            case EnvelopeStage::Decay:
              ++voice.stageSamples;
              if (voice.stageSamples >= decaySamples) {
                voice.envelope = sustainLevel;
                voice.stageSamples = 0;
                voice.stage = EnvelopeStage::Sustain;
              } else {
                voice.envelope = static_cast<uint8_t>(
                    255 - ((255 - sustainLevel) * voice.stageSamples) /
                              decaySamples);
              }
              break;
            case EnvelopeStage::Sustain:
              voice.envelope = sustainLevel;
              break;
            case EnvelopeStage::Release:
              ++voice.stageSamples;
              if (voice.stageSamples >= releaseSamples) {
                voice.envelope = 0;
                voice.stageSamples = 0;
                voice.stage = EnvelopeStage::Off;
                voice.assigned = false;
                continue;
              }
              voice.envelope = static_cast<uint8_t>(
                  (static_cast<uint16_t>(voice.releaseStart) *
                   (releaseSamples - voice.stageSamples)) /
                  releaseSamples);
              break;
          }

          if (voice.glideProgress < NOTE_GLIDE_SAMPLES) {
            ++voice.glideProgress;
            const int64_t difference =
                static_cast<int64_t>(voice.glideTargetPhaseStep) -
                voice.glideStartPhaseStep;
            voice.phaseStep = static_cast<uint32_t>(
                static_cast<int64_t>(voice.glideStartPhaseStep) +
                (difference * voice.glideProgress) / NOTE_GLIDE_SAMPLES);
          } else {
            voice.phaseStep = voice.glideTargetPhaseStep;
          }

          int16_t wave = 0;
          if (selectedSample != nullptr) {
            wave = static_cast<int16_t>(
                sampleInstrument(
                    *selectedSample, voice.samplePositionQ16,
                    voice.stage != EnvelopeStage::Off,
                    sampleFadeFrames[voiceIndex],
                    sampleFadeReciprocalQ32[voiceIndex], sampleLoopGainQ15,
                    sampleLoopGainPositionScaleQ32) /
                256);
            voice.samplePositionQ16 +=
                (static_cast<uint64_t>(voice.phaseStep) * sampleStepScale) >>
                32;
          } else {
            wave = waveformSample(state.waveform, voice.phase,
                                  timbreModulationPhase);
            uint32_t samplePhaseStep = voice.phaseStep;
            if (state.waveform == Waveform::Bird) {
              samplePhaseStep = static_cast<uint32_t>(
                  static_cast<int64_t>(voice.phaseStep) +
                  (static_cast<int64_t>(voice.phaseStep) *
                   sineTable[timbreModulationPhase >> 24]) /
                      500);
            }
            voice.phase += samplePhaseStep;
          }
          int32_t waveEnvelopeQ8 =
              (static_cast<int32_t>(wave) * voice.envelope * 92 * 256) /
              (127 * 255);
          if (state.waveform == Waveform::Percussion) {
            waveEnvelopeQ8 = (waveEnvelopeQ8 * 460) / 256;
          }
          dryMix +=
              (waveEnvelopeQ8 * voice.velocityQ8) / (127 * 256 * 256);
          if (voice.gate && voice.envelope > 0 && voice.velocityQ8 > 0) {
            ++heldVoiceCount;
          }
        }
        timbreModulationPhase += modulationStep;
        const uint8_t mixVoiceCount =
            heldVoiceCount > 0 ? heldVoiceCount : 1;
        if (dryMix != 0) {
          dryMix = static_cast<int32_t>(
              (static_cast<int64_t>(dryMix) *
               polyphonyGainQ15[mixVoiceCount]) >>
              15);
        }
        int16_t dry = static_cast<int16_t>(
            softLimitAudio(dryMix, 100, 120));

        int16_t delayed = 0;
        size_t activeDelaySamples = configuredDelaySamples;
        if (state.effect == EffectMode::Chorus) {
          const int16_t modulation = sineTable[chorusPhase >> 24];
          activeDelaySamples = chorusBaseSamples +
              (static_cast<size_t>(modulation + 127) * chorusDepthSamples) / 254;
          chorusPhase += chorusPhaseStep;
        } else if (state.effect == EffectMode::Reverb) {
          activeDelaySamples = (SAMPLE_RATE * 53UL) / 1000;
        }

        if (state.effect == EffectMode::Distortion) {
          dry = static_cast<int16_t>(
              constrain(static_cast<int32_t>(dry) * 3, -100, 100));
        } else if ((state.effect == EffectMode::Delay ||
                    state.effect == EffectMode::Chorus ||
                    state.effect == EffectMode::Reverb) &&
                   activeDelaySamples > 0) {
          const size_t readIndex =
              (delayWriteIndex + DELAY_BUFFER_SAMPLES - activeDelaySamples) %
              DELAY_BUFFER_SAMPLES;
          delayed = delayBuffer[readIndex];
        }

        if (state.effect == EffectMode::Reverb) {
          const size_t tapOneIndex =
              (delayWriteIndex + DELAY_BUFFER_SAMPLES -
               (SAMPLE_RATE * 71UL) / 1000) % DELAY_BUFFER_SAMPLES;
          const size_t tapTwoIndex =
              (delayWriteIndex + DELAY_BUFFER_SAMPLES -
               (SAMPLE_RATE * 89UL) / 1000) % DELAY_BUFFER_SAMPLES;
          delayed = static_cast<int16_t>(
              (static_cast<int32_t>(delayed) + delayBuffer[tapOneIndex] +
               delayBuffer[tapTwoIndex]) / 3);
        }

        const bool usesDelay = state.effect == EffectMode::Delay ||
                               state.effect == EffectMode::Chorus ||
                               state.effect == EffectMode::Reverb;
        const int16_t feedbackSample = usesDelay
            ? static_cast<int16_t>(
                  dry + (static_cast<int32_t>(delayed) *
                         state.feedbackPercent) / 100)
            : 0;
        delayBuffer[delayWriteIndex] =
            constrain(feedbackSample, -120, 120);
        const int16_t mixed = usesDelay
            ? static_cast<int16_t>(
                  dry + (static_cast<int32_t>(delayed) * state.mixPercent) / 100)
            : dry;
        const int32_t volumeAdjusted =
            (static_cast<int32_t>(mixed) * state.volumePercent) /
            DEFAULT_VOLUME_PERCENT;
        const int32_t output = softLimitAudio(volumeAdjusted, 100, 120);
        const int16_t pcmSample = static_cast<int16_t>(output * 256);
        samples[i * 2] = pcmSample;
        samples[i * 2 + 1] = pcmSample;
        delayWriteIndex = (delayWriteIndex + 1) % DELAY_BUFFER_SAMPLES;
      }
    }

    size_t bytesWritten = 0;
    const esp_err_t error = i2s_channel_write(
        audioTxHandle, samples, sizeof(samples), &bytesWritten, 1000);
    if (error != ESP_OK) {
      reportAudioError("I2S block write", error);
    } else if (bytesWritten != sizeof(samples)) {
      Serial.printf("I2S short block: %u/%u bytes\n",
                    static_cast<unsigned>(bytesWritten),
                    static_cast<unsigned>(sizeof(samples)));
    }
  }
}

bool setupAudio() {
  i2s_chan_config_t channelConfig =
      I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  channelConfig.dma_desc_num = I2S_DMA_DESCRIPTOR_COUNT;
  channelConfig.dma_frame_num = AUDIO_BLOCK_SIZE;

  esp_err_t error = i2s_new_channel(&channelConfig, &audioTxHandle, nullptr);
  if (error != ESP_OK) {
    reportAudioError("I2S channel setup", error);
    return false;
  }

  const i2s_std_config_t standardConfig = {
      .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
      .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
          I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
      .gpio_cfg = {
          .mclk = I2S_GPIO_UNUSED,
          .bclk = PIN_I2S_BCLK,
          .ws = PIN_I2S_LRCLK,
          .dout = PIN_I2S_DOUT,
          .din = I2S_GPIO_UNUSED,
          .invert_flags = {
              .mclk_inv = false,
              .bclk_inv = false,
              .ws_inv = false
          }
      }
  };
  error = i2s_channel_init_std_mode(audioTxHandle, &standardConfig);
  if (error != ESP_OK) {
    reportAudioError("I2S standard-mode setup", error);
    i2s_del_channel(audioTxHandle);
    audioTxHandle = nullptr;
    return false;
  }

  error = i2s_channel_enable(audioTxHandle);
  if (error != ESP_OK) {
    reportAudioError("I2S channel enable", error);
    i2s_del_channel(audioTxHandle);
    audioTxHandle = nullptr;
    return false;
  }

  if (xTaskCreate(audioTask, "synth_audio", 4096, nullptr, 5,
                  &audioTaskHandle) != pdPASS) {
    Serial.println("Audio task creation failed");
    i2s_channel_disable(audioTxHandle);
    i2s_del_channel(audioTxHandle);
    audioTxHandle = nullptr;
    return false;
  }

  return true;
}

void refreshActiveNotesLocked() {
  settings.activeNoteCount = 0;
  if (manualGate) {
    int32_t midiNote =
        (static_cast<int32_t>(octave) + 1) * 12 + noteIndex;
    if (midiNote < MIDI_MIN_NOTE) {
      midiNote = MIDI_MIN_NOTE;
    } else if (midiNote > MIDI_MAX_NOTE) {
      midiNote = MIDI_MAX_NOTE;
    }
    settings.activeNotes[0] = {
        static_cast<uint8_t>(midiNote), 127, settings.triggerId};
    settings.activeNoteCount = 1;
    return;
  }

  for (uint16_t note = MIDI_MIN_NOTE; note <= MIDI_MAX_NOTE; ++note) {
    if (midiNotePresses[note] == 0) {
      continue;
    }
    uint8_t insertAt = 0;
    while (insertAt < settings.activeNoteCount &&
           settings.activeNotes[insertAt].order >= midiNoteOrder[note]) {
      ++insertAt;
    }
    if (insertAt >= MAX_POLYPHONY) {
      continue;
    }
    if (settings.activeNoteCount < MAX_POLYPHONY) {
      ++settings.activeNoteCount;
    }
    for (uint8_t move = settings.activeNoteCount - 1; move > insertAt;
         --move) {
      settings.activeNotes[move] = settings.activeNotes[move - 1];
    }
    settings.activeNotes[insertAt] = {
        static_cast<uint8_t>(note), midiNoteVelocities[note],
        midiNoteOrder[note]};
  }
  for (uint8_t i = settings.activeNoteCount; i < MAX_POLYPHONY; ++i) {
    settings.activeNotes[i] = {};
  }
}

void publishSettings() {
  portENTER_CRITICAL(&settingsMux);
  settings.noteIndex = noteIndex;
  settings.octave = octave;
  settings.waveform = waveform;
  settings.effect = effectMode;
  settings.attackMs = attackMs;
  settings.decayMs = decayMs;
  settings.sustainPercent = sustainPercent;
  settings.releaseMs = releaseMs;
  settings.delayMs = delayMs;
  settings.feedbackPercent = feedbackPercent;
  settings.mixPercent = mixPercent;
  settings.volumePercent = volumePercent;
  settings.pitchBend = pitchBend;
  settings.outputEnabled = outputEnabled;
  settings.gate = manualGate || midiGate;
  refreshActiveNotesLocked();
  portEXIT_CRITICAL(&settingsMux);
}

void triggerVoice(uint8_t newNote, int8_t newOctave) {
  noteIndex = newNote;
  octave = newOctave;
  manualGate = true;
  portENTER_CRITICAL(&settingsMux);
  settings.noteIndex = noteIndex;
  settings.octave = octave;
  settings.velocity = 127;
  settings.gate = true;
  ++settings.triggerId;
  refreshActiveNotesLocked();
  portEXIT_CRITICAL(&settingsMux);
}

void setVoiceGate(bool enabled) {
  manualGate = enabled;
  portENTER_CRITICAL(&settingsMux);
  settings.gate = manualGate || midiGate;
  if (enabled) {
    settings.velocity = 127;
    ++settings.triggerId;
  }
  refreshActiveNotesLocked();
  portEXIT_CRITICAL(&settingsMux);
}

void cancelStartupMelody(bool releaseVoice = true) {
  if (melodyPlaying) {
    melodyPlaying = false;
    melodyNoteActive = false;
    if (releaseVoice && manualGate) {
      setVoiceGate(false);
    }
  }
}

void clearMidiNotes() {
  memset(midiNotePresses, 0, sizeof(midiNotePresses));
  memset(midiKeyPresses, 0, sizeof(midiKeyPresses));
  memset(midiNoteVelocities, 0, sizeof(midiNoteVelocities));
  memset(midiNoteOrder, 0, sizeof(midiNoteOrder));
  midiGate = false;
  midiSustainPedal = false;
  portENTER_CRITICAL(&settingsMux);
  settings.gate = manualGate;
  refreshActiveNotesLocked();
  portEXIT_CRITICAL(&settingsMux);
}

int16_t newestMidiNote() {
  int16_t newest = -1;
  uint32_t newestOrder = 0;
  for (uint16_t note = MIDI_MIN_NOTE; note <= MIDI_MAX_NOTE; ++note) {
    if (midiNotePresses[note] > 0 && midiNoteOrder[note] >= newestOrder) {
      newestOrder = midiNoteOrder[note];
      newest = static_cast<int16_t>(note);
    }
  }
  return newest;
}

void triggerMidiNote(uint8_t midiNote, uint8_t velocity) {
  noteIndex = midiNote % 12;
  octave = static_cast<int8_t>(midiNote / 12) - 1;
  manualGate = false;
  midiGate = true;
  portENTER_CRITICAL(&settingsMux);
  settings.noteIndex = noteIndex;
  settings.octave = octave;
  settings.velocity = velocity;
  settings.gate = true;
  ++settings.triggerId;
  refreshActiveNotesLocked();
  portEXIT_CRITICAL(&settingsMux);
  markMidiDisplayDirty();
}

void handleMidiNoteOn(uint8_t midiNote, uint8_t velocity) {
  if (midiNote < MIDI_MIN_NOTE || midiNote > MIDI_MAX_NOTE) {
    return;
  }

  cancelStartupMelody(false);
  midiGate = true;
  manualGate = false;
  midiNotePresses[midiNote] = 1;
  midiKeyPresses[midiNote] = 1;
  midiNoteVelocities[midiNote] = velocity;
  midiNoteOrder[midiNote] = ++nextMidiOrder;
  triggerMidiNote(midiNote, velocity);
}

void handleMidiNoteOff(uint8_t midiNote) {
  if (midiNote < MIDI_MIN_NOTE || midiNote > MIDI_MAX_NOTE ||
      midiKeyPresses[midiNote] == 0) {
    return;
  }

  midiKeyPresses[midiNote] = 0;
  if (!midiSustainPedal) {
    midiNotePresses[midiNote] = 0;
  }
  const int16_t newest = newestMidiNote();
  if (newest >= 0) {
    noteIndex = static_cast<uint8_t>(newest % 12);
    octave = static_cast<int8_t>(newest / 12) - 1;
    midiGate = true;
    portENTER_CRITICAL(&settingsMux);
    settings.velocity = midiNoteVelocities[newest];
    portEXIT_CRITICAL(&settingsMux);
  } else {
    midiGate = false;
  }
  publishSettings();
  markMidiDisplayDirty();
}

void handleMidiSustain(bool enabled) {
  if (midiSustainPedal == enabled) {
    return;
  }
  midiSustainPedal = enabled;
  if (enabled) {
    return;
  }

  for (uint16_t note = MIDI_MIN_NOTE; note <= MIDI_MAX_NOTE; ++note) {
    if (midiKeyPresses[note] == 0) {
      midiNotePresses[note] = 0;
    }
  }
  const int16_t newest = newestMidiNote();
  if (newest >= 0) {
    noteIndex = static_cast<uint8_t>(newest % 12);
    octave = static_cast<int8_t>(newest / 12) - 1;
    midiGate = true;
    portENTER_CRITICAL(&settingsMux);
    settings.velocity = midiNoteVelocities[newest];
    portEXIT_CRITICAL(&settingsMux);
  } else {
    midiGate = false;
  }
  publishSettings();
  markMidiDisplayDirty();
}

uint16_t scaleMidiValue(uint8_t value, uint16_t maximum) {
  return static_cast<uint16_t>((static_cast<uint32_t>(value) * maximum) / 127);
}

void handleMidiControlChange(uint8_t control, uint8_t value) {
  switch (control) {
    case 64:
      handleMidiSustain(value >= 64);
      return;
    case 7:
      volumePercent = static_cast<uint8_t>(scaleMidiValue(value, 100));
      break;
    case 1:
    case 91:
      mixPercent = static_cast<uint8_t>(scaleMidiValue(value, 100));
      break;
    case 12:
      delayMs = scaleMidiValue(value, 500);
      break;
    case 13:
      feedbackPercent = static_cast<uint8_t>(scaleMidiValue(value, 80));
      break;
    case 70:
      sustainPercent = static_cast<uint8_t>(scaleMidiValue(value, 100));
      break;
    case 71:
      waveform = static_cast<Waveform>(
          (static_cast<uint16_t>(value) * WAVEFORM_COUNT) / 128);
      break;
    case 72:
      releaseMs = scaleMidiValue(value, 3000);
      break;
    case 73:
      attackMs = scaleMidiValue(value, 2000);
      break;
    case 75:
      decayMs = scaleMidiValue(value, 2000);
      break;
    case 120:
    case 123:
      clearMidiNotes();
      markMidiDisplayDirty();
      return;
    default:
      return;
  }
  publishSettings();
  markConfigurationDirty();
  displayDirty = true;
}

void handleMidiPacket(const midiEventPacket_t &packet) {
  const uint8_t command = packet.byte1 & 0xF0;
  switch (command) {
    case 0x80:
      handleMidiNoteOff(packet.byte2);
      break;
    case 0x90:
      if (packet.byte3 == 0) {
        handleMidiNoteOff(packet.byte2);
      } else {
        handleMidiNoteOn(packet.byte2, packet.byte3);
      }
      break;
    case 0xB0:
      handleMidiControlChange(packet.byte2, packet.byte3);
      break;
    case 0xC0:
      waveform = static_cast<Waveform>(packet.byte2 % WAVEFORM_COUNT);
      markConfigurationDirty();
      publishSettings();
      displayDirty = true;
      break;
    case 0xE0:
      pitchBend = static_cast<int16_t>(
          ((static_cast<uint16_t>(packet.byte3) << 7) | packet.byte2) - 8192);
      portENTER_CRITICAL(&settingsMux);
      settings.pitchBend = pitchBend;
      portEXIT_CRITICAL(&settingsMux);
      break;
    default:
      break;
  }
}

void pollUsbMidi() {
  midiEventPacket_t packet = {};
  while (usbMidiReady && usbMidi.readPacket(&packet)) {
    handleMidiPacket(packet);
  }
}

void serviceStartupMelody() {
  if (!melodyPlaying || !outputEnabled) {
    return;
  }

  const uint32_t now = millis();
  if (now < melodyDeadline) {
    return;
  }

  if (melodyNoteActive) {
    setVoiceGate(false);
    melodyNoteActive = false;
    melodyDeadline = now + 35;
    return;
  }

  if (melodyIndex >= sizeof(STARTUP_MELODY) / sizeof(STARTUP_MELODY[0])) {
    melodyPlaying = false;
    displayDirty = true;
    return;
  }

  const MelodyNote &note = STARTUP_MELODY[melodyIndex++];
  triggerVoice(note.noteIndex, note.octave);
  melodyNoteActive = true;
  melodyDeadline = now + note.durationMs;
}

int32_t clampValue(int32_t value, int32_t minimum, int32_t maximum) {
  return value < minimum ? minimum : (value > maximum ? maximum : value);
}

void adjustValue(int8_t direction) {
  if (!editing) {
    int8_t item = static_cast<int8_t>(selectedItem) + direction;
    if (item < 0) {
      item = static_cast<int8_t>(MenuItem::Count) - 1;
    } else if (item >= static_cast<int8_t>(MenuItem::Count)) {
      item = 0;
    }
    selectedItem = static_cast<MenuItem>(item);
    displayDirty = true;
    return;
  }

  const uint8_t oldNoteIndex = noteIndex;
  const int8_t oldOctave = octave;
  const Waveform oldWaveform = waveform;
  const EffectMode oldEffectMode = effectMode;
  const uint16_t oldAttackMs = attackMs;
  const uint16_t oldDecayMs = decayMs;
  const uint8_t oldSustainPercent = sustainPercent;
  const uint16_t oldReleaseMs = releaseMs;
  const uint16_t oldDelayMs = delayMs;
  const uint8_t oldFeedbackPercent = feedbackPercent;
  const uint8_t oldMixPercent = mixPercent;
  const uint8_t oldVolumePercent = volumePercent;

  switch (selectedItem) {
    case MenuItem::Note:
      noteIndex = static_cast<uint8_t>(
          (static_cast<int8_t>(noteIndex) + direction + 12) % 12);
      if (manualGate) {
        triggerVoice(noteIndex, octave);
      }
      break;
    case MenuItem::Octave:
      octave = static_cast<int8_t>(
          clampValue(octave + direction, MIN_OCTAVE, MAX_OCTAVE));
      if (manualGate) {
        triggerVoice(noteIndex, octave);
      }
      break;
    case MenuItem::Wave:
      waveform = static_cast<Waveform>(
          (static_cast<int8_t>(waveform) + direction + WAVEFORM_COUNT) %
          WAVEFORM_COUNT);
      break;
    case MenuItem::Volume:
      volumePercent = static_cast<uint8_t>(
          clampValue(volumePercent + direction * 5, 0, 100));
      break;
    case MenuItem::Effect:
      effectMode = static_cast<EffectMode>(
          (static_cast<int8_t>(effectMode) + direction + 5) % 5);
      break;
    case MenuItem::Attack:
      attackMs = static_cast<uint16_t>(
          clampValue(attackMs + direction * 10, 0, 2000));
      break;
    case MenuItem::Decay:
      decayMs = static_cast<uint16_t>(
          clampValue(decayMs + direction * 10, 0, 2000));
      break;
    case MenuItem::Sustain:
      sustainPercent = static_cast<uint8_t>(
          clampValue(sustainPercent + direction * 5, 0, 100));
      break;
    case MenuItem::Release:
      releaseMs = static_cast<uint16_t>(
          clampValue(releaseMs + direction * 10, 0, 3000));
      break;
    case MenuItem::Delay:
      delayMs = static_cast<uint16_t>(
          clampValue(delayMs + direction * 20, 0, 500));
      break;
    case MenuItem::Feedback:
      feedbackPercent = static_cast<uint8_t>(
          clampValue(feedbackPercent + direction * 5, 0, 80));
      break;
    case MenuItem::Mix:
      mixPercent = static_cast<uint8_t>(
          clampValue(mixPercent + direction * 5, 0, 100));
      break;
    case MenuItem::Gate:
    case MenuItem::Count:
      break;
  }

  publishSettings();
  if (oldNoteIndex != noteIndex || oldOctave != octave ||
      oldWaveform != waveform || oldEffectMode != effectMode ||
      oldAttackMs != attackMs || oldDecayMs != decayMs ||
      oldSustainPercent != sustainPercent || oldReleaseMs != releaseMs ||
      oldDelayMs != delayMs || oldFeedbackPercent != feedbackPercent ||
      oldMixPercent != mixPercent || oldVolumePercent != volumePercent) {
    markConfigurationDirty();
  }
  displayDirty = true;
}

void toggleOutput() {
  outputEnabled = !outputEnabled;
  if (!outputEnabled) {
    manualGate = false;
    clearMidiNotes();
    setVoiceGate(false);
  }
  publishSettings();
  markConfigurationDirty();
  saveConfiguration();
  displayDirty = true;
}

void handleShortPress() {
  cancelStartupMelody();
  if (selectedItem == MenuItem::Gate) {
    clearMidiNotes();
    manualGate = !manualGate;
    setVoiceGate(manualGate);
  } else {
    const bool exitingEdit = editing;
    editing = !editing;
    if (exitingEdit) {
      saveConfiguration();
    }
  }
  displayDirty = true;
}

void pollEncoder() {
  const uint8_t currentState =
      static_cast<uint8_t>((digitalRead(PIN_ENCODER_CLK) << 1) |
                           digitalRead(PIN_ENCODER_DT));
  const uint8_t transition = static_cast<uint8_t>((encoderState << 2) | currentState);
  encoderAccumulator += ENCODER_TRANSITIONS[transition];
  encoderState = currentState;

  if (encoderAccumulator >= 4) {
    cancelStartupMelody();
    adjustValue(1);
    encoderAccumulator = 0;
  } else if (encoderAccumulator <= -4) {
    cancelStartupMelody();
    adjustValue(-1);
    encoderAccumulator = 0;
  }

  const uint32_t now = millis();
  const bool rawPressed = digitalRead(PIN_ENCODER_SW) == LOW;
  if (rawPressed != buttonPressed &&
      now - lastButtonChangeAt >= BUTTON_DEBOUNCE_MS) {
    buttonPressed = rawPressed;
    lastButtonChangeAt = now;
    if (buttonPressed) {
      buttonDownAt = now;
      longPressHandled = false;
    } else if (!longPressHandled) {
      handleShortPress();
    }
  }

  if (buttonPressed && !longPressHandled &&
      now - buttonDownAt >= LONG_PRESS_MS) {
    cancelStartupMelody();
    toggleOutput();
    longPressHandled = true;
  }
}

const char *menuTitle(MenuItem item) {
  switch (item) {
    case MenuItem::Gate:
      return "GATE";
    case MenuItem::Note:
      return "NOTE";
    case MenuItem::Octave:
      return "OCTAVE";
    case MenuItem::Wave:
      return "VOICE";
    case MenuItem::Volume:
      return "VOLUME";
    case MenuItem::Effect:
      return "EFFECT";
    case MenuItem::Attack:
      return "ATTACK";
    case MenuItem::Decay:
      return "DECAY";
    case MenuItem::Sustain:
      return "SUSTAIN";
    case MenuItem::Release:
      return "RELEASE";
    case MenuItem::Delay:
      return "DELAY";
    case MenuItem::Feedback:
      return "FEEDBACK";
    case MenuItem::Mix:
      return "MIX";
    case MenuItem::Count:
      return "";
  }
  return "";
}

void printDuration(uint16_t milliseconds) {
  if (milliseconds >= 1000) {
    tft.print(milliseconds / 1000);
    tft.print('.');
    tft.print((milliseconds % 1000) / 100);
    tft.print('s');
  } else {
    tft.print(milliseconds);
    tft.print("ms");
  }
}

void drawSelectedValue() {
  switch (selectedItem) {
    case MenuItem::Gate:
      tft.print((manualGate || midiGate) ? "ON" : "OFF");
      break;
    case MenuItem::Note:
      tft.print(NOTE_NAMES[noteIndex]);
      tft.print(octave);
      break;
    case MenuItem::Octave:
      tft.print("OCT ");
      tft.print(octave);
      break;
    case MenuItem::Wave:
      tft.print(WAVE_NAMES[static_cast<uint8_t>(waveform)]);
      break;
    case MenuItem::Volume:
      tft.print(volumePercent);
      tft.print('%');
      break;
    case MenuItem::Effect:
      tft.print(EFFECT_NAMES[static_cast<uint8_t>(effectMode)]);
      break;
    case MenuItem::Attack:
      printDuration(attackMs);
      break;
    case MenuItem::Decay:
      printDuration(decayMs);
      break;
    case MenuItem::Sustain:
      tft.print(sustainPercent);
      tft.print('%');
      break;
    case MenuItem::Release:
      printDuration(releaseMs);
      break;
    case MenuItem::Delay:
      printDuration(delayMs);
      break;
    case MenuItem::Feedback:
      tft.print(feedbackPercent);
      tft.print('%');
      break;
    case MenuItem::Mix:
      tft.print(mixPercent);
      tft.print('%');
      break;
    case MenuItem::Count:
      break;
  }
}

uint8_t selectedValuePercent();

void drawMidiNoteReadout() {
  tft.fillRect(6, 34, 40, 22, UI_PANEL);
  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE, UI_PANEL);
  tft.setCursor(8, 37);
  tft.print(NOTE_NAMES[noteIndex]);
  tft.print(octave);
  tft.setTextSize(1);
}

void drawSelectedValueReadout() {
  tft.fillRect(7, 77, 66, 25, UI_PANEL);
  tft.setTextSize(2);
  tft.setTextColor(editing ? TFT_YELLOW : TFT_WHITE, UI_PANEL);
  tft.setCursor(9, 80);
  drawSelectedValue();
  tft.setTextSize(1);
  tft.fillRoundRect(9, 103, 62, 4, 2, UI_BACKGROUND);
  tft.fillRoundRect(9, 103,
                    static_cast<int16_t>((selectedValuePercent() * 62) / 100),
                    4, 2, editing ? TFT_YELLOW : UI_ACCENT);
}

uint8_t selectedValuePercent() {
  switch (selectedItem) {
    case MenuItem::Gate:
      return (manualGate || midiGate) ? 100 : 0;
    case MenuItem::Note:
      return static_cast<uint8_t>((noteIndex * 100) / 11);
    case MenuItem::Octave:
      return static_cast<uint8_t>(
          ((octave - MIN_OCTAVE) * 100) / (MAX_OCTAVE - MIN_OCTAVE));
    case MenuItem::Wave:
      return static_cast<uint8_t>(
          (static_cast<uint8_t>(waveform) * 100) / (WAVEFORM_COUNT - 1));
    case MenuItem::Volume:
      return volumePercent;
    case MenuItem::Effect:
      return static_cast<uint8_t>(
          (static_cast<uint8_t>(effectMode) * 100) / 4);
    case MenuItem::Attack:
      return static_cast<uint8_t>((attackMs * 100UL) / 2000);
    case MenuItem::Decay:
      return static_cast<uint8_t>((decayMs * 100UL) / 2000);
    case MenuItem::Sustain:
      return sustainPercent;
    case MenuItem::Release:
      return static_cast<uint8_t>((releaseMs * 100UL) / 3000);
    case MenuItem::Delay:
      return static_cast<uint8_t>((delayMs * 100UL) / 500);
    case MenuItem::Feedback:
      return static_cast<uint8_t>((feedbackPercent * 100UL) / 80);
    case MenuItem::Mix:
      return mixPercent;
    case MenuItem::Count:
      return 0;
  }
  return 0;
}

void drawWaveformPreview(int16_t x, int16_t y) {
  tft.fillRect(x, y, 22, 16, UI_BACKGROUND);
  const InstrumentSample *selectedSample = instrumentSample(waveform);
  int16_t previousY = y + 8;
  for (uint8_t sample = 0; sample < 16; ++sample) {
    int16_t value = 0;
    if (selectedSample != nullptr) {
      const uint32_t frame =
          (static_cast<uint32_t>(sample) * selectedSample->frameCount) / 32;
      value = static_cast<int16_t>(sampleFrameValue(*selectedSample, frame) /
                                   256);
    } else {
      const uint32_t phase = static_cast<uint32_t>(sample) << 28;
      value = waveformSample(waveform, phase);
    }
    const int16_t currentY = y + 8 - (value * 6) / 127;
    if (sample > 0) {
      tft.drawLine(x + sample - 1, previousY, x + sample, currentY, UI_ACCENT);
    }
    previousY = currentY;
  }
}

void drawScreen() {
  tft.fillScreen(UI_BACKGROUND);
  tft.fillRect(0, 0, 80, 18, UI_PANEL);
  tft.setTextWrap(false);
  tft.setTextSize(1);
  tft.setTextColor(UI_ACCENT, UI_PANEL);
  tft.setCursor(5, 5);
  tft.print("A-Synth");
  tft.setTextColor(usbMidiReady ? UI_GREEN : UI_MUTED, UI_PANEL);
  tft.setCursor(49, 5);
  tft.print("MIDI");
  tft.fillCircle(74, 9, 2, usbMidiReady ? UI_GREEN : UI_RED);

  tft.fillRoundRect(4, 22, 72, 35, 5, UI_PANEL);
  tft.setTextColor(UI_MUTED, UI_PANEL);
  tft.setCursor(9, 26);
  tft.print("VOICE");
  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE, UI_PANEL);
  tft.setCursor(8, 37);
  tft.print(NOTE_NAMES[noteIndex]);
  tft.print(octave);
  tft.setTextSize(1);
  tft.setTextColor(UI_ACCENT, UI_PANEL);
  tft.setCursor(49, 26);
  tft.print(WAVE_NAMES[static_cast<uint8_t>(waveform)]);
  drawWaveformPreview(49, 35);

  tft.fillRoundRect(4, 62, 72, 51, 5, UI_PANEL);
  tft.setTextSize(1);
  tft.setTextColor(editing ? UI_ACCENT : UI_MUTED, UI_PANEL);
  tft.setCursor(9, 67);
  tft.print(editing ? "EDITING" : menuTitle(selectedItem));
  tft.setTextSize(2);
  tft.setTextColor(editing ? TFT_YELLOW : TFT_WHITE, UI_PANEL);
  tft.setCursor(9, 80);
  drawSelectedValue();
  tft.fillRoundRect(9, 103, 62, 4, 2, UI_BACKGROUND);
  tft.fillRoundRect(9, 103,
                    static_cast<int16_t>((selectedValuePercent() * 62) / 100),
                    4, 2, editing ? TFT_YELLOW : UI_ACCENT);

  const uint8_t itemCount = static_cast<uint8_t>(MenuItem::Count);
  const uint8_t previousItem =
      (static_cast<uint8_t>(selectedItem) + itemCount - 1) % itemCount;
  const uint8_t nextItem =
      (static_cast<uint8_t>(selectedItem) + 1) % itemCount;
  tft.setTextSize(1);
  tft.setTextColor(UI_MUTED, UI_BACKGROUND);
  tft.setCursor(7, 120);
  tft.print("< ");
  tft.print(menuTitle(static_cast<MenuItem>(previousItem)));
  tft.setCursor(7, 133);
  tft.print("> ");
  tft.print(menuTitle(static_cast<MenuItem>(nextItem)));

  tft.fillRect(0, 147, 80, 13, UI_PANEL);
  tft.setTextColor(outputEnabled ? UI_GREEN : UI_RED, UI_PANEL);
  tft.setCursor(5, 150);
  tft.print(!audioReady ? "AUDIO ERROR" :
            (outputEnabled ? "HOLD: MUTE" : "SOUND MUTED"));

  displayDirty = false;
  midiNoteDisplayDirty = false;
  midiValueDisplayDirty = false;
}

void drawMainScreen() {
  drawScreen();
}

void drawBootSplash() {
  tft.fillScreen(UI_BACKGROUND);
  tft.pushImage(4, 17, ALDYDUINO_LOGO_WIDTH, ALDYDUINO_LOGO_HEIGHT,
                ALDYDUINO_LOGO);
  tft.setTextSize(1);
  tft.setTextColor(UI_GREEN, UI_BACKGROUND);
  tft.setCursor(13, 116);
  tft.print("ALDYDUINO");
  tft.setTextColor(TFT_WHITE, UI_BACKGROUND);
  tft.setCursor(16, 132);
  tft.print("USB MIDI");
  tft.setCursor(25, 145);
  tft.print("SYNTH");

}

}  // namespace

void setup() {
#if defined(LCD_ONLY_TEST)
  pinMode(PIN_TFT_BL, OUTPUT);
  digitalWrite(PIN_TFT_BL, TFT_BACKLIGHT_ON);
  tft.init();
  tft.setColorDepth(16);
  tft.setRotation(0);
  tft.fillScreen(TFT_RED);
#else
  pinMode(PIN_ENCODER_SW, INPUT_PULLUP);
  pinMode(PIN_ENCODER_DT, INPUT_PULLUP);
  pinMode(PIN_ENCODER_CLK, INPUT_PULLUP);
  pinMode(PIN_GATE_LED, OUTPUT);
  digitalWrite(PIN_GATE_LED, LOW);
  Serial.begin(115200);
  loadConfiguration();
  publishSettings();
  usbMidi.begin();
  USB.onEvent(ARDUINO_USB_STOPPED_EVENT, onMidiTransportLost);
  USB.onEvent(ARDUINO_USB_SUSPEND_EVENT, onMidiTransportLost);
  usbMidiReady = USB.begin();
  if (!usbMidiReady) {
    Serial.println("USB MIDI device startup failed");
  }

  for (uint16_t i = 0; i < 256; ++i) {
    sineTable[i] = static_cast<int8_t>(
        lroundf(sinf((2.0f * PI * i) / 256.0f) * 127.0f));
  }

  encoderState = static_cast<uint8_t>((digitalRead(PIN_ENCODER_CLK) << 1) |
                                      digitalRead(PIN_ENCODER_DT));

  tft.init();
  tft.setColorDepth(16);
  tft.setRotation(0);
  pinMode(PIN_TFT_BL, OUTPUT);
  digitalWrite(PIN_TFT_BL, TFT_BACKLIGHT_ON);
  drawBootSplash();
  bootSplashActive = true;
  bootSplashDeadline = millis() + BOOT_SPLASH_DURATION_MS;
  displayDirty = true;

  audioReady = setupAudio();
  if (audioReady) {
    melodyPlaying = true;
    melodyDeadline = millis() + STARTUP_AUDIO_SETTLE_MS;
  }
#endif
}

void loop() {
#if defined(LCD_ONLY_TEST)
  static uint8_t colorIndex = 0;
  static const uint16_t colors[] = {
      TFT_RED, TFT_GREEN, TFT_BLUE, TFT_WHITE
  };
  tft.fillScreen(colors[colorIndex]);
  if (colorIndex == 3) {
    tft.setTextColor(TFT_BLACK, TFT_WHITE);
    tft.setCursor(5, 75);
    tft.print("LCD TEST");
  }
  colorIndex = (colorIndex + 1) % (sizeof(colors) / sizeof(colors[0]));
  delay(2000);
#else
  if (midiTransportLost) {
    midiTransportLost = false;
    clearMidiNotes();
    markMidiDisplayDirty();
  }
  pollUsbMidi();
  pollEncoder();
  serviceStartupMelody();
  digitalWrite(PIN_GATE_LED, (manualGate || midiGate) ? HIGH : LOW);
  const uint32_t now = millis();
  saveConfigurationWhenDue(now);
  if (bootSplashActive &&
      static_cast<int32_t>(now - bootSplashDeadline) >= 0) {
    bootSplashActive = false;
    drawMainScreen();
    lastDisplayRefresh = now;
  } else if (!bootSplashActive && displayDirty &&
             now - lastDisplayRefresh >= DISPLAY_REFRESH_INTERVAL_MS) {
    drawScreen();
    lastDisplayRefresh = now;
  } else if (!bootSplashActive &&
             (midiNoteDisplayDirty || midiValueDisplayDirty) &&
             now - lastDisplayRefresh >= DISPLAY_REFRESH_INTERVAL_MS) {
    if (midiNoteDisplayDirty) {
      drawMidiNoteReadout();
      midiNoteDisplayDirty = false;
    }
    if (midiValueDisplayDirty) {
      drawSelectedValueReadout();
      midiValueDisplayDirty = false;
    }
    lastDisplayRefresh = now;
  }
  taskYIELD();
#endif
}
