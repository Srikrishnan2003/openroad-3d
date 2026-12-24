#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace orr {

struct AudioParams {
    float speedKmh = 0.0f;
    float throttle = 0.0f;     // 0..1
    float drift = 0.0f;        // 0..1 tire screech intensity
    float rain = 0.0f;         // 0..1 rain ambient intensity
    float boost = 0.0f;        // 0..1 turbo whine
    float bumpImpulse = 0.0f;  // 0..1 one-shot thud trigger (decayed by synth)
    float tunnelFactor = 0.0f; // 0..1 smooth muffle + short tunnel echo reverb
    float sirenGain = 0.0f;    // 0..1 distance-attenuated police siren
    float sirenDoppler = 1.0f; // 0.84..1.18 Doppler shift multiplier
    float scrapeGain = 0.0f;   // 0..1 metallic side-by-side / guardrail scrape
    int gear = 1;              // -1..6
    bool airborne = false;
    bool onRoad = true;
};

// Mixer slots for short mono Opus (24-32 kbps) impact stems layered over the live synth.
// When no external decoded bank is registered, crisp zero-byte procedural fallbacks fire.
enum class StemKind : uint8_t {
    CrashCrunch  = 0,
    GlassShatter = 1,
    ExhaustPop   = 2,
    Thunder      = 3,
    Count        = 4,
};

// Zero-asset procedural sound synthesizer (~2.5 KB compiled code, 0 bytes audio files!)
// Decoupled from game physics and ready to layer decoded mono Opus (24-32 kbps) impact stems.
class AudioSynth {
public:
    explicit AudioSynth(uint32_t sampleRate = 22050);

    void setParams(const AudioParams& p);
    void triggerBump(float strength); // 0..1

    // Register a decoded mono PCM stem buffer (caller owns lifetime; safe before audio starts).
    void registerStem(StemKind kind, const int16_t* pcmMono, size_t frameCount);
    // Fire a stem one-shot layered over the synth (plays registered PCM or procedural fallback).
    void triggerStem(StemKind kind, float gain = 1.0f);
    // Zero-byte procedural feedback voices:
    void triggerHorn(float gain = 1.0f, float pitchScale = 1.0f); // dual-tone 400+500 Hz car horn burst
    void triggerChime(float pitchScale = 1.0f);                   // crisp near-miss combo chime
    void triggerRadarBeep();                                      // dual-beep speed-trap radar ping

    void render(int16_t* outMono, size_t frameCount);

    float currentRpm() const { return smoothRpm_; }
    bool hasStem(StemKind kind) const {
        size_t idx = static_cast<size_t>(kind);
        return idx < stems_.size() && stems_[idx].pcm != nullptr && stems_[idx].length > 0;
    }

private:
    struct StemSlot {
        const int16_t* pcm = nullptr;
        size_t length = 0;
        size_t cursor = 0;
        float gain = 0.0f;
        float fallbackEnv = 0.0f;
        float fallbackPhase = 0.0f;
        bool active = false;
    };

    static constexpr size_t kTunnelDelayLen = 1024; // ~46 ms mono echo ring buffer (zero heap!)

    float nextNoise();

    uint32_t sampleRate_ = 22050;
    AudioParams params_{};
    float phaseEngine_ = 0.0f;
    float phaseSub_ = 0.0f;
    float phaseTurbo_ = 0.0f;
    float smoothRpm_ = 0.18f;
    float smoothScreech_ = 0.0f;
    float smoothWind_ = 0.0f;
    float smoothRain_ = 0.0f;
    float smoothTunnel_ = 0.0f;
    float screechLp_ = 0.0f;
    float screechBp_ = 0.0f;
    float rainLp_ = 0.0f;
    float thunderLp_ = 0.0f;
    float tunnelLp_ = 0.0f;
    float bumpEnv_ = 0.0f;
    float bumpPhase_ = 0.0f;
    float shiftPopEnv_ = 0.0f;
    // Dual-tone car horn (~400 Hz + 500 Hz detuned saw/square, soft bandpass)
    float hornTime_ = 0.0f;
    float hornDur_ = 0.0f;
    float hornGain_ = 0.0f;
    float hornPitch_ = 1.0f;
    float hornPhaseA_ = 0.0f;
    float hornPhaseB_ = 0.0f;
    float hornLp_ = 0.0f;
    float hornHp_ = 0.0f;
    // Near-miss combo arpeggio chime
    float chimeTime_ = 0.0f;
    float chimeDur_ = 0.0f;
    float chimePitch_ = 1.0f;
    float chimePhase_ = 0.0f;
    // Speed-trap dual-beep radar ping
    float beepTime_ = 0.0f;
    float beepDur_ = 0.0f;
    float beepPhase_ = 0.0f;
    // Dual-tone alternating police siren (Doppler-shifted) & metallic scrape voice
    float smoothSiren_ = 0.0f;
    float smoothScrape_ = 0.0f;
    float sirenModPhase_ = 0.0f;
    float sirenPhase_ = 0.0f;
    float scrapePhaseA_ = 0.0f;
    float scrapePhaseB_ = 0.0f;
    float scrapeLp_ = 0.0f;
    float scrapeHp_ = 0.0f;
    int lastGear_ = 1;
    uint32_t noiseState_ = 0x13579BDFu;
    size_t delayCursor_ = 0;
    std::array<float, kTunnelDelayLen> delayBuf_{};
    std::array<StemSlot, static_cast<size_t>(StemKind::Count)> stems_{};
};

} // namespace orr
