#include "engine/audio/audio_synth.hpp"
#include "engine/core/math.hpp"

#include <algorithm>
#include <cmath>

namespace orr {

AudioSynth::AudioSynth(uint32_t sampleRate) : sampleRate_(sampleRate ? sampleRate : 22050u) {}

void AudioSynth::setParams(const AudioParams& p) {
    if (p.gear != lastGear_ && p.gear > 0 && lastGear_ > 0 && p.speedKmh > 15.0f) {
        bool highRpmShift = (smoothRpm_ > 0.62f || p.boost > 0.1f);
        shiftPopEnv_ = highRpmShift ? 0.95f : 0.62f; // punchy turbo blow-off crackle on high-RPM upshifts!
        triggerStem(StemKind::ExhaustPop, highRpmShift ? 0.85f : 0.45f);
    }
    lastGear_ = p.gear;
    params_ = p;
}

void AudioSynth::triggerBump(float strength) {
    float s = clampf(strength, 0.0f, 1.0f);
    if (s > bumpEnv_) {
        bumpEnv_ = s;
        bumpPhase_ = 0.0f;
    }
    if (s > 0.30f) {
        triggerStem(StemKind::CrashCrunch, s);
    }
    if (s > 0.42f) {
        triggerStem(StemKind::GlassShatter, clampf((s - 0.25f) * 1.15f, 0.35f, 1.0f));
    }
}

void AudioSynth::registerStem(StemKind kind, const int16_t* pcmMono, size_t frameCount) {
    size_t idx = static_cast<size_t>(kind);
    if (idx >= stems_.size()) return;
    stems_[idx].pcm = pcmMono;
    stems_[idx].length = pcmMono ? frameCount : 0;
    stems_[idx].cursor = 0;
    stems_[idx].active = false;
}

void AudioSynth::triggerStem(StemKind kind, float gain) {
    size_t idx = static_cast<size_t>(kind);
    if (idx >= stems_.size()) return;
    StemSlot& slot = stems_[idx];
    slot.gain = clampf(gain, 0.0f, 1.5f);
    slot.cursor = 0;
    slot.active = true;
    if (!slot.pcm || slot.length == 0) {
        slot.fallbackEnv = clampf(gain, 0.0f, 1.0f);
        slot.fallbackPhase = 0.0f;
    }
}

void AudioSynth::triggerHorn(float gain, float pitchScale) {
    float g = clampf(gain, 0.0f, 1.0f);
    // Avoid harsh overlapping clipping: only re-trigger if louder or current burst nearly finished
    if (hornTime_ >= hornDur_ * 0.72f || g > hornGain_ + 0.08f) {
        hornGain_ = g;
        hornPitch_ = clampf(pitchScale, 0.72f, 1.35f);
        hornDur_ = 0.28f;
        hornTime_ = 0.0f;
    }
}

void AudioSynth::triggerChime(float pitchScale) {
    chimePitch_ = clampf(pitchScale, 0.85f, 1.85f);
    chimeDur_ = 0.22f;
    chimeTime_ = 0.0f;
    chimePhase_ = 0.0f;
}

void AudioSynth::triggerRadarBeep() {
    beepDur_ = 0.26f;
    beepTime_ = 0.0f;
    beepPhase_ = 0.0f;
}

float AudioSynth::nextNoise() {
    uint32_t x = noiseState_;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    noiseState_ = x;
    return (static_cast<float>(x & 0xFFFFu) / 32767.5f) - 1.0f;
}

void AudioSynth::render(int16_t* outMono, size_t frameCount) {
    const float invSr = 1.0f / static_cast<float>(sampleRate_);
    const float smoothFast = 1.0f - std::exp(-invSr * 26.0f);
    const float smoothSlow = 1.0f - std::exp(-invSr * 12.0f);

    float targetRpm = 0.16f;
    if (params_.gear <= 0) {
        targetRpm = 0.18f + clampf(params_.speedKmh / 68.0f, 0.0f, 0.82f);
    } else {
        static constexpr float kGearTop[7] = {0.0f, 44.0f, 84.0f, 128.0f, 174.0f, 220.0f, 320.0f};
        float lo = (params_.gear > 1) ? kGearTop[params_.gear - 1] * 0.56f : 0.0f;
        float hi = kGearTop[params_.gear <= 6 ? params_.gear : 6];
        targetRpm = 0.20f + clampf((params_.speedKmh - lo) / std::max(hi - lo, 12.0f), 0.0f, 0.82f);
    }
    if (params_.airborne && params_.throttle > 0.1f) {
        targetRpm = std::max(targetRpm, 0.82f);
    }
    targetRpm = clampf(targetRpm + params_.throttle * 0.08f, 0.15f, 1.05f);

    const float screechTarget = (params_.airborne ? 0.0f : clampf(params_.drift, 0.0f, 1.0f));
    const float windTarget = clampf(params_.speedKmh / 240.0f, 0.0f, 1.0f);
    const float rainTarget = clampf(params_.rain, 0.0f, 1.0f);
    const float tunnelTarget = clampf(params_.tunnelFactor, 0.0f, 1.0f);
    const float sirenTarget = clampf(params_.sirenGain, 0.0f, 1.0f);
    const float sirenDoppler = clampf(params_.sirenDoppler, 0.82f, 1.20f);
    const float scrapeTarget = clampf(params_.scrapeGain, 0.0f, 1.0f);

    for (size_t i = 0; i < frameCount; ++i) {
        smoothRpm_ += (targetRpm - smoothRpm_) * smoothFast;
        smoothScreech_ += (screechTarget - smoothScreech_) * smoothFast;
        smoothWind_ += (windTarget - smoothWind_) * smoothSlow;
        smoothRain_ += (rainTarget - smoothRain_) * smoothSlow;
        smoothTunnel_ += (tunnelTarget - smoothTunnel_) * smoothSlow;
        smoothSiren_ += (sirenTarget - smoothSiren_) * smoothSlow;
        smoothScrape_ += (scrapeTarget - smoothScrape_) * smoothFast;

        // 1. Multi-harmonic sports coupe engine
        float engFreq = 46.0f + smoothRpm_ * 172.0f;
        phaseEngine_ += engFreq * invSr;
        if (phaseEngine_ >= 1.0f) phaseEngine_ -= 1.0f;
        phaseSub_ += (engFreq * 0.5f) * invSr;
        if (phaseSub_ >= 1.0f) phaseSub_ -= 1.0f;

        float saw = phaseEngine_ * 2.0f - 1.0f;
        float sub = std::sin(phaseSub_ * kTwoPi);
        float h2 = std::sin(phaseEngine_ * kTwoPi * 2.0f);
        float engRaw = sub * 0.52f + saw * 0.34f + h2 * 0.24f;
        float loadGain = 0.19f + params_.throttle * 0.17f;
        float engSample = std::tanh(engRaw * (1.2f + params_.throttle * 0.8f)) * loadGain;

        float n = nextNoise();
        if (shiftPopEnv_ > 0.002f) {
            engSample += n * shiftPopEnv_ * 0.18f;
            shiftPopEnv_ *= (1.0f - invSr * 20.0f);
        }

        // 2. Turbo whistle under boost
        float turboSample = 0.0f;
        if (params_.boost > 0.05f) {
            float tFreq = 680.0f + smoothRpm_ * 920.0f;
            phaseTurbo_ += tFreq * invSr;
            if (phaseTurbo_ >= 1.0f) phaseTurbo_ -= 1.0f;
            turboSample = std::sin(phaseTurbo_ * kTwoPi) * params_.boost * 0.055f;
        }

        // 3. Tire screech / gravel crunch
        float screechSample = 0.0f;
        if (smoothScreech_ > 0.02f) {
            if (params_.onRoad) {
                screechLp_ += (n - screechLp_) * 0.38f;
                screechBp_ += (screechLp_ - screechBp_) * 0.18f;
                float mod = 0.72f + 0.28f * std::sin(phaseEngine_ * kTwoPi * 0.35f);
                screechSample = (screechLp_ - screechBp_) * smoothScreech_ * 0.32f * mod;
            } else {
                screechLp_ += (n - screechLp_) * 0.14f;
                screechSample = screechLp_ * smoothScreech_ * 0.24f;
            }
        }

        // 4. Wind rush + rain hiss (muffled slightly inside tunnels!)
        rainLp_ += (n - rainLp_) * 0.26f;
        float windSample = rainLp_ * (smoothWind_ * smoothWind_) * 0.11f;
        float rainSample = (n * 0.55f + rainLp_ * 0.45f) * smoothRain_ * 0.085f * (1.0f - smoothTunnel_ * 0.70f);

        // 5. Heavy collision thud
        float bumpSample = 0.0f;
        if (bumpEnv_ > 0.005f) {
            bumpPhase_ += (78.0f + bumpEnv_ * 35.0f) * invSr;
            bumpSample = (std::sin(bumpPhase_ * kTwoPi) * 0.7f + rainLp_ * 0.3f) * bumpEnv_ * 0.42f;
            bumpEnv_ *= (1.0f - invSr * 11.0f);
        }

        // 6. Layered Opus/PCM impact stem mixer slots (with enhanced procedural fallbacks!)
        float stemMix = 0.0f;
        for (size_t k = 0; k < stems_.size(); ++k) {
            StemSlot& slot = stems_[k];
            if (!slot.active) continue;
            if (slot.pcm && slot.cursor < slot.length) {
                stemMix += (static_cast<float>(slot.pcm[slot.cursor++]) / 32768.0f) * slot.gain;
                if (slot.cursor >= slot.length) slot.active = false;
            } else if (slot.fallbackEnv > 0.004f) {
                if (k == static_cast<size_t>(StemKind::CrashCrunch)) {
                    slot.fallbackPhase += (110.0f + slot.fallbackEnv * 90.0f) * invSr;
                    float metallic = std::sin(slot.fallbackPhase * kTwoPi * 3.1f) * 0.25f;
                    stemMix += (n * 0.65f + metallic) * slot.fallbackEnv * 0.30f;
                    slot.fallbackEnv *= (1.0f - invSr * 7.2f);
                } else if (k == static_cast<size_t>(StemKind::GlassShatter)) {
                    // Crisp high-frequency metallic glass tinkle burst on crash-cam hitstop
                    slot.fallbackPhase += (2600.0f + n * 420.0f) * invSr;
                    float shard = std::sin(slot.fallbackPhase * kTwoPi) * 0.45f + n * 0.55f;
                    stemMix += shard * slot.fallbackEnv * 0.19f;
                    slot.fallbackEnv *= (1.0f - invSr * 11.5f);
                } else if (k == static_cast<size_t>(StemKind::ExhaustPop)) {
                    // Subtle blow-off swoosh + crackle bark on high-RPM upshifts
                    slot.fallbackPhase += 520.0f * invSr;
                    float pshh = n * 0.58f + rainLp_ * 0.32f + std::sin(slot.fallbackPhase * kTwoPi) * 0.10f;
                    stemMix += pshh * slot.fallbackEnv * 0.15f;
                    slot.fallbackEnv *= (1.0f - invSr * 24.0f);
                } else {
                    thunderLp_ += (n - thunderLp_) * 0.048f;
                    stemMix += thunderLp_ * slot.fallbackEnv * 0.42f;
                    slot.fallbackEnv *= (1.0f - invSr * 1.15f);
                }
                if (slot.fallbackEnv <= 0.004f) slot.active = false;
            } else {
                slot.active = false;
            }
        }

        // 6b. Procedural dual-tone car horn (~400 Hz + 500 Hz detuned saw/square, soft bandpass!)
        float hornSample = 0.0f;
        if (hornTime_ < hornDur_ && hornGain_ > 0.01f) {
            float tNorm = hornTime_ / hornDur_;
            float atk = clampf(tNorm / 0.07f, 0.0f, 1.0f);
            float rel = clampf((1.0f - tNorm) / 0.14f, 0.0f, 1.0f);
            float env = atk * rel * hornGain_;

            float fA = 398.0f * hornPitch_;
            float fB = 502.5f * hornPitch_;
            hornPhaseA_ += fA * invSr;
            if (hornPhaseA_ >= 1.0f) hornPhaseA_ -= 1.0f;
            hornPhaseB_ += fB * invSr;
            if (hornPhaseB_ >= 1.0f) hornPhaseB_ -= 1.0f;

            float sawA = hornPhaseA_ * 2.0f - 1.0f;
            float sqA  = (hornPhaseA_ < 0.5f) ? 1.0f : -1.0f;
            float sawB = hornPhaseB_ * 2.0f - 1.0f;
            float sqB  = (hornPhaseB_ < 0.5f) ? 1.0f : -1.0f;
            float raw = (sawA * 0.55f + sqA * 0.45f) * 0.52f + (sawB * 0.55f + sqB * 0.45f) * 0.48f;

            // Soft bandpass (~240 Hz..1.6 kHz) so horn sounds brassy & authentic, not harsh
            hornLp_ += (raw - hornLp_) * 0.30f;
            hornHp_ += (hornLp_ - hornHp_) * 0.06f;
            hornSample = std::tanh((hornLp_ - hornHp_) * 1.65f) * env * 0.28f;
            hornTime_ += invSr;
        }

        // 6c. Crisp near-miss combo chime (quick ascending harmonic pluck)
        float chimeSample = 0.0f;
        if (chimeTime_ < chimeDur_) {
            float tNorm = chimeTime_ / chimeDur_;
            float f = ((tNorm < 0.42f) ? 880.0f : 1318.5f) * chimePitch_;
            chimePhase_ += f * invSr;
            if (chimePhase_ >= 1.0f) chimePhase_ -= 1.0f;
            float env = (1.0f - tNorm) * clampf(tNorm / 0.04f, 0.0f, 1.0f);
            chimeSample = (std::sin(chimePhase_ * kTwoPi) * 0.72f +
                           std::sin(chimePhase_ * kTwoPi * 2.0f) * 0.28f) * env * 0.20f;
            chimeTime_ += invSr;
        }

        // 6d. Dual-beep speed-trap radar ping
        float beepSample = 0.0f;
        if (beepTime_ < beepDur_) {
            bool on = (beepTime_ < 0.085f) || (beepTime_ > 0.135f && beepTime_ < 0.235f);
            if (on) {
                float f = (beepTime_ < 0.12f) ? 1480.0f : 1975.0f;
                beepPhase_ += f * invSr;
                if (beepPhase_ >= 1.0f) beepPhase_ -= 1.0f;
                beepSample = std::sin(beepPhase_ * kTwoPi) * 0.18f;
            }
            beepTime_ += invSr;
        }

        // 6e. Dual-tone alternating police siren (hi-lo yelp wail, Doppler-shifted!)
        float sirenSample = 0.0f;
        if (smoothSiren_ > 0.01f) {
            sirenModPhase_ += 1.65f * invSr;
            if (sirenModPhase_ >= 1.0f) sirenModPhase_ -= 1.0f;
            float alt = (sirenModPhase_ < 0.5f) ? 0.0f : 1.0f;
            float sweep = 0.5f - 0.5f * std::cos(sirenModPhase_ * kTwoPi);
            float baseF = lerpf(675.0f, 955.0f, lerpf(sweep, alt, 0.35f)) * sirenDoppler;
            sirenPhase_ += baseF * invSr;
            if (sirenPhase_ >= 1.0f) sirenPhase_ -= 1.0f;
            float sRaw = std::sin(sirenPhase_ * kTwoPi) * 0.72f +
                         std::sin(sirenPhase_ * kTwoPi * 2.0f) * 0.22f +
                         ((sirenPhase_ < 0.5f) ? 0.06f : -0.06f);
            sirenSample = sRaw * smoothSiren_ * 0.21f;
        }

        // 6f. Metallic side-by-side / guardrail scraping voice
        float scrapeSample = 0.0f;
        if (smoothScrape_ > 0.01f) {
            scrapeLp_ += (n - scrapeLp_) * 0.45f;
            scrapeHp_ += (scrapeLp_ - scrapeHp_) * 0.14f;
            scrapePhaseA_ += 1840.0f * invSr;
            if (scrapePhaseA_ >= 1.0f) scrapePhaseA_ -= 1.0f;
            scrapePhaseB_ += 2735.0f * invSr;
            if (scrapePhaseB_ >= 1.0f) scrapePhaseB_ -= 1.0f;
            float ring = std::sin(scrapePhaseA_ * kTwoPi) * 0.22f +
                         std::sin(scrapePhaseB_ * kTwoPi) * 0.14f;
            scrapeSample = ((scrapeLp_ - scrapeHp_) * 0.80f + ring * (0.5f + 0.5f * n)) * smoothScrape_ * 0.26f;
        }

        float mix = engSample + turboSample + screechSample + windSample + rainSample
                  + bumpSample + stemMix + hornSample + chimeSample + beepSample
                  + sirenSample + scrapeSample;

        // 7. Highway tunnel acoustic muffle + ~46 ms slapback reverb echo!
        if (smoothTunnel_ > 0.01f) {
            tunnelLp_ += (mix - tunnelLp_) * 0.30f;
            float delayed = delayBuf_[delayCursor_];
            delayBuf_[delayCursor_] = (tunnelLp_ * 0.65f + delayed * 0.38f);
            delayCursor_ = (delayCursor_ + 1u) % kTunnelDelayLen;
            float wetMix = tunnelLp_ * 0.85f + delayed * 0.42f;
            mix = lerpf(mix, wetMix, smoothTunnel_ * 0.72f);
        } else {
            delayBuf_[delayCursor_] = 0.0f;
            delayCursor_ = (delayCursor_ + 1u) % kTunnelDelayLen;
        }

        mix = clampf(mix, -0.95f, 0.95f);
        outMono[i] = static_cast<int16_t>(mix * 32000.0f);
    }
}

} // namespace orr
