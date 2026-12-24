#pragma once

#include "engine/core/math.hpp"

namespace orr {

struct TouchRect {
    float x = 0, y = 0, w = 0, h = 0;
    bool contains(float px, float py) const {
        return px >= x && px <= x + w && py >= y && py <= y + h;
    }
};

// Shared touch hitboxes used by both platform input (android_main.cpp) and Renderer HUD drawing.
struct TouchLayout {
    TouchRect steerLeft;
    TouchRect steerRight;
    TouchRect gas;
    TouchRect brake;
    TouchRect drift;
    TouchRect boost;
    TouchRect btnTime;
    TouchRect btnCam;
    TouchRect btnWeather;
    TouchRect btnGyro;
    TouchRect btnReset;
    float scale = 1.0f;
};

inline TouchLayout computeTouchLayout(int width, int height) {
    TouchLayout tl;
    float w = static_cast<float>(width);
    float h = static_cast<float>(height);
    float s = clampf(h / 720.0f, 0.70f, 2.2f);
    tl.scale = s;

    float pad = 26.0f * s;
    float btnW = 128.0f * s;
    float btnH = 112.0f * s;
    float gap = 14.0f * s;

    // Bottom-left: steering pair
    tl.steerLeft  = {pad, h - pad - btnH, btnW, btnH};
    tl.steerRight = {pad + btnW + gap, h - pad - btnH, btnW, btnH};

    // Bottom-right: gas (big rightmost), brake (left of gas), boost (above gas), drift (above brake)
    float gasW = 126.0f * s;
    float gasH = 136.0f * s;
    float brkW = 104.0f * s;
    float brkH = 108.0f * s;
    float auxH = 74.0f * s;

    tl.gas   = {w - pad - gasW, h - pad - gasH, gasW, gasH};
    tl.brake = {tl.gas.x - gap - brkW, h - pad - brkH, brkW, brkH};
    tl.boost = {tl.gas.x, tl.gas.y - gap - auxH, gasW, auxH};
    tl.drift = {tl.brake.x, tl.brake.y - gap - auxH, brkW, auxH};

    // Top-center compact utility pills (TIME, CAM, WX, GYRO, RESET)
    float pillW = 74.0f * s;
    float pillH = 42.0f * s;
    float topY = 18.0f * s;
    float totalW = pillW * 5.0f + gap * 4.0f;
    float startX = (w - totalW) * 0.5f;
    tl.btnTime    = {startX, topY, pillW, pillH};
    tl.btnCam     = {startX + (pillW + gap) * 1.0f, topY, pillW, pillH};
    tl.btnWeather = {startX + (pillW + gap) * 2.0f, topY, pillW, pillH};
    tl.btnGyro    = {startX + (pillW + gap) * 3.0f, topY, pillW, pillH};
    tl.btnReset   = {startX + (pillW + gap) * 4.0f, topY, pillW, pillH};
    return tl;
}

struct TouchState {
    bool left = false;
    bool right = false;
    bool gas = false;
    bool brake = false;
    bool drift = false;
    bool boost = false;
};

} // namespace orr
