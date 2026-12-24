#include "engine/audio/audio_synth.hpp"
#include "engine/core/binary_pack.hpp"
#include "engine/core/fixed_loop.hpp"
#include "engine/core/weather_director.hpp"
#include "engine/gfx/gl_loader.hpp"
#include "engine/gfx/renderer.hpp"
#include "engine/input/gyro_steering.hpp"
#include "engine/input/touch_layout.hpp"
#include "game/openroad/physics.hpp"
#include "game/openroad/traffic.hpp"
#include "game/openroad/world.hpp"

#include <EGL/egl.h>
#include <GLES3/gl3.h>
#include <SLES/OpenSLES.h>
#include <SLES/OpenSLES_Android.h>
#include <android/log.h>
#include <android/native_activity.h>
#include <android/sensor.h>
#include <android/window.h>
#include <android_native_app_glue.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <sys/stat.h>

#define LOGI(...) __android_log_print(ANDROID_LOG_INFO,  "OpenRoad3D", __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "OpenRoad3D", __VA_ARGS__)

namespace {

// Minimal zero-bloat OpenSL ES audio output (built into Android since API 9!)
struct AudioOutput {
    static constexpr uint32_t kSampleRate = 22050;
    static constexpr size_t kBufFrames = 512;

    SLObjectItf engineObj = nullptr;
    SLEngineItf engineIf = nullptr;
    SLObjectItf mixObj = nullptr;
    SLObjectItf playerObj = nullptr;
    SLPlayItf playerIf = nullptr;
    SLAndroidSimpleBufferQueueItf queueIf = nullptr;

    int16_t buffers[2][kBufFrames]{};
    int curBuf = 0;
    bool running = false;

    orr::AudioSynth synth{kSampleRate};
    std::atomic<int> speedKmh10{0};
    std::atomic<int> throttle100{0};
    std::atomic<int> drift100{0};
    std::atomic<int> rain100{0};
    std::atomic<int> boost100{0};
    std::atomic<int> gear{1};
    std::atomic<int> flags{1}; // bit0=onRoad, bit1=airborne
    std::atomic<int> pendingBump100{0};
    std::atomic<int> pendingThunder100{0};
    std::atomic<int> pendingHorn100{0};
    std::atomic<int> pendingHornPitch100{100};
    std::atomic<int> pendingChime100{0};
    std::atomic<int> pendingBeep{0};
    std::atomic<int> tunnel100{0};
    std::atomic<int> siren100{0};
    std::atomic<int> sirenDoppler100{100};
    std::atomic<int> scrape100{0};

    static void bufferCallback(SLAndroidSimpleBufferQueueItf bq, void* ctx) {
        auto* ao = static_cast<AudioOutput*>(ctx);
        if (!ao->running) return;
        orr::AudioParams p;
        p.speedKmh = ao->speedKmh10.load(std::memory_order_relaxed) * 0.1f;
        p.throttle = ao->throttle100.load(std::memory_order_relaxed) * 0.01f;
        p.drift    = ao->drift100.load(std::memory_order_relaxed) * 0.01f;
        p.rain     = ao->rain100.load(std::memory_order_relaxed) * 0.01f;
        p.boost    = ao->boost100.load(std::memory_order_relaxed) * 0.01f;
        p.tunnelFactor = ao->tunnel100.load(std::memory_order_relaxed) * 0.01f;
        p.sirenGain    = ao->siren100.load(std::memory_order_relaxed) * 0.01f;
        p.sirenDoppler = ao->sirenDoppler100.load(std::memory_order_relaxed) * 0.01f;
        p.scrapeGain   = ao->scrape100.load(std::memory_order_relaxed) * 0.01f;
        p.gear     = ao->gear.load(std::memory_order_relaxed);
        int fl     = ao->flags.load(std::memory_order_relaxed);
        p.onRoad   = (fl & 1) != 0;
        p.airborne = (fl & 2) != 0;
        int bump = ao->pendingBump100.exchange(0, std::memory_order_relaxed);
        if (bump > 0) ao->synth.triggerBump(bump * 0.01f);
        int thunder = ao->pendingThunder100.exchange(0, std::memory_order_relaxed);
        if (thunder > 0) ao->synth.triggerStem(orr::StemKind::Thunder, thunder * 0.01f);
        int horn = ao->pendingHorn100.exchange(0, std::memory_order_relaxed);
        if (horn > 0) {
            int hp = ao->pendingHornPitch100.load(std::memory_order_relaxed);
            ao->synth.triggerHorn(horn * 0.01f, hp * 0.01f);
        }
        int chime = ao->pendingChime100.exchange(0, std::memory_order_relaxed);
        if (chime > 0) ao->synth.triggerChime(chime * 0.01f);
        if (ao->pendingBeep.exchange(0, std::memory_order_relaxed) > 0) {
            ao->synth.triggerRadarBeep();
        }

        ao->synth.setParams(p);
        int16_t* dst = ao->buffers[ao->curBuf];
        ao->curBuf ^= 1;
        ao->synth.render(dst, kBufFrames);
        (*bq)->Enqueue(bq, dst, static_cast<SLuint32>(kBufFrames * sizeof(int16_t)));
    }

    bool init() {
        if (slCreateEngine(&engineObj, 0, nullptr, 0, nullptr, nullptr) != SL_RESULT_SUCCESS) return false;
        if ((*engineObj)->Realize(engineObj, SL_BOOLEAN_FALSE) != SL_RESULT_SUCCESS) return false;
        if ((*engineObj)->GetInterface(engineObj, SL_IID_ENGINE, &engineIf) != SL_RESULT_SUCCESS) return false;
        if ((*engineIf)->CreateOutputMix(engineIf, &mixObj, 0, nullptr, nullptr) != SL_RESULT_SUCCESS) return false;
        if ((*mixObj)->Realize(mixObj, SL_BOOLEAN_FALSE) != SL_RESULT_SUCCESS) return false;

        SLDataLocator_AndroidSimpleBufferQueue locBufq{SL_DATALOCATOR_ANDROIDSIMPLEBUFFERQUEUE, 2};
        SLDataFormat_PCM fmtPcm{
            SL_DATAFORMAT_PCM,
            1,
            kSampleRate * 1000u,
            SL_PCMSAMPLEFORMAT_FIXED_16,
            SL_PCMSAMPLEFORMAT_FIXED_16,
            SL_SPEAKER_FRONT_CENTER,
            SL_BYTEORDER_LITTLEENDIAN
        };
        SLDataSource audioSrc{&locBufq, &fmtPcm};
        SLDataLocator_OutputMix locOutmix{SL_DATALOCATOR_OUTPUTMIX, mixObj};
        SLDataSink audioSnk{&locOutmix, nullptr};

        const SLInterfaceID ids[1] = {SL_IID_BUFFERQUEUE};
        const SLboolean req[1] = {SL_BOOLEAN_TRUE};
        if ((*engineIf)->CreateAudioPlayer(engineIf, &playerObj, &audioSrc, &audioSnk, 1, ids, req) != SL_RESULT_SUCCESS) return false;
        if ((*playerObj)->Realize(playerObj, SL_BOOLEAN_FALSE) != SL_RESULT_SUCCESS) return false;
        if ((*playerObj)->GetInterface(playerObj, SL_IID_PLAY, &playerIf) != SL_RESULT_SUCCESS) return false;
        if ((*playerObj)->GetInterface(playerObj, SL_IID_BUFFERQUEUE, &queueIf) != SL_RESULT_SUCCESS) return false;
        if ((*queueIf)->RegisterCallback(queueIf, bufferCallback, this) != SL_RESULT_SUCCESS) return false;

        running = true;
        (*playerIf)->SetPlayState(playerIf, SL_PLAYSTATE_PLAYING);
        // Prime both double buffers immediately
        bufferCallback(queueIf, this);
        bufferCallback(queueIf, this);
        LOGI("OpenSL ES procedural synth started (%u Hz)", kSampleRate);
        return true;
    }

    void setPaused(bool paused) {
        if (!playerIf) return;
        (*playerIf)->SetPlayState(playerIf, paused ? SL_PLAYSTATE_PAUSED : SL_PLAYSTATE_PLAYING);
    }

    void shutdown() {
        running = false;
        if (playerObj) { (*playerObj)->Destroy(playerObj); playerObj = nullptr; }
        if (mixObj)    { (*mixObj)->Destroy(mixObj);       mixObj = nullptr; }
        if (engineObj) { (*engineObj)->Destroy(engineObj); engineObj = nullptr; }
        playerIf = nullptr;
        queueIf = nullptr;
        engineIf = nullptr;
    }
};

// Zero-bloat NDK sensor wrapper:
//   1. Prefers GAME_ROTATION_VECTOR (type 15, hardware-fused gyro+accel, no magnet distortion)
//   2. Falls back to GYROSCOPE + ACCELEROMETER complementary filter
//   3. Falls back to ACCELEROMETER only on budget devices without a gyro
struct SensorInput {
    static constexpr int kTypeGameRotationVector = 15;
    static constexpr int kRateUs = 10000; // 100 Hz (SENSOR_DELAY_GAME)

    ASensorManager* mgr = nullptr;
    ASensorEventQueue* queue = nullptr;
    const ASensor* gameRotSensor = nullptr;
    const ASensor* gyroSensor = nullptr;
    const ASensor* accelSensor = nullptr;
    bool usingGameRot = false;
    bool usingComplementary = false;
    bool active = false;
    int64_t lastRotNs = 0;
    int64_t lastGyroNs = 0;
    int64_t lastAccelNs = 0;
    orr::GyroSteering steering;

    void init(ALooper* looper) {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
        mgr = ASensorManager_getInstance();
#pragma clang diagnostic pop
        if (!mgr || !looper) return;
        queue = ASensorManager_createEventQueue(mgr, looper, LOOPER_ID_USER, nullptr, nullptr);
        if (!queue) return;

        gameRotSensor = ASensorManager_getDefaultSensor(mgr, kTypeGameRotationVector);
        gyroSensor = ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_GYROSCOPE);
        accelSensor = ASensorManager_getDefaultSensor(mgr, ASENSOR_TYPE_ACCELEROMETER);

        if (gameRotSensor) {
            usingGameRot = true;
            LOGI("Gyro steering: using GAME_ROTATION_VECTOR (100 Hz)");
        } else if (gyroSensor && accelSensor) {
            usingComplementary = true;
            LOGI("Gyro steering: using Complementary Filter (GYRO + ACCEL, 100 Hz)");
        } else if (accelSensor) {
            LOGI("Gyro steering: using ACCELEROMETER fallback (100 Hz)");
        } else {
            LOGE("Gyro steering: no motion sensors available");
        }
    }

    void setEnabled(bool enable) {
        if (!queue) return;
        if (enable && !active) {
            steering.reset();
            lastRotNs = lastGyroNs = lastAccelNs = 0;
            if (usingGameRot && gameRotSensor) {
                ASensorEventQueue_enableSensor(queue, gameRotSensor);
                ASensorEventQueue_setEventRate(queue, gameRotSensor, kRateUs);
            } else if (usingComplementary) {
                ASensorEventQueue_enableSensor(queue, accelSensor);
                ASensorEventQueue_setEventRate(queue, accelSensor, kRateUs);
                ASensorEventQueue_enableSensor(queue, gyroSensor);
                ASensorEventQueue_setEventRate(queue, gyroSensor, kRateUs);
            } else if (accelSensor) {
                ASensorEventQueue_enableSensor(queue, accelSensor);
                ASensorEventQueue_setEventRate(queue, accelSensor, kRateUs);
            }
            active = true;
        } else if (!enable && active) {
            if (gameRotSensor) ASensorEventQueue_disableSensor(queue, gameRotSensor);
            if (gyroSensor) ASensorEventQueue_disableSensor(queue, gyroSensor);
            if (accelSensor) ASensorEventQueue_disableSensor(queue, accelSensor);
            active = false;
        }
    }

    void poll() {
        if (!queue || !active) return;
        ASensorEvent ev[16];
        ssize_t n = 0;
        int batches = 0;
        while (batches++ < 4 && (n = ASensorEventQueue_getEvents(queue, ev, 16)) > 0) {
            for (ssize_t i = 0; i < n; ++i) {
                int64_t ts = ev[i].timestamp;
                if (usingGameRot && ev[i].type == kTypeGameRotationVector) {
                    if (!std::isfinite(ev[i].data[0]) || !std::isfinite(ev[i].data[1]) || !std::isfinite(ev[i].data[2])) continue;
                    float dt = (lastRotNs > 0) ? static_cast<float>(ts - lastRotNs) * 1e-9f : 0.01f;
                    lastRotNs = ts;
                    steering.feedGameRotationVector(ev[i].data[0], ev[i].data[1], ev[i].data[2], dt);
                } else if (ev[i].type == ASENSOR_TYPE_ACCELEROMETER) {
                    if (!std::isfinite(ev[i].acceleration.x) || !std::isfinite(ev[i].acceleration.y) || !std::isfinite(ev[i].acceleration.z)) continue;
                    float dt = (lastAccelNs > 0) ? static_cast<float>(ts - lastAccelNs) * 1e-9f : 0.01f;
                    lastAccelNs = ts;
                    steering.feedAccelerometer(ev[i].acceleration.x, ev[i].acceleration.y, ev[i].acceleration.z,
                                               dt, !usingComplementary);
                } else if (usingComplementary && ev[i].type == ASENSOR_TYPE_GYROSCOPE) {
                    if (!std::isfinite(ev[i].gyro.z)) continue;
                    float dt = (lastGyroNs > 0) ? static_cast<float>(ts - lastGyroNs) * 1e-9f : 0.01f;
                    lastGyroNs = ts;
                    steering.feedGyroscopeZ(ev[i].gyro.z, dt);
                }
            }
        }
    }

    void shutdown() {
        setEnabled(false);
        if (mgr && queue) {
            ASensorManager_destroyEventQueue(mgr, queue);
            queue = nullptr;
        }
    }
};

struct Engine {
    android_app* app = nullptr;
    EGLDisplay display = EGL_NO_DISPLAY;
    EGLSurface surface = EGL_NO_SURFACE;
    EGLContext context = EGL_NO_CONTEXT;
    int32_t width = 0;
    int32_t height = 0;
    bool animating = false;
    bool glReady = false;

    orr::World world;
    orr::CarState car;
    orr::CarState prevCar;
    orr::TrafficSystem traffic;
    orr::TrafficSystem prevTraffic;
    orr::TrafficSystem drawTraffic;
    orr::Renderer renderer;
    orr::Telemetry tel;
    orr::WeatherDirector weatherDir;
    AudioOutput audio;
    SensorInput sensors;

    uint64_t frameIndex = 0;
    float accum = 0.0f;
    std::chrono::steady_clock::time_point lastTime;

    static constexpr int kMaxPointers = 10;
    struct Pointer {
        bool active = false;
        int32_t id = -1;
        float x = 0.0f;
        float y = 0.0f;
    };
    Pointer pointers[kMaxPointers]{};
};

size_t findSelfLibSize() {
    FILE* fp = std::fopen("/proc/self/maps", "r");
    if (!fp) return 0;
    char line[512];
    size_t result = 0;
    while (std::fgets(line, sizeof(line), fp)) {
        if (std::strstr(line, "libopenroad.so")) {
            char* path = std::strchr(line, '/');
            if (path) {
                char* nl = std::strpbrk(path, "\r\n");
                if (nl) *nl = '\0';
                struct stat st{};
                if (stat(path, &st) == 0 && st.st_size > 0) {
                    result = static_cast<size_t>(st.st_size);
                    break;
                }
            }
        }
    }
    std::fclose(fp);
    return result;
}

void destroyEgl(Engine* e) {
    if (e->glReady) {
        e->renderer.shutdown();
        e->glReady = false;
    }
    if (e->display != EGL_NO_DISPLAY) {
        eglMakeCurrent(e->display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        if (e->context != EGL_NO_CONTEXT) {
            eglDestroyContext(e->display, e->context);
            e->context = EGL_NO_CONTEXT;
        }
        if (e->surface != EGL_NO_SURFACE) {
            eglDestroySurface(e->display, e->surface);
            e->surface = EGL_NO_SURFACE;
        }
        eglTerminate(e->display);
        e->display = EGL_NO_DISPLAY;
    }
    e->animating = false;
}

bool initEgl(Engine* e) {
    const EGLint attribs[] = {
        EGL_SURFACE_TYPE, EGL_WINDOW_BIT,
        EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
        EGL_RED_SIZE, 8,
        EGL_GREEN_SIZE, 8,
        EGL_BLUE_SIZE, 8,
        EGL_ALPHA_SIZE, 8,
        EGL_DEPTH_SIZE, 24,
        EGL_NONE
    };

    EGLDisplay display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    if (display == EGL_NO_DISPLAY || !eglInitialize(display, nullptr, nullptr)) {
        LOGE("eglInitialize failed");
        return false;
    }

    EGLint numConfigs = 0;
    EGLConfig config = nullptr;
    if (!eglChooseConfig(display, attribs, &config, 1, &numConfigs) || numConfigs == 0) {
        const EGLint fallbackAttribs[] = {
            EGL_SURFACE_TYPE, EGL_WINDOW_BIT,
            EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
            EGL_RED_SIZE, 8,
            EGL_GREEN_SIZE, 8,
            EGL_BLUE_SIZE, 8,
            EGL_DEPTH_SIZE, 16,
            EGL_NONE
        };
        if (!eglChooseConfig(display, fallbackAttribs, &config, 1, &numConfigs) || numConfigs == 0) {
            LOGE("eglChooseConfig failed");
            eglTerminate(display);
            return false;
        }
    }

    EGLSurface surface = eglCreateWindowSurface(display, config, e->app->window, nullptr);
    if (surface == EGL_NO_SURFACE) {
        LOGE("eglCreateWindowSurface failed");
        eglTerminate(display);
        return false;
    }

    const EGLint ctxAttribs[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
    EGLContext context = eglCreateContext(display, config, EGL_NO_CONTEXT, ctxAttribs);
    if (context == EGL_NO_CONTEXT) {
        LOGE("eglCreateContext (GLES 3.0) failed");
        eglDestroySurface(display, surface);
        eglTerminate(display);
        return false;
    }

    if (!eglMakeCurrent(display, surface, surface, context)) {
        LOGE("eglMakeCurrent failed");
        eglDestroyContext(display, context);
        eglDestroySurface(display, surface);
        eglTerminate(display);
        return false;
    }

    eglSwapInterval(display, 1);

    e->display = display;
    e->surface = surface;
    e->context = context;
    eglQuerySurface(display, surface, EGL_WIDTH, &e->width);
    eglQuerySurface(display, surface, EGL_HEIGHT, &e->height);

    orr::gl::load();
    if (!e->renderer.init(e->world)) {
        LOGE("Renderer::init failed");
        destroyEgl(e);
        return false;
    }

    e->glReady = true;
    e->animating = true;
    e->lastTime = std::chrono::steady_clock::now();
    LOGI("GLES 3.0 ready (%dx%d)", e->width, e->height);
    return true;
}

void updateTouchButtons(Engine* e) {
    orr::TouchState ts;
    orr::TouchLayout layout = orr::computeTouchLayout(e->width, e->height);
    for (const auto& p : e->pointers) {
        if (!p.active) continue;
        if (layout.steerLeft.contains(p.x, p.y))  ts.left = true;
        if (layout.steerRight.contains(p.x, p.y)) ts.right = true;
        if (layout.gas.contains(p.x, p.y))        ts.gas = true;
        if (layout.brake.contains(p.x, p.y))      ts.brake = true;
        if (layout.drift.contains(p.x, p.y))      ts.drift = true;
        if (layout.boost.contains(p.x, p.y))      ts.boost = true;
    }
    e->tel.touch = ts;
}

void handleTapUtility(Engine* e, float x, float y) {
    orr::TouchLayout layout = orr::computeTouchLayout(e->width, e->height);
    if (layout.btnTime.contains(x, y)) {
        e->tel.timeOfDayHours = std::fmod(e->tel.timeOfDayHours + 3.0f, 24.0f);
    } else if (layout.btnCam.contains(x, y)) {
        e->tel.camMode = (e->tel.camMode + 1) % 3;
    } else if (layout.btnWeather.contains(x, y)) {
        e->weatherDir.cycleOverride();
        e->tel.autoWeather = e->weatherDir.autoMode;
    } else if (layout.btnGyro.contains(x, y)) {
        e->tel.gyroEnabled = !e->tel.gyroEnabled;
        e->sensors.setEnabled(e->tel.gyroEnabled);
        if (e->tel.gyroEnabled) {
            e->sensors.steering.calibrateCenter();
        } else {
            e->tel.gyroSteer = 0.0f;
        }
    } else if (layout.btnReset.contains(x, y)) {
        orr::resetCarToRoad(e->car, e->world, e->car.roadDistance);
        e->renderer.resetEffects();
        if (e->tel.gyroEnabled) e->sensors.steering.calibrateCenter();
    }
}

int32_t onInputEvent(android_app* app, AInputEvent* event) {
    auto* e = static_cast<Engine*>(app->userData);
    if (AInputEvent_getType(event) != AINPUT_EVENT_TYPE_MOTION) return 0;

    int32_t action = AMotionEvent_getAction(event);
    int32_t masked = action & AMOTION_EVENT_ACTION_MASK;
    int32_t pIdx = (action & AMOTION_EVENT_ACTION_POINTER_INDEX_MASK) >> AMOTION_EVENT_ACTION_POINTER_INDEX_SHIFT;

    auto setPtr = [&](int32_t id, float x, float y) {
        for (auto& p : e->pointers) {
            if (p.active && p.id == id) { p.x = x; p.y = y; return; }
        }
        for (auto& p : e->pointers) {
            if (!p.active) { p.active = true; p.id = id; p.x = x; p.y = y; return; }
        }
    };
    auto clearPtr = [&](int32_t id) {
        for (auto& p : e->pointers) {
            if (p.active && p.id == id) { p.active = false; p.id = -1; }
        }
    };

    switch (masked) {
        case AMOTION_EVENT_ACTION_DOWN:
        case AMOTION_EVENT_ACTION_POINTER_DOWN: {
            int32_t id = AMotionEvent_getPointerId(event, pIdx);
            float x = AMotionEvent_getX(event, pIdx);
            float y = AMotionEvent_getY(event, pIdx);
            setPtr(id, x, y);
            handleTapUtility(e, x, y);
            break;
        }
        case AMOTION_EVENT_ACTION_MOVE: {
            size_t count = AMotionEvent_getPointerCount(event);
            for (size_t i = 0; i < count; ++i) {
                int32_t id = AMotionEvent_getPointerId(event, i);
                setPtr(id, AMotionEvent_getX(event, i), AMotionEvent_getY(event, i));
            }
            break;
        }
        case AMOTION_EVENT_ACTION_UP:
        case AMOTION_EVENT_ACTION_POINTER_UP: {
            int32_t id = AMotionEvent_getPointerId(event, pIdx);
            clearPtr(id);
            break;
        }
        case AMOTION_EVENT_ACTION_CANCEL: {
            for (auto& p : e->pointers) { p.active = false; p.id = -1; }
            break;
        }
        default:
            return 0;
    }

    updateTouchButtons(e);
    return 1;
}

void onAppCmd(android_app* app, int32_t cmd) {
    auto* e = static_cast<Engine*>(app->userData);
    switch (cmd) {
        case APP_CMD_INIT_WINDOW:
            if (app->window != nullptr) initEgl(e);
            break;
        case APP_CMD_TERM_WINDOW:
            destroyEgl(e);
            break;
        case APP_CMD_GAINED_FOCUS:
            e->animating = e->glReady;
            e->audio.setPaused(false);
            if (e->tel.gyroEnabled) e->sensors.setEnabled(true);
            e->lastTime = std::chrono::steady_clock::now();
            break;
        case APP_CMD_LOST_FOCUS:
            e->animating = false;
            e->audio.setPaused(true);
            e->sensors.setEnabled(false);
            for (auto& p : e->pointers) { p.active = false; p.id = -1; }
            e->tel.touch = orr::TouchState{};
            break;
        default:
            break;
    }
}

} // namespace

void android_main(android_app* app) {
    Engine engine;
    engine.app = app;
    app->userData = &engine;
    app->onAppCmd = onAppCmd;
    app->onInputEvent = onInputEvent;

    ANativeActivity_setWindowFlags(app->activity, AWINDOW_FLAG_KEEP_SCREEN_ON | AWINDOW_FLAG_FULLSCREEN, 0);

    std::string worldPath = "world_default.orr";
    if (app->activity->internalDataPath) {
        worldPath = std::string(app->activity->internalDataPath) + "/world_default.orr";
    }
    std::string err;
    if (!orr::loadWorldFile(worldPath, engine.world, &engine.tel.packStats, &err)) {
        engine.world.initDefault(0x2026C0DEu);
        orr::saveWorldFile(worldPath, engine.world, &engine.tel.packStats);
    }

    float startS = engine.world.roadTotalLength() * 0.62f;
    engine.tel.touchUi = true;
    engine.tel.timeOfDayHours = 16.9f;
    engine.tel.exeBytes = findSelfLibSize();
    orr::resetCarToRoad(engine.car, engine.world, startS);
    engine.traffic.init(engine.world, startS);
    engine.prevCar = engine.car;
    engine.prevTraffic = engine.traffic;
    engine.drawTraffic = engine.traffic;
    engine.sensors.init(app->looper);
    engine.tel.audioActive = engine.audio.init();
    engine.lastTime = std::chrono::steady_clock::now();

    auto wxSeed = static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
    engine.weatherDir.seed(static_cast<uint32_t>(wxSeed ^ (wxSeed >> 32)));
    engine.tel.autoWeather = engine.weatherDir.autoMode;
    orr::FixedLoopState loop;

    while (true) {
        int ident = 0;
        int events = 0;
        android_poll_source* source = nullptr;
        bool polledSensors = false;
        while ((ident = ALooper_pollOnce(engine.animating ? 0 : -1, nullptr, &events,
                                         reinterpret_cast<void**>(&source))) >= 0) {
            if (source) {
                source->process(app, source);
            } else if (ident == LOOPER_ID_USER) {
                engine.sensors.poll();
                polledSensors = true;
                if (engine.animating) break; // never let continuous 100 Hz sensors starve rendering
            }
            if (app->destroyRequested) {
                engine.sensors.shutdown();
                engine.audio.shutdown();
                destroyEgl(&engine);
                return;
            }
        }

        if (!engine.animating || !engine.glReady) continue;

        auto now = std::chrono::steady_clock::now();
        float frameDt = std::chrono::duration<float>(now - engine.lastTime).count();
        engine.lastTime = now;
        if (frameDt > orr::FixedLoopState::kMaxFrameDt) frameDt = orr::FixedLoopState::kMaxFrameDt;
        if (frameDt > 0.001f) {
            engine.tel.fps = orr::lerpf(engine.tel.fps, std::min(144.0f, 1.0f / frameDt), 0.1f);
        }

        engine.tel.elapsedSec += frameDt;
        engine.tel.timeOfDayHours = std::fmod(engine.tel.timeOfDayHours + frameDt / 30.0f, 24.0f);

        // Drain 100 Hz hardware sensor queue into 1-Euro gyro steering filter
        if (engine.tel.gyroEnabled) {
            if (!polledSensors) engine.sensors.poll();
            engine.tel.gyroSteer = engine.sensors.steering.steer();
        } else {
            engine.tel.gyroSteer = 0.0f;
        }

        // Unpredictable dynamic in-run weather & seamless wetness/snow/thunder transitions
        float bw[4]{};
        engine.world.biomeWeights(engine.car.pos.x, engine.car.pos.z, bw);
        if (engine.weatherDir.update(frameDt, bw)) {
            engine.audio.pendingThunder100.store(68, std::memory_order_relaxed);
        }
        engine.tel.weather = static_cast<orr::Weather>(engine.weatherDir.activeKind);
        engine.tel.autoWeather = engine.weatherDir.autoMode;
        engine.tel.weatherIntensity = engine.weatherDir.intensity;
        engine.tel.wetness = engine.weatherDir.wetness;
        engine.tel.snowCover = engine.weatherDir.snowCover;
        engine.tel.lightningFlash = engine.weatherDir.lightningFlash;
        engine.audio.tunnel100.store(
            static_cast<int>(engine.world.tunnelFactorAt(engine.car.pos.x, engine.car.pos.z) * 100.0f),
            std::memory_order_relaxed);

        orr::CarInput inp;
        inp.throttle  = engine.tel.touch.gas ? 1.0f : 0.0f;
        inp.brake     = engine.tel.touch.brake ? 1.0f : 0.0f;
        float touchSteer = (engine.tel.touch.left ? 1.0f : 0.0f) - (engine.tel.touch.right ? 1.0f : 0.0f);
        // Touch LEFT/RIGHT smoothly overrides gyro whenever pressed
        inp.steer     = (touchSteer != 0.0f) ? touchSteer : (engine.tel.gyroEnabled ? engine.tel.gyroSteer : 0.0f);
        inp.handbrake = engine.tel.touch.drift;
        inp.boost     = engine.tel.touch.boost;

        engine.tel.brakeHeld = engine.tel.touch.brake;
        engine.tel.driftHeld = engine.tel.touch.drift;
        engine.tel.boostHeld = engine.tel.touch.boost;

        float timeScale = engine.renderer.updateCrashState(engine.car, frameDt, inp.throttle > 0.1f);
        float grip = orr::clampf(1.0f - engine.tel.wetness * 0.28f - engine.tel.snowCover * 0.30f, 0.58f, 1.0f);
        float bump = 0.0f;
        float horn = 0.0f;
        float hornPitch = 1.0f;
        float siren = 0.0f;
        float sirenDop = 1.0f;
        float scrape = 0.0f;
        bool chime = false;
        bool beep = false;
        loop.beginFrame(frameDt, timeScale);
        while (loop.consumeStep()) {
            engine.prevCar = engine.car;
            engine.prevTraffic = engine.traffic;
            int subSteps = (engine.car.speedKmh() > 210.0f) ? 4 : ((engine.car.speedKmh() > 165.0f) ? 3 : ((engine.car.speedKmh() > 120.0f) ? 2 : 1));
            float subDt = orr::FixedLoopState::kFixedDt / static_cast<float>(subSteps);
            for (int ss = 0; ss < subSteps; ++ss) {
                orr::stepCarPhysics(engine.car, inp, engine.world, subDt, grip);
                orr::TrafficUpdateResult tr = engine.traffic.updateEx(engine.world, engine.car, subDt);
                if (tr.nearMiss > 0.0f) engine.renderer.triggerNearMiss(tr.nearMiss, tr.nearMissSide);
                if (tr.sparkTrigger) engine.renderer.spawnContactSparks(tr.sparkPos, tr.sparkNormal, tr.sparkStrength);
                if (tr.microHitstop > 0.0f) engine.renderer.triggerMicroHitstop(tr.microHitstop);
                if (tr.impact > bump) bump = tr.impact;
                if (tr.hornGain > horn) { horn = tr.hornGain; hornPitch = tr.hornPitch; }
                if (tr.sirenGain > siren) { siren = tr.sirenGain; sirenDop = tr.sirenDoppler; }
                if (tr.scrapeGain > scrape) scrape = tr.scrapeGain;
                if (tr.chimeTrigger) chime = true;
                if (tr.trapBeep) beep = true;
            }
            engine.renderer.syncTrafficDrops(engine.traffic);
            engine.renderer.updateEffects(engine.car, engine.world, inp.brake > 0.1f || inp.handbrake, inp.boost, orr::FixedLoopState::kFixedDt, engine.tel.wetness);
            engine.renderer.updateTrafficEffects(engine.traffic, engine.car, engine.tel.wetness, orr::FixedLoopState::kFixedDt);
        }
        float alpha = loop.computeAlpha();
        orr::CarState drawCar = orr::lerpCarState(engine.prevCar, engine.car, alpha);
        orr::lerpTraffic(engine.prevTraffic, engine.traffic, alpha, engine.drawTraffic);

        // Feed live parameters lock-free into OpenSL ES synth thread
        engine.audio.speedKmh10.store(static_cast<int>(engine.car.speedKmh() * 10.0f), std::memory_order_relaxed);
        engine.audio.throttle100.store(static_cast<int>(inp.throttle * 100.0f), std::memory_order_relaxed);
        engine.audio.drift100.store(static_cast<int>(engine.car.driftFactor * 100.0f), std::memory_order_relaxed);
        float rainAmt = (engine.tel.weather == orr::Weather::Rain) ? engine.tel.weatherIntensity : 0.0f;
        engine.audio.rain100.store(static_cast<int>(rainAmt * 100.0f), std::memory_order_relaxed);
        engine.audio.boost100.store(inp.boost && inp.throttle > 0.1f ? 100 : 0, std::memory_order_relaxed);
        engine.audio.siren100.store(static_cast<int>(siren * 100.0f), std::memory_order_relaxed);
        engine.audio.sirenDoppler100.store(static_cast<int>(sirenDop * 100.0f), std::memory_order_relaxed);
        engine.audio.scrape100.store(static_cast<int>(scrape * 100.0f), std::memory_order_relaxed);
        engine.audio.gear.store(engine.car.gear, std::memory_order_relaxed);
        engine.audio.flags.store((engine.car.onRoad ? 1 : 0) | (engine.car.airborne ? 2 : 0), std::memory_order_relaxed);
        if (bump > 0.05f) {
            engine.audio.pendingBump100.store(static_cast<int>(bump * 100.0f), std::memory_order_relaxed);
        }
        if (horn > 0.05f) {
            engine.audio.pendingHornPitch100.store(static_cast<int>(hornPitch * 100.0f), std::memory_order_relaxed);
            engine.audio.pendingHorn100.store(static_cast<int>(horn * 100.0f), std::memory_order_relaxed);
        }
        if (chime) {
            float cp = orr::clampf(1.0f + static_cast<float>(engine.traffic.comboCount() - 1) * 0.08f, 1.0f, 1.65f);
            engine.audio.pendingChime100.store(static_cast<int>(cp * 100.0f), std::memory_order_relaxed);
        }
        if (beep) {
            engine.audio.pendingBeep.store(1, std::memory_order_relaxed);
        }

        eglQuerySurface(engine.display, engine.surface, EGL_WIDTH, &engine.width);
        eglQuerySurface(engine.display, engine.surface, EGL_HEIGHT, &engine.height);
        engine.renderer.render(engine.world, drawCar, &engine.drawTraffic, engine.tel,
                               engine.width, engine.height, ++engine.frameIndex);
        eglSwapBuffers(engine.display, engine.surface);
    }
}
