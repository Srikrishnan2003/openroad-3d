#include "engine/core/binary_pack.hpp"
#include "engine/core/fixed_loop.hpp"
#include "engine/core/weather_director.hpp"
#include "engine/gfx/gl_loader.hpp"
#include "engine/gfx/renderer.hpp"
#include "game/openroad/physics.hpp"
#include "game/openroad/traffic.hpp"
#include "game/openroad/world.hpp"

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>

namespace {

size_t getFileSize(const char* path) {
    std::error_code ec;
    auto sz = std::filesystem::file_size(path, ec);
    return ec ? 0 : static_cast<size_t>(sz);
}

void printUsage() {
    std::printf("Usage: openroad_racer [options]\n"
                "  --world <file.orr>         Load/save compact binary world file\n"
                "  --time <0..24>             Initial time of day (hours)\n"
                "  --weather <clear|rain|snow> Initial weather mode\n"
                "  --cam <0|1|2>              Camera mode (0=chase, 1=hood, 2=scenic)\n"
                "  --frames <N>               Exit after rendering N frames\n"
                "  --drive-demo <seconds>     Auto-drive forward for screenshots/benchmarks\n"
                "  --touch-ui                 Preview Android multi-touch HUD layout\n"
                "  --screenshot <out.ppm>     Dump final frame as PPM image\n"
                "  --size <WxH>               Window size (default 1280x720)\n");
}

} // namespace

int main(int argc, char** argv) {
    std::string worldPath = "world_default.orr";
    std::string screenshotPath;
    float initialTime = 16.8f; // golden sunset hour!
    float startFrac = 0.62f;   // lush coastal meadow -> alpine pass by default
    float startDistOpt = -1.0f;
    orr::Weather weather = orr::Weather::Clear;
    bool weatherExplicit = false;
    int camMode = 0;
    int maxFrames = -1;
    float driveDemoSec = 0.0f;
    bool demoCrash = false;
    bool demoBoost = false;
    bool demoLightning = false;
    bool demoWreck = false;
    bool demoPursuit = false;
    bool demoFork = false;
    bool demoTrap = false;
    bool touchUi = false;
    int winW = 1280, winH = 720;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--world") == 0 && i + 1 < argc) {
            worldPath = argv[++i];
        } else if (std::strcmp(argv[i], "--time") == 0 && i + 1 < argc) {
            initialTime = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(argv[i], "--weather") == 0 && i + 1 < argc) {
            const char* w = argv[++i];
            weatherExplicit = true;
            if (std::strcmp(w, "rain") == 0) weather = orr::Weather::Rain;
            else if (std::strcmp(w, "snow") == 0) weather = orr::Weather::Snow;
            else weather = orr::Weather::Clear;
        } else if (std::strcmp(argv[i], "--start-dist") == 0 && i + 1 < argc) {
            startDistOpt = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(argv[i], "--start-frac") == 0 && i + 1 < argc) {
            startFrac = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(argv[i], "--cam") == 0 && i + 1 < argc) {
            camMode = std::atoi(argv[++i]) % 3;
        } else if (std::strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            maxFrames = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--drive-demo") == 0 && i + 1 < argc) {
            driveDemoSec = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(argv[i], "--demo-crash") == 0) {
            demoCrash = true;
        } else if (std::strcmp(argv[i], "--demo-boost") == 0) {
            demoBoost = true;
        } else if (std::strcmp(argv[i], "--demo-lightning") == 0) {
            demoLightning = true;
        } else if (std::strcmp(argv[i], "--demo-wreck") == 0) {
            demoWreck = true;
        } else if (std::strcmp(argv[i], "--demo-pursuit") == 0) {
            demoPursuit = true;
        } else if (std::strcmp(argv[i], "--demo-fork") == 0) {
            demoFork = true;
        } else if (std::strcmp(argv[i], "--demo-trap") == 0) {
            demoTrap = true;
        } else if (std::strcmp(argv[i], "--screenshot") == 0 && i + 1 < argc) {
            screenshotPath = argv[++i];
        } else if (std::strcmp(argv[i], "--touch-ui") == 0) {
            touchUi = true;
        } else if (std::strcmp(argv[i], "--size") == 0 && i + 1 < argc) {
            std::sscanf(argv[++i], "%dx%d", &winW, &winH);
        } else if (std::strcmp(argv[i], "--help") == 0) {
            printUsage();
            return 0;
        }
    }

    // Load or generate & pack the compact .orr binary world file
    orr::World world;
    orr::PackStats packStats{};
    std::string err;
    if (!orr::loadWorldFile(worldPath, world, &packStats, &err)) {
        world.initDefault(0x2026C0DEu);
        if (orr::saveWorldFile(worldPath, world, &packStats)) {
            std::printf("[World] Generated & packed %s (%zu bytes)\n",
                        worldPath.c_str(), packStats.binaryBytes);
        }
    } else {
        std::printf("[World] Loaded %s (%zu bytes, CRC32 OK)\n",
                    worldPath.c_str(), packStats.binaryBytes);
    }

    size_t exeBytes = getFileSize(argv[0]);
    std::printf("[Stats] World area : %.1f km x %.1f km (%.0f km^2, %d chunks)\n",
                orr::kWorldSize / 1000.0f, orr::kWorldSize / 1000.0f,
                (orr::kWorldSize / 1000.0f) * (orr::kWorldSize / 1000.0f),
                orr::kTotalWorldChunks);
    std::printf("[Stats] Highway    : %.2f km closed loop (%zu control pts -> %zu samples)\n",
                world.roadTotalLength() / 1000.0f,
                world.controlPoints().size(),
                world.roadSamples().size());
    std::printf("[Stats] Storage    : exe = %.1f KB | .orr = %zu B (raw floats %zu B, JSON ~%zu B, baked terrain %.1f MB)\n",
                static_cast<double>(exeBytes) / 1024.0,
                packStats.binaryBytes,
                packStats.rawFloatBytes,
                packStats.equivalentJsonBytes,
                static_cast<double>(packStats.naiveBakedMeshBytes) / (1024.0 * 1024.0));

    if (!glfwInit()) {
        std::fprintf(stderr, "Failed to initialize GLFW.\n");
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 4);

    GLFWwindow* window = glfwCreateWindow(winW, winH, "OpenRoad 3D - Procedural C++ Racer", nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "Failed to create OpenGL 3.3 window.\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    if (!orr::gl::load()) {
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    orr::Renderer renderer;
    if (!renderer.init(world)) {
        std::fprintf(stderr, "Failed to initialize Renderer.\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    float startS = (startDistOpt >= 0.0f) ? startDistOpt : (world.roadTotalLength() * startFrac);
    if (demoFork && !world.branches().empty()) {
        startS = world.branches()[0].forkS - 28.0f;
    } else if (demoTrap && !world.speedTraps().empty()) {
        startS = world.speedTraps()[0].s - 48.0f;
    }
    orr::CarState car;
    orr::resetCarToRoad(car, world, startS);

    orr::TrafficSystem traffic;
    traffic.init(world, startS);

    orr::WeatherDirector weatherDir;
    auto seedNow = static_cast<uint64_t>(std::chrono::high_resolution_clock::now().time_since_epoch().count());
    weatherDir.seed(static_cast<uint32_t>(seedNow ^ (seedNow >> 32)));
    if (weatherExplicit || maxFrames >= 0) {
        weatherDir.forceImmediate(static_cast<uint8_t>(weather), 1.0f);
    }

    orr::Telemetry tel;
    tel.timeOfDayHours = initialTime;
    tel.camMode = camMode;
    tel.weather = static_cast<orr::Weather>(weatherDir.activeKind);
    tel.autoWeather = weatherDir.autoMode;
    tel.wetness = weatherDir.wetness;
    tel.snowCover = weatherDir.snowCover;
    tel.weatherIntensity = weatherDir.intensity;
    tel.lightningFlash = demoLightning ? 0.85f : 0.0f;
    tel.touchUi = touchUi;
    tel.touch.gas = touchUi;
    tel.touch.boost = touchUi;
    tel.exeBytes = exeBytes;
    tel.packStats = packStats;

    // Optional automated drive-in for demo screenshots (look-ahead spline tracking + smoke/skids!)
    if (driveDemoSec > 0.0f) {
        constexpr float kDt = 1.0f / 120.0f;
        int steps = static_cast<int>(driveDemoSec / kDt);
        float grip = (weather == orr::Weather::Snow) ? 0.68f : (weather == orr::Weather::Rain ? 0.72f : 1.0f);
        for (int s = 0; s < steps; ++s) {
            orr::CarInput inp;
            inp.throttle = (demoBoost || car.speedKmh() < 165.0f) ? 1.0f : 0.30f;
            inp.boost = (demoBoost && s > steps - 432) || ((s > steps - 90) && touchUi);
            inp.handbrake = !demoBoost && (s > steps - 70 && s < steps - 35); // show real skidmarks & drift smoke!
            orr::RoadQuery rq = world.queryRoad(car.pos.x, car.pos.z);
            float trackS = rq.valid ? rq.s : car.roadDistance;
            orr::RoadSample aim = world.sampleAtDistance(trackS + 28.0f);
            orr::Vec3 toAim = aim.pos - car.pos;
            float aimYaw = std::atan2(toAim.x, toAim.z);
            float yawErr = orr::wrapAngle(aimYaw - car.yaw);
            inp.steer = orr::clampf(yawErr * 2.6f, -1.0f, 1.0f);
            int subSteps = (car.speedKmh() > 210.0f) ? 4 : ((car.speedKmh() > 165.0f) ? 3 : ((car.speedKmh() > 120.0f) ? 2 : 1));
            float subDt = kDt / static_cast<float>(subSteps);
            for (int ss = 0; ss < subSteps; ++ss) {
                orr::stepCarPhysics(car, inp, world, subDt, grip);
                orr::TrafficUpdateResult tr = traffic.updateEx(world, car, subDt);
                if (tr.nearMiss > 0.0f) renderer.triggerNearMiss(tr.nearMiss, tr.nearMissSide);
                if (tr.sparkTrigger) renderer.spawnContactSparks(tr.sparkPos, tr.sparkNormal, tr.sparkStrength);
                if (tr.microHitstop > 0.0f) renderer.triggerMicroHitstop(tr.microHitstop);
            }
            renderer.syncTrafficDrops(traffic);
            renderer.updateEffects(car, world, inp.brake > 0.1f || inp.handbrake, inp.boost, kDt, tel.wetness);
            renderer.updateTrafficEffects(traffic, car, tel.wetness, kDt);
            tel.boostHeld = inp.boost;
            tel.elapsedSec += kDt;
        }
    }
    if (demoFork && !world.branches().empty()) {
        auto& cars = traffic.carsMutable();
        const auto& br = world.branches()[0];
        orr::RoadSample bs = world.sampleBranchAtDistance(0, 32.0f);
        cars[0].archetype = 1;
        cars[0].colorIdx = 0; // cobalt sedan exiting!
        cars[0].branchIdx = 0;
        cars[0].branchS = 32.0f;
        cars[0].s = std::fmod(br.forkS + 32.0f, world.roadTotalLength());
        cars[0].pos = bs.pos + orr::Vec3{0.0f, 0.08f, 0.0f};
        cars[0].yaw = std::atan2(bs.tangent.x, bs.tangent.z);
        cars[0].blinkerDir = (br.side > 0.0f) ? -1 : 1;
        cars[0].braking = true;
        cars[0].speed = 18.0f;
        tel.elapsedSec = 0.08f; // catch exit blinker lit ON!
    }
    if (demoWreck) {
        // Place a tilted persistent wrecked sedan sideways right ahead with amber hazards + queuing cars!
        auto& cars = traffic.carsMutable();
        orr::RoadSample ws = world.sampleAtDistance(car.roadDistance + 16.0f);
        cars[0].archetype = 1; // sculpted sedan
        cars[0].colorIdx = 4;  // sunset orange
        cars[0].s = ws.s;
        cars[0].pos = ws.pos + ws.right * -0.5f + orr::Vec3{0.0f, 0.08f, 0.0f};
        cars[0].yaw = std::atan2(ws.tangent.x, ws.tangent.z) + 1.08f; // spun sideways!
        cars[0].state = orr::AiState::Wrecked;
        cars[0].knocked = true;
        cars[0].speed = 0.0f;
        cars[0].knockVel = {0.0f, 0.0f, 0.0f};
        cars[0].crumpleRoll = 0.12f;
        cars[0].crumplePitch = 0.06f;
        cars[0].rollTilt = 0.12f;
        cars[0].pitchTilt = 0.06f;
        cars[0].headlightDim = 0.35f;
        cars[0].hazardPhase = 0.05f;
        tel.elapsedSec = 0.08f; // catches amber hazards cleanly lit ON!
        // Place a queuing SUV/van stopped right behind the wreck in Honk/BlockedBrake state
        orr::RoadSample qs = world.sampleAtDistance(car.roadDistance + 7.5f);
        cars[1].archetype = 3; // sculpted SUV
        cars[1].colorIdx = 3;  // silver
        cars[1].s = qs.s;
        cars[1].pos = qs.pos + qs.right * -2.2f + orr::Vec3{0.0f, 0.08f, 0.0f};
        cars[1].yaw = std::atan2(qs.tangent.x, qs.tangent.z);
        cars[1].state = orr::AiState::Honk;
        cars[1].braking = true;
        cars[1].speed = 0.0f;
    }
    if (demoPursuit) {
        // Engage stealth interceptor right ahead-right with flashing red/blue light bar + combo + trap popup!
        traffic.setHeat(2.4f);
        auto& cars = traffic.carsMutable();
        int idx = orr::TrafficSystem::kPursuitStartIdx;
        orr::RoadSample ps = world.sampleAtDistance(car.roadDistance + 14.0f);
        cars[idx].isPursuit = true;
        cars[idx].activePursuit = true;
        cars[idx].archetype = 1; // sleek pursuit sedan
        cars[idx].colorIdx = 8;  // obsidian stealth
        cars[idx].s = ps.s;
        cars[idx].pos = ps.pos + ps.right * 2.1f + orr::Vec3{0.0f, 0.08f, 0.0f};
        cars[idx].yaw = std::atan2(ps.tangent.x, ps.tangent.z);
        cars[idx].speed = car.speed;
        cars[idx].headlightDim = 1.0f;
        // Also place a speed trap right ahead or trigger a live combo & trap readout
        orr::CarState dummy = car;
        dummy.vel = car.forward() * 51.0f;
        traffic.updateEx(world, dummy, 0.016f);
        // Directly pulse combo & trap popup via driving briefly past trap[0] if not set
        if (traffic.comboCount() == 0 && !world.speedTraps().empty()) {
            orr::CarState c0 = car;
            orr::RoadSample ts0 = world.sampleAtDistance(world.speedTraps()[0].s - 6.0f);
            orr::RoadSample ts1 = world.sampleAtDistance(world.speedTraps()[0].s + 6.0f);
            c0.roadDistance = ts0.s; c0.pos = ts0.pos; c0.vel = ts0.tangent * 51.1f;
            traffic.updateEx(world, c0, 0.016f);
            c0.roadDistance = ts1.s; c0.pos = ts1.pos; c0.vel = ts1.tangent * 51.1f;
            traffic.updateEx(world, c0, 0.016f);
        }
        // Trigger a live near-miss combo x2
        cars[2].archetype = 0;
        cars[2].knocked = false;
        cars[2].state = orr::AiState::Normal;
        cars[2].nearMissCooldown = 0.0f;
        cars[2].speed = 16.0f;
        cars[2].s = car.roadDistance;
        cars[2].yaw = car.yaw;
        cars[2].pos = car.pos + car.left() * 2.45f - orr::Vec3{0.0f, 0.42f, 0.0f};
        orr::CarState nmCar = car;
        nmCar.vel = car.forward() * 50.0f;
        traffic.updateEx(world, nmCar, 0.016f);
        tel.elapsedSec = 0.02f; // red strobe ON on left pod + PURSUIT! red flash!
    }
    if (demoCrash) {
        orr::Vec3 right = car.right();
        car.lastImpactStrength = 0.92f;
        car.lastImpactNormal = orr::normalize(right * -0.85f + car.forward() * -0.35f);
        car.lastImpactPos = car.pos + right * 0.95f + car.forward() * 1.1f + orr::Vec3{0.0f, 0.25f, 0.0f};
        car.rollVel = -1.6f;
        car.pitchVel = 0.8f;
        ++car.impactSeq;
        renderer.updateCrashState(car, 0.016f, false);
        // Step sparks/debris briefly into mid-flight for crisp Impact Time visual capture!
        for (int i = 0; i < 16; ++i) {
            renderer.updateCrashState(car, 0.016f, false);
            renderer.updateEffects(car, world, true, false, 0.012f);
        }
    }

    bool prevT = false, prevC = false, prevR = false, prevTab = false, prevP = false, prevV = false;
    bool pauseTime = false;
    orr::FixedLoopState loop;
    orr::CarState prevCar = car;
    orr::TrafficSystem prevTraffic = traffic;
    orr::TrafficSystem drawTraffic = traffic;
    uint64_t frameIndex = 0;
    auto lastTime = std::chrono::steady_clock::now();

    while (!glfwWindowShouldClose(window)) {
        auto now = std::chrono::steady_clock::now();
        float frameDt = std::chrono::duration<float>(now - lastTime).count();
        lastTime = now;
        if (frameDt > orr::FixedLoopState::kMaxFrameDt) frameDt = orr::FixedLoopState::kMaxFrameDt;
        if (frameDt > 0.001f) {
            float instFps = std::min(999.0f, 1.0f / frameDt);
            tel.fps = orr::lerpf(tel.fps, instFps, 0.1f);
        }

        glfwPollEvents();
        if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS) {
            glfwSetWindowShouldClose(window, GLFW_TRUE);
        }

        auto pressedOnce = [&](int key, bool& prev) {
            bool cur = glfwGetKey(window, key) == GLFW_PRESS;
            bool trig = cur && !prev;
            prev = cur;
            return trig;
        };

        if (pressedOnce(GLFW_KEY_C, prevC)) tel.camMode = (tel.camMode + 1) % 3;
        if (pressedOnce(GLFW_KEY_R, prevR)) {
            orr::resetCarToRoad(car, world, car.roadDistance);
            prevCar = car;
            renderer.resetEffects();
        }
        if (pressedOnce(GLFW_KEY_TAB, prevTab)) tel.showHud = !tel.showHud;
        if (pressedOnce(GLFW_KEY_P, prevP)) pauseTime = !pauseTime;
        if (pressedOnce(GLFW_KEY_T, prevT)) tel.timeOfDayHours = std::fmod(tel.timeOfDayHours + 3.0f, 24.0f);
        if (pressedOnce(GLFW_KEY_V, prevV)) {
            weatherDir.cycleOverride();
            tel.autoWeather = weatherDir.autoMode;
        }

        if (!pauseTime && maxFrames < 0) {
            tel.timeOfDayHours = std::fmod(tel.timeOfDayHours + frameDt / 30.0f, 24.0f);
        }

        // Unpredictable dynamic in-run weather & seamless wetness/snow/lightning transitions
        if (maxFrames < 0) {
            tel.elapsedSec += frameDt;
            float bw[4]{};
            world.biomeWeights(car.pos.x, car.pos.z, bw);
            weatherDir.update(frameDt, bw);
            tel.weather = static_cast<orr::Weather>(weatherDir.activeKind);
            tel.autoWeather = weatherDir.autoMode;
            tel.weatherIntensity = weatherDir.intensity;
            tel.wetness = weatherDir.wetness;
            tel.snowCover = weatherDir.snowCover;
            tel.lightningFlash = weatherDir.lightningFlash;
        }

        orr::CarInput input;
        if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_UP) == GLFW_PRESS)
            input.throttle = 1.0f;
        if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_DOWN) == GLFW_PRESS)
            input.brake = 1.0f;
        if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS)
            input.steer += 1.0f;
        if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS)
            input.steer -= 1.0f;
        input.handbrake = (glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS);
        input.boost = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                       glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);

        if (maxFrames < 0) {
            tel.brakeHeld = input.brake > 0.1f;
            tel.driftHeld = input.handbrake;
            tel.boostHeld = input.boost;
            float timeScale = renderer.updateCrashState(car, frameDt, input.throttle > 0.1f);
            float grip = weatherDir.gripMultiplier();
            loop.beginFrame(frameDt, timeScale);
            while (loop.consumeStep()) {
                prevCar = car;
                prevTraffic = traffic;
                int subSteps = (car.speedKmh() > 210.0f) ? 4 : ((car.speedKmh() > 165.0f) ? 3 : ((car.speedKmh() > 120.0f) ? 2 : 1));
                float subDt = orr::FixedLoopState::kFixedDt / static_cast<float>(subSteps);
                for (int ss = 0; ss < subSteps; ++ss) {
                    orr::stepCarPhysics(car, input, world, subDt, grip);
                    orr::TrafficUpdateResult tr = traffic.updateEx(world, car, subDt);
                    if (tr.nearMiss > 0.0f) renderer.triggerNearMiss(tr.nearMiss, tr.nearMissSide);
                    if (tr.sparkTrigger) renderer.spawnContactSparks(tr.sparkPos, tr.sparkNormal, tr.sparkStrength);
                    if (tr.microHitstop > 0.0f) renderer.triggerMicroHitstop(tr.microHitstop);
                }
                renderer.syncTrafficDrops(traffic);
                renderer.updateEffects(car, world, input.brake > 0.1f || input.handbrake, input.boost, orr::FixedLoopState::kFixedDt, tel.wetness);
                renderer.updateTrafficEffects(traffic, car, tel.wetness, orr::FixedLoopState::kFixedDt);
            }
        }

        int fbW = winW, fbH = winH;
        glfwGetFramebufferSize(window, &fbW, &fbH);
        if (maxFrames < 0) {
            float alpha = loop.computeAlpha();
            orr::CarState drawCar = orr::lerpCarState(prevCar, car, alpha);
            orr::lerpTraffic(prevTraffic, traffic, alpha, drawTraffic);
            renderer.render(world, drawCar, &drawTraffic, tel, fbW, fbH, ++frameIndex);
        } else {
            renderer.render(world, car, &traffic, tel, fbW, fbH, ++frameIndex);
        }

        if (maxFrames > 0 && static_cast<int>(frameIndex) >= maxFrames) {
            if (!screenshotPath.empty()) {
                if (orr::Renderer::saveScreenshotPPM(screenshotPath, fbW, fbH)) {
                    std::printf("[Shot] Saved %s (%dx%d)\n", screenshotPath.c_str(), fbW, fbH);
                } else {
                    std::fprintf(stderr, "[Shot] Failed to save %s\n", screenshotPath.c_str());
                }
            }
            glfwSwapBuffers(window);
            break;
        }

        glfwSwapBuffers(window);
    }

    std::printf("[Mem]  Streamed chunks: %d/%d | Props: %d trees, %d rocks, %d lamps | AI rivals: %d\n",
                renderer.loadedChunks(), orr::kTotalWorldChunks,
                renderer.activeTreeCount(), renderer.activeRockCount(), renderer.activeLampCount(),
                orr::TrafficSystem::kNumCars);
    std::printf("[Mem]  FX pool: %.1f KB (%d skids, %d smoke) | VRAM terrain: %.2f MB | VRAM props: %.1f KB\n",
                static_cast<double>(renderer.fxPoolRamBytes()) / 1024.0,
                renderer.activeSkidCount(), renderer.activeSmokeCount(),
                static_cast<double>(renderer.gpuTerrainBytes()) / (1024.0 * 1024.0),
                static_cast<double>(renderer.gpuPropInstanceBytes()) / 1024.0);

    renderer.shutdown();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
