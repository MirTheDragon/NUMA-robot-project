// Runs the same moves as update_time.cpp and prints the clock ticks per function. No servos, no screen.
// With NO_TIMERS it only times whole updates, to check how much the timers disturb the result.
#define SIM_PLATFORM
#include "shim/prelude.h"
#include "function_timer.hpp"
#include <vector>
#define private public
#include "PathPlanner.hpp"
#ifdef WITH_FACE_AND_PAD
#include <SDL2/SDL.h>
#include <SDL2/SDL2_gfxPrimitives.h>
#include "gamepad.hpp"
void updateAndDrawEyes();
#endif
#undef private

static int64_t robotTime = 1'000'000'000;       // moves on 8 ms per update
int64_t simNowNs() { return robotTime; }
int64_t simPadNowNs() { return robotTime; }
void simSleepForNs(int64_t) {}
void simSleepUntilNs(int64_t) {}
int simThreadCreate() { return 0; }
void simThreadBegin(int) {}
void simThreadEnd() {}
extern "C" {
int PCA9685_openI2C(unsigned char, unsigned char) { return 1; }
int PCA9685_initPWM(int, unsigned char, unsigned int) { return 0; }
int PCA9685_setPWMVals(int, unsigned char, unsigned int*, unsigned int*) { return 0; }
}
static long boxes = 0; static double pixels = 0;
#ifdef WITH_FACE_AND_PAD
DIR* simOpendir(const char*) { return nullptr; }
struct sim_dirent; sim_dirent* simReaddir(DIR*) { return nullptr; }
int simOpen(const char*, int) { return -1; }
long long simRead(int, void*, size_t) { errno = EAGAIN; return -1; }
int SDL_Init(Uint32) { return 0; }
void SDL_Quit() {}
const char* SDL_GetError() { return ""; }
SDL_Window* SDL_CreateWindow(const char*, int, int, int, int, Uint32) { return nullptr; }
int SDL_SetWindowFullscreen(SDL_Window*, Uint32) { return 0; }
SDL_Renderer* SDL_CreateRenderer(SDL_Window*, int, Uint32) { return nullptr; }
void SDL_DestroyRenderer(SDL_Renderer*) {}
void SDL_DestroyWindow(SDL_Window*) {}
int SDL_ShowCursor(int) { return 0; }
int SDL_SetRenderDrawColor(SDL_Renderer*, Uint8, Uint8, Uint8, Uint8) { return 0; }
int SDL_RenderClear(SDL_Renderer*) { return 0; }
void SDL_RenderPresent(SDL_Renderer*) {}
int roundedBoxRGBA(SDL_Renderer*, Sint16 x1, Sint16 y1, Sint16 x2, Sint16 y2, Sint16, Uint8, Uint8, Uint8, Uint8) {
    ++boxes; pixels += double(x2 - x1 + 1) * (y2 - y1 + 1); return 0;
}
#endif

struct NoText : std::streambuf {                 // stands in for the terminal
    int overflow(int c) override { return c; }
    std::streamsize xsputn(const char*, std::streamsize n) override { return n; }
} noText;

int main() {
    constexpr int kUpdates = 1000, kRuns = 15;   // 8 s of robot time per move
    struct Move { const char* name; float side, ahead, turn; };
    const Move moves[] = {{"stand", 0, 0, 0}, {"forward", 0, 1, 0}, {"turn", 0, 0, 1}, {"curve", 0, 1, 1}, {"diagonal turn", 0.7f, 0.7f, 0.5f}};
    timing::calibrate();
    std::streambuf* out = std::cout.rdbuf(&noText);
    std::printf("clock,%.1f,%.1f,%.1f\n", timing::ticksPerUs, timing::inside, timing::outside);
    for (int cycle = 0; cycle < 3; ++cycle) for (int m = 0; m < 5; ++m) {
        // Every run makes the very same moves: the fastest run of each update leaves out interruptions
        std::vector<std::vector<double>> best(200, std::vector<double>(kUpdates, 1e18));
        std::vector<double> calls(200), total(200, 1e18), whole(kUpdates, 1e18);
        for (int run = 0; run < kRuns; ++run) {
            WalkCycle cycles[] = {WalkCycle({{0, 2, 4}, {1, 3, 5}}, 2.0f, 1.0f, 1.0f), WalkCycle({{0, 3}, {1, 4}, {2, 5}}, 3.f, 1.0f, 0.5f),
                                  WalkCycle({{0}, {1}, {2}, {3}, {4}, {5}}, 6.f, 1.0f, 0.2f)};
            RobotController robot(6); robot.initialize();
            robot.Body.position = {0.f, 0.f, robot.Body.originStartingHeight - 3.0f};
            PathPlanner planner(robot); planner.currentWalkCycle_ = &cycles[cycle];
            auto update = [&](const Move& mv) { robotTime += 8'000'000; planner.update(Vec2{mv.side, mv.ahead}, mv.turn, 0.008f); robot.updateKinematicsAndApply(); };
            for (int i = 0; i < 400; ++i) update(moves[0]);
            std::vector<double> sum(200);
            for (int i = 0; i < kUpdates; ++i) {
                for (auto& r : timing::records) { const char* n = r.name; r = {}; r.name = n; }
                const uint64_t t0 = timing::ticks(); update(moves[m]); const double t = double(timing::ticks() - t0);
                whole[i] = std::min(whole[i], t);
                for (int k = 0; k < timing::recordCount; ++k) {
                    const auto& r = timing::records[k];
                    best[k][i] = std::min(best[k][i], timing::selfTicks(r)); sum[k] += timing::totalTicks(r);
                    if (!run) calls[k] += r.calls;
                }
            }
            for (int k = 0; k < 200; ++k) total[k] = std::min(total[k], sum[k]);
        }
        auto mean = [&](const std::vector<double>& v) { double s = 0; for (double x : v) s += x; return s / kUpdates; };
        std::printf("whole,%d,%s,%.1f,%.1f\n", cycle, moves[m].name, mean(whole), *std::max_element(whole.begin(), whole.end()));
        for (int k = 0; k < timing::recordCount; ++k) if (calls[k] > 0)
            std::printf("f,%d,%s,%s,%.3f,%.1f,%.1f,%.1f\n", cycle, moves[m].name, timing::records[k].name, calls[k] / kUpdates, mean(best[k]),
                        *std::max_element(best[k].begin(), best[k].end()), total[k] / kUpdates);
    }
#ifdef WITH_FACE_AND_PAD
    GamepadController pad; GamepadState state; pad.fd = 1;
    for (const auto& [code, name] : pad.buttonMap) pad.buttonStates[name] = 0;
    auto time = [&](const char* name, int n, auto&& work) {
        std::vector<double> t(n);
        for (auto& x : t) { robotTime += 5'000'000; const uint64_t t0 = timing::ticks(); work(); x = double(timing::ticks() - t0); }
        std::sort(t.begin(), t.end()); double s = 0; for (int i = 0; i < n * 99 / 100; ++i) s += t[i];
        std::printf("other,%s,%.0f,%.0f\n", name, s / (n * 99 / 100), t[n * 99 / 100]);
    };
    time("gamepad", 5000, [&] { pad.update(state); pad.pollEvents(); });
    time("face", 3000, [] { updateAndDrawEyes(); });
    std::printf("face,%.1f,%.0f\n", boxes / 3000.0, pixels / 3000);
#endif
    std::cout.rdbuf(out);
}
