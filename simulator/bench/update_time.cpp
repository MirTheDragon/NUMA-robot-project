// Measures how long the robot code needs for one update: PathPlanner::update plus
// RobotController::updateKinematicsAndApply, as in ikThread. No simulator, no physics, no I2C bus.
// Every run makes the very same moves, so the fastest of several runs of each update leaves out the
// moments in which Windows was busy with something else. See update_time.py.
#define SIM_PLATFORM
#include "shim/prelude.h"
#include <windows.h>
#include <new>
#include "PathPlanner.hpp"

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

static long allocations = 0, printed = 0;
void* operator new(size_t n) { ++allocations; if (void* p = std::malloc(n)) return p; throw std::bad_alloc(); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, size_t) noexcept { std::free(p); }
struct CountLines : std::streambuf {             // stands in for the terminal, and costs next to nothing
    int overflow(int c) override { printed += c == '\n'; return c; }
    std::streamsize xsputn(const char* s, std::streamsize n) override { printed += std::count(s, s + n, '\n'); return n; }
} countLines;

int main() {
    constexpr int kUpdates = 1000, kRuns = 15;   // 8 s of robot time per move
    struct Move { const char* name; float side, ahead, turn; };
    const Move moves[] = {{"stand", 0, 0, 0}, {"forward", 0, 1, 0}, {"turn", 0, 0, 1}, {"curve", 0, 1, 1}, {"diagonal turn", 0.7f, 0.7f, 0.5f}};
    LARGE_INTEGER f; QueryPerformanceFrequency(&f);
    std::streambuf* out = std::cout.rdbuf(&countLines);
    std::vector<std::string> lines;
    for (int cycle = 0; cycle < 3; ++cycle) {
        std::vector<std::vector<double>> best(5, std::vector<double>(kUpdates, 1e9));
        long news[5] = {}, texts[5] = {};
        for (int run = 0; run < kRuns; ++run) {
            WalkCycle cycles[] = {WalkCycle({{0, 2, 4}, {1, 3, 5}}, 2.0f, 1.0f, 1.0f), WalkCycle({{0, 3}, {1, 4}, {2, 5}}, 3.f, 1.0f, 0.5f),
                                  WalkCycle({{0}, {1}, {2}, {3}, {4}, {5}}, 6.f, 1.0f, 0.2f)};
            RobotController robot(6); robot.initialize();
            robot.Body.position = {0.f, 0.f, robot.Body.originStartingHeight - 3.0f};
            PathPlanner planner(robot); planner.currentWalkCycle_ = &cycles[cycle];
            auto update = [&](const Move& m) { robotTime += 8'000'000; planner.update(Vec2{m.side, m.ahead}, m.turn, 0.008f); robot.updateKinematicsAndApply(); };
            for (int i = 0; i < 400; ++i) update(moves[0]);
            for (int m = 0; m < 5; ++m) {
                const long a = allocations, p = printed;
                for (int i = 0; i < kUpdates; ++i) {
                    LARGE_INTEGER t0, t1; QueryPerformanceCounter(&t0); update(moves[m]); QueryPerformanceCounter(&t1);
                    best[m][i] = std::min(best[m][i], double(t1.QuadPart - t0.QuadPart) * 1e6 / f.QuadPart);
                }
                news[m] = allocations - a; texts[m] = printed - p;
                for (int i = 0; i < 200; ++i) update(moves[0]);
            }
        }
        for (int m = 0; m < 5; ++m) {
            auto& b = best[m]; double sum = 0; for (double x : b) sum += x;
            std::sort(b.begin(), b.end());
            char text[200]; snprintf(text, sizeof text, "%d,%s,%.2f,%.2f,%.2f,%.2f,%.1f\n", cycle, moves[m].name, sum / kUpdates, b[kUpdates * 99 / 100], b.back(),
                                     news[m] / double(kUpdates), texts[m] / (kUpdates * 0.008));
            lines.push_back(text);
        }
    }
    std::cout.rdbuf(out);
    for (auto& l : lines) fputs(l.c_str(), stdout);
}
