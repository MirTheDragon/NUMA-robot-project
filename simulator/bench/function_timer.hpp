// Counts the clock ticks spent in each function. function_time.py puts TIME_FUNCTION at the start of
// every function in a copy of the robot code; the robot code itself is never changed.
#pragma once
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <thread>
#if defined(__x86_64__)
#include <x86intrin.h>
#endif

namespace timing {
inline uint64_t ticks() {
#if defined(__x86_64__)
    unsigned cpu; return __rdtscp(&cpu);
#elif defined(__aarch64__)
    uint64_t t; asm volatile("isb; mrs %0, cntvct_el0" : "=r"(t)); return t;  // 54 MHz on a Pi 4
#else
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::high_resolution_clock::now().time_since_epoch()).count();
#endif
}

// What was measured for one function. "self" leaves out the timed functions it calls.
struct Record { const char* name; uint64_t calls, total, self, children, descendants, worst; };
inline Record records[200];
inline int recordCount = 0;
inline Record* add(const char* name) { records[recordCount].name = name; return &records[recordCount++]; }

struct Scope;
inline thread_local Scope* top = nullptr;
struct Scope {
    Record* record; Scope* parent; uint64_t childTicks = 0, children = 0, descendants = 0, start;
    explicit Scope(Record* r) : record(r), parent(top) { top = this; start = ticks(); }
    ~Scope() {
        const uint64_t t = ticks() - start;
        record->calls++; record->total += t; record->self += t - childTicks;
        record->children += children; record->descendants += descendants;
        record->worst = std::max(record->worst, t);
        if (parent) { parent->childTicks += t; parent->children++; parent->descendants += descendants + 1; }
        top = parent;
    }
};

// The timer's own cost, to subtract: "inside" lands in the function itself, "outside" in its caller
inline double inside = 0, outside = 0, ticksPerUs = 1;
inline void calibrate() {
    static Record outer{}, inner{};
    double bestInside = 1e9, bestOutside = 1e9;
    for (int run = 0; run < 200; ++run) {
        outer = inner = {};
        { Scope a(&outer); for (int i = 0; i < 1000; ++i) Scope b(&inner); }
        bestInside = std::min(bestInside, inner.self / 1000.0);
        bestOutside = std::min(bestOutside, outer.self / 1000.0);
    }
    inside = bestInside; outside = bestOutside;
    using clock = std::chrono::high_resolution_clock;
    const auto t0 = clock::now(); const uint64_t c0 = ticks();
    while (clock::now() - t0 < std::chrono::milliseconds(100)) {}
    ticksPerUs = double(ticks() - c0) / std::chrono::duration<double, std::micro>(clock::now() - t0).count();
}
inline double selfTicks(const Record& r)  { return std::max(0.0, r.self - r.calls * inside - r.children * outside); }
inline double totalTicks(const Record& r) { return std::max(0.0, r.total - r.calls * inside - r.descendants * (inside + outside)); }

#ifdef TIMING_LIVE
// In the robot program itself: write the table to function_times.txt every 10 seconds
struct Writer {
    Writer() {
        std::thread([] {
            calibrate();
            for (int seconds = 10;; seconds += 10) {
                std::this_thread::sleep_for(std::chrono::seconds(10));
                double mhz = 0;
                if (FILE* f = std::fopen("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq", "r")) {
                    if (std::fscanf(f, "%lf", &mhz) != 1) mhz = 0;
                    std::fclose(f); mhz /= 1000;
                }
                FILE* f = std::fopen("function_times.txt", "w");
                if (!f) continue;
                std::fprintf(f, "after %d s, processor at %.0f MHz\n%-55s %10s %12s %12s %12s %10s\n", seconds, mhz,
                             "function", "calls/s", "self us/s", "us per call", "cycles/call", "worst us");
                for (int i = 0; i < recordCount; ++i) {
                    const Record r = records[i]; if (!r.calls) continue;
                    const double us = selfTicks(r) / ticksPerUs / r.calls;
                    std::fprintf(f, "%-55s %10.1f %12.1f %12.3f %12.0f %10.1f\n", r.name, double(r.calls) / seconds, us * r.calls / seconds, us, us * mhz, r.worst / ticksPerUs);
                }
                std::fclose(f);
            }
        }).detach();
    }
};
inline Writer writer;
#endif
}
#define TIME_FUNCTION(name) static timing::Record* timedRecord_ = timing::add(name); timing::Scope timedScope_(timedRecord_)
