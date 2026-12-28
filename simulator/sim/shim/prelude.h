// Force-included ahead of every robot source file, so the sources themselves stay unmodified.
// It pre-loads the standard headers, then redirects the clock (so the sim can pause, slow
// down and single-step) and, for gamepad.cpp only, the /dev/input file calls.
#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <mutex>
#include <queue>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>
#include <cerrno>
#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>

// Implemented in platform.cpp.
int64_t simNowNs();             // virtual time
void simSleepUntilNs(int64_t);  // returns once virtual time gets there
void simSleepForNs(int64_t);    // real time normally, virtual time in fast mode
int64_t simPadNowNs();          // likewise, for the gamepad's debounce
int simThreadCreate();          // fast mode bookkeeping, see platform.cpp
void simThreadBegin(int);
void simThreadEnd();

// A clock with the same interface as steady_clock, but driven by the simulator.
namespace std { namespace chrono {
template <int64_t (*Now)()>
struct sim_clock_base {
    using duration = nanoseconds;
    using rep = duration::rep;
    using period = duration::period;
    using time_point = chrono::time_point<sim_clock_base>;
    static constexpr bool is_steady = true;
    static time_point now() noexcept { return time_point(duration(Now())); }
};
struct sim_clock : sim_clock_base<simNowNs> {};
struct pad_clock : sim_clock_base<simPadNowNs> {};
}
// A std::thread that fast mode knows about, so it can run the program's threads one at a time.
struct sim_thread : thread {
    template <class F, class... A>
    explicit sim_thread(F&& f, A&&... a)
        : thread([id = simThreadCreate(), run = std::bind(std::forward<F>(f), std::forward<A>(a)...)]() mutable {
              simThreadBegin(id); run(); simThreadEnd(); }) {}
};
namespace this_thread {
template <class R, class P>
void sim_sleep_for(const chrono::duration<R, P>& d) {
    simSleepForNs(chrono::duration_cast<chrono::nanoseconds>(d).count());
}
template <class D>
void sim_sleep_until(const chrono::time_point<chrono::sim_clock_base<simNowNs>, D>& t) {
    simSleepUntilNs(chrono::duration_cast<chrono::nanoseconds>(t.time_since_epoch()).count());
}
}}

#ifdef SIM_GAMEPAD_IO
// Button debounce is about a human thumb, so gamepad.cpp keeps the real clock (except in fast mode).
#define steady_clock pad_clock
#ifndef O_NONBLOCK
#define O_NONBLOCK 0x800
#endif
struct sim_dirent { char d_name[32]; };
DIR* simOpendir(const char*);
sim_dirent* simReaddir(DIR*);
int simOpen(const char*, int);
long long simRead(int, void*, size_t);
#define dirent sim_dirent
#define opendir(p) simOpendir(p)
#define readdir(d) simReaddir(d)
#define closedir(d) ((void)(d))
#define open(p, f) simOpen(p, f)
#define read(fd, b, n) simRead(fd, b, n)
#define close(fd) ((void)(fd))
#elif !defined(SIM_PLATFORM)
// Every other robot source: "steady_clock" now means the simulated clock. The macro is only
// safe here because the standard headers above have already been read.
#define steady_clock sim_clock
#define sleep_until sim_sleep_until
#define sleep_for sim_sleep_for
#define thread sim_thread
#endif
