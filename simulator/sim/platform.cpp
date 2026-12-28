// Stand-ins for the robot's hardware: clock, gamepad device, I2C servo boards and face screen.
#define SIM_PLATFORM  // this file implements the simulated clock, so it needs the real one
#include "shim/prelude.h"
#include "shim/linux/input.h"
#include "shim/SDL2/SDL.h"
#include "shim/SDL2/SDL_ttf.h"
#include "shim/SDL2/SDL2_gfxPrimitives.h"
#include "platform.h"
#include <fstream>
#include <algorithm>
#include <atomic>
#include <sstream>
#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <timeapi.h>
static void startNetwork() { WSADATA w; WSAStartup(MAKEWORD(2, 2), &w); }
#else
// Linux: the same calls under slightly different names
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
using SOCKET = int;
#define SD_SEND SHUT_WR
static void startNetwork() {}
static void timeBeginPeriod(int) {}  // Linux sleeps are precise enough without it
#endif

// ---------- link to the web server ----------
// Telemetry goes over a local TCP connection, one JSON message per line, which leaves the
// program's own stdout and stderr free for the messages the robot code prints.
static SOCKET linkSocket() {
    static SOCKET s = [] {
        startNetwork();
        const char* port = std::getenv("NUMA_SIM_PORT");
        SOCKET k = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons((uint16_t)atoi(port ? port : "0"));
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (connect(k, (sockaddr*)&a, sizeof a) != 0) { fprintf(stderr, "[sim] no server\n"); _exit(3); }
        int one = 1; setsockopt(k, IPPROTO_TCP, TCP_NODELAY, (char*)&one, sizeof one);
        return k;
    }();
    return s;
}
void simSend(const std::string& json) {
    static std::mutex m;
    std::lock_guard<std::mutex> lk(m);
    std::string line = json + "\n";
    size_t done = 0;
    while (done < line.size()) {
        int n = send(linkSocket(), line.data() + done, (int)(line.size() - done), 0);
        if (n <= 0) _exit(3);
        done += n;
    }
}

// ---------- clock ----------
// Virtual time advances with real time multiplied by "rate". It stands still while paused, and
// "step" pushes it forward by an exact amount, so one 8 ms step runs exactly one control tick.
static std::mutex& clockMutex() { static std::mutex m; return m; }
static struct { int64_t virt = 1'000'000'000, real = 0; double rate = 1; bool paused = false; } clk;
static int64_t realNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
static void foldClock() {  // call with the mutex held
    int64_t r = realNs();
    if (clk.real && !clk.paused) clk.virt += (int64_t)((r - clk.real) * clk.rate);
    clk.real = r;
}

// Fast mode, used for the test route. The program's threads take turns: whichever is due next runs
// alone until it sleeps, and the clock then jumps straight to the next wake-up time. Nothing waits
// for real time and nothing depends on thread timing, so every run gives the same result.
static const char* scriptPath() { static const char* p = std::getenv("NUMA_SIM_SCRIPT"); return p; }
struct Turns {
    std::mutex m; std::condition_variable cv;
    std::map<int, int64_t> waiting;  // thread id -> wake-up time
    int64_t now = 1'000'000'000, end = INT64_MAX;
    int current = 0, lastId = 0;     // the thread whose turn it is; the main thread is 0
};
static Turns& turns() { static Turns t; return t; }
static thread_local int myId = 0;
static void finishRun();
static void nextTurn(Turns& t) {  // call with the mutex held
    auto next = t.waiting.begin();
    for (auto i = t.waiting.begin(); i != t.waiting.end(); ++i) if (i->second < next->second) next = i;
    if (next == t.waiting.end()) return;
    t.now = std::max(t.now, next->second);
    if (t.now >= t.end) finishRun();
    t.current = next->first;
    t.waiting.erase(next);
    t.cv.notify_all();
}
int simThreadCreate() {
    if (!scriptPath()) return 0;
    Turns& t = turns(); std::lock_guard<std::mutex> lk(t.m);
    t.waiting[++t.lastId] = t.now;
    return t.lastId;
}
void simThreadBegin(int id) {
    if (!scriptPath()) return;
    myId = id;
    Turns& t = turns(); std::unique_lock<std::mutex> lk(t.m);
    t.cv.wait(lk, [&] { return t.current == id; });
}
void simThreadEnd() {
    if (!scriptPath()) return;
    Turns& t = turns(); std::lock_guard<std::mutex> lk(t.m);
    nextTurn(t);
}
static void sleepFast(int64_t until) {
    Turns& t = turns(); std::unique_lock<std::mutex> lk(t.m);
    t.waiting[myId] = until; t.current = -1;
    nextTurn(t);
    t.cv.wait(lk, [&] { return t.current == myId; });
}

int64_t simNowNs() {
    if (scriptPath()) { std::lock_guard<std::mutex> lk(turns().m); return turns().now; }
    std::lock_guard<std::mutex> lk(clockMutex());
    foldClock();
    return clk.virt;
}
int64_t simPadNowNs() { return scriptPath() ? simNowNs() : realNs(); }
void simSleepForNs(int64_t ns) {
    if (scriptPath()) sleepFast(simNowNs() + ns);
    else std::this_thread::sleep_for(std::chrono::nanoseconds(ns));
}
void simSleepUntilNs(int64_t t) {
    if (scriptPath()) return sleepFast(t);
    // Sleep in 1 ms slices so pause and speed changes take effect at once, then yield for the
    // last stretch because Windows sleeps are too coarse to hit an 8 ms period.
    for (;;) {
        int64_t left = t - simNowNs();
        if (left <= 0) return;
        double rate; bool paused;
        { std::lock_guard<std::mutex> lk(clockMutex()); rate = clk.rate; paused = clk.paused; }
        if (paused || left / rate > 2'000'000) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        else std::this_thread::yield();
    }
}

// ---------- gamepad ----------
// gamepad.cpp believes it is reading an 8BitDo pad from /dev/input/event0. The bytes it reads are
// events queued by the web page, so its own debounce, combo and stick code all run for real.
static std::mutex& padMutex() { static std::mutex m; return m; }
static std::deque<input_event>& padQueue() { static std::deque<input_event> q; return q; }
static int dirReads;
struct sim_dirent { char d_name[32]; };
DIR* simOpendir(const char*) { dirReads = 0; return reinterpret_cast<DIR*>(1); }
sim_dirent* simReaddir(DIR*) { static sim_dirent e{"event0"}; return dirReads++ ? nullptr : &e; }
int simOpen(const char*, int) { return 77; }
// The test route, in time order. Each line starts with a time in ms, followed by one of:
//   <type> <code> <value>   a gamepad event
//   mark <n>                part n of the route starts here; the moment is reported as a "mark" message
//   settle <max ms>         wait until the robot has stood still for a while; everything later moves along
//   end                     the run is over
struct ScriptLine { int64_t at; std::string op; input_event event; long long value; };
static std::deque<ScriptLine>& script() {
    static std::deque<ScriptLine> s = [] {
        std::deque<ScriptLine> out;
        std::ifstream in(scriptPath()); std::string line;
        while (std::getline(in, line)) {
            std::istringstream f(line), g(line); long long ms, value = 0; int type, code, v; std::string op;
            f >> ms; g >> ms;
            if (f >> type >> code >> v) out.push_back({ms * 1'000'000, "event", input_event{0, 0, (uint16_t)type, (uint16_t)code, v}, 0});
            else { g >> op >> value; out.push_back({ms * 1'000'000, op, {}, value}); }
        }
        return out;
    }();
    return s;
}
// Set by telemetry.cpp each time a foot or the body is told to go somewhere else.
static std::atomic<int64_t> lastMove{0};
void simRobotMoved() { lastMove = simNowNs(); }

// Hand over all events that are due. Runs on robot time only, so a run always goes the same way.
static void readScript(int64_t now) {
    constexpr int64_t kStill = 250'000'000;  // standing still this long also lets the servos catch up
    static int64_t shift = 0, settling = -1; // how much later than planned we are; when this wait began
    auto& s = script();
    while (!s.empty() && s.front().at + shift <= now) {
        const ScriptLine line = s.front();
        if (line.op == "settle") {
            if (settling < 0) settling = line.at + shift;
            const bool still = now - std::max(settling, lastMove.load()) >= kStill;
            if (!still && now - settling < line.value * 1'000'000) return;
            shift += now - (line.at + shift); settling = -1;
        } else if (line.op == "mark") {
            simSend("{\"t\":\"mark\",\"n\":" + std::to_string(line.value) + ",\"ms\":" + std::to_string(now / 1'000'000) + "}");
        } else if (line.op == "end") {
            std::lock_guard<std::mutex> lk(turns().m); turns().end = now;
        } else padQueue().push_back(line.event);
        s.pop_front();
    }
}
static void finishRun() {
    simSend("{\"t\":\"done\"}");
    shutdown(linkSocket(), SD_SEND);
    char c; while (recv(linkSocket(), &c, 1, 0) > 0) {}  // let the server read everything first
    _exit(0);
}
long long simRead(int, void* buf, size_t n) {
    if (scriptPath()) {
        const int64_t now = simNowNs();
        std::lock_guard<std::mutex> lk(padMutex());
        readScript(now);
    }
    std::lock_guard<std::mutex> lk(padMutex());
    if (padQueue().empty() || n < sizeof(input_event)) { errno = EAGAIN; return -1; }
    memcpy(buf, &padQueue().front(), sizeof(input_event));
    padQueue().pop_front();
    return sizeof(input_event);
}

// ---------- commands from the web page, one per line on stdin ----------
static void commandLoop() {
    std::string line;
    while (std::getline(std::cin, line)) {
        std::istringstream in(line);
        std::string op; in >> op;
        if (op == "ev") {
            int type = 0, code = 0, value = 0; in >> type >> code >> value;
            input_event e{0, 0, (uint16_t)type, (uint16_t)code, value};
            std::lock_guard<std::mutex> lk(padMutex()); padQueue().push_back(e);
        } else {
            double v = 0; in >> v;
            std::lock_guard<std::mutex> lk(clockMutex());
            foldClock();
            if (op == "rate" && v > 0) clk.rate = v;
            if (op == "pause") clk.paused = v != 0;
            if (op == "step") { clk.paused = true; clk.virt += (int64_t)(v * 1e6); }  // milliseconds
        }
    }
    _exit(0);  // the server went away
}
static struct Starter {
    Starter() { if (scriptPath()) return; timeBeginPeriod(1); std::thread(commandLoop).detach(); }
} starter;

// ---------- servo boards (PCA9685 over I2C) ----------
// These three functions replace PCA9685.c. They keep the PWM counts that would have been written
// to the chips; those counts are the only thing the page uses to move the robot.
static std::map<int, ServoBoard> boards;
static int lastBoard;
extern "C" {
int PCA9685_openI2C(unsigned char, unsigned char addr) { boards[addr]; lastBoard = addr; return 100 + addr; }
int PCA9685_initPWM(int, unsigned char addr, unsigned int freq) { boards[addr].freq = freq; return 0; }
int PCA9685_isRunning(int, unsigned char) { return 1; }
int PCA9685_recover(int, unsigned char, unsigned int) { return 0; }
int PCA9685_setPWMRange(int, unsigned char addr, int first, int count, unsigned int* on, unsigned int* off) {
    ServoBoard& b = boards[addr];
    for (int i = first; i < first + count; ++i) b.counts[i] = off[i] - on[i];
    if (addr == lastBoard) simControlTick(boards);  // one full servo update went out
    return 0;
}
int PCA9685_setPWMVals(int fd, unsigned char addr, unsigned int* on, unsigned int* off) {  // older robot code
    return PCA9685_setPWMRange(fd, addr, 0, 16, on, off);
}
}

// ---------- face screen ----------
// Each SDL draw call becomes a small JSON array; a finished frame is sent on SDL_RenderPresent.
// To support another SDL call in the face code, declare it in shim/SDL2 and record it here.
static std::string frame;
static SDL_Color drawColor{0, 0, 0, 255};
static bool drawBlend = false;
static void op(const char* name, std::initializer_list<int> v) {
    if (!frame.empty()) frame += ',';
    frame += "[\""; frame += name; frame += '"';
    for (int x : v) { frame += ','; frame += std::to_string(x); }
    frame += ']';
}
int SDL_Init(Uint32) { return 0; }
int SDL_InitSubSystem(Uint32) { return 0; }
void SDL_QuitSubSystem(Uint32) {}
void SDL_Quit() {}
const char* SDL_GetError() { return "simulated SDL"; }
int SDL_GetCurrentDisplayMode(int, SDL_DisplayMode* d) { *d = {800, 480}; return 0; }
SDL_Window* SDL_CreateWindow(const char*, int, int, int, int, Uint32) { return reinterpret_cast<SDL_Window*>(1); }
int SDL_SetWindowFullscreen(SDL_Window*, Uint32) { return 0; }
SDL_Renderer* SDL_CreateRenderer(SDL_Window*, int, Uint32) { return reinterpret_cast<SDL_Renderer*>(1); }
void SDL_DestroyRenderer(SDL_Renderer*) {}
void SDL_DestroyWindow(SDL_Window*) {}
int SDL_ShowCursor(int) { return 0; }
int SDL_PollEvent(SDL_Event*) { return 0; }
void SDL_Delay(Uint32 ms) { simSleepForNs(ms * 1'000'000LL); }
Uint32 SDL_GetTicks() { return (Uint32)(simNowNs() / 1'000'000); }
int SDL_NumJoysticks() { return 0; }
SDL_Joystick* SDL_JoystickOpen(int) { return nullptr; }
SDL_Texture* SDL_CreateTextureFromSurface(SDL_Renderer*, SDL_Surface* s) { return new SDL_Texture{s->w, s->h, s->text, s->size, s->color}; }
void SDL_FreeSurface(SDL_Surface* s) { delete s; }
void SDL_DestroyTexture(SDL_Texture* t) { delete t; }
int SDL_QueryTexture(SDL_Texture* t, Uint32*, int*, int* w, int* h) { if (w) *w = t->w; if (h) *h = t->h; return 0; }
int SDL_SetTextureAlphaMod(SDL_Texture* t, Uint8 a) { t->alpha = a; return 0; }
int SDL_SetRenderDrawColor(SDL_Renderer*, Uint8 r, Uint8 g, Uint8 b, Uint8 a) { drawColor = {r, g, b, a}; return 0; }
int SDL_SetRenderDrawBlendMode(SDL_Renderer*, SDL_BlendMode m) { drawBlend = m != SDL_BLENDMODE_NONE; return 0; }
int SDL_RenderClear(SDL_Renderer*) { frame.clear(); op("clear", {drawColor.r, drawColor.g, drawColor.b}); return 0; }
// Scored runs leave the face out, the split screen asks for it.
void SDL_RenderPresent(SDL_Renderer*) { static const bool show = !scriptPath() || std::getenv("NUMA_SIM_FACE"); if (show) simSend("{\"t\":\"face\",\"c\":[" + frame + "]}"); frame.clear(); }
static int drawAlpha() { return drawBlend ? drawColor.a : 255; }
int SDL_RenderFillRect(SDL_Renderer*, const SDL_Rect* q) {
    SDL_Rect f = q ? *q : SDL_Rect{0, 0, 800, 480};
    op("box", {f.x, f.y, f.x + f.w - 1, f.y + f.h - 1, 0, drawColor.r, drawColor.g, drawColor.b, drawAlpha()}); return 0;
}
int SDL_RenderDrawLine(SDL_Renderer*, int x1, int y1, int x2, int y2) {
    op("line", {x1, y1, x2, y2, 1, drawColor.r, drawColor.g, drawColor.b, drawAlpha()}); return 0;
}
int SDL_RenderCopy(SDL_Renderer*, SDL_Texture* t, const SDL_Rect*, const SDL_Rect* d) {
    SDL_Rect r = d ? *d : SDL_Rect{0, 0, 800, 480};
    if (!frame.empty()) frame += ',';
    std::string esc;
    for (char c : t->text) { if (c == '\n') esc += "\\n"; else { if (c == '"' || c == '\\') esc += '\\'; esc += c; } }
    frame += "[\"text\"," + std::to_string(r.x) + "," + std::to_string(r.y) + "," + std::to_string(t->size) + ",\"" + esc + "\"," + std::to_string(t->alpha) + "]";
    return 0;
}
int TTF_Init() { return 0; }
void TTF_Quit() {}
const char* TTF_GetError() { return "simulated TTF"; }
TTF_Font* TTF_OpenFont(const char*, int size) { return new TTF_Font{size}; }
void TTF_CloseFont(TTF_Font* f) { delete f; }
SDL_Surface* TTF_RenderText_Blended_Wrapped(TTF_Font* f, const char* s, SDL_Color c, Uint32) {
    int cols = 0, cur = 0, rows = 1;
    for (const char* p = s; *p; ++p) { if (*p == '\n') { ++rows; cur = 0; } else cols = std::max(cols, ++cur); }
    return new SDL_Surface{(int)(cols * f->size * 0.58f), (int)(rows * f->size * 1.2f), s, f->size, c};
}
SDL_Surface* TTF_RenderText_Blended(TTF_Font* f, const char* s, SDL_Color c) { return TTF_RenderText_Blended_Wrapped(f, s, c, 0); }
int boxRGBA(SDL_Renderer*, Sint16 x1, Sint16 y1, Sint16 x2, Sint16 y2, SIM_RGBA) { op("box", {x1, y1, x2, y2, 0, r, g, b, a}); return 0; }
int roundedBoxRGBA(SDL_Renderer*, Sint16 x1, Sint16 y1, Sint16 x2, Sint16 y2, Sint16 rad, SIM_RGBA) { op("box", {x1, y1, x2, y2, rad, r, g, b, a}); return 0; }
int filledEllipseRGBA(SDL_Renderer*, Sint16 x, Sint16 y, Sint16 rx, Sint16 ry, SIM_RGBA) { op("oval", {x, y, rx, ry, r, g, b, a}); return 0; }
int filledCircleRGBA(SDL_Renderer*, Sint16 x, Sint16 y, Sint16 rad, SIM_RGBA) { op("oval", {x, y, rad, rad, r, g, b, a}); return 0; }
int lineRGBA(SDL_Renderer*, Sint16 x1, Sint16 y1, Sint16 x2, Sint16 y2, SIM_RGBA) { op("line", {x1, y1, x2, y2, 1, r, g, b, a}); return 0; }
int thickLineRGBA(SDL_Renderer*, Sint16 x1, Sint16 y1, Sint16 x2, Sint16 y2, Uint8 w, SIM_RGBA) { op("line", {x1, y1, x2, y2, w, r, g, b, a}); return 0; }
int filledPolygonRGBA(SDL_Renderer*, const Sint16* vx, const Sint16* vy, int n, SIM_RGBA) {
    if (!frame.empty()) frame += ',';
    frame += "[\"poly\"," + std::to_string(r) + "," + std::to_string(g) + "," + std::to_string(b) + "," + std::to_string(a);
    for (int i = 0; i < n; ++i) frame += "," + std::to_string(vx[i]) + "," + std::to_string(vy[i]);
    frame += "]"; return 0;
}
