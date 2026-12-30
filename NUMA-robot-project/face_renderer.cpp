#include "face_renderer.hpp"
#include <SDL2/SDL.h>
#include <SDL2/SDL2_gfxPrimitives.h>
#include <SDL2/SDL_ttf.h>
#include <iostream>
#include <random>
#include <algorithm>
#include <atomic>
#include <string>
#include <vector>
#include <cmath>

// === Screen Parameters ===
const int SCREEN_WIDTH = 800;
const int SCREEN_HEIGHT = 480;

// === Eye Parameters ===
const SDL_Point leftEyeBaseCenter  = {160, 240};
const SDL_Point rightEyeBaseCenter = {640, 240};
const int eyeBaseWidth  = 200;
const int eyeBaseHeight = 300;

// === Movement Limits ===
const int maxGazeOffsetX = 60;
const int maxGazeOffsetY = 40;

const int gazeTransitionFrames   = 10;
const int gazeIntervalMinFrames  = 30;
const int gazeIntervalMaxFrames  = 300;

const int jitterIntervalMinFrames = 30;
const int jitterIntervalMaxFrames = 120;
const int jitterMaxOffset         = 8;

const float pupilGazeFollowRatio = 0.15f;
const float pupilWidthRatio  = 0.8f;
const float pupilHeightRatio = 0.8f;

const int totalBlinkFrames = 10;

const float minDilation       = 0.80f;
const float rareMinDilation   = 0.20f;
const float rareMaxDilation   = 0.40f;  // Maximum size for rare dilation (e.g. not more than 75%)
const float rareMinChance     = 0.20f;

const SDL_Color glowColor     = {64, 200, 255, 8};
const SDL_Color eyeFillColor  = {20, 220, 255, 255};
const SDL_Color pupilColor    = {255, 255, 255, 220};
const int glowPadding = 80;

// === Eye Modes ===
// How an expression changes the normal eye. Heights are parts of the eye height.
struct EyeShape {
    float topLidOuter;     // how far the top lid comes down at the outer corner
    float topLidInner;     // the same at the corner next to the nose
    float bottomLid;       // how far the bottom lid comes up
    float widthScale;      // 1 = normal width
    float gazeScale;       // 1 = looks around as normal, 0 = straight ahead
    float closed = 0;      // 0 = open, 0.5 = closed to a bar, 1 = bar bent to a smile
    float lower = 0;       // pixels the eyes move down, negative = up
};

// The change to another shape moves like a soft spring: it speeds up, goes a little too far and settles.
// A change of mode halfway simply turns the movement around.
const float eyeSpringPull    = 0.13f;  // higher = faster
const float eyeSpringDamping = 0.42f;  // higher = less bounce

EyeShape getEyeShape(EyeMode mode) {
    switch (mode) {
        case EyeMode::Sprint: return {0.32f, 0.38f, 0.20f, 1.08f, 0.35f};  // squint at high speed, focused ahead
        default:              return {0.0f, 0.0f, 0.0f, 1.0f, 1.0f};
    }
}

// === Emotes ===
struct EmotePlan {
    EyeShape shape;
    int frames;        // how long it is held, 30 frames per second
    float hop;         // pixels the eyes hop up, 0 = none
};
const int hopFrames = 11;             // length of one hop
const float closedEyeHeight = 54;     // a closed blue eye is a bar this high
const float closedEyeBend = 62;       // pixels the smile is higher in the middle than at its ends
const float closedEyeRim = 11;        // width of the coloured rim of the smile

EmotePlan getEmote(Emote emote) {
    switch (emote) {
        case Emote::Happy: return {{0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f}, 66, 26.0f};     // smiling eyes that hop
        case Emote::Sad:   return {{0.40f, 0.10f, 0.0f, 0.95f, 0.2f, 0.0f, 34.0f}, 75, 0.0f};  // lids hang outwards, looks down
        case Emote::Cool:  return {{0.42f, 0.42f, 0.08f, 1.05f, 0.6f}, 75, 0.0f};              // lids half down
        default:           return {getEyeShape(EyeMode::Normal), 0, 0.0f};
    }
}

// === Joint ===
// A big joint swings up under the eyes, gets lit, is gone in one pull, and leaves in a cloud of smoke.
// Lengths of the parts in frames, 30 per second
const int jointRaiseFrames  = 24;
const int jointLightFrames  = 24;
const int jointBurnFrames   = 90;   // the one long pull
const int jointHoldFrames   = 18;   // holds its breath, the stub flies off
const int jointExhaleFrames = 75;
const int jointBurnStart   = jointRaiseFrames + jointLightFrames;
const int jointHoldStart   = jointBurnStart + jointBurnFrames;
const int jointExhaleStart = jointHoldStart + jointHoldFrames;
const int jointEnd         = jointExhaleStart + jointExhaleFrames;

const float jointMouthX = 318, jointMouthY = 430;  // the end it is smoked from
const float jointLength = 436, jointStubLength = 40;   // the stub is what is left after the pull
const float jointHalfThin = 17, jointHalfThick = 46;  // half the thickness at the mouth and at the tip
const float jointAngle = -0.19f;                      // radians, the tip points up to the right

const SDL_Color jointPaperColor  = {236, 246, 250, 255};
const SDL_Color jointShadeColor  = {176, 208, 220, 255};
const SDL_Color jointWeedColor   = {158, 188, 142, 255};  // green that shows through the paper
const SDL_Color jointAshColor    = {122, 134, 142, 255};
const SDL_Color jointEmberColor  = {255, 96, 20, 255};
const SDL_Color jointHotColor    = {255, 214, 96, 255};
const SDL_Color smokeColor       = {186, 214, 226, 255};
const SDL_Color smokeDarkColor   = {92, 124, 142, 255};

// === High ===
// After the joint: heavy lids, pink eyes that slowly turn white again, a dark red outline and now and then a short glitch.
// Other expressions still work, and have the same colours
const int highFrames = 30 * 30;            // 30 s
const int highFadeFrames = 45;             // the outline takes this long to turn red, and blue again
const int highGlitchMinFrames = 5,  highGlitchMaxFrames = 13;   // length of a glitch
const int highGlitchMinWait   = 60, highGlitchMaxWait   = 170;  // time between two
const EyeShape highShape = {0.48f, 0.38f, 0.10f, 1.05f, 0.6f, 0.0f, 8.0f};
const SDL_Color highGlowColor = {215, 26, 20, 8};
const SDL_Color highPupilColor = {255, 200, 215, 245};  // the white of the blue eyes turns light pink during the pull, and slowly back

// === Boot Screen ===
// The eyes are closed under the instructions. When the robot starts the text fades and the eyes open slowly
const int wakeFrames     = 60;    // time to open the eyes, 30 frames per second
const int firstLookFrames = 20;   // then the eyes look straight ahead for this long before the idle animation moves them
const int textFadeFrames = 24;    // the text is gone after this many of them
const float sleepingBend = 0.25f; // closed eyes: 0 = straight bar, 1 = bent down as far as the happy eyes go up
const int bootTextSize   = 28;
const int bootTextTop    = 44;    // top of the first line
const int bootLineHeight = 42;

// === Flashing Words ===
// One word at a time in big fat white letters. The face stands still meanwhile and goes on after it
const std::vector<std::string> flashWords = {"DONT", "CALL", "ME", "CLANKER", "MEAT", "PLEP"};  // A to Z, ! and '
const int wordFrames    = 8;        // each word stays this long, 30 frames per second
const int wordGapFrames = 2;        // black before the next one
const float letterHeight = 280;
const float letterGap    = 9;       // pixels between two letters
const float maxLetterWidth = 150;   // the longest word sets the width of the letters, up to this
const int wordMargin     = 8;       // pixels left free at the sides
const SDL_Color wordColor = {255, 255, 255, 255};

// === Red Eyes ===
// Small red squares that look around and change size like the blue idle eyes, but never blink or squint
const int redEyeSize = 110;          // width and height
const float redEyeRounding = 0.32f;  // corner radius, part of the size. The blue eyes have 0.25
const float redEyeMovement = 0.45f;  // part of the blue eyes' movement, to match the smaller size
const SDL_Color redGlowColor  = {255, 36, 24, 8};
const SDL_Color redFillColor  = {255, 28, 28, 255};
const SDL_Color redPupilColor = {255, 106, 66, 255};

// Between blue and red the picture glitches: it falls apart into bands that jump sideways
const float glitchPerFrame = 1.0f / 24;  // the whole change takes 0.8 s at 30 frames per second
const int glitchHoldFrames = 2;          // the bands stay this long before they jump again
const int glitchMaxJump    = 70;         // pixels sideways
const int glitchGlowStep   = 2;          // draw half of the glow layers meanwhile, to save time

struct GlitchBand {
    int top, bottom;   // rows of the screen
    int jump;          // pixels sideways
    float shape;       // 0 = shape of the blue eyes, 1 = of the red ones
    float color;       // the same for the colours
    float height;      // 1 = eyes at full height
};

// === Internal State and Random Setup ===
struct EyeMotion {
    SDL_Point gazeOffset{0, 0};
    SDL_Point gazeTarget{0, 0};
    SDL_Point jitterOffset{0, 0};
    int transitionFrame = 0;
    int totalFrames = gazeTransitionFrames;
    int gazeWaitTimer = 0;
    int jitterTimer = 0;
    float dilationFactor = 1.0f;
};

static EyeMotion eyeMotion;
static std::atomic<EyeMode> eyeMode{EyeMode::Normal};  // set from the walking thread
static EyeShape eyeShape = getEyeShape(EyeMode::Normal);  // shape on screen now
static EyeShape eyeShapeSpeed{0, 0, 0, 0, 0};             // change per frame
static EmotePlan emote = getEmote(Emote::None);           // emote playing now
static std::atomic<Emote> heldEmote{Emote::None};         // stays on, set from the walking thread
static int emoteFrame = 0;                                // frames since it began. Over from emote.frames on
static float redLevel = 0;                                // 0 = blue eyes, 1 = red eyes, glitching in between
static int jointFrame = jointEnd;                         // frames since the joint came up. Over from jointEnd on
static int highFrame = highFrames;                        // frames since it began to breathe out. Sober from highFrames on
static float highLevel = 0;                               // 0 = normal outline, 1 = dark red
static float pinkLevel = 0;                               // 0 = white pupils, 1 = light pink
static int highGlitchFrame = 0;                           // frames left of the glitch now
static int jointSteps = 1;                                // frames of 1/30 s the joint, the smoke and the high go on in this picture
static int highGlitchWait = 0;                            // frames until the next one
static bool asleep = false;                               // boot screen: eyes closed
static int wakeFrame = wakeFrames;                        // frames since the eyes began to open. Awake from wakeFrames on
static std::vector<SDL_Texture*> bootText;                // one picture per line
static int wordFrame = -1;                                // frames since the first flashing word. -1 = no words
static SDL_Window* window = nullptr;
static SDL_Renderer* renderer = nullptr;

std::mt19937 rng(std::random_device{}());
std::uniform_int_distribution<int> centerChance(0, 4);
std::uniform_int_distribution<int> gazeWaitDist(gazeIntervalMinFrames, gazeIntervalMaxFrames);
std::uniform_int_distribution<int> jitterWaitDist(jitterIntervalMinFrames, jitterIntervalMaxFrames);
std::uniform_real_distribution<float> dilationDist(rareMinDilation, 1.0f);

float getRandomDilation() {
    float d = dilationDist(rng);
    if (d < minDilation && dilationDist(rng) > rareMinChance) {
        d = minDilation + ((rng() % 10) / 100.0f);
        d = std::min(d, rareMaxDilation);  // Cap rare dilation to max
    }
    return d;
}

int randRange(int minVal, int maxVal) {
    return minVal + (rng() % (maxVal - minVal + 1));
}

SDL_Renderer* getRenderer() {
    return renderer;
}

bool initGraphics() {
    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_TIMER) != 0) {
        std::cerr << "SDL_Init failed: " << SDL_GetError() << "\n";
        return false;
    }
    window = SDL_CreateWindow("Robot Face",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        SCREEN_WIDTH, SCREEN_HEIGHT, SDL_WINDOW_BORDERLESS);
    SDL_SetWindowFullscreen(window, SDL_WINDOW_FULLSCREEN_DESKTOP);
    if (!window) return false;
    renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED);

        
    // Hide the OS cursor
    SDL_ShowCursor(SDL_DISABLE);

    return renderer != nullptr;
}

void clearBootText() {
    for (SDL_Texture* line : bootText) SDL_DestroyTexture(line);
    bootText.clear();
}

void shutdownGraphics() {
    clearBootText();
    if (renderer) SDL_DestroyRenderer(renderer);
    if (window) SDL_DestroyWindow(window);

    
    // Show the OS cursor
    SDL_ShowCursor(SDL_ENABLE);

    SDL_Quit();
}

void setEyeMode(EyeMode mode) {
    eyeMode = mode;
}

void playEmote(Emote chosen) {
    if (chosen == Emote::Joint) {
        if (!asleep && wakeFrame >= wakeFrames) jointFrame = 0;
        emoteFrame = emote.frames;
        return;
    }
    if (jointFrame < jointExhaleStart) jointFrame = jointEnd;  // another emote takes the joint away
    emote = getEmote(chosen);
    emoteFrame = 0;
}

void holdEmote(Emote chosen) {
    heldEmote = chosen;
}

bool closeEyes(const std::vector<std::string>& lines) {
    if (TTF_Init() != 0) {
        std::cerr << "TTF_Init failed: " << TTF_GetError() << "\n";
        return false;
    }
    TTF_Font* font = TTF_OpenFont("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", bootTextSize);
    if (!font) {
        std::cerr << "Failed to open font: " << TTF_GetError() << "\n";
        TTF_Quit();
        return false;
    }
    clearBootText();
    for (const std::string& line : lines) {
        SDL_Surface* surface = TTF_RenderText_Blended(font, line.c_str(), {255, 255, 255, 255});
        if (!surface) continue;
        if (SDL_Texture* texture = SDL_CreateTextureFromSurface(renderer, surface)) bootText.push_back(texture);
        SDL_FreeSurface(surface);
    }
    TTF_CloseFont(font);
    TTF_Quit();
    asleep = true;
    // The size the idle eyes have most of the time, looking straight ahead, so nothing jumps once they are open
    eyeMotion = EyeMotion{};
    eyeMotion.dilationFactor = minDilation;
    eyeMotion.gazeWaitTimer = firstLookFrames;
    eyeMotion.jitterTimer = firstLookFrames;
    return true;
}

void openEyes() {
    if (!asleep) return;
    asleep = false;
    wakeFrame = 0;
}

// Eyes closed, or still opening: no looking around and no blinking yet
bool isDozing() {
    return asleep || wakeFrame < wakeFrames;
}

// Boot screen: closed eyes hang down like those of a sleeper. They straighten to a bar first and then open
void updateWaking() {
    if (!asleep) ++wakeFrame;
    const float t = asleep ? 0.0f : (float)wakeFrame / wakeFrames;
    eyeShape.closed = (0.5f + sleepingBend / 2) * (1.0f - t * t * (3 - 2 * t));  // starts and ends gently
}

// The instructions above the closed eyes. They fade once the eyes begin to open
void drawBootText() {
    if (bootText.empty()) return;
    const float visible = asleep ? 1.0f : 1.0f - (float)wakeFrame / textFadeFrames;
    if (visible <= 0.0f) {
        clearBootText();
        return;
    }
    int y = bootTextTop;
    for (SDL_Texture* line : bootText) {
        SDL_Rect place{0, y, 0, 0};
        SDL_QueryTexture(line, nullptr, nullptr, &place.w, &place.h);
        place.x = (SCREEN_WIDTH - place.w) / 2;
        SDL_SetTextureAlphaMod(line, static_cast<Uint8>(255 * visible));
        SDL_RenderCopy(getRenderer(), line, nullptr, &place);
        y += bootLineHeight;
    }
}

// The joint is in the picture. While it breathes out the eyes are free again
bool isSmoking() {
    return jointFrame < jointExhaleStart;
}

// What the eyes do with the joint in the picture
EyeShape getJointShape() {
    if (jointFrame < jointBurnStart) return {0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, -34.0f};  // make room and look at it
    if (jointFrame < jointHoldStart) {                                                      // squeeze harder and harder
        const float t = (float)(jointFrame - jointBurnStart) / jointBurnFrames;
        return {0.12f + 0.20f * t, 0.16f + 0.26f * t, 0.10f + 0.16f * t, 1.0f + 0.08f * t, 1.0f, 0.0f, -38.0f};
    }
    return {0.0f, 0.0f, 0.0f, 1.16f, 0.2f, 0.0f, -14.0f};  // wide open, holding its breath
}

// Move the shape on screen a step towards the shape of the emote, or else of the chosen mode
void updateEyeShape() {
    if (isDozing()) {
        updateWaking();
        return;
    }
    if (emoteFrame < emote.frames) ++emoteFrame;
    if (eyeMode == EyeMode::Red && redLevel < 1.0f) return;  // keep the shape the blue eyes had
    const EyeShape target = isSmoking() ? getJointShape() : emoteFrame < emote.frames ? emote.shape
                          : heldEmote != Emote::None ? getEmote(heldEmote).shape
                          : highFrame < highFrames && eyeMode != EyeMode::Sprint ? highShape : getEyeShape(eyeMode);
    for (float EyeShape::*part : {&EyeShape::topLidOuter, &EyeShape::topLidInner, &EyeShape::bottomLid,
                                  &EyeShape::widthScale, &EyeShape::gazeScale, &EyeShape::closed,
                                  &EyeShape::lower}) {
        float& value = eyeShape.*part;
        float& speed = eyeShapeSpeed.*part;
        const float distance = target.*part - value;
        speed += distance * eyeSpringPull - speed * eyeSpringDamping;
        value += speed;
        // Close enough: stop exactly on the shape
        if (std::abs(target.*part - value) < 0.002f && std::abs(speed) < 0.002f) {
            value = target.*part;
            speed = 0;
        }
    }
}

// Pixels a happy emote lifts the eyes now
float getHop() {
    if (emoteFrame >= emote.frames) return 0;
    const float left = 1.0f - (float)emoteFrame / emote.frames;  // the hops get lower
    return emote.hop * left * std::abs(std::sin(static_cast<float>(M_PI) * emoteFrame / hopFrames));
}

struct EyePoint { float x, y; };

const int maxOutlinePoints = 72;

// Fill an outline. It covers the same pixels as filledPolygonRGBA, but that sends every row on its own, which is
// too slow for many large shapes on the Pi. Here equal rows become one box, and all boxes of a shape go together
void fillShape(const Sint16* px, const Sint16* py, int n, SDL_Color color) {
#ifdef SDL_VERSION_ATLEAST
    const int first = std::max<int>(*std::min_element(py, py + n), 0), end = *std::max_element(py, py + n);
    const int last = std::min(end, SCREEN_HEIGHT - 1);
    const int maxCrossings = 8;  // a bent bar has 4
    static int crossings[SCREEN_HEIGHT][maxCrossings];  // where the outline crosses each row, in 1/65536 pixel
    static int count[SCREEN_HEIGHT];
    for (int y = first; y <= last; ++y) count[y] = 0;
    for (int i = 0; i < n; ++i) {
        int a = (i + n - 1) % n, b = i;
        if (py[a] == py[b]) continue;
        if (py[a] > py[b]) std::swap(a, b);
        for (int y = std::max<int>(py[a], first); y <= last && (y < py[b] || (y == end && y == py[b])); ++y) {
            if (count[y] < maxCrossings) crossings[y][count[y]++] = 65536 * (y - py[a]) / (py[b] - py[a]) * (px[b] - px[a]) + 65536 * px[a];
        }
    }

    static SDL_Rect boxes[SCREEN_HEIGHT * maxCrossings / 2];
    int m = 0, before = 0;  // boxes so far, and how many of them the row above has
    for (int y = first; y <= last; ++y) {
        std::sort(crossings[y], crossings[y] + count[y]);
        const int spans = count[y] / 2;
        SDL_Rect row[maxCrossings / 2];
        bool same = spans == before;
        for (int i = 0; i < spans; ++i) {
            const int from = (crossings[y][2 * i] + 1 + 32768) >> 16, to = (crossings[y][2 * i + 1] - 1 + 32768) >> 16;
            row[i] = {std::min(from, to), y, std::abs(to - from) + 1, 1};
            same = same && boxes[m - before + i].x == row[i].x && boxes[m - before + i].w == row[i].w;
        }
        if (same) {
            for (int i = 0; i < spans; ++i) ++boxes[m - before + i].h;
        } else {
            for (int i = 0; i < spans; ++i) boxes[m++] = row[i];
            before = spans;
        }
    }
    SDL_SetRenderDrawBlendMode(getRenderer(), color.a == 255 ? SDL_BLENDMODE_NONE : SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(getRenderer(), color.r, color.g, color.b, color.a);
    if (m > 0) SDL_RenderFillRects(getRenderer(), boxes, m);
#else  // the simulator draws outlines itself
    filledPolygonRGBA(getRenderer(), px, py, n, color.r, color.g, color.b, color.a);
#endif
}

// Fill an outline. With a band only the part inside it, moved sideways
void fillOutline(const Sint16* px, const Sint16* py, int n, SDL_Color color, const GlitchBand* band) {
    if (!band) {
        fillShape(px, py, n, color);
        return;
    }

    // Cut the outline where it crosses the band's edges
    Sint16 cx[2 * maxOutlinePoints], cy[2 * maxOutlinePoints];
    int m = 0;
    for (int i = 0; i < n; ++i) {
        const int j = (i + 1) % n;
        const int from = std::clamp<int>(py[i], band->top, band->bottom), to = std::clamp<int>(py[j], band->top, band->bottom);
        auto add = [&](int y) {
            const float share = py[j] == py[i] ? 0.0f : (float)(y - py[i]) / (py[j] - py[i]);
            cx[m] = static_cast<Sint16>(px[i] + share * (px[j] - px[i]) + band->jump);
            cy[m++] = static_cast<Sint16>(y);
        };
        const bool outside = std::max(py[i], py[j]) < band->top || std::min(py[i], py[j]) > band->bottom;
        if (outside) continue;
        add(from);
        if (to != from) add(to);
    }
    if (m > 2) fillShape(cx, cy, m, color);
}

// Bar with round ends, bent up in the middle: the outline of a round pen drawn along a curve.
// halfLength is that of the pen's path, curveHalf the half width over which the curve drops by bend
void drawSmile(float x, float y, float halfLength, float curveHalf, float bend, float penRadius, SDL_Color color) {
    const int columns = maxOutlinePoints / 2 - 1, steps = 24;
    Sint16 px[maxOutlinePoints], py[maxOutlinePoints];
    for (int k = 0; k <= columns; ++k) {
        const float column = -(halfLength + penRadius) * std::cos(static_cast<float>(M_PI) * k / columns);  // closer together at the ends
        float top = 1e6f, bottom = -1e6f;
        for (int i = 0; i <= steps; ++i) {
            const float penX = halfLength * (2.0f * i / steps - 1), dx = column - penX;
            if (std::abs(dx) > penRadius + 0.01f) continue;
            float penY;
            if (bend < 0) {
                penY = bend * (penX * penX / (curveHalf * curveHalf) - 0.5f);  // sleeping: an even, shallow curve
            } else {
                const float side = 0.95f * penX / curveHalf;  // part of an ellipse: round on top, steep at the ends
                penY = bend * (0.5f - std::sqrt(1.0f - side * side)) / 0.69f;
            }
            const float reach = std::sqrt(std::max(0.0f, penRadius * penRadius - dx * dx));
            top = std::min(top, penY - reach);
            bottom = std::max(bottom, penY + reach);
        }
        px[k] = px[2 * columns + 1 - k] = static_cast<Sint16>(std::lround(x + column));
        py[k] = static_cast<Sint16>(std::lround(y + top));
        py[2 * columns + 1 - k] = static_cast<Sint16>(std::lround(y + bottom));
    }
    fillShape(px, py, 2 * columns + 2, color);
}

// A closed eye with its glow and rim. bent: 0 = straight bar, 1 = smile, -1 = hanging down, asleep. size: 1 = blue eyes, less for the red ones
void drawClosedEye(float x, float y, float halfWidth, float bent, float size, SDL_Color glow, SDL_Color fill, SDL_Color pupil) {
    const float pen = closedEyeHeight * size / 2, path = halfWidth - pen, bend = closedEyeBend * size * bent;
    for (int i = glowPadding - 1; i >= 0; --i) {
        const float brightness = std::pow(1.0f - (float)i / glowPadding, 2.2f);
        drawSmile(x, y, path, path, bend, pen + i, {static_cast<Uint8>(glow.r * brightness), static_cast<Uint8>(glow.g * brightness),
                                                    static_cast<Uint8>(glow.b * brightness), glow.a});
    }
    drawSmile(x, y, path, path, bend, pen, fill);
    // The rim begins as that of the flat box and evens out while the bar bends
    const float even = std::clamp(bent < 0 ? -bent / sleepingBend : bent, 0.0f, 1.0f), rim = closedEyeRim * size;
    const float rimX = halfWidth * (1.0f - pupilWidthRatio) * (1 - even) + rim * even;
    const float rimY = pen * (1.0f - pupilHeightRatio) * (1 - even) + rim * even;
    drawSmile(x, y, halfWidth - rimX - (pen - rimY), path, bend, pen - rimY, pupil);
}

// Shape with four rounded corners, given clockwise. A corner may not use more than maxCut of its sides
void drawRoundedShape(const EyePoint (&corners)[4], float radius, float maxCut, SDL_Color color, const GlitchBand* band = nullptr) {
    const int arcSteps = 8;  // points per rounded corner
    Sint16 px[4 * (arcSteps + 1)], py[4 * (arcSteps + 1)];
    int n = 0;

    maxCut = std::max(0.0f, maxCut);
    for (int k = 0; k < 4; ++k) {
        const EyePoint c = corners[k], before = corners[(k + 3) % 4], after = corners[(k + 1) % 4];
        const float lenIn = std::max(1.0f, std::hypot(before.x - c.x, before.y - c.y));
        const float lenOut = std::max(1.0f, std::hypot(after.x - c.x, after.y - c.y));
        const EyePoint in  = {(before.x - c.x) / lenIn, (before.y - c.y) / lenIn};
        const EyePoint out = {(after.x - c.x) / lenOut, (after.y - c.y) / lenOut};

        // Circle that touches both sides of this corner
        const float halfAngle = std::acos(std::clamp(in.x * out.x + in.y * out.y, -1.0f, 1.0f)) / 2;
        const float cut = std::min(radius / std::tan(halfAngle), maxCut);
        const float r = cut * std::tan(halfAngle);
        const float toCentre = r / std::sin(halfAngle);
        const float midLen = std::hypot(in.x + out.x, in.y + out.y);
        const EyePoint centre = {c.x + (in.x + out.x) / midLen * toCentre, c.y + (in.y + out.y) / midLen * toCentre};

        const float start = std::atan2(c.y + in.y * cut - centre.y, c.x + in.x * cut - centre.x);
        const float turn = static_cast<float>(M_PI) - 2 * halfAngle;
        for (int i = 0; i <= arcSteps; ++i) {
            const float angle = start + turn * i / arcSteps;
            px[n] = static_cast<Sint16>(std::lround(centre.x + r * std::cos(angle)));
            py[n] = static_cast<Sint16>(std::lround(centre.y + r * std::sin(angle)));
            ++n;
        }
    }
    fillOutline(px, py, n, color, band);
}

// Rounded box with a sloping top: like roundedBoxRGBA, with a top height for each side
void drawSlopedBox(float x1, float yTopLeft, float yTopRight, float x2, float yBottom, float radius, SDL_Color color,
                  const GlitchBand* band = nullptr) {
    yTopLeft  = std::min(yTopLeft, yBottom);   // stays closed in the middle of a blink
    yTopRight = std::min(yTopRight, yBottom);
    const EyePoint corners[4] = {{x1, yTopLeft}, {x2, yTopRight}, {x2, yBottom}, {x1, yBottom}};
    // The rounding may not use more than half of the shortest side
    drawRoundedShape(corners, radius, std::min({x2 - x1, yBottom - yTopLeft, yBottom - yTopRight}) / 2, color, band);
}

// Frames of 1/30 s that passed since the last picture. Slow pictures then do not slow the joint down
int getPassedFrames() {
    static Uint32 last = 0;  // ms
    static int rest = 0;     // part of a frame that is not used yet, in 1/1000
    const Uint32 now = SDL_GetTicks();
    const Uint32 passedMs = std::min<Uint32>(now - last, 150);  // after a longer break it goes on where it was
    last = now;
    rest += passedMs * 30;
    const int frames = rest / 1000;
    rest -= frames * 1000;
    return frames;
}

// While high: count down to the next glitch, and through the one now
void updateHigh(bool blinking) {
    if (highFrame < highFrames) ++highFrame;
    const bool high = highFrame < highFrames;
    highLevel = std::clamp(highLevel + (high ? 1.0f : -1.0f) / highFadeFrames, 0.0f, 1.0f);
    // Pink grows with the pull and then slowly returns to white over the whole time, in every blue expression
    const bool pulling = jointFrame > jointBurnStart && isSmoking();
    const float pink = pulling ? 1.0f : 1.0f - (float)highFrame / highFrames;
    pinkLevel += std::clamp(pink - pinkLevel, -1.0f / highFadeFrames, 1.0f / jointBurnFrames);
    if (!high || isSmoking()) highGlitchFrame = 0;
    else if (highGlitchFrame > 0) --highGlitchFrame;
    else if (--highGlitchWait <= 0 && !blinking && eyeShape.closed == 0) {
        highGlitchFrame = randRange(highGlitchMinFrames, highGlitchMaxFrames);
        highGlitchWait = randRange(highGlitchMinWait, highGlitchMaxWait);
    }
}

// Bands for a glitch while high: the eyes keep their shape, some bands jump and a few have the other eyes' colour
void cutHighGlitch(std::vector<GlitchBand>& bands, float eyes) {
    bands.clear();
    for (int top = 0; top < SCREEN_HEIGHT; top = bands.back().bottom + 1) {
        GlitchBand band{top, std::min(top + randRange(12, 54), SCREEN_HEIGHT - 1), 0, eyes, eyes, 1};
        if (randRange(0, 99) < 60) band.jump = randRange(-glitchMaxJump, glitchMaxJump) * 2 / 3;
        if (randRange(0, 99) < 22) band.color = 1.0f - eyes;
        bands.push_back(band);
    }
}

// Move towards the chosen eyes and cut the screen into new bands. Empty while the blue eyes are on
const std::vector<GlitchBand>& updateGlitch() {
    static std::vector<GlitchBand> bands;
    static int holdFrames = 0;
    const float before = redLevel;
    redLevel = std::clamp(redLevel + (eyeMode == EyeMode::Red ? glitchPerFrame : -glitchPerFrame), 0.0f, 1.0f);

    // The red eyes start without lids, and an emote does not go on in the other eyes
    if (before < 1.0f && redLevel >= 1.0f) {
        eyeShape = getEyeShape(EyeMode::Normal);
        eyeShapeSpeed = EyeShape{0, 0, 0, 0, 0};
    }
    if (redLevel > 0.0f && redLevel < 1.0f) emoteFrame = emote.frames;

    if ((redLevel <= 0.0f || redLevel >= 1.0f) && highGlitchFrame > 0) {
        if (--holdFrames <= 0 || bands.size() < 2) {
            holdFrames = glitchHoldFrames;
            cutHighGlitch(bands, redLevel);
        }
    }
    else if (redLevel <= 0.0f) bands.clear();
    else if (redLevel >= 1.0f) bands = {{0, SCREEN_HEIGHT - 1, 0, 1.0f, 1.0f, 1.0f}};  // steady red eyes
    else {
        if (before <= 0.0f || before >= 1.0f || --holdFrames <= 0) {
            holdFrames = glitchHoldFrames;
            bands.clear();
            const float strength = std::sin(redLevel * static_cast<float>(M_PI));  // strongest halfway
            for (int top = 0; top < SCREEN_HEIGHT; top = bands.back().bottom + 1) {
                GlitchBand band{top, std::min(top + randRange(14, 60), SCREEN_HEIGHT - 1), 0, 0, 0, 1};
                band.jump = static_cast<int>(randRange(-glitchMaxJump, glitchMaxJump) * strength * 0.6f);
                band.color = bands.empty() ? (randRange(0, 99) < redLevel * 100 ? 1.0f : 0.0f) : bands[0].color;
                bands.push_back(band);
            }
        }
        // The old eyes collapse to a line and the new ones open from it
        for (GlitchBand& band : bands) {
            band.shape = redLevel < 0.5f ? 0.0f : 1.0f;
            band.height = std::max(0.06f, std::pow(std::abs(1.0f - 2 * redLevel), 1.5f));
        }
    }
    return bands;
}

SDL_Color mixColor(SDL_Color a, SDL_Color b, float t) {
    auto mix = [t](Uint8 from, Uint8 to) { return static_cast<Uint8>(std::lround(from + (to - from) * t)); };
    return {mix(a.r, b.r), mix(a.g, b.g), mix(a.b, b.b), mix(a.a, b.a)};
}

float randFloat(float minVal, float maxVal) {
    return minVal + (maxVal - minVal) * (rng() % 1001) / 1000.0f;
}

// === Joint: smoke, ash and sparks ===
enum class BitKind { Smoke, Ash, Spark };

// A loose rounded square that drifts, turns and fades
struct Bit {
    BitKind kind;
    float x, y, speedX, speedY;
    float size, growth;    // pixels, and pixels per frame
    float angle, spin;     // radians, and radians per frame
    int age, life;         // frames
    float strength;        // 1 = solid when it is most visible
    float tone = 0;        // smoke: 0 = light, 1 = dark
};
static std::vector<Bit> bits;
const size_t maxBits = 90;  // keeps the drawing time in check

void addBit(const Bit& bit) {
    if (bits.size() < maxBits) bits.push_back(bit);
}

// Smoke that rises from a point
void addSmoke(float x, float y, float size, float strength) {
    addBit({BitKind::Smoke, x + randFloat(-8, 8), y, randFloat(-0.9f, 0.9f), randFloat(-4.6f, -2.8f), size, size * 0.045f,
            randFloat(0, 1.5f), randFloat(-0.04f, 0.04f), 0, randRange(26, 42), strength, randFloat(0, 0.7f)});
}

void drawTurnedBox(float x, float y, float halfW, float halfH, float angle, float radius, SDL_Color color) {
    const float c = std::cos(angle), s = std::sin(angle);
    auto corner = [&](float u, float v) { return EyePoint{x + u * c - v * s, y + u * s + v * c}; };
    const EyePoint corners[4] = {corner(-halfW, -halfH), corner(halfW, -halfH), corner(halfW, halfH), corner(-halfW, halfH)};
    drawRoundedShape(corners, radius, std::min(halfW, halfH), color);
}

void updateBits() {
    for (Bit& bit : bits) {
        ++bit.age;
        bit.x += bit.speedX;
        bit.y += bit.speedY;
        bit.size += bit.growth;
        bit.angle += bit.spin;
        if (bit.kind == BitKind::Smoke) {  // slows down in the air
            bit.speedX *= 0.965f;
            bit.speedY = bit.speedY * 0.965f - 0.06f;
            bit.growth *= 0.97f;
        }
        else bit.speedY += bit.kind == BitKind::Ash ? 0.75f : 0.35f;  // falls
    }
    bits.erase(std::remove_if(bits.begin(), bits.end(), [](const Bit& bit) {
        return bit.age >= bit.life || bit.y > SCREEN_HEIGHT + 60;
    }), bits.end());
}

void drawBits() {
    for (const Bit& bit : bits) {
        const float t = std::min(1.0f, (float)bit.age / bit.life);
        if (bit.kind == BitKind::Smoke) {
            const float visible = bit.strength * std::min(1.0f, bit.age / 4.0f) * (1 - t) * (1 + t);
            SDL_Color color = mixColor(smokeColor, smokeDarkColor, bit.tone);
            color.a = static_cast<Uint8>(80 * visible);
            drawTurnedBox(bit.x, bit.y, bit.size * 1.18f, bit.size * 1.18f, bit.angle, bit.size * 0.62f, color);
            color.a = static_cast<Uint8>(120 * visible);
            drawTurnedBox(bit.x, bit.y, bit.size, bit.size, bit.angle, bit.size * 0.5f, color);
        } else {
            SDL_Color color = bit.kind == BitKind::Ash ? jointAshColor : mixColor(jointHotColor, jointEmberColor, t);
            color.a = static_cast<Uint8>(255 * (1 - t * t));
            drawTurnedBox(bit.x, bit.y, bit.size, bit.size, bit.angle, bit.size * 0.5f, color);
        }
    }
}

// === Joint: the thing itself ===
// Where the joint is now. Points on it are given by the distance from the mouth end and from its middle line
struct JointPlace {
    float x, y, angle;
    EyePoint at(float along, float across) const {
        const float c = std::cos(angle), s = std::sin(angle);
        return {x + along * c - across * s, y + along * s + across * c};
    }
};

float getJointHalfWidth(float along) {
    return jointHalfThin + (jointHalfThick - jointHalfThin) * along / jointLength;
}

// Length that is left. The pull starts gently and gets greedy
float getJointLeft() {
    const float t = std::clamp((float)(jointFrame - jointBurnStart) / jointBurnFrames, 0.0f, 1.0f);
    return jointLength - (jointLength - jointStubLength) * std::pow(t, 1.35f);
}

JointPlace getJointPlace() {
    JointPlace place{jointMouthX, jointMouthY, jointAngle};
    if (jointFrame < jointRaiseFrames) {  // swings up from below, a little too far, and settles
        const float t = (float)jointFrame / jointRaiseFrames - 1;
        const float away = -(2.4f * t * t * t + 1.4f * t * t);
        place.y += 330 * away;
        place.angle += 0.95f * away;
    }
    else if (jointFrame >= jointHoldStart) {  // the stub is spat out
        const float t = jointFrame - jointHoldStart;
        place.x -= 15 * t;
        place.y += -13 * t + 1.1f * t * t;
        place.angle -= 0.42f * t;
    }
    else if (jointFrame >= jointBurnStart) {  // trembles with the pull
        const float pull = (float)(jointFrame - jointBurnStart) / jointBurnFrames;
        place.y += 3.5f * pull * std::sin(jointFrame * 2.4f);
        place.angle += 0.008f * pull * std::sin(jointFrame * 1.9f);
    }
    return place;
}

// Piece of the joint between two distances from the mouth end. grow makes it thicker
void drawJointPart(const JointPlace& place, float from, float to, float grow, float radius, SDL_Color color) {
    const float h1 = getJointHalfWidth(from) + grow, h2 = getJointHalfWidth(to) + grow;
    const EyePoint corners[4] = {place.at(from, -h1), place.at(to, -h2), place.at(to, h2), place.at(from, h1)};
    drawRoundedShape(corners, radius, std::min({(to - from) / 2, h1, h2}), color);
}

// Soft light around a point
void drawJointGlow(EyePoint centre, float size, SDL_Color color) {
    const int layers = 14;
    for (int i = layers; i > 0; --i) {
        const float half = size * i / layers;
        drawTurnedBox(centre.x, centre.y, half, half, jointAngle, half * 0.7f, {color.r, color.g, color.b, 11});
    }
}

// Lighter that comes up under the tip
void drawLighter(EyePoint tip) {
    const float t = (float)(jointFrame - jointRaiseFrames) / jointLightFrames;
    const float up = std::sin(static_cast<float>(M_PI) * std::clamp(t * 1.05f, 0.0f, 1.0f));
    const float x = tip.x - 8, top = SCREEN_HEIGHT - 62 * std::min(1.0f, up * 1.7f);
    if (t > 0.18f && t < 0.88f) {
        const float flicker = 1 + 0.12f * std::sin(jointFrame * 2.7f);
        const EyePoint flame[4] = {{x - 3, top - 74 * flicker}, {x + 5, top - 74 * flicker}, {x + 17, top - 6}, {x - 17, top - 6}};
        const EyePoint core[4]  = {{x - 2, top - 44 * flicker}, {x + 2, top - 44 * flicker}, {x + 9, top - 6}, {x - 9, top - 6}};
        drawJointGlow({x, top - 34}, 74, jointEmberColor);
        drawRoundedShape(flame, 12, 14, jointEmberColor);
        drawRoundedShape(core, 7, 8, jointHotColor);
    }
    drawTurnedBox(x, top + 2, 15, 9, 0, 4, jointAshColor);
    drawTurnedBox(x, top + 64, 25, 58, 0, 10, eyeFillColor);
    drawTurnedBox(x, top + 66, 19, 52, 0, 8, pupilColor);
}

// One frame further: the eyes follow the glow, and smoke, sparks and ash come loose
void updateJoint() {
    if (jointFrame >= jointEnd) return;
    ++jointFrame;
    if (jointFrame == jointExhaleStart) {
        highFrame = 0;
        highGlitchWait = jointExhaleFrames + randRange(0, highGlitchMinWait);  // the first glitch once the smoke is gone
    }

    const JointPlace place = getJointPlace();
    const float left = getJointLeft();
    const EyePoint tip = place.at(left, 0);

    if (isSmoking()) {
        // Look at the burning end, at the size the idle eyes have most of the time
        const EyePoint look = {(tip.x - SCREEN_WIDTH / 2) * 0.17f, 34.0f};
        eyeMotion.gazeOffset.x += static_cast<int>((look.x - eyeMotion.gazeOffset.x) * 0.3f);
        eyeMotion.gazeOffset.y += static_cast<int>((look.y - eyeMotion.gazeOffset.y) * 0.3f);
        eyeMotion.gazeTarget = eyeMotion.gazeOffset;
        eyeMotion.transitionFrame = 0;
        eyeMotion.gazeWaitTimer = jointHoldFrames;
        eyeMotion.dilationFactor += (minDilation - eyeMotion.dilationFactor) * 0.25f;
        const int shake = jointFrame > jointBurnStart && jointFrame < jointHoldStart ? 4 * (jointFrame - jointBurnStart) / jointBurnFrames : 0;
        eyeMotion.jitterOffset = {randRange(-shake, shake), randRange(-shake, shake)};
    }

    if (jointFrame > jointBurnStart && jointFrame < jointHoldStart) {
        if (jointFrame % 2 == 0) addSmoke(tip.x, tip.y - 20, randFloat(13, 22), 0.8f);
        addBit({BitKind::Spark, tip.x, tip.y + randFloat(-30, 30), randFloat(-2, 7), randFloat(-8, 1), randFloat(2.5f, 5), 0,
                randFloat(0, 1.5f), 0.2f, 0, randRange(12, 24), 1});
        if (jointFrame % 5 == 0) {  // a piece of ash breaks off
            const EyePoint end = place.at(left + 34, randFloat(-26, 26));
            addBit({BitKind::Ash, end.x, end.y, randFloat(-1, 3), randFloat(-3, 0), randFloat(8, 17), 0,
                    randFloat(0, 1.5f), randFloat(-0.2f, 0.2f), 0, 34, 1});
        }
    }
    const int out = jointFrame - jointExhaleStart;  // breathe out: a cloud that fills the picture
    if (out >= 0 && out < 26) {
        for (int i = 0; i < 2; ++i) {
            const float angle = randFloat(-2.85f, -0.3f), speed = randFloat(8, 19);
            addBit({BitKind::Smoke, SCREEN_WIDTH / 2 + randFloat(-20, 20), jointMouthY + 10, speed * std::cos(angle), speed * std::sin(angle) * 0.75f,
                    randFloat(28, 46), randFloat(2.6f, 4.2f), randFloat(0, 1.5f), randFloat(-0.04f, 0.04f), 0, randRange(34, 54), 1, randFloat(0, 1)});
        }
    }
}

void drawJoint() {
    if (jointFrame < jointExhaleStart) {
        const JointPlace place = getJointPlace();
        const float left = getJointLeft();
        const bool lit = jointFrame > jointRaiseFrames + jointLightFrames * 2 / 3;

        // Dark edge, so that it stands out from the eyes
        drawJointPart(place, -7, left + 7, 7, 14, {0, 0, 0, 255});

        // Rolled paper from end to end, with a shadow along the lower side
        drawJointPart(place, 0, left, 0, 7, jointPaperColor);
        const EyePoint shade[4] = {place.at(3, getJointHalfWidth(3) * 0.45f), place.at(left, getJointHalfWidth(left) * 0.45f),
                                   place.at(left, getJointHalfWidth(left)), place.at(3, getJointHalfWidth(3))};
        drawRoundedShape(shade, 4, 6, jointShadeColor);
        for (int i = 0; i < 26; ++i) {  // the weed shows through here and there
            const float along = 48 + i * 14.6f, across = std::sin(i * 2.4f) * 0.68f * getJointHalfWidth(along);
            if (along + 14 > left) break;
            const EyePoint fleck = place.at(along, across);
            drawTurnedBox(fleck.x, fleck.y, 5 + i % 3 * 1.5f, 3.5f + i % 2 * 1.5f, place.angle + i * 0.9f, 3, jointWeedColor);
        }
        for (float seam = 64; seam + 34 < left; seam += 88) {  // seams of the paper
            const float h1 = getJointHalfWidth(seam), h2 = getJointHalfWidth(seam + 30);
            const EyePoint line[4] = {place.at(seam + 26, -h2), place.at(seam + 31, -h2), place.at(seam + 5, h1), place.at(seam, h1)};
            drawRoundedShape(line, 1, 1, jointShadeColor);
        }
        for (int i = -1; i <= 1; ++i)  // creases where it is pinched at the mouth
            drawTurnedBox(place.at(15, i * 9.0f).x, place.at(15, i * 9.0f).y, 11, 1.5f, place.angle + i * 0.08f, 1, jointShadeColor);

        if (!lit) {  // twisted end of a fresh one
            const float h = getJointHalfWidth(jointLength);
            const EyePoint twist[4] = {place.at(left - 4, -h * 0.85f), place.at(left + 30, -9), place.at(left + 34, 7), place.at(left - 4, h * 0.85f)};
            drawRoundedShape(twist, 6, 8, jointShadeColor);
        }
        else {
            const float heat = jointFrame > jointBurnStart && jointFrame < jointHoldStart ? 1.0f : 0.5f, flicker = randFloat(0.88f, 1.0f);
            drawJointGlow(place.at(left, 0), 115 * heat * flicker, jointEmberColor);
            if (jointFrame > jointBurnStart && jointFrame < jointHoldStart) drawJointPart(place, left, left + 24 + 10 * std::sin(jointFrame * 1.26f), -5, 12, jointAshColor);
            drawJointPart(place, left - 12, left + 9, 1, 7, jointEmberColor);
            drawJointPart(place, left - 6, left + 4, -7, 5, mixColor(jointEmberColor, jointHotColor, heat * flicker));
        }
        if (jointFrame >= jointRaiseFrames && jointFrame < jointBurnStart) drawLighter(place.at(jointLength, 0));
    }
    drawBits();
}

// === Flashing words: block letters ===
// A letter is built from white parts and black cut-outs, in percent of its width and height
struct LetterPart {
    SDL_Color color;
    float radius;          // pixels
    EyePoint corners[4];   // clockwise
};
struct Letter {
    float width;           // 1 = normal letter
    std::vector<LetterPart> parts;
};

Letter getLetter(char c) {
    const SDL_Color black = {0, 0, 0, 255};
    const float stem = 36, right = 100 - stem, bar = 14, low = 100 - bar;  // thickness of the upright and the flat strokes
    const float outer = 30, inner = 10, sharp = 3;                          // corner radius
    auto box = [](SDL_Color color, float radius, float x1, float y1, float x2, float y2) {
        return LetterPart{color, radius, {{x1, y1}, {x2, y1}, {x2, y2}, {x1, y2}}};
    };
    auto ink = [&](float x1, float y1, float x2, float y2) { return box(wordColor, sharp, x1, y1, x2, y2); };
    auto round = [&](float x1, float y1, float x2, float y2) { return box(wordColor, outer, x1, y1, x2, y2); };
    auto hole = [&](float x1, float y1, float x2, float y2) { return box(black, inner, x1, y1, x2, y2); };
    auto cut = [&](float x1, float y1, float x2, float y2) { return box(black, 0, x1, y1, x2, y2); };
    // Sloping stroke from a flat top edge to a flat bottom edge
    auto slope = [&](float top1, float top2, float yTop, float bottom1, float bottom2, float yBottom) {
        return LetterPart{wordColor, sharp, {{top1, yTop}, {top2, yTop}, {bottom2, yBottom}, {bottom1, yBottom}}};
    };

    switch (c) {
        case 'A': return {1, {round(0, 0, 100, 100), ink(0, 50, 100, 100), hole(stem, bar, right, 50), cut(stem, 64, right, 101)}};
        case 'B': return {1, {round(0, 0, 100, 51), round(0, 49, 100, 100), ink(0, 0, 50, 100), hole(stem, bar, right, 43), hole(stem, 57, right, low)}};
        case 'C': return {1, {round(0, 0, 100, 100), hole(stem, bar, right, low), cut(right - 1, 37, 101, 63)}};
        case 'D': return {1, {round(0, 0, 100, 100), ink(0, 0, 50, 100), hole(stem, bar, right, low)}};
        case 'E': return {0.9f, {ink(0, 0, stem + 4, 100), ink(0, 0, 100, bar), ink(0, 43, 90, 43 + bar), ink(0, low, 100, 100)}};
        case 'F': return {0.9f, {ink(0, 0, stem + 4, 100), ink(0, 0, 100, bar), ink(0, 43, 90, 43 + bar)}};
        case 'G': return {1, {round(0, 0, 100, 100), hole(stem, bar, right, low), cut(right - 1, 32, 101, 48), ink(52, 48, 100, 48 + bar)}};
        case 'H': return {1, {ink(0, 0, stem, 100), ink(right, 0, 100, 100), ink(0, 43, 100, 43 + bar)}};
        case 'I': return {0.36f, {ink(0, 0, 100, 100)}};
        case 'J': return {1, {round(0, 0, 100, 100), ink(right, 0, 100, 50), hole(stem, bar, right, low), cut(-1, -1, right, 66)}};
        case 'K': return {1, {ink(0, 0, stem, 100), slope(63, 100, 0, 30, 69, 50), slope(30, 69, 50, 63, 100, 100)}};
        case 'L': return {0.9f, {ink(0, 0, stem + 4, 100), ink(0, low, 100, 100)}};
        case 'M': return {1.35f, {ink(0, 0, 27, 100), ink(73, 0, 100, 100), slope(0, 28, 0, 38, 62, 66), slope(72, 100, 0, 38, 62, 66)}};
        case 'N': return {1, {ink(0, 0, stem - 3, 100), ink(right + 3, 0, 100, 100), slope(0, 36, 0, 64, 100, 100)}};
        case 'O': return {1, {round(0, 0, 100, 100), hole(stem, bar, right, low)}};
        case 'P': return {1, {round(0, 0, 100, 58), ink(0, 0, 50, 58), ink(0, 0, stem, 100), hole(stem, bar, right, 44)}};
        case 'Q': return {1, {round(0, 0, 100, 100), hole(stem, bar, right, low), slope(40, 74, 76, 58, 92, 97)}};
        case 'R': return {1, {round(0, 0, 100, 58), ink(0, 0, 50, 58), ink(0, 0, stem, 100), slope(34, 72, 54, 63, 100, 100), hole(stem, bar, right, 44)}};
        case 'S': return {1, {round(0, 0, 100, 100), hole(stem, bar, right, 43), hole(stem, 57, right, low), cut(right - 14, 29, 101, 43), cut(-1, 57, stem + 14, 71)}};
        case 'T': return {1, {ink(0, 0, 100, bar), ink(32, 0, 68, 100)}};
        case 'U': return {1, {round(0, 0, 100, 100), ink(0, 0, 100, 50), hole(stem, bar, right, low), cut(stem, -1, right, 50)}};
        case 'V': return {1, {slope(0, 36, 0, 32, 68, 100), slope(64, 100, 0, 32, 68, 100)}};
        case 'W': return {1.35f, {ink(0, 0, 27, 100), ink(73, 0, 100, 100), slope(38, 62, 34, 0, 28, 100), slope(38, 62, 34, 72, 100, 100)}};
        case 'X': return {1, {slope(0, 37, 0, 63, 100, 100), slope(63, 100, 0, 0, 37, 100)}};
        case 'Y': return {1, {slope(0, 36, 0, 32, 68, 55), slope(64, 100, 0, 32, 68, 55), ink(32, 50, 68, 100)}};
        case 'Z': return {1, {ink(0, 0, 100, bar), ink(0, low, 100, 100), slope(61, 100, 5, 0, 39, 95)}};
        case '!': return {0.36f, {ink(0, 0, 100, 74), ink(0, 87, 100, 100)}};
        case '\'': return {0.3f, {ink(0, 0, 100, 22)}};
        default:  return {0.5f, {}};  // space, or a letter that is missing here
    }
}

// Width of a word in normal letters, without the gaps
float getWordWidth(const std::string& word) {
    float width = 0;
    for (char c : word) width += getLetter(c).width;
    return width;
}

// Width of a normal letter, the same for all words: the longest one just fits
float getLetterWidth() {
    float width = maxLetterWidth;
    for (const std::string& word : flashWords) {
        if (!word.empty()) width = std::min(width, (SCREEN_WIDTH - 2 * wordMargin - (word.size() - 1) * letterGap) / getWordWidth(word));
    }
    return width;
}

void drawWord(const std::string& word) {
    if (word.empty()) return;
    static const float letterWidth = getLetterWidth();
    float left = (SCREEN_WIDTH - getWordWidth(word) * letterWidth - (word.size() - 1) * letterGap) / 2;
    const float top = (SCREEN_HEIGHT - letterHeight) / 2;
    for (char c : word) {
        const Letter letter = getLetter(c);
        const float width = letter.width * letterWidth;
        for (const LetterPart& part : letter.parts) {
            EyePoint corners[4];
            for (int i = 0; i < 4; ++i) corners[i] = {left + part.corners[i].x * width / 100, top + part.corners[i].y * letterHeight / 100};
            drawRoundedShape(corners, part.radius, part.radius * 1.5f, part.color);
        }
        left += width + letterGap;
    }
}

void playFlashWords() {
    if (!isDozing()) wordFrame = 0;
}

// Draw the word of this frame. Returns false when there are none, then the face is drawn
bool drawFlashWords() {
    if (wordFrame < 0) return false;
    const size_t word = wordFrame / (wordFrames + wordGapFrames);
    if (word >= flashWords.size()) {
        wordFrame = -1;
        return false;
    }
    SDL_SetRenderDrawColor(getRenderer(), 0, 0, 0, 255);
    SDL_RenderClear(getRenderer());
    if (wordFrame % (wordFrames + wordGapFrames) < wordFrames) drawWord(flashWords[word]);
    SDL_RenderPresent(getRenderer());
    ++wordFrame;
    return true;
}

void updateAndDrawEyes() {
    if (drawFlashWords()) return;  // nothing of the face moves on until they are over
    const bool dozing = isDozing();
    jointSteps = getPassedFrames();
    for (int i = 0; i < jointSteps; ++i) {
        updateBits();
        updateJoint();
    }
    updateEyeShape();
    eyeMotion.dilationFactor = std::clamp(eyeMotion.dilationFactor, minDilation, 1.0f);
    int eyeW = static_cast<int>(eyeBaseWidth * eyeShape.widthScale * eyeMotion.dilationFactor);
    int eyeH = static_cast<int>(eyeBaseHeight * eyeMotion.dilationFactor);
    int radius = std::min(eyeW, eyeH) / 4;
    const float redSize = redEyeSize * eyeMotion.dilationFactor;

    SDL_Point maxOffset = { maxGazeOffsetX, maxGazeOffsetY };

    if (!dozing && !isSmoking() && --eyeMotion.gazeWaitTimer <= 0 && eyeMotion.transitionFrame == 0) {
        eyeMotion.gazeTarget = (centerChance(rng) == 0) ? SDL_Point{0, 0}
            : SDL_Point{ randRange(-maxOffset.x, maxOffset.x), randRange(-maxOffset.y, maxOffset.y) };
        eyeMotion.dilationFactor = getRandomDilation();
        eyeMotion.transitionFrame = eyeMotion.totalFrames;
        eyeMotion.gazeWaitTimer = gazeWaitDist(rng);
    }

    if (!dozing && !isSmoking() && --eyeMotion.jitterTimer <= 0) {
        eyeMotion.jitterOffset = {
            randRange(-jitterMaxOffset, jitterMaxOffset),
            randRange(-jitterMaxOffset, jitterMaxOffset)
        };
        eyeMotion.jitterTimer = jitterWaitDist(rng);
    }

    if (eyeMotion.transitionFrame > 0) {
        float t = 1.0f - (float)eyeMotion.transitionFrame / eyeMotion.totalFrames;
        eyeMotion.gazeOffset.x = static_cast<int>(
            eyeMotion.gazeOffset.x * (1 - t) + eyeMotion.gazeTarget.x * t);
        eyeMotion.gazeOffset.y = static_cast<int>(
            eyeMotion.gazeOffset.y * (1 - t) + eyeMotion.gazeTarget.y * t);
        eyeMotion.transitionFrame--;
    }

    // The eye mode sets how far the eyes look around
    SDL_Point gaze = {
        static_cast<int>(eyeMotion.gazeOffset.x * eyeShape.gazeScale),
        static_cast<int>(eyeMotion.gazeOffset.y * eyeShape.gazeScale)
    };
    SDL_Point totalOffset = {
        gaze.x + eyeMotion.jitterOffset.x,
        gaze.y + eyeMotion.jitterOffset.y + static_cast<int>(eyeShape.lower - getHop())
    };

    SDL_Point leftCenter  = {leftEyeBaseCenter.x + totalOffset.x, leftEyeBaseCenter.y + totalOffset.y};
    SDL_Point rightCenter = {rightEyeBaseCenter.x + totalOffset.x, rightEyeBaseCenter.y + totalOffset.y};

    static bool blinkingL = false, blinkingR = false;
    static int blinkFrame = 0;
    static std::uniform_int_distribution<int> blinkTimerDist(1, 15);
    static std::uniform_real_distribution<float> doubleBlinkChance(0.0f, 1.0f);
    static int blinkTimer = blinkTimerDist(rng) * 60;

    if (blinkingL || blinkingR) {
        blinkFrame++;
        if (blinkFrame > totalBlinkFrames) {
            blinkingL = blinkingR = false;
            blinkFrame = 0;
        }
    }

    for (int i = 0; i < jointSteps; ++i) updateHigh(blinkingL || blinkingR);
    const std::vector<GlitchBand>& glitchBands = updateGlitch();
    const SDL_Color outline = mixColor(glowColor, highGlowColor, highLevel);
    const SDL_Color pupil = mixColor(pupilColor, highPupilColor, pinkLevel);

    // The red eyes never blink, and no eyes blink in the middle of an emote, with the joint or in a glitch
    if (!dozing && !isSmoking() && highGlitchFrame <= 0 && redLevel <= 0.0f && emoteFrame >= emote.frames && heldEmote == Emote::None && --blinkTimer <= 0 && !blinkingL && !blinkingR) {
        blinkingL = blinkingR = true;
        blinkFrame = 0;
        blinkTimer = blinkTimerDist(rng) * 60;
        if (doubleBlinkChance(rng) < 0.1f) blinkTimer /= 2;
    }

    SDL_SetRenderDrawColor(getRenderer(), 0, 0, 0, 255);
    SDL_RenderClear(getRenderer());

    auto drawEye = [&](SDL_Point center, bool isBlinking, bool noseOnRight) {
        int w = eyeW;
        int h = eyeH;
        int r = radius;

        if (isBlinking) {
            float t = static_cast<float>(blinkFrame) / totalBlinkFrames;
            float squish = (t < 0.5f) ? (1.0f - 2 * t) : ((t - 0.5f) * 2);
            h = static_cast<int>(h * squish);
        }

        // Closing for an emote: down to a bar first, then the bar bends
        const float closed = eyeShape.closed;
        const bool isBar = closed >= 0.5f, isRed = redLevel >= 1.0f;
        if (isBar && glitchBands.empty()) {
            const float bent = dozing ? 1 - closed * 2 : closed * 2 - 1;
            drawClosedEye(center.x, center.y, w / 2.0f, bent, 1.0f, outline, eyeFillColor, pupil);
            return;
        }
        auto closeTo = [&](float height, float bar) { return height + (bar - height) * std::min(closed * 2, 1.0f); };
        if (closed != 0) h = static_cast<int>(closeTo(h, closedEyeHeight));

        int x1 = center.x - w / 2;
        int y1 = center.y - h / 2;
        int x2 = center.x + w / 2;
        int y2 = center.y + h / 2;

        // Lids of the eye mode: the normal eye has none and is drawn as before
        const bool hasLids = eyeShape.topLidOuter != 0 || eyeShape.topLidInner != 0 || eyeShape.bottomLid != 0 || closed != 0;
        const float lidLeft  = h * (noseOnRight ? eyeShape.topLidOuter : eyeShape.topLidInner);
        const float lidRight = h * (noseOnRight ? eyeShape.topLidInner : eyeShape.topLidOuter);
        const float lidBottom = h * eyeShape.bottomLid;

        // On the way to the red eyes, or there: every band has its own mix of both
        if (!glitchBands.empty()) {
            const SDL_Point base = noseOnRight ? leftEyeBaseCenter : rightEyeBaseCenter;
            // Once they are there, the red eyes play emotes too
            const float redGaze = isRed ? eyeShape.gazeScale : 1.0f, redLower = isRed ? eyeShape.lower - getHop() : 0.0f;
            const EyePoint look = {eyeMotion.gazeOffset.x * redGaze + eyeMotion.jitterOffset.x,
                                   eyeMotion.gazeOffset.y * redGaze + eyeMotion.jitterOffset.y + redLower};
            const float redHeight = isRed ? closeTo(redSize, closedEyeHeight * redSize / eyeBaseWidth) : redSize;
            if (isRed && isBar) {
                drawClosedEye(base.x + look.x * redEyeMovement, base.y + look.y * redEyeMovement, redSize / 2, closed * 2 - 1,
                              redSize / eyeBaseWidth, redGlowColor, redFillColor, redPupilColor);
                return;
            }
            for (const GlitchBand& band : glitchBands) {
                auto mix = [&](float blue, float red) { return blue + (red - blue) * band.shape; };
                // Whole pixels, so that the red eyes are exactly square
                const float x = std::round(mix(center.x, base.x + look.x * redEyeMovement));
                const float y = std::round(mix(center.y, base.y + look.y * redEyeMovement));
                const float halfW = std::round(mix(w, redSize) / 2), halfH = std::round(mix(h, redHeight) / 2 * band.height);
                const float rounding = mix(r, redSize * redEyeRounding);
                const float lids = isRed ? redHeight / std::max(h, 1) : band.height * (1.0f - band.shape);  // only an emote gives red eyes lids

                // One rounded box, larger than the eye by growX and growY and moved by moveX and moveY
                auto box = [&](float moveX, float moveY, float growX, float growY, float round, SDL_Color blue, SDL_Color red, float brightness) {
                    const float top = y + moveY - halfH - growY, bottom = y + moveY + halfH + growY - lidBottom * lids;
                    if (top > band.bottom || bottom < band.top) return;  // not in this band
                    auto part = [&](Uint8 b, Uint8 r) { return static_cast<Uint8>((b + (r - b) * band.color) * brightness); };
                    drawSlopedBox(x + moveX - halfW - growX, top + lidLeft * lids, top + lidRight * lids, x + moveX + halfW + growX, bottom,
                                  round, {part(blue.r, red.r), part(blue.g, red.g), part(blue.b, red.b), static_cast<Uint8>(mix(blue.a, red.a))},
                                  &band);
                };

                const int step = redLevel < 1.0f ? glitchGlowStep : 1;
                SDL_Color blueGlow = outline, redGlow = redGlowColor;
                blueGlow.a *= step;  // fewer layers, each stronger
                redGlow.a *= step;
                for (int i = glowPadding - step; i >= 0; i -= step)
                    box(0, 0, i, i, rounding + i * 2, blueGlow, redGlow, std::pow(1.0f - (float)i / glowPadding, 2.2f));
                box(0, 0, 0, 0, rounding, eyeFillColor, redFillColor, 1.0f);

                const float open = 1.0f - ((eyeShape.topLidOuter + eyeShape.topLidInner) / 2 + eyeShape.bottomLid) * (isRed ? 1.0f : lids);
                const float rimX = std::round(halfW * (1.0f - pupilWidthRatio));
                const float rimY = std::round(std::max(halfH * (1.0f - pupilHeightRatio) * open, rimX * band.height * (isRed ? redHeight / redSize : 1.0f)));
                box(std::round(mix(gaze.x, eyeMotion.gazeOffset.x * redGaze * redEyeMovement) * pupilGazeFollowRatio),
                    std::round(mix(gaze.y, eyeMotion.gazeOffset.y * redGaze * redEyeMovement) * pupilGazeFollowRatio),
                    -rimX, -rimY, rounding * pupilWidthRatio, pupil, redPupilColor, 1.0f);
            }
            return;
        }

        auto drawBox = [&](int bx1, int by1, int bx2, int by2, int rounding, SDL_Color c) {
            if (hasLids) drawSlopedBox(bx1, by1 + lidLeft, by1 + lidRight, bx2, by2 - lidBottom, rounding, c);
            else roundedBoxRGBA(getRenderer(), bx1, by1, bx2, by2, rounding, c.r, c.g, c.b, c.a);
        };

        // Simulated glow without blend mode: outer layers first, dimmer as they get closer
        for (int i = glowPadding - 1; i >= 0; --i) {
            float normalized = (float)i / glowPadding;

            // Simulated exponential decay in brightness (not alpha)
            float brightness = std::pow(1.0f - normalized, 2.2f);

            Uint8 r = static_cast<Uint8>(outline.r * brightness);
            Uint8 g = static_cast<Uint8>(outline.g * brightness);
            Uint8 b = static_cast<Uint8>(outline.b * brightness);
            Uint8 a = static_cast<Uint8>(outline.a);  // Always max (opaque), since we're not blending

            drawBox(x1 - i, y1 - i, x2 + i, y2 + i, r + i * 2, SDL_Color{r, g, b, a});
        }

        drawBox(x1, y1, x2, y2, r, eyeFillColor);

        int pupilW = static_cast<int>(w * pupilWidthRatio);
        int pupilH = static_cast<int>(h * pupilHeightRatio);
        int pupilX = center.x + static_cast<int>(gaze.x * pupilGazeFollowRatio);
        int pupilY = center.y + static_cast<int>(gaze.y * pupilGazeFollowRatio);
        int px1 = pupilX - pupilW / 2;
        int py1 = pupilY - pupilH / 2;
        int px2 = pupilX + pupilW / 2;
        int py2 = pupilY + pupilH / 2;

        // Under lids the rim gets thinner with the eye, down to the width it has at the sides
        if (hasLids) {
            const float open = 1.0f - (eyeShape.topLidOuter + eyeShape.topLidInner) / 2 - eyeShape.bottomLid;
            const float rim = std::max((h - pupilH) / 2 * open, (w - pupilW) / 2.0f * h / eyeH);
            py1 = pupilY - h / 2 + static_cast<int>(rim);
            py2 = pupilY + h / 2 - static_cast<int>(rim);
        }

        drawBox(px1, py1, px2, py2, std::min(pupilW, pupilH) / 4, pupil);
    };

    drawEye(leftCenter, blinkingL, true);
    drawEye(rightCenter, blinkingR, false);
    drawJoint();
    drawBootText();
    SDL_RenderPresent(getRenderer());
}
