#include "face_renderer.hpp"
#include <SDL2/SDL.h>
#include <SDL2/SDL2_gfxPrimitives.h>
#include <iostream>
#include <random>
#include <algorithm>
#include <atomic>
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
};

// The change to another shape moves like a soft spring: it speeds up, goes a little too far and settles.
// A change of mode halfway simply turns the movement around.
const float eyeSpringPull    = 0.13f;  // higher = faster
const float eyeSpringDamping = 0.42f;  // higher = less bounce

EyeShape getEyeShape(EyeMode mode) {
    switch (mode) {
        case EyeMode::Sprint: return {0.27f, 0.42f, 0.20f, 1.08f, 0.35f};  // squint at high speed, focused ahead
        default:              return {0.0f, 0.0f, 0.0f, 1.0f, 1.0f};
    }
}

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

void shutdownGraphics() {
    if (renderer) SDL_DestroyRenderer(renderer);
    if (window) SDL_DestroyWindow(window);

    
    // Show the OS cursor
    SDL_ShowCursor(SDL_ENABLE);

    SDL_Quit();
}

void setEyeMode(EyeMode mode) {
    eyeMode = mode;
}

// Move the shape on screen a step towards the shape of the chosen mode
void updateEyeShape() {
    const EyeShape target = getEyeShape(eyeMode);
    for (float EyeShape::*part : {&EyeShape::topLidOuter, &EyeShape::topLidInner, &EyeShape::bottomLid,
                                  &EyeShape::widthScale, &EyeShape::gazeScale}) {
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

struct EyePoint { float x, y; };

// Rounded box with a sloping top: like roundedBoxRGBA, with a top height for each side
void drawSlopedBox(float x1, float yTopLeft, float yTopRight, float x2, float yBottom, float radius, SDL_Color color) {
    yTopLeft  = std::min(yTopLeft, yBottom);   // stays closed in the middle of a blink
    yTopRight = std::min(yTopRight, yBottom);
    const EyePoint corners[4] = {{x1, yTopLeft}, {x2, yTopRight}, {x2, yBottom}, {x1, yBottom}};
    const int arcSteps = 8;  // points per rounded corner
    Sint16 px[4 * (arcSteps + 1)], py[4 * (arcSteps + 1)];
    int n = 0;

    // The rounding may not use more than half of the shortest side
    const float shortest = std::min({x2 - x1, yBottom - yTopLeft, yBottom - yTopRight});
    const float maxCut = std::max(0.0f, shortest / 2);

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
    filledPolygonRGBA(getRenderer(), px, py, n, color.r, color.g, color.b, color.a);
}

void updateAndDrawEyes() {
    updateEyeShape();
    eyeMotion.dilationFactor = std::clamp(eyeMotion.dilationFactor, minDilation, 1.0f);
    int eyeW = static_cast<int>(eyeBaseWidth * eyeShape.widthScale * eyeMotion.dilationFactor);
    int eyeH = static_cast<int>(eyeBaseHeight * eyeMotion.dilationFactor);
    int radius = std::min(eyeW, eyeH) / 4;

    SDL_Point maxOffset = { maxGazeOffsetX, maxGazeOffsetY };

    if (--eyeMotion.gazeWaitTimer <= 0 && eyeMotion.transitionFrame == 0) {
        eyeMotion.gazeTarget = (centerChance(rng) == 0) ? SDL_Point{0, 0}
            : SDL_Point{ randRange(-maxOffset.x, maxOffset.x), randRange(-maxOffset.y, maxOffset.y) };
        eyeMotion.dilationFactor = getRandomDilation();
        eyeMotion.transitionFrame = eyeMotion.totalFrames;
        eyeMotion.gazeWaitTimer = gazeWaitDist(rng);
    }

    if (--eyeMotion.jitterTimer <= 0) {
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
        gaze.y + eyeMotion.jitterOffset.y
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

    if (--blinkTimer <= 0 && !blinkingL && !blinkingR) {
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

        int x1 = center.x - w / 2;
        int y1 = center.y - h / 2;
        int x2 = center.x + w / 2;
        int y2 = center.y + h / 2;

        // Lids of the eye mode: the normal eye has none and is drawn as before
        const bool hasLids = eyeShape.topLidOuter != 0 || eyeShape.topLidInner != 0 || eyeShape.bottomLid != 0;
        const float lidLeft  = h * (noseOnRight ? eyeShape.topLidOuter : eyeShape.topLidInner);
        const float lidRight = h * (noseOnRight ? eyeShape.topLidInner : eyeShape.topLidOuter);
        const float lidBottom = h * eyeShape.bottomLid;
        auto drawBox = [&](int bx1, int by1, int bx2, int by2, int rounding, SDL_Color c) {
            if (hasLids) drawSlopedBox(bx1, by1 + lidLeft, by1 + lidRight, bx2, by2 - lidBottom, rounding, c);
            else roundedBoxRGBA(getRenderer(), bx1, by1, bx2, by2, rounding, c.r, c.g, c.b, c.a);
        };

        // Simulated glow without blend mode: outer layers first, dimmer as they get closer
        for (int i = glowPadding - 1; i >= 0; --i) {
            float normalized = (float)i / glowPadding;

            // Simulated exponential decay in brightness (not alpha)
            float brightness = std::pow(1.0f - normalized, 2.2f);

            Uint8 r = static_cast<Uint8>(glowColor.r * brightness);
            Uint8 g = static_cast<Uint8>(glowColor.g * brightness);
            Uint8 b = static_cast<Uint8>(glowColor.b * brightness);
            Uint8 a = static_cast<Uint8>(glowColor.a);  // Always max (opaque), since we're not blending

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

        drawBox(px1, py1, px2, py2, std::min(pupilW, pupilH) / 4, pupilColor);
    };

    drawEye(leftCenter, blinkingL, true);
    drawEye(rightCenter, blinkingR, false);
    SDL_RenderPresent(getRenderer());
}
