// The part of SDL2 the robot uses. Draw calls are recorded and sent to the web page.
#pragma once
#include <cstdint>
#include <string>
typedef uint8_t Uint8; typedef uint16_t Uint16; typedef int16_t Sint16; typedef uint32_t Uint32; typedef int32_t Sint32;
struct SDL_Point { int x, y; };
struct SDL_Rect { int x, y, w, h; };
struct SDL_Color { Uint8 r, g, b, a; };
struct SDL_DisplayMode { int w, h; };
struct SDL_Window; struct SDL_Renderer; struct SDL_Joystick;
struct SDL_Surface { int w, h; std::string text; int size; SDL_Color color; };
struct SDL_Texture { int w, h; std::string text; int size; SDL_Color color; Uint8 alpha = 255; };
struct SDL_Event {
    Uint32 type;
    struct { struct { int sym; } keysym; } key;
    struct { Uint8 button; } jbutton;
};
enum { SDL_INIT_TIMER = 1, SDL_INIT_VIDEO = 0x20, SDL_INIT_JOYSTICK = 0x200 };
enum { SDL_WINDOW_BORDERLESS = 0x10, SDL_WINDOW_FULLSCREEN_DESKTOP = 0x1001 };
enum { SDL_WINDOWPOS_UNDEFINED = 0, SDL_WINDOWPOS_CENTERED = 0 };
enum { SDL_RENDERER_ACCELERATED = 2, SDL_RENDERER_PRESENTVSYNC = 4 };
enum { SDL_DISABLE = 0, SDL_ENABLE = 1 };
enum { SDL_QUIT = 0x100, SDL_KEYDOWN = 0x300, SDL_KEYUP = 0x301, SDL_JOYBUTTONDOWN = 0x603 };
enum { SDLK_ESCAPE = 27, SDLK_a = 'a', SDLK_b = 'b', SDLK_x = 'x', SDLK_y = 'y' };
enum SDL_BlendMode { SDL_BLENDMODE_NONE = 0, SDL_BLENDMODE_BLEND = 1 };

int SDL_Init(Uint32); int SDL_InitSubSystem(Uint32); void SDL_QuitSubSystem(Uint32); void SDL_Quit(); const char* SDL_GetError();
int SDL_GetCurrentDisplayMode(int, SDL_DisplayMode*);
SDL_Window* SDL_CreateWindow(const char*, int, int, int, int, Uint32);
int SDL_SetWindowFullscreen(SDL_Window*, Uint32);
SDL_Renderer* SDL_CreateRenderer(SDL_Window*, int, Uint32);
void SDL_DestroyRenderer(SDL_Renderer*); void SDL_DestroyWindow(SDL_Window*);
int SDL_ShowCursor(int); int SDL_PollEvent(SDL_Event*); void SDL_Delay(Uint32); Uint32 SDL_GetTicks();
int SDL_NumJoysticks(); SDL_Joystick* SDL_JoystickOpen(int);
SDL_Texture* SDL_CreateTextureFromSurface(SDL_Renderer*, SDL_Surface*);
void SDL_FreeSurface(SDL_Surface*); void SDL_DestroyTexture(SDL_Texture*);
int SDL_QueryTexture(SDL_Texture*, Uint32* format, int* access, int* w, int* h); int SDL_SetTextureAlphaMod(SDL_Texture*, Uint8);
int SDL_SetRenderDrawColor(SDL_Renderer*, Uint8, Uint8, Uint8, Uint8);
int SDL_SetRenderDrawBlendMode(SDL_Renderer*, SDL_BlendMode);
int SDL_RenderClear(SDL_Renderer*); void SDL_RenderPresent(SDL_Renderer*);
int SDL_RenderCopy(SDL_Renderer*, SDL_Texture*, const SDL_Rect*, const SDL_Rect*);
int SDL_RenderFillRect(SDL_Renderer*, const SDL_Rect*);
int SDL_RenderDrawLine(SDL_Renderer*, int, int, int, int);
