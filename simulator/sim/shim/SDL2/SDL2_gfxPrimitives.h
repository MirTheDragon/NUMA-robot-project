#pragma once
#include "SDL.h"
#define SIM_RGBA Uint8 r, Uint8 g, Uint8 b, Uint8 a
int boxRGBA(SDL_Renderer*, Sint16 x1, Sint16 y1, Sint16 x2, Sint16 y2, SIM_RGBA);
int roundedBoxRGBA(SDL_Renderer*, Sint16 x1, Sint16 y1, Sint16 x2, Sint16 y2, Sint16 rad, SIM_RGBA);
int filledEllipseRGBA(SDL_Renderer*, Sint16 x, Sint16 y, Sint16 rx, Sint16 ry, SIM_RGBA);
int filledCircleRGBA(SDL_Renderer*, Sint16 x, Sint16 y, Sint16 rad, SIM_RGBA);
int lineRGBA(SDL_Renderer*, Sint16 x1, Sint16 y1, Sint16 x2, Sint16 y2, SIM_RGBA);
int thickLineRGBA(SDL_Renderer*, Sint16 x1, Sint16 y1, Sint16 x2, Sint16 y2, Uint8 width, SIM_RGBA);
int filledPolygonRGBA(SDL_Renderer*, const Sint16* vx, const Sint16* vy, int n, SIM_RGBA);
