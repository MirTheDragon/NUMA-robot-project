#pragma once
#include "SDL.h"
struct TTF_Font { int size; };
int TTF_Init(); void TTF_Quit(); const char* TTF_GetError();
TTF_Font* TTF_OpenFont(const char*, int); void TTF_CloseFont(TTF_Font*);
SDL_Surface* TTF_RenderText_Blended_Wrapped(TTF_Font*, const char*, SDL_Color, Uint32);
SDL_Surface* TTF_RenderText_Blended(TTF_Font*, const char*, SDL_Color);
