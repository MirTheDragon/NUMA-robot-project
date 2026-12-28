#pragma once
#include <SDL2/SDL.h>
#include <SDL2/SDL_ttf.h>

// Initializes SDL window and renderer
bool initGraphics();
void shutdownGraphics();

// Eye expressions. A new one needs a name here and a line in getEyeShape().
enum class EyeMode { Normal, Sprint, Red };  // Sprint: squint at high speed. Red: small red squares, no squint or blink

// Choose the expression. The eyes glide to it over the next frames.
void setEyeMode(EyeMode mode);

// Short emotes in the blue or the red eyes. A new one needs a name here and a line in getEmote().
enum class Emote { None, Happy, Sad, Cool };  // Cool: relaxed squint

// Play an emote once. The eyes go back to their mode by themselves.
void playEmote(Emote emote);

// Keep an emote on until it is changed to None. playEmote goes before it.
void holdEmote(Emote emote);

// Call this every frame to update and render the robot face (eyes)
void updateAndDrawEyes();
bool showBootPrompt(SDL_Joystick*& joystick);

// Gives access to the SDL renderer if needed
SDL_Renderer* getRenderer();
