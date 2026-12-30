#pragma once
#include <SDL2/SDL.h>
#include <string>
#include <vector>

// Initializes SDL window and renderer
bool initGraphics();
void shutdownGraphics();

// Eye expressions. A new one needs a name here and a line in getEyeShape().
enum class EyeMode { Normal, Sprint, Red };  // Sprint: squint at high speed. Red: small red squares, no squint or blink

// Choose the expression. The eyes glide to it over the next frames.
void setEyeMode(EyeMode mode);

// Short emotes in the blue or the red eyes. A new one needs a name here and a line in getEmote().
enum class Emote { None, Happy, Sad, Cool, Joint };  // Cool: relaxed squint. Joint: smokes a big one, then is high for 30 s

// Play an emote once. The eyes go back to their mode by themselves.
void playEmote(Emote emote);

// Keep an emote on until it is changed to None. playEmote goes before it.
void holdEmote(Emote emote);

// Flash the words of flashWords over the whole screen, one at a time. The face continues where it was.
void playFlashWords();

// Boot screen: close the eyes and show these lines of text above them. Returns false without a font.
bool closeEyes(const std::vector<std::string>& lines);

// The text fades and the eyes open slowly to the idle animation. Nothing happens if they are open.
void openEyes();

// Call this every frame to update and render the robot face (eyes)
void updateAndDrawEyes();

// Shows the boot screen and waits for a choice. Call initGraphics() first. Returns true to boot
bool showBootPrompt(SDL_Joystick*& joystick);

// Gives access to the SDL renderer if needed
SDL_Renderer* getRenderer();
