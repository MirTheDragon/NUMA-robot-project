# Flashing words on X + double tap Down

**Code:** 177539d, against 22d3c71

**Question:** Mir wants six words to flash over the screen on a double tap of Down, after which the face goes on where it was. Does one tap still play sad, and does the face really continue?

**Setup:** Real program in the simulator, standing, buttons sent as gamepad events: X held with Down once, Down twice, Up once, Up once again, Up twice. The face was also drawn off screen with the real SDL, with the words started in the idle eyes and halfway through the happy emote.

## Result

- One tap plays sad, 0.45 s later than before, because it waits for a second tap.
- A double tap shows the six words in 2.0 s and never starts sad.
- The face stands still under the words. The idle eyes and the happy emote go on with the very next frame.
- X + Up changes the face and a double tap of it plays the joint, as before.
- A frame with a word takes 1.3 ms on a PC, against 64 ms for the eyes with the same slow drawing in software.

## Decision

First version was 440 pixels high and 0.53 s per word. Mir: "make the words less stretched and flash quicker". Now 280 pixels high and 0.33 s per word, pushed as 177539d.

## Missing

Not tried on the real pad and robot, and not while walking.
