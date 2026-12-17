#pragma once
#include <Arduino.h>

namespace render {
void rebuild();                  // (re)create LED drivers from cfg layout
void startBoot(uint32_t now);    // begin the power-on sequence
void playStartup();              // replay the power-on sequence (preview)
void modeChanged();              // smooth crossfade into the new effect
void setTest(bool on);           // wiring test pattern
void setOta(bool on, float progress);
void frame(uint32_t now);        // render + push one frame
void dumpCanvas();  // debug: print the effect canvas and LED sample positions
void stats(uint32_t& lastUs, uint32_t& maxUs, bool& dma);  // render cost, LED driver in use
const uint8_t* pixels();        // logical RGB: outer strip then inner strip
size_t pixelBytes();
}  // namespace render
