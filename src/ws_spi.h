#pragma once
#include <Arduino.h>

// WS2812B driver that generates the LED waveform with the SPI peripheral + DMA.
// The whole frame is encoded in RAM and streamed by hardware, so Bluetooth or
// flash interrupts can never stretch a bit and corrupt colours (unlike the
// interrupt-refilled RMT driver).
//
// Encoding: SPI at 3.2 MHz, 4 SPI bits per LED bit (312.5 ns each)
//   0 -> 1000  (T0H 312 ns, T0L 938 ns)
//   1 -> 1100  (T1H 625 ns, T1L 625 ns)
// which fits both the original and the V5 WS2812B timing specs.
class WsSpi {
 public:
  bool begin(int pin, int numLeds, uint8_t colorOrder);
  void end();
  bool ok() const { return dev_ != nullptr; }
  void set(int i, uint8_t r, uint8_t g, uint8_t b);
  void clear();
  void show();  // non-blocking: queues the DMA transfer

 private:
  void* dev_ = nullptr;
  uint8_t* px_ = nullptr;  // r,g,b per LED
  uint8_t* buf_[2] = {nullptr, nullptr};
  void* trans_ = nullptr;
  size_t bufLen_ = 0;
  int n_ = 0, pin_ = -1, cur_ = 0;
  uint8_t order_ = 0;
  bool inflight_ = false;
};
