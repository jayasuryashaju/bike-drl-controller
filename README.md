# Bike DRL controller — ESP32-C3 Super Mini + WS2812B

Firmware for the headlight DRL: an outer strip of 35 LEDs and an inner strip of 30 LEDs, kept in sync. You control it from a web page over Bluetooth LE, and firmware updates also install over Bluetooth.

## How the two strips stay in sync
Every effect draws onto one shared "canvas" that runs along the U shape (bottom-left → top → bottom-right). Each LED looks up its own position on that canvas, so the outer 35 and the inner 30 always show the same colour at the same spot. **Mirror** (on by default) folds the U at the top centre, so the left and right sides are exact mirror images and effects run from both bottom ends up to the top.

## Glitch-free, smooth output
- **LED data goes out through SPI + DMA**, not the interrupt-driven RMT driver. The whole frame is built in RAM and streamed by hardware, so Bluetooth activity can't corrupt bits (which used to show as stray green flecks on white). The serial `?` status shows `driver=spi-dma`. A second, separate inner-strip pin, if you use one, still goes through RMT, so the single chained wire is recommended.
- **100 fps** with microsecond timing; a frame renders in under 2 ms.
- **Anti-aliasing:** each LED averages the part of the effect it covers, so stripes, comets and sparks glide instead of shimmering.
- **Gamma colour correction** with 16-bit maths and temporal dithering, for smooth fades even when dim. Switch it off under *Effect → Colour correction* for the older, brighter mid-tones.
- Brightness changes ease in over about 70 ms, and effect changes crossfade.
- If a phone or PC connects but doesn't enter the PIN within 45 s, it's disconnected, so a stray connection can't lock you out.

## Wiring (default)
| What | Where |
|---|---|
| LED data (both strips chained: outer first, then inner) | GPIO 4 (through a 330 Ω resistor if you have one) |
| LED 5 V / GND | A 5 V buck converter off the bike's 12 V, rated 3 A or more |
| ESP32-C3 | 5 V pin from the same buck; common GND with the LEDs |

At full white, 65 LEDs can draw about 3.9 A. The firmware caps them at 2.5 A by default; change that under **Setup → Current limit**. A 470–1000 µF capacitor across the LED 5 V/GND helps on a bike's noisy power.

The standard wiring is one continuous strip: seen from the front, the outer LEDs run from bottom-right to bottom-left, then the inner LEDs continue from bottom-left back to bottom-right (**Outer strip reversed** on, **Inner strip reversed** off).

If the strips are on two separate data pins, set the inner pin under **Setup**. Use **Run wiring test** to check direction: each strip's first LED should be white at the bottom-left. If it isn't, flip that strip's "reversed" switch.

## Using the control app
1. Open **https://drl-control.onrender.com** in **Chrome** (Android, Windows, macOS) or **Edge**. On iPhone, use the **Bluefy** browser. Tap **Install** (or the browser menu → *Install app*) to get a full-screen app with its own icon.
   - The app's source is a separate repo: [drl-control-app](https://github.com/jayasuryashaju/drl-control-app). The old address, https://jayasuryashaju.github.io/bike-drl-controller/, forwards there.
2. Tap **Connect** and pick **DRL-Headlight**. The default PIN is **1234**; change it under **Device**.
3. **Effects** tab: 30 running effects with speed and size. **Colours**: 3 colour slots. **Power-on**: 19 power-on sequences, with their colour and speed. **Ride**: brightness and one-tap quick looks.
   - Effects: Solid, Gradient, Breathe, Colour cycle, Hue cycle, Rainbow, Wipe, Comet, Scanner, Chase, Twinkle, Fire, Wave, Dual wave, Pulse, Meteor, Aurora, Plasma, Heartbeat, Bounce, Glitter, Candle, Stacker, Colour flow.
   - Left and right (each side its own colour: colour 1 left, colour 2 right, as seen from the front): Split, Split breathe, Alternate flash, Split comet, Split wave, Colour swap.
   - Startups: None, Rise, Descend, Comet fill, Rainbow fill, Scanner, Heartbeat, Sparkle, Sequential, Ignite, Power charge, Converge, Deep breath, Sweep, Glitch, Hyperspace, Stack, Laser, Shockwave.
   - The page only lists what the connected firmware supports, so an older controller never shows options it can't play.

Settings save to the ESP32 automatically, 2 s after your last change. The power-on sequence plays every time the board powers up, then fades into the running effect.

## Firmware updates over Bluetooth
- `ui/firmware/` always holds the latest build plus a `manifest.json`, written automatically on every `pio run`.
- The app reads `ui/firmware/manifest.json` straight from this repo on GitHub and compares versions on connect. If the controller is older, it shows **Install update**: one tap and it installs over BLE in about 70 s. The DRL shows a blue progress bar while it installs.
- You can also pick any `.bin` under **Device → Choose .bin**.
- The image is checked before the ESP32 switches to it. If a transfer fails or is cancelled, the old firmware keeps running.

**To release a new version:** bump `FW_VERSION` in `src/version.h` → `pio run` → commit and push. Within about 5 minutes every phone that connects will offer the update.

## Build / flash by USB
```
pio run                      # build (also refreshes ui/firmware/)
pio run -t upload            # flash over USB
pio device monitor           # serial: ? = status, k = disconnect phone/PC, c = dump effect canvas
pio run -e esp32c3_test -t upload   # bench build with a random BLE address (bypasses a PC's GATT cache)
```

**Windows note:** Windows can keep a stale list of an unpaired BLE device's services. Chrome on that PC then connects but reports the DRL service as missing. Phones aren't affected. Turning Bluetooth off and on in Windows usually clears it; the `esp32c3_test` build gets around it for bench testing.

## BLE protocol (for reference)
Service `6e0f0001-3c1b-4d2a-9b8e-2f5d1a7c4b00`, characteristics `…0002` state (read, JSON) · `…0003` command (write, JSON) · `…0004` events (notify/read) · `…0005` firmware chunks (write) · `…0006` live LED frame (notify).
Commands: `{"auth":"1234"}`, `{"set":{"mode":5,"c1":"#ff0000",...}}`, `{"cmd":"play"|"test"|"save"|"reboot"|"factory"}`, `{"ota":"begin","size":N}` → chunks → `{"ota":"end"}`.
