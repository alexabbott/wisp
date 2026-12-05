# wisp — animated kaleidoscope for the Waveshare ESP32-S3-Touch-LCD-2.1

Draws full-resolution (480×480) animations on the round ST7701 panel.
The frame rate is locked to the panel refresh, about 58 fps.

## Modes
**Tap the centre** of the screen to switch modes. A tap is a short, still touch (under 0.3 s, moving less than 18 px) that starts within 72 px of the centre. The new mode grows out from the centre over the old one in a 0.6 s ring wipe. Tuning values are at the top of `tap.h`.
1. **Kaleidoscope**: a morphing mandala (`kaleido.h`).
2. **Neon tunnel**: a flight down a hexagonal tunnel lined with glowing neon panels (`tunnel.h`). Each panel is outlined by nested neon tubes with white-hot cores. The rings of panels stream out of a glowing vanishing point, and the colour scheme cross-fades every 6 s.

All the touch interactions below work the same way in both modes.

## Touch
On its own the kaleidoscope drifts calmly. Touching the screen whips it up:
- resting a finger speeds it up a little
- rubbing or swiping makes the shapes morph faster and the colours change every fraction of a second

When you let go it eases back over about a second. Finger speed drives an "energy" value that speeds up two animation clocks, one for the shapes and one for the palette. Both clocks change speed smoothly, so the image never jumps. Tuning values are at the top of `stir.h`.

**Turning the rim.** Put a finger near the edge (outer ~45% of the radius) and slide it around the screen, and the pattern turns with it like a dial. The outer rings follow the finger directly and the middle lags behind, so the mandala twists into a swirl and then untwists as the centre catches up. Flick and let go, and it keeps spinning and coasts to a stop. While you turn the rim, the colours stay mostly calm so the rotation is easy to see. Tuning values are at the top of `spin.h`.

Only one quadrant is rendered and mirrored by the display. Because of that, the rotation is mirrored too: the X and Y axes act as kaleidoscope mirrors. The direction follows the quadrant your finger is in, so the pattern under your finger always moves with it.

**Drag to stretch.** Drag a finger across the screen, starting anywhere inside the rim zone, and the pattern under it is pulled along behind the finger. The shapes there stretch out into teardrops and streaks. Nothing happens to a finger that is resting still: the stretch exists only while the finger moves and relaxes when it stops or lifts. Unlike everything else, the stretch is not mirrored. Only the area under the finger changes. A touch that starts near the rim turns the pattern instead. The stretched area is an ellipse that is long along the drag and narrower across it. It grows with drag speed, up to 92 px half-length with stretches of up to 54 px, and the frame rate stays at 58.5 fps. Tuning values are at the top of `stretch.h`.

## Files
| File | Purpose |
|---|---|
| `wisp.ino` | Setup and the dual-core render loop. Prints fps and render time to Serial every 2 s |
| `kaleido.h` | Portable renderer (fixed-point, table driven). Renders one 240×240 quadrant |
| `kaleido.cpp` | The per-pixel inner loop, kept in IRAM on the ESP32 |
| `tunnel.h`, `tunnel.cpp` | Second mode: neon hex tunnel renderer. It shares kaleido's per-pixel geometry, and its inner loop is in IRAM (portable) |
| `tap.h` | Touch interaction: tapping the centre switches modes (portable) |
| `stir.h` | Touch interaction: rubbing/swiping speeds up the animation (portable) |
| `spin.h` | Touch interaction: dragging around the rim turns and twists the pattern (portable) |
| `stretch.h`, `stretch.cpp` | Touch interaction: dragging stretches the pattern under the finger. The resampling loop is in IRAM (portable) |
| `board.h/.cpp` | Display driver: TCA9554 IO expander, ST7701 init over 9-bit SPI, RGB panel in bounce-buffer (`no_fb`) mode |
| `tools/preview.cpp`, `tools/make_preview.py` | Host preview: renders the same code on your Mac to an mp4 |

## How it works
- **Quadrant mirroring:** every fold count is even, so the image is mirror-symmetric about both axes. Only one 240×240 quadrant (115 KB) is rendered per frame.
- **Scan-out:** the RGB panel runs without a framebuffer. The bounce-buffer ISR builds each 480-px line by mirroring the quadrant, reading from internal SRAM, so no PSRAM bandwidth is used.
- **Stretch overlay:** while you stretch, both cores resample an ellipse around the finger out of the finished quadrant. They use a coarse displacement grid with bilinear filtering where the content is stretched and nearest-pixel elsewhere. The result goes into a PSRAM patch (`board::backPatch()`, plus per-row spans), and the ISR copies the patch over the mirrored lines at its real, unmirrored position. The patch is double-buffered with the quadrant.
- **Tunnel:** the angle is folded into half a hexagon side and the radius is converted to a "hexagon radius". The tunnel depth (`depthScale / h + scroll`) comes from a per-frame table, and the colour comes from a small LUT indexed by haze level, colour pair and distance to the panel edge. It costs about 9.4 ms per frame, compared with 13.2 ms for the kaleidoscope.
- **Tear-free:** the quadrant is double-buffered and swapped at vsync.
- **Dual core:** both cores render rows in parallel.
- **Vsync-locked time:** animation time comes from the refresh counter, so motion stays smooth.

## Arduino IDE settings
- Board: **ESP32S3 Dev Module** (esp32 core 3.x/4.x)
- PSRAM: **OPI PSRAM**
- Flash Size: **16MB**
- Partition: any 16MB scheme (e.g. *3MB APP/9.9MB FATFS*)
- CPU: **240 MHz**
- USB CDC On Boot: **Disabled** (the USB port is a CH343 USB-UART bridge; Serial at 115200)

To build and flash from the command line:
```sh
arduino-cli compile --fqbn esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=default,PartitionScheme=app3M_fat9M_16MB,CPUFreq=240 .
arduino-cli upload  --fqbn esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=default,PartitionScheme=app3M_fat9M_16MB,CPUFreq=240 -p /dev/cu.usbmodemXXXX .
```

## Tweaking (`kaleido.h`)
- `speed`: global animation speed multiplier
- `sceneSeconds`: time between symmetry (fold) changes
- `paletteSeconds`: time between palette changes
- `FOLDS[]`: fold sequence. Values **must be even**
- palette table in `buildPalette()`
- `PCLK_HZ` in `board.h`: panel pixel clock (16 MHz gives about 58 Hz). Lower it if you see flicker or shifting.

## Tweaking (`tunnel.h`)
- `ringsPerSecond`: flight speed (rubbing speeds it up)
- `depthScale`: tunnel perspective. Smaller values give bigger panels
- `panelsPerSide`: wall panels per hexagon side
- `paletteSeconds`: time between colour scheme changes
- colour schemes: `TUNNEL_SCHEMES[]`
- neon tube profile: `prof_` in `begin()`

## Host preview
Requires Python with `opencv-python-headless` and `numpy`.
```sh
cd tools
clang++ -O2 -std=c++17 preview.cpp -o /tmp/kpreview
/tmp/kpreview 40 30 | python3 make_preview.py out/preview 30       # 40 s at 30 fps
/tmp/kpreview 36 30 0 1 | python3 make_preview.py out/touch 30     # scripted finger (rub, taps, swipes, rim turn 21-25 s, flick 26.5 s, stretch 28-35.5 s)
/tmp/kpreview 36 30 0 1 1 | python3 make_preview.py out/tunnel 30  # 5th argument: mode (0 kaleidoscope, 1 tunnel)
```
