# wisp — animated kaleidoscope for Waveshare ESP32-S3 round touch displays

Draws full-resolution kaleidoscope animations on a round touch screen, locked to the panel refresh. Two boards are supported:

| Board | Display | Touch | Frame rate |
|---|---|---|---|
| **ESP32-S3-Touch-LCD-2.1** (default) | 480×480 ST7701 RGB LCD | CST820 | 58.5 fps (panel refresh) |
| **ESP32-S3-Touch-AMOLED-1.75** | 466×466 CO5300 QSPI AMOLED | CST9217 | 59.4 fps idle (panel refresh), about 58.4–59 fps while stretching |

Pick the board in `board_select.h` (see [Choosing a board](#choosing-a-board)).

## Themes
**Tap the centre** of the screen to cycle through five modes: three colour themes of the kaleidoscope, reaction-diffusion and the starfield. A tap is a short, still touch (under 0.3 s, moving less than 18 px) that starts within 72 px of the centre. The new mode grows out from the centre over the old one in a 0.6 s ring wipe. Tuning values are at the top of `tap.h`.
1. **Classic**: the original colour palettes on a light background.
2. **Night**: the same shapes on a black background, with saturated rainbow bands whose hues slowly slide through the pattern, plus twinkling four-pointed star glitter.
3. **Bubblegum**: blush-pink background with fills that breathe between hot pink and lavender, pastel accents (mint, sky, peach) and a pearly sheen sliding through the bands, plus twinkling pastel glitter like the night theme. The kaleidoscope's shapes are hearts (one per fold, tips pointing at the centre, the same size as the other themes' shapes) that wobble with the pattern and slowly flow outward, turning into a star in the middle.
4. **Reaction**: a Gray-Scott reaction-diffusion simulation, with the same four-way mirror symmetry. Blobs grow, split and curl into coral, spots, mazes and worms, drawn with a soft glow, a crisp dark outline and a bright core. Every 10–15 s a new generation starts: a dark ring sweeps out from the centre, dissolving the old pattern, and a new pattern with new colours grows in behind it. Drawing with a finger leaves trails that grow into the pattern. Rubbing speeds up the generation cycle; the rim turn and the stretch don't apply in this mode.
5. **Starfield**: hyperspace. About 420 glowing stars fly out of the depths towards you, each drawn as a streak with a soft coloured halo, a whiter core and a fading tail. Every star slowly shifts colour and pulses at its own rate, and switching to this mode launches with a short warp-speed burst. The finger is a gentle gravity well: stars bend towards it and swirl around it, and rubbing speeds the flight up a little with longer streaks. A quick tap away from the centre sends out a shockwave: a ring races out from the tap, flinging the stars outwards and lighting them up as it passes. At its centre a supernova flashes white and bursts into a spray of coloured sparks, and the whole background briefly glows in the tap's colour before fading back to black. Unlike the other modes the starfield is not mirrored: it renders the whole screen. Tuning values are at the top of `starfield.h`.

All the touch interactions below work the same way in the three kaleidoscope themes.

## Touch
On its own the kaleidoscope drifts calmly. Touching the screen whips it up:
- resting a finger speeds it up a little
- rubbing or swiping makes the shapes morph faster and the colours change every fraction of a second

When you let go it eases back over about a second. Finger speed drives an "energy" value that speeds up two animation clocks, one for the shapes and one for the palette. Both clocks change speed smoothly, so the image never jumps. Tuning values are at the top of `stir.h`.

**Turning the rim.** Put a finger near the edge (outer ~45% of the radius) and slide it around the screen, and the pattern turns with it like a dial. The outer rings follow the finger directly and the middle lags behind, so the mandala twists into a swirl and then untwists as the centre catches up. Flick and let go, and it keeps spinning and coasts to a stop. While you turn the rim, the colours stay mostly calm so the rotation is easy to see. Tuning values are at the top of `spin.h`.

Only one quadrant is rendered and mirrored by the display. Because of that, the rotation is mirrored too: the X and Y axes act as kaleidoscope mirrors. The direction follows the quadrant your finger is in, so the pattern under your finger always moves with it.

**Drag to stretch.** Drag a finger across the screen, starting anywhere inside the rim zone, and the pattern under it is pulled along behind the finger. The shapes there stretch out into teardrops and streaks. Nothing happens to a finger that is resting still: the stretch exists only while the finger moves and relaxes when it stops or lifts. Unlike everything else, the stretch is not mirrored. Only the area under the finger changes. A touch that starts near the rim turns the pattern instead. The stretched area is an ellipse that is long along the drag and narrower across it. It grows with drag speed, up to 92 px half-length with stretches of up to 54 px (scaled to the screen size on the AMOLED). On the LCD the frame rate stays at 58.5 fps; on the AMOLED a large, fast stretch drops about one frame in 60–100. Tuning values are at the top of `stretch.h`.

**Hold to see the battery.** Hold a finger still anywhere on the screen for 3 seconds (moving less than 30 px) and the battery charge fades in at the centre in big block digits, such as `87%`, on a dark rounded panel. It stays for 3 seconds and fades out again, while the pattern keeps moving behind it. It shows `--%` if there's no battery. On the AMOLED the level comes from the AXP2101 PMIC's fuel gauge; on the LCD it's estimated from the battery voltage (GPIO4, 3:1 divider). Like the stretch, the badge is drawn into the unmirrored patch, so a stretch isn't drawn during those few seconds. Tuning values are in `battery.h`.

## Files
| File | Purpose |
|---|---|
| `wisp.ino` | Setup and the dual-core render loop. Prints fps and render time (and on the AMOLED the transfer time) to Serial every 2 s |
| `kaleido.h` | Portable renderer (fixed-point, table driven). Renders one 240×240 quadrant |
| `kaleido.cpp` | The per-pixel inner loop, the glitter pass (night and bubblegum) and the bubblegum heart lattice, kept in IRAM on the ESP32 |
| `reaction.h`, `reaction.cpp` | Reaction-diffusion mode: the simulation, its generation cycle, touch painting, palettes and the upscaling pixel loop. The step and pixel loops are in IRAM (portable) |
| `starfield.h`, `starfield.cpp` | Starfield mode: star motion, the finger's gravity well, segments with colour ramps, and the full-screen line renderer (in IRAM) (portable) |
| `imu.cpp` | QMI8658 accelerometer on the touch I2C bus (tilt is read and printed, but the starfield's tilt response is off: `tiltAccel = 0`) |
| `tap.h` | Touch interaction: tapping the centre switches to the next theme / mode (portable) |
| `stir.h` | Touch interaction: rubbing/swiping speeds up the animation (portable) |
| `spin.h` | Touch interaction: dragging around the rim turns and twists the pattern (portable) |
| `stretch.h`, `stretch.cpp` | Touch interaction: dragging stretches the pattern under the finger. The resampling loop is in IRAM (portable) |
| `battery.h` | Touch interaction: holding still for 3 s shows the battery level in block digits (hold gesture, fade, badge drawing; portable) |
| `board_select.h` | Which board to build for, and the per-board screen size, pixel byte order and quadrant layout |
| `board.h` | Display and touch interface shared by both boards, including the full-screen streaming path the starfield uses |
| `board.cpp` | LCD-2.1 driver: TCA9554 IO expander, ST7701 init over 9-bit SPI, RGB panel in bounce-buffer (`no_fb`) mode, CST820 touch, battery voltage ADC |
| `board_amoled175.cpp` | AMOLED-1.75 driver: CO5300 over QSPI, frame transfer timed to the tearing-effect (TE) signal, CST9217 touch, AXP2101 battery gauge |
| `tools/preview.cpp`, `tools/make_preview.py` | Host preview: renders the same code on your Mac to an mp4 |

## How it works
- **Quadrant mirroring:** every fold count is even, so the image is mirror-symmetric about both axes. Only one 240×240 quadrant (115 KB) is rendered per frame.
- **Scan-out:** the RGB panel runs without a framebuffer. The bounce-buffer ISR builds each 480-px line by mirroring the quadrant, reading from internal SRAM, so no PSRAM bandwidth is used.
- **Stretch overlay:** while you stretch, both cores resample an ellipse around the finger out of the finished quadrant. They use a coarse displacement grid with bilinear filtering where the content is stretched and nearest-pixel elsewhere. The result goes into a PSRAM patch (`board::backPatch()`, plus per-row spans), and the ISR copies the patch over the mirrored lines at its real, unmirrored position. The patch is double-buffered with the quadrant.
- **Themes:** a theme only swaps the colour LUT the pixel loop reads, so the classic theme costs nothing extra. The night theme then runs a glitter pass over each row: one hash per 8×8 cell decides whether that cell holds a star, plus its twinkle phase, speed and rainbow tint. Only lit stars touch pixels, and they only brighten them (per-channel max). Night renders in about 14.0 ms per frame, compared with 13.1 ms for classic. Bubblegum bends the pattern with a heart lattice in log-polar coordinates (one heart per fold in square cells, so they keep their shape and grow towards the rim). An 8 KB table in internal SRAM holds the distance to the nearest heart. Each frame, every ring's table row and blend weight are worked out once (that is how the hearts flow outward), so the pixel loop only reads two neighbouring table rows and blends them. The result is added to the pattern value, which runs at quarter strength without its finest layer, and turns the colour bands into heart outlines. Then the same glitter pass as night runs with pastel tints. Bubblegum renders in about 14.1 ms. All three run at 58.5 fps.
- **Reaction-diffusion:** the simulation runs on one quadrant too, with mirror edges along the axes, which is the same as simulating the whole mirrored screen. The grid is coarser than the screen (2×2 px cells on the LCD, 120×120; 3×3 px on the AMOLED, 78×78, so its PSRAM-resident grid mostly fits the 32 KB data cache; only cells inside the circle are simulated), with U and V as 14-bit fixed point packed into one 32-bit word per cell so both neighbour sums take three adds. The grid is updated in place (~58 KB); each step is split into row bands that both cores take from a shared counter. The feed/kill rates come from a per-radius table, which is how the dissolving ring and the old and new patterns share the grid. Each pixel is a bilinear blend of V, looked up in a 1024-entry palette, so outlines stay sharp at full resolution. The firmware runs as many steps per frame as fit (2–24, adapted every frame and printed in the Serial stats) so the frame rate stays at the panel's.
- **Starfield:** the starfield can't be mirrored, and a full 466×466 frame would have to live in PSRAM, whose bandwidth can't keep up with rendering and scanning it out at 60 fps. So it streams instead: it renders 16-line chunks of the full screen into a small ring of internal buffers just ahead of the display (`board::streamAcquire()`), and no frame is ever stored. Each frame, both cores move the stars and turn each one into a segment (head, tail, glow radius and a 16-step colour ramp from halo to white core), and the segments are sorted into the chunks they touch. Both cores then take chunks from a shared counter. For each line, only the pixels within a segment's glow are visited (exact spans: the head cap, along the streak, the tail cap), and colours add into a per-line accumulator so overlapping stars blend. Only the 8-px blocks that were drawn into are converted to RGB565; the rest of the line is cleared to black. A pixel budget (`pixelBudget`) keeps busy frames, with long streaks while rubbing, at 60 fps by making streaks thinner, then shorter. On the AMOLED it holds 60 fps (about 18 ms of chunk rendering split across both cores, plus about 4.7 ms to prepare). The LCD build compiles but its streaming hasn't been tested on hardware.
- **Tear-free:** the quadrant is double-buffered and swapped at vsync.
- **AMOLED transfer:** the CO5300 keeps its own frame memory, so each frame is sent over 80 MHz QSPI (about 11.8 ms). A transfer task on core 0 mirrors the quadrant into 16-line chunks (two buffers in internal RAM, with the stretch patch applied) and DMAs them out. It starts each transfer at a moment, measured from the TE pin, when the write can't overtake or fall behind the panel's scan, so there's no tearing. Rendering of the next frame overlaps the transfer. Pixels are stored big-endian, as the panel wants them, and the quadrant rows are packed to the circle so both buffers fit in internal RAM.
- **Dual core:** both cores render rows in parallel.
- **Vsync-locked time:** animation time comes from the refresh counter, so motion stays smooth.

## Choosing a board
The LCD-2.1 is the default. To build for the AMOLED-1.75, uncomment `#define WISP_BOARD_AMOLED175` in `board_select.h`, or pass `-DWISP_BOARD_AMOLED175` to the compiler (see the command line below).

On the AMOLED the touch panel is mounted rotated 180° relative to the display; `touchRead()` in `board_amoled175.cpp` corrects for it. Its touch controller also reports unevenly (every 17 or 33 ms), so on that board the stretch centre glides after the finger instead of jumping (`WISP_TOUCH_UNEVEN` in `board_select.h`, `followSeconds` in `stretch.h`).

## Arduino IDE settings
Both boards:
- Board: **ESP32S3 Dev Module** (esp32 core 3.x/4.x)
- PSRAM: **OPI PSRAM**
- Flash Size: **16MB**
- Partition: any 16MB scheme (e.g. *3MB APP/9.9MB FATFS*)
- CPU: **240 MHz**

LCD-2.1:
- USB CDC On Boot: **Disabled** (the USB port is a CH343 USB-UART bridge; Serial at 115200)

AMOLED-1.75 (its only USB port is the ESP32-S3's own):
- USB Mode: **USB-OTG (TinyUSB)**
- USB CDC On Boot: **Enabled**
- Upload Mode: **USB-OTG CDC (TinyUSB)**

The default USB mode ("Hardware CDC and JTAG") floods core 0 with interrupts while the display transfers run, which drops frames and stalls serial, so the AMOLED needs TinyUSB.

To build and flash from the command line, LCD-2.1:
```sh
arduino-cli compile --fqbn esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=default,PartitionScheme=app3M_fat9M_16MB,CPUFreq=240 .
arduino-cli upload  --fqbn esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,CDCOnBoot=default,PartitionScheme=app3M_fat9M_16MB,CPUFreq=240 -p /dev/cu.usbmodemXXXX .
```
AMOLED-1.75:
```sh
FQBN=esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,USBMode=default,UploadMode=cdc,CDCOnBoot=cdc,PartitionScheme=app3M_fat9M_16MB,CPUFreq=240
arduino-cli compile --fqbn $FQBN --build-property "compiler.cpp.extra_flags=-DWISP_BOARD_AMOLED175" .
arduino-cli upload  --fqbn $FQBN -p /dev/cu.usbmodemXXXX .
```
If the upload can't find the board, hold BOOT, tap RESET, release BOOT, and upload again.

## Tweaking (`kaleido.h`)
- `speed`: global animation speed multiplier
- `sceneSeconds`: time between symmetry (fold) changes
- `paletteSeconds`: time between palette changes
- `FOLDS[]`: fold sequence. Values **must be even**
- palette table in `buildPalette()`
- `PCLK_HZ` in `board.h`: panel pixel clock (16 MHz gives about 58 Hz). Lower it if you see flicker or shifting.

## Tweaking the night theme (`kaleido.h`)
- `nightHueSpeed`: how fast the rainbow hues slide through the bands
- `sparkleSeconds`: base twinkle period
- `sparkleDensity`: share of 8×8 cells that hold a star (out of 256)
- `sparkleOn`: share of each twinkle cycle a star is lit (out of 4096)
- slot colours and glitter tints: `buildNight()`

## Tweaking the bubblegum theme (`kaleido.h`)
- `bubbleMixSeconds`: pink to lavender breathing period
- `pearlSeconds`: time for the pearly sheen to sweep through the bands
- `heartFlow`: how fast the heart rings flow outward (rings per second)
- `heartSize`: heart size within its lattice cell (set before `begin()`)
- `heartWeight`: heart contour strength; higher gives more nested outlines (set before `begin()`)
- `heartCore`: radius in px inside which the hearts stop shrinking and become a star (set before `begin()`)
- glitter: shares `sparkleSeconds`, `sparkleDensity` and `sparkleOn` with the night theme
- colours and glitter tints: `buildBubble()`

## Tweaking the reaction mode (`reaction.h`, `reaction.cpp`)
- the generation cycle is timed in simulation steps, so the ring and the growth behind it stay in sync on either board: `waveStepsPerCell` (ring speed), `settleSteps` (pause after the ring reaches the rim), `seedSteps`, `killWidth` (ring width, cells)
- `WISP_RD_CELL`: grid cell size in pixels (2 on the LCD, 3 on the AMOLED, whose grid lives in PSRAM; smaller cells = finer pattern but slower steps)
- `PRESETS`: the feed/kill pairs, one per generation in turn (see Pearson's Gray-Scott classification for more)
- `diffU`, `diffV`: diffusion rates; `brushRadius`: finger brush size
- `quietLevel`, `quietSeconds`: when the pattern has died out, new seeds are dropped
- colours: `RD_PALETTES` and `buildColor()` in `reaction.cpp`
- steps per frame: `kSimStepsMin` / `kSimStepsMax` in `wisp.ino` (more steps = faster growth)

## Tweaking the starfield (`starfield.h`)
- `count` (stars, up to `MAXSTARS`), `cruise` (forward speed), `launchBoost` / `launchSeconds` (the warp burst when the mode starts)
- finger: `wellPull`, `wellSwirl`, `wellSoft` (softening radius), `maxSpeed` (sideways speed limit); rubbing: `boost` (speed), `streakBoost` (streak length)
- look: `streakFrames`, `streakMax`, `glowBase` / `glowNear` / `glowMax` (glow radius), `hueSpeed`, `pulseMin` / `pulseMax` / `pulseDepth`, `saturation`, `whiteCore`
- tilt: `tiltAccel` (0 = off; try 2.4 to make stars stream towards the low side), `tiltDead`, `drag`
- `pixelBudget`: glow pixels per frame before streaks are thinned and shortened (higher = longer streaks while rubbing, but may drop frames)

## Host preview
Requires Python with `opencv-python-headless` and `numpy`.
```sh
cd tools
clang++ -O2 -std=c++17 preview.cpp -o /tmp/kpreview
/tmp/kpreview 40 30 | python3 make_preview.py out/preview 30       # 40 s at 30 fps
/tmp/kpreview 36 30 0 1 | python3 make_preview.py out/touch 30     # scripted finger (rub, taps, swipes, rim turn 21-25 s, flick 26.5 s, stretch 28-35.5 s)
/tmp/kpreview 36 30 0 1 1 | python3 make_preview.py out/night 30   # 5th argument: theme (0 classic, 1 night, 2 bubblegum, 3 reaction, 4 starfield)
/tmp/kpreview 40 30 0 1 3 12 | python3 make_preview.py out/reaction 30  # 6th argument: reaction steps per panel refresh
```
