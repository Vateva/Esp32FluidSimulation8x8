# esp32-s3-flip-fluid-simulation
FLIP (+ PIC) fluid simulation on ESP32-S3 with 8x8 LED matrix display and accelerometer-controlled gravity.

Main objective is to implement a particle-based fluid dynamics simulation using the FLIP method on embedded hardware, exploring the challenges of real-time physics calculations with limited computational resources while creating an interactive, visually appealing display.

## Table of Contents
- [Hardware Components](#hardware-components)
- [Assembly](#assembly)
- [Pinout Configuration](#pinout-configuration)
- [Physical Setup](#physical-setup)
- [Key Features](#key-features)
  - [FLIP Fluid Simulation](#flip-fluid-simulation)
  - [Incompressibility Solver](#incompressibility-solver)
  - [Particle Dynamics Pipeline](#particle-dynamics-pipeline)
  - [Spatial Hash Grid](#spatial-hash-grid)
  - [Bilinear Interpolation](#bilinear-interpolation)
  - [Button Control System](#button-control-system)
  - [Color Presets](#color-presets)
  - [Visualization](#visualization)
  - [Accelerometer Integration](#accelerometer-integration)
- [Technical Specifications](#technical-specifications)
  - [Performance](#performance)
  - [Memory Usage](#memory-usage)
  - [Compiler Optimizations](#compiler-optimizations)
- [Algorithm Details](#algorithm-details)
  - [FLIP Method](#flip-method)
  - [Pressure Projection](#pressure-projection)
  - [Particle Collision](#particle-collision)
- [Build Environment](#build-environment)
- [Configuration Options](#configuration-options)
- [Usage](#usage)
- [Credit](#credit)
- [License](#license)

## Hardware Components
- Waveshare ESP32-S3-Matrix Development Board with 8x8 led matrix and QMI8658 6-Axis IMU (Accelerometer + Gyroscope) integrated
- Momentary Push Button
- Small switch
- TP4057 1A
- 220mAh Lipo pouch battery
<img width="650" height="310" alt="hardwareComponents" src="https://github.com/user-attachments/assets/90149b72-0045-4879-8765-851080bced2d" />

## Assembly

### Solder de components together using AWG30 wires
<img width="478" height="350" alt="guts" src="https://github.com/user-attachments/assets/23cf3dd8-04e4-4dfe-a456-4fdc2e495380" />

### Design and print the casing
<img width="482" height="350" alt="casing" src="https://github.com/user-attachments/assets/28c9bfaa-b1ef-40e2-9b1b-5ab7b9efb6e8" />

### Place the components in casing
<img width="350" height="455" alt="gutsincasing" src="https://github.com/user-attachments/assets/609cc651-fc70-4232-86ad-caa702ecf82c" />


### Finished product
<img width="1135" height="1500" alt="finished2" src="https://github.com/user-attachments/assets/a118e2cc-514e-43a4-b093-3f5e72528e4d" />


## Pinout Configuration

### NeoPixel LED Matrix
```cpp
LED_PIN = GPIO 14   // WS2812B data line
NUM_LEDS = 64       // 8x8 matrix
```

### QMI8658 IMU (I2C)
```cpp
SDA_PIN = GPIO 11   // I2C data
SCL_PIN = GPIO 12   // I2C clock
QMI8658_ADDR = 0x6B // I2C device address
I2C_FREQ = 400kHz   // fast mode
```

### Control Button
```cpp
BUTTON_PIN = GPIO 5  // user input (with internal pullup)
```

Button is active low (pressed = LOW, released = HIGH)

## Physical Setup
The simulation uses a 500mm x 500mm virtual container. Particles are constrained inside the solid simulation boundary, and the reachable fluid area is mapped across the full 8x8 LED grid for display. The LED matrix serves as a low-resolution display. The QMI8658 accelerometer continuously updates the gravity direction, allowing the fluid to respond naturally to device orientation.

## Key Features

### FLIP Fluid Simulation

(* means configurable as parameter in config.h)
Particle-In-Cell hybrid method combining Lagrangian particles with Eulerian grid:
- **400 Particles:** hexagonally packed for optimal density, radius = 0.3 * cell_size(*)
- **20x20 Simulation Grid:** provides velocity field for incompressibility solving(*)
- **FLIP/PIC Blending:** 99% FLIP + 1% PIC per 23ms, rescaled per frame (~99.6% FLIP at 10ms)(*)
- **Frame Interval:** 10ms real-time (100 fps target)(*)
- **Physics Timestep:** 17ms simulated time per frame (1.7x speed multiplier, raised from 1.2x at 23ms frames to keep the same tilt response)(*)
- **Gravity:** the accelerometer's in-plane reading times `GRAVITY_MAGNITUDE` (9.81), updated each frame, so its strength follows the tilt as well as its direction. The reading comes out in units of 4g, so the device held upright gives about 2.45 m/s² in the simulation(*)

### Incompressibility Solver
Iterative pressure projection using Gauss-Seidel with successive over-relaxation:
- **15 Iterations:** balances accuracy vs. computation time (~0.6ms solve time)(*)
- **Over-Relaxation Factor:** 1.9x to accelerate convergence(*)
- **Density Correction:** compensates for particle drift using K-factor = 3.0, raised from 1.0 at 23ms frames to keep the same fluid volume and liveliness(*)
- **Grid Classification:** cells marked as LIQUID, AIR, or WALL based on particle occupancy

### Particle Dynamics Pipeline
Nine-stage FLIP cycle executed each frame:
1. **Integration:** apply gravity, update positions based on velocity
2. **Separation:** push overlapping particles apart (1 iteration, spatial hash grid)(*)
3. **Collision & Classification:** clamp particles inside boundaries with restitution/friction, then mark the cells they land in as liquid (one fused pass, since collisions never read cell types)
4. **Grid Preparation:** zero velocities and weight accumulators
5. **Particle → Grid Transfer:** scatter particle velocities to grid using bilinear weights, caching each particle's 4-point stencil
6. **Normalization:** divide accumulated velocities by weights, zero the fixed list of wall faces
7. **Density Calculation:** compute particle density per cell for drift compensation
8. **Incompressibility Solve:** iteratively adjust velocities to minimize divergence
9. **Grid → Particle Transfer:** interpolate corrected velocities back to particles with FLIP/PIC blending, reusing the stencils cached in stage 5 (particles do not move in between, so the weights are identical). Face validity and the folded PIC/FLIP term are tabulated once per face, so each particle component needs two weighted sums and one division

### Spatial Hash Grid
Efficient particle separation using uniform grid acceleration structure:
- **Cell Spacing:** 2.2 × particle_radius for optimal bucket size
- **Initial Packing:** particles initialized at 1.8 × radius spacing (tighter than 2.0) to increase rest density
- **Collision Detection:** only checks particles in same/adjacent cells (9 cells total)
- **Separation Force:** pushes particles to minimum separation distance
- **Memory Layout:** flat arrays (num_cell_particles, first_cell_particle, cell_particle_ids)
- Significantly faster than O(n²) all-pairs check for 400 particles

### Bilinear Interpolation
Smooth velocity transfers between particles and staggered MAC grid:
- **Staggered Grid:** vx stored on vertical faces, vy on horizontal faces
- **4-Point Weights:** precomputed for each particle based on position
- **Sub-Cell Accuracy:** particles can be anywhere within cell, not just at centers
- **Weight Accumulation:** prevents velocity discontinuities at cell boundaries
- Computed once per particle and velocity component in the particle to grid pass, then reused by the grid to particle pass

### Button Control System
State machine with debouncing for three interaction types:
- **Single Tap (< 600ms):** cycle through 7 brightness levels (3-13 intensity)(*)
- **Double Tap (< 250ms between):** cycle through 17 color presets (blues, greens, reds, yellows, purples, pinks, white)(*)
- **Long Press (≥ 600ms):** cycle through 5 foam threshold levels (0.4-3.0 LED intensity)(*)
- **Debouncing:** 25ms settling time eliminates mechanical noise(*)
- **NVS Persistence:** settings saved to flash immediately after change, restored on boot

### Color Presets
17 carefully tuned color combinations optimized for LED visibility:
- **Blues/Cyans (4):** pure blue, cyan, sky blue, aqua
- **Greens (2):** lime green, yellow-green
- **Reds (2):** pure red, crimson
- **Oranges/Yellows (3):** orange, golden yellow, amber
- **Purples (3):** violet, lavender, deep purple
- **Pinks/Magentas (2):** hot pink, magenta
- **White (1):** full spectrum white

Each preset is scaled by current brightness setting (0-255 range)

### Visualization
Particle density mapping to LED colors with foam effect:
- **Liquid Rendering:** LEDs with intensity above 2.0 show fluid color at current brightness(*)
- **Foam Effect:** LEDs above the current foam threshold display white at 30% brightness(*)
- **Brightness Scaling:** base color RGB values multiplied by brightness factor (3-13)(*)
- **LED Smoothing:** particles are bilinearly splatted into neighboring LEDs with 0.60 persistence per 23ms, rescaled per frame (~0.80 at 10ms)(*)
- **Update Rate:** 10ms target frame interval (100 fps), with measured compute headroom up to ~295 fps (measured with two separation passes)
- **Async Output:** `matrix.show()` runs in a task pinned to core 0, so the ~1.9ms WS2812 transmission overlaps the next physics step on core 1
- Physical-to-pixel mapping: reachable particle region (meters) -> LED coordinates (0-7)

### Accelerometer Integration
Real-time gravity direction from QMI8658 6-axis IMU:
- **Sensor Mode:** accelerometer only (gyroscope disabled for efficiency)
- **Update Frequency:** polled every 4ms by the core 0 display task, each frame picks up the latest reading
- **Range:** CTRL2 is written as 0x35, which selects ±16g at 250Hz (2048 LSB/g). Readings are divided by 8192, so they come out in units of 4g and the gravity reaching the simulation is a quarter of the real acceleration times 9.81. The rest of the tuning is set against that strength
- **Axis Mapping:** device Y-axis → simulation X (horizontal), device X-axis → simulation Y (vertical)
- **Magnitude:** scales with how far the device is tilted out of the horizontal, up to `GRAVITY_MAGNITUDE` times the converted reading
- **Response:** fluid immediately reacts to device orientation changes
- **Calibration:** automatic via sensor hardware, no user calibration needed

## Technical Specifications

### Performance
- **Simulation Grid:** 20x20 cells (400 total)
- **Display Grid:** 8x8 LEDs (64 total, low-resolution fluid projection)
- **Particle Count:** 400 active particles
- **Frame Interval:** 10ms target (100 fps)
- **Measured Compute Headroom:** ~3.4ms total frame time (~295 fps theoretical max)
- **Current Frame Breakdown** (measured on hardware after both optimization passes
  described below, with two separation passes per frame):
  - Integration: ~0.03ms
  - Separation: ~1.48ms
  - Classify: ~0.10ms
  - Grid Prep: ~0.01ms
  - P->G Transfer: ~0.45ms
  - Density: ~0.12ms
  - Solver: ~0.60ms
  - G->P Transfer: ~0.47ms
  - Visualization: ~0.15ms (the LED transmission now runs on core 0)
  - **Total:** ~3.4ms per frame
- **Original Frame Breakdown** (measured on hardware *before* either optimization
  pass; the stage names match the serial report, which now prints on one line):
  - Integration: ~0.02ms
  - Separation: ~2.40ms
  - Classify: ~0.11ms
  - Grid Prep: ~0.18ms
  - P->G Transfer: ~0.55ms
  - Density: ~0.21ms
  - Solver: ~1.53ms
  - G->P Transfer: ~1.00ms
  - Visualization: ~2.16ms
  - **Total:** ~8.16ms per frame

The first optimization pass made the grid to particle transfer reuse the stencils
computed by the particle to grid pass and hoisted the solver's per cell wall
coefficients out of its iteration loop, which made the step 13.5% faster on an
x86 host build.

A second pass then:
- removed the framework's `-Os`, which had been overriding `-O3` (see below)
- inlined the separation pass's inverse square root, which was making two `memcpy`
  library calls per overlapping pair
- scanned each spatial hash column as one contiguous run
- tabulated grid to particle face data once per frame
- replaced the wall velocity restore with a fixed face list
- moved `matrix.show()` and the accelerometer read to core 0

The physics changes were checked on the host against the previous code: the
separation and wall changes are bit identical over 600 frames, and the grid to
particle rewrite only differs by float rounding, with long run kinetic energy and
fluid spread inside the noise of the old code's own `-ffast-math` build. The host
step got about 18% faster. On the device the frame went from ~8.16ms to ~3.4ms.
The visualization stage no longer includes the ~1.9ms transmission, and the
accelerometer read is no longer on the simulation core.

That headroom moved the frame interval from 23ms to 10ms. Shorter physics steps
on their own made the fluid calmer and denser, because much of the old motion
came from the density correction fighting the compression of long steps. Raising
`SPEED_MULTIPLIER` to 1.7 and `K_FACTOR` to 3.0 restored it, matched in a host
simulation against the 23ms build on tilt response time, lit LED count and
fluid motion. One separation pass instead of two, less PIC damping and less wall
friction then brought back the splash: more isolated droplets and foam than the
23ms build. The single separation pass also makes that stage roughly half as
expensive, so the frame breakdown above overstates it.

### Memory Usage
- **Particle Array:** 400 * 16 bytes = 6.4 KB
- **Grid Velocities:** 4 * 400 * 4 bytes = 6.4 KB (current + previous)
- **Weight Accumulators:** 2 * 400 * 4 bytes = 3.2 KB
- **Cell Types:** 400 bytes, plus a 400 byte pristine template copied in each frame
- **Spatial Hash:** ~9 KB (particle bucketing) + 1.6 KB cached per-particle cell ids
- **Density Array:** 400 * 4 bytes = 1.6 KB
- **Liquid Cell List:** 400 * 4 bytes = 1.6 KB
- **Solver Cells:** 400 * 24 bytes = 9.6 KB (precomputed per-cell coefficients)
- **Transfer Stencils:** 2 * 400 * 20 bytes = 16 KB (shared between the two transfer passes)
- **Face Sample Tables:** 4 * 400 * 4 bytes = 6.4 KB (grid to particle validity and folded PIC/FLIP term)
- **Wall Face Lists:** 2 * 400 * 4 bytes = 3.2 KB (allocated for the worst case, filled once)
- **Total:** ~66 KB for the main simulation arrays

### Compiler Optimizations
Aggressive optimization flags for maximum performance. The Arduino framework
appends its own `-Os` after `build_flags`, and the last `-O` flag wins, so
`build_unflags = -Os` is required for `-O3` to take effect:
- **-O3:** maximum optimization level
- **-ffast-math:** aggressive floating-point optimizations (IEEE compliance relaxed)
- **-funroll-loops:** unroll loops for better pipelining
- **-fomit-frame-pointer:** free up register for computations
- **CPU Frequency:** 240 MHz (maximum ESP32-S3 speed)
- **Flash Frequency:** 80 MHz for fast code fetching

## Algorithm Details

Implemented following Ten Minute Physics tutorial closely (https://www.youtube.com/watch?v=XmzBREkK8kY)

### FLIP Method
- **Particles:** carry velocity and position, no pressure field
- **Grid:** solves for incompressibility, enforces boundary conditions
- **Transfer P→G:** particles scatter velocities to grid with bilinear interpolation
- **Solve Pressure:** grid velocities adjusted to satisfy ∇⋅u = 0
- **Transfer G→P:** particles updated with FLIP/PIC blend:
  - **PIC (~0.4% per 10ms frame):** vnew = vgrid (dissipative, stable)
  - **FLIP (~99.6% per 10ms frame):** vnew = vold + (vgrid - vgrid_old) (preserves momentum)

### Pressure Projection
- **Divergence Calculation:** sum of velocity flux through cell faces
- **Pressure Gradient:** distributes correction to neighboring cells
- **Over-Relaxation:** scales correction by 1.9x to accelerate convergence
- **Boundary Conditions:** solid walls have zero normal velocity
- **Density Compensation:** adds drift correction term based on particle deficit/surplus

### Particle Collision
Handles boundaries with configurable restitution and friction:
- **Wall Detection:** clamp position one simulation cell plus particle_radius inside the domain
- **Restitution Factor:** 0.2 (20% velocity preserved on bounce)(*)
- **Friction Factor:** 0.5 per 23ms (50% tangential velocity preserved), rescaled per frame (~0.74 at 10ms)(*)
- **Clamping:** prevents particles from penetrating walls
- Applied after position update, before grid transfer

## Build Environment

### PlatformIO Configuration
```ini
[env:esp32-s3-matrix]
platform = espressif32
board = esp32-s3-devkitc-1
framework = arduino

; CRITICAL: Flash configuration for ESP32-S3-Matrix
board_build.flash_mode = dio
board_build.flash_size = 4MB
board_build.partitions = default.csv
board_upload.flash_size = 4MB

; 1. Hardware Accelerations
board_build.f_cpu = 240000000L
board_build.f_flash = 80000000L

build_flags = 
    -DARDUINO_USB_CDC_ON_BOOT=1
    ; compiler optimizations
    -O3
    -ffast-math
    -funroll-loops
    -fomit-frame-pointer
    ; disable debug overhead
    -DCORE_DEBUG_LEVEL=0
; the framework appends -Os after build_flags and the last -O wins, so it has
; to be removed for -O3 to apply
build_unflags = -Os

monitor_speed = 115200
upload_speed = 921600

lib_deps = 
    adafruit/Adafruit NeoPixel@^1.12.0
```

Flash mode and size are pinned explicitly since this board's flash chip isn't always autodetected correctly; the partition table uses PlatformIO's standard `default.csv` scheme.

## Configuration Options

All simulation parameters can be adjusted in `config.h`:

### Physics Constants
Factors applied once per frame are written as `PER_FRAME(value at 23ms)`, which
rescales them so changing `FRAME_INTERVAL` keeps their effect per second.
```cpp
GRAVITY_MAGNITUDE = 9.81f          // scale on the accelerometer reading (units of 4g)
FRAME_INTERVAL = 0.010f            // real time between frames (100 fps)
SPEED_MULTIPLIER = 1.7f            // time acceleration
FLIP_RATIO = PER_FRAME(0.99f)      // FLIP vs PIC blend, 0.99 per 23ms
K_FACTOR = 3.0f                    // density correction stiffness
INCOMPRESSIBILITY_ITERATIONS = 15  // solver iterations
OVERRELAXATION = 1.9f              // convergence acceleration
```

### Particle Settings
```cpp
NUM_PARTICLES = 400                // total particle count
RESTITUTION_FACTOR = 0.2f          // bounce coefficient
FRICTION_FACTOR = PER_FRAME(0.5f)  // wall friction, 0.5 per 23ms
SEPARATION_ITERATIONS = 1          // push apart passes per frame
```

### Grid Resolution
```cpp
GRID_SIZE_X = 20                   // simulation cells
GRID_SIZE_Y = 20
PHYSICAL_WIDTH = 0.5f              // meters
PHYSICAL_HEIGHT = 0.5f
```

### Visualization
```cpp
PARTICLE_THRESHOLD = 2.0f          // min LED intensity for liquid color
LED_PERSISTENCE = PER_FRAME(0.60f) // display smoothing decay, 0.60 per 23ms frame
// Foam thresholds: 3.0, 1.6, 1.2, 0.8, 0.4  // configured in button presets
```

## Usage

### First Boot
1. Device initializes with default settings (blue color, low brightness, low foam)
2. Particles appear in block formation at bottom of display
3. Tilt device to control gravity direction - fluid responds immediately
### Test


https://github.com/user-attachments/assets/9a86d0c9-9984-4224-b226-0375ce9b3e63



### Button Controls
- **Single Tap:** cycle brightness (3 → 4 → 5 → 6 → 9 → 11 → 13 → 3...)
- **Double Tap:** cycle through the 17 color presets in the order listed under [Color Presets](#color-presets), from pure blue to white and back
- **Long Press:** cycle foam threshold (none → low → medium → high → max → none...)
### Button funcionality test


https://github.com/user-attachments/assets/5af7af76-c64d-4482-b536-27835820dfac



### Settings Persistence
All button settings automatically save to flash and restore on next power-up.


## Credit

- MAtthias Müller´s Ten Minute Physics: "18 - How to write a FLIP water / fluid simulation running in your browser"
- https://www.youtube.com/watch?v=XmzBREkK8kY

## License
MIT License - feel free to use, modify, and distribute.

