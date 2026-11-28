#include "config.h"
#include "grid.h"
#include "particle.h"
#include "utils.h"
#include "button.h"

// global instances
Adafruit_NeoPixel matrix = Adafruit_NeoPixel(NUM_LEDS, LED_PIN, NEO_RGB + NEO_KHZ800);
Grid grid;                          // single grid instance for the simulation
Particle particles[NUM_PARTICLES];  // array of all particles
ButtonHandler button;               // button

// timing control for fixed timestep
unsigned long lastStepTime = 0;
// const unsigned long stepInterval = (unsigned long)(DELTA_T * 1000.0f); // Moved to loop for consistency

// gravity vector used by the current frame, copied from the sensor values below
float gravityX = 0.0f;
float gravityY = -GRAVITY_MAGNITUDE;  // default: pointing down

// latest accelerometer gravity, written by the display task on core 0 and read
// by the simulation on core 1, so the pair is guarded by a spinlock
float sensorGravityX = 0.0f;
float sensorGravityY = -GRAVITY_MAGNITUDE;
portMUX_TYPE gravityLock = portMUX_INITIALIZER_UNLOCKED;

// matrix.show() blocks for the whole ~1.9ms WS2812 transmission, so it runs on
// the otherwise idle core 0 while core 1 starts the next physics step.
// displayIdle is held while a show is in flight so the pixel buffer is never
// rewritten mid transmission
TaskHandle_t displayTaskHandle = nullptr;
SemaphoreHandle_t displayIdle = nullptr;

// how often the display task refreshes gravity between frames
#define SENSOR_POLL_MS 4

// particle radius - calculated from cell size like reference code
// reference uses: r = 0.3 * h where h is cell_size
float particleRadius = 0.0f;

// LED intensity buffers. Particles are splatted into the 8x8 display with
// bilinear weights, then lightly decayed to hide 8x8 quantization.
float ledIntensity[NUM_LEDS] = {0.0f};
float ledNextIntensity[NUM_LEDS] = {0.0f};

// --- Profiling Variables (Time in milliseconds) ---
float t_integrate = 0;  // Movement & Gravity
float t_push = 0;       // Particle Separation (Heavy)
float t_classify = 0;   // Wall handling + cell types
float t_grid_prep = 0;  // Saving/Clearing grid
float t_p2g = 0;        // Particle -> Grid Transfer
float t_density = 0;    // Density calculation
float t_solve = 0;      // Incompressibility (Heavy)
float t_g2p = 0;        // Grid -> Particle Transfer
float t_vis = 0;        // LED Visualization

// function to initialize particles in a block formation
void initializeParticles() {
  // calculate cell size the same way grid does
  // this is needed to properly space particles relative to grid cells
  float cell_size_x = PHYSICAL_WIDTH / GRID_SIZE_X;
  float cell_size_y = PHYSICAL_HEIGHT / GRID_SIZE_Y;
  float cell_size = (cell_size_x > cell_size_y) ? cell_size_x : cell_size_y;

  // particle radius is 0.3 times cell size (matches reference code)
  particleRadius = 0.3f * cell_size;

  // particle spacing: diameter with slight overlap for dense packing
  // dx = 2.0 * r for horizontal, dy = sqrt(3)/2 * dx for vertical (hexagonal)
  // initialize tightly packed(1.8 radius) to increase rest density
  float dx = 1.8f * particleRadius;
  float dy = sqrtf(3.0f) / 2.0f * dx;

  // calculate how many particles fit in each dimension
  // leave padding of one cell from walls on each side
  float available_width = PHYSICAL_WIDTH - 2.0f * cell_size - 2.0f * particleRadius;
  float available_height = PHYSICAL_HEIGHT - 2.0f * cell_size - 2.0f * particleRadius;

  int particles_per_row = (int)(available_width / dx);
  int particles_per_col = (int)(available_height / dy);

  // make sure we don't exceed NUM_PARTICLES
  while (particles_per_row * particles_per_col > NUM_PARTICLES) {
    if (particles_per_row > particles_per_col) {
      particles_per_row--;
    } else {
      particles_per_col--;
    }
  }

  // starting position: one cell in from walls plus particle radius
  float start_x = cell_size + particleRadius;
  float start_y = cell_size + particleRadius;

  int particle_index = 0;
  for (int j = 0; j < particles_per_col && particle_index < NUM_PARTICLES; j++) {
    for (int i = 0; i < particles_per_row && particle_index < NUM_PARTICLES; i++) {
      // hexagonal packing: offset every other row by half dx
      float offset = (j % 2 == 0) ? 0.0f : 0.5f * dx;

      particles[particle_index].x_pos = (start_x + i * dx + offset);
      particles[particle_index].y_pos = (start_y + j * dy);
      particles[particle_index].vx = (0.0f);
      particles[particle_index].vy = (0.0f);
      particle_index++;
    }
  }

  // if the lattice didn't fill every slot, spread the leftovers on a fine sub
  // lattice. they must not share a position: pushParticlesApart skips zero
  // distance pairs and coincident particles always sample identical grid
  // velocities, so a stack of them would stay fused forever
  int leftover_columns = (int)(available_width / (0.5f * particleRadius));
  if (leftover_columns < 1) {
    leftover_columns = 1;
  }

  int leftover_index = 0;
  while (particle_index < NUM_PARTICLES) {
    particles[particle_index].x_pos = start_x + (leftover_index % leftover_columns) * 0.5f * particleRadius;
    particles[particle_index].y_pos = start_y + (leftover_index / leftover_columns) * 0.5f * particleRadius;
    particles[particle_index].vx = (0.0f);
    particles[particle_index].vy = (0.0f);
    particle_index++;
    leftover_index++;
  }

  Serial.print("Particle radius: ");
  Serial.print(particleRadius * 1000.0f, 3);
  Serial.println(" mm");
  Serial.print("Particles arranged: ");
  Serial.print(particles_per_row);
  Serial.print(" x ");
  Serial.println(particles_per_col);
}

// function to map particles to led matrix and display
void visualizeParticles() {
  const float cell_size_x = PHYSICAL_WIDTH / GRID_SIZE_X;
  const float cell_size_y = PHYSICAL_HEIGHT / GRID_SIZE_Y;
  const float render_min_x = cell_size_x + particleRadius;
  const float render_min_y = cell_size_y + particleRadius;
  const float render_max_x = PHYSICAL_WIDTH - cell_size_x - particleRadius;
  const float render_max_y = PHYSICAL_HEIGHT - cell_size_y - particleRadius;
  const float led_scale_x = 7.0f / (render_max_x - render_min_x);
  const float led_scale_y = 7.0f / (render_max_y - render_min_y);

  memset(ledNextIntensity, 0, sizeof(ledNextIntensity));

  // Splat each particle into four LEDs instead of truncating to one LED.
  // This keeps lower particle counts from looking like hard cell jumps.
  for (int i = 0; i < NUM_PARTICLES; i++) {
    float fx = (particles[i].x_pos - render_min_x) * led_scale_x;
    float fy = (particles[i].y_pos - render_min_y) * led_scale_y;

    fx = utils::clamp(fx, 0.0f, 7.0f);
    fy = utils::clamp(fy, 0.0f, 7.0f);

    int x0 = (int)fx;
    int y0 = (int)fy;
    int x1 = (x0 < 7) ? x0 + 1 : x0;
    int y1 = (y0 < 7) ? y0 + 1 : y0;

    float tx = fx - x0;
    float ty = fy - y0;
    float sx = 1.0f - tx;
    float sy = 1.0f - ty;

    ledNextIntensity[y0 * 8 + x0] += sx * sy;
    ledNextIntensity[y0 * 8 + x1] += tx * sy;
    ledNextIntensity[y1 * 8 + x1] += tx * ty;
    ledNextIntensity[y1 * 8 + x0] += sx * ty;
  }

  // get current color and brightness from button handler
  uint8_t base_r, base_g, base_b;
  button.getCurrentColorRGB(&base_r, &base_g, &base_b);
  int brightness = button.getCurrentBrightness();

  // scale base color by brightness setting (0-255 range)
  // this gives us the maximum intensity for this brightness level
  uint8_t scaled_r = (base_r * brightness) / 255;
  uint8_t scaled_g = (base_g * brightness) / 255;
  uint8_t scaled_b = (base_b * brightness) / 255;

  // get current foam threshold
  float foam_threshold = button.getCurrentFoamThreshold();

  // wait for the previous frame to finish transmitting before touching pixels
  xSemaphoreTake(displayIdle, portMAX_DELAY);

  // turn on LEDs with scaled colors
  for (int i = 0; i < NUM_LEDS; i++) {
    float previous = ledIntensity[i] * LED_PERSISTENCE;
    float current = ledNextIntensity[i];
    ledIntensity[i] = (current > previous) ? current : previous;

    if (ledIntensity[i] > PARTICLE_THRESHOLD) {
      float amount = utils::clamp(ledIntensity[i] / (PARTICLE_THRESHOLD * 2.5f), 0.25f, 1.0f);
      matrix.setPixelColor(i, matrix.Color((uint8_t)(scaled_r * amount), (uint8_t)(scaled_g * amount),
                                           (uint8_t)(scaled_b * amount)));
    } else if (ledIntensity[i] >= foam_threshold) {
      uint8_t foam = (uint8_t)(0.3f * brightness);
      matrix.setPixelColor(i, matrix.Color(foam, foam, foam));
    } else {
      matrix.setPixelColor(i, matrix.Color(0, 0, 0));
    }
  }

  // hand the frame to the display task, which gives displayIdle back when done
  xTaskNotifyGive(displayTaskHandle);
}

// read accelerometer and update gravity direction
void updateGravityFromSensor() {
  float accelX, accelY, accelZ;

  // a short i2c read leaves these uninitialized, so keep the previous gravity
  // rather than flinging every particle with whatever was on the stack
  if (!utils::readQMI8658Accel(&accelX, &accelY, &accelZ)) {
    return;
  }

  // mappings based on your device orientation
  taskENTER_CRITICAL(&gravityLock);
  sensorGravityX = -accelY * GRAVITY_MAGNITUDE;
  sensorGravityY = accelX * GRAVITY_MAGNITUDE;
  taskEXIT_CRITICAL(&gravityLock);
}

// runs on core 0: transmits each finished frame, and keeps gravity fresh by
// polling the accelerometer every few ms in between, so the i2c read is off the
// simulation core and the value a frame picks up is at most a few ms old
void displayTask(void* parameters) {
  for (;;) {

    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(SENSOR_POLL_MS)) > 0) {

      matrix.show();
      xSemaphoreGive(displayIdle);

    }

    updateGravityFromSensor();

  }
}

// execute one complete flip timestep with profiling
void runFLIPStep() {
  unsigned long t0 = micros();

  // ===== STEP 1: INTEGRATE PARTICLES =====
  // apply gravity and update positions based on velocity
  for (int i = 0; i < NUM_PARTICLES; i++) {
    particles[i].addGravity(gravityX, gravityY);
    particles[i].updatePosition();
  }
  unsigned long t1 = micros();

  // ===== STEP 2: PUSH PARTICLES APART =====
  // prevent particles from clumping together
  grid.pushParticlesApart(particles, NUM_PARTICLES, SEPARATION_ITERATIONS);
  unsigned long t2 = micros();

  // ===== STEP 3-4: WALL COLLISIONS & CLASSIFY =====
  // clamp particles inside boundaries, then mark the cells they land in as liquid
  grid.handleCollisionsAndMarkLiquid(particles, NUM_PARTICLES);
  unsigned long t3 = micros();

  // ===== STEP 5-6: PREPARE GRID =====
  // zero out velocities and weight accumulators
  grid.clearVelocitiesAndWeights();
  unsigned long t4 = micros();

  // ===== STEP 7-9: TRANSFER P->G & NORMALIZE =====
  // each particle scatters its velocity to nearby grid points
  grid.transferVelocitiesToGrid(particles, NUM_PARTICLES);

  // divide accumulated velocities by accumulated weights
  grid.normalizeGridVelocities();

  // restore solid boundary velocities
  grid.restoreSolidCellVelocities();
  unsigned long t5 = micros();

  // ===== STEP 10-11: DENSITY =====
  // compute how many particles are in each cell (using bilinear weights)
  grid.updateParticleDensity(particles, NUM_PARTICLES);

  // save the velocities before forcingIncompressibility so we can calculate the
  // correct change in velocity for the FLIP update.
  grid.savePreviousVelocities();
  unsigned long t6 = micros();

  // ===== STEP 12: SOLVE FOR INCOMPRESSIBILITY =====
  // iteratively adjust velocities to minimize divergence
  grid.forcingIncompressibility();
  unsigned long t7 = micros();

  // ===== STEP 13: TRANSFER VELOCITIES FROM GRID TO PARTICLES =====
  // interpolate corrected grid velocities back to particles
  grid.transferVelocitiesToParticles(particles, NUM_PARTICLES);
  unsigned long t8 = micros();

  // Convert micros to milliseconds for display
  t_integrate = (t1 - t0) / 1000.0f;
  t_push = (t2 - t1) / 1000.0f;
  t_classify = (t3 - t2) / 1000.0f;
  t_grid_prep = (t4 - t3) / 1000.0f;
  t_p2g = (t5 - t4) / 1000.0f;
  t_density = (t6 - t5) / 1000.0f;
  t_solve = (t7 - t6) / 1000.0f;
  t_g2p = (t8 - t7) / 1000.0f;
}

void setup() {
  // initialize serial for debugging
  Serial.begin(115200);
  delay(1000);

  // the arduino core never brings up wifi or bluetooth unless asked, so there
  // is nothing to shut down here

  setCpuFrequencyMhz(240);

  Serial.println("\n\n================================");
  Serial.println("FLIP Fluid Simulation - ESP32-S3");
  Serial.println("================================\n");

  // initialize led matrix
  matrix.begin();
  matrix.clear();
  matrix.show();

  // initialize button handler
  // this loads saved settings from NVS
  Serial.println("Initializing button...");
  button.init();

  // initialize i2c for accelerometer
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  delay(100);

  // initialize qmi8658 accelerometer
  Serial.println("Initializing QMI8658 sensor...");
  if (!utils::initQMI8658()) {
    Serial.println("ERROR: QMI8658 initialization failed!");
    // show error pattern on matrix
    while (1) {
      matrix.clear();
      for (int i = 0; i < 8; i++) {
        matrix.setPixelColor(i * 9, matrix.Color(50, 0, 0));  // red diagonal
      }
      matrix.show();
      delay(500);
      matrix.clear();
      matrix.show();
      delay(500);
    }
  }
  Serial.println("QMI8658 initialized successfully!");

  // start the display task on core 0. from here on only that task touches the
  // matrix output and the i2c bus
  displayIdle = xSemaphoreCreateBinary();
  xSemaphoreGive(displayIdle);
  xTaskCreatePinnedToCore(displayTask, "display", 4096, nullptr, 2, &displayTaskHandle, 0);

  // initialize particles in starting formation
  // this also calculates particleRadius
  Serial.println("Initializing particles...");
  initializeParticles();
  Serial.print("Created ");
  Serial.print(NUM_PARTICLES);
  Serial.println(" particles");

  // allocate the per particle grid buffers: spatial hash, density and the
  // cached transfer stencils
  // must be called after particleRadius is calculated in initializeParticles()
  Serial.println("Initializing particle buffers...");
  grid.initParticleBuffers(NUM_PARTICLES, particleRadius);

  // initialize grid boundaries (walls) safely after boot
  grid.markCellWalls();

  // print configuration
  Serial.println("\n=== Configuration ===");
  Serial.print("Grid size: ");
  Serial.print(GRID_SIZE_X);
  Serial.print(" x ");
  Serial.println(GRID_SIZE_Y);
  Serial.print("Physical size: ");
  Serial.print(PHYSICAL_WIDTH * 1000.0f);
  Serial.print(" x ");
  Serial.print(PHYSICAL_HEIGHT * 1000.0f);
  Serial.println(" mm");
  Serial.print("Timestep: ");
  Serial.print(DELTA_T * 1000);
  Serial.println(" ms");
  Serial.print("Target FPS: ");
  Serial.println(1.0 / FRAME_INTERVAL);
  Serial.print("FLIP ratio: ");
  Serial.println(FLIP_RATIO);
  Serial.print("Incompressibility iterations: ");
  Serial.println(INCOMPRESSIBILITY_ITERATIONS);

  Serial.println("\n=== Starting simulation ===");

  // record start time for fixed timestep control
  lastStepTime = micros();
}

void loop() {
  // timed in microseconds so intervals that are not a whole millisecond stay exact
  unsigned long currentTime = micros();
  const unsigned long stepInterval = (unsigned long)(FRAME_INTERVAL * 1000000.0f);
  static unsigned long accumulatedTime = 0;
  const unsigned long maxFrameCatchup = stepInterval * 2;

  /* a button action saves to NVS, and a flash write stalls interrupts long enough
     to corrupt a WS2812 transmission in flight, so only poll the button while
     no show is running. debouncing is time based, skipping a poll costs nothing */
  if (xSemaphoreTake(displayIdle, 0) == pdTRUE) {

    button.update();
    xSemaphoreGive(displayIdle);

  }

  // only run simulation step when enough time has passed for fixed timestep
  accumulatedTime += currentTime - lastStepTime;
  lastStepTime = currentTime;
  if (accumulatedTime > maxFrameCatchup) {
    accumulatedTime = maxFrameCatchup;
  }

  if (accumulatedTime >= stepInterval) {
    accumulatedTime -= stepInterval;

    // pick up the latest gravity the display task read from the accelerometer
    taskENTER_CRITICAL(&gravityLock);
    gravityX = sensorGravityX;
    gravityY = sensorGravityY;
    taskEXIT_CRITICAL(&gravityLock);

    // execute one complete flip simulation step (with profiling internally)
    runFLIPStep();

    // visualize the results on led matrix
    unsigned long t_vis_start = micros();
    visualizeParticles();
    t_vis = (micros() - t_vis_start) / 1000.0f;

    // print debug info every second
    // kept to a single write: a dozen separate printfs over usb cdc stalled the
    // frame they landed on, showing up as a once per second stutter
    static unsigned long lastPrintTime = 0;
    if (currentTime - lastPrintTime > 1000000) {
      float total_ms = t_integrate + t_push + t_classify + t_grid_prep + t_p2g + t_density + t_solve + t_g2p + t_vis;
      float max_fps = 1000.0f / total_ms;  // Theoretical max FPS based on calc time

      Serial.printf(
          "%.2f ms (max %.0f fps) | integrate %.2f separate %.2f classify %.2f prep %.2f p2g %.2f density %.2f "
          "solve %.2f g2p %.2f visualize %.2f\n",
          total_ms, max_fps, t_integrate, t_push, t_classify, t_grid_prep, t_p2g, t_density, t_solve, t_g2p, t_vis);

      lastPrintTime = currentTime;
    }
  }
}
