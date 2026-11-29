// config.h
#ifndef CONFIG_H
#define CONFIG_H

#include <Adafruit_NeoPixel.h>
#include <Arduino.h>
#include <Wire.h>

// LED Matrix Configuration
#define LED_PIN 14
#define NUM_LEDS 64
//#define BRIGHTNESS 5 configurable in button

// QMI8658 Configuration
#define QMI8658_ADDR 0x6B
#define SDA_PIN 11
#define SCL_PIN 12

// QMI8658 Registers
#define QMI8658_WHO_AM_I 0x00
#define QMI8658_CTRL1 0x02
#define QMI8658_CTRL2 0x03
#define QMI8658_CTRL3 0x04
#define QMI8658_CTRL7 0x08
#define QMI8658_ACC_X_L 0x35
//#define QMI8658_GYR_X_L 0x3B
//#define QMI8658_TEMP_L 0x33

//button
#define BUTTON_PIN 5

// timing thresholds in milliseconds
#define DEBOUNCE_TIME 25
#define LONG_PRESS_THRESHOLD 600
#define DOUBLE_TAP_WINDOW 250

// NVS namespace for storing settings
#define NVS_NAMESPACE "fluid_settings"
#define NVS_KEY_COLOR "color"
#define NVS_KEY_BRIGHTNESS "brightness"
#define NVS_KEY_FOAM "foam"

//------simulation constants------

// general
#define GRAVITY_MAGNITUDE 9.81f                      // scale on the accelerometer reading, 1g of tilt gives a quarter of this
#define FRAME_INTERVAL 0.010f                        // real time between frames (100 fps)
#define SPEED_MULTIPLIER 1.7f                        // adjust this to control speed
#define DELTA_T (FRAME_INTERVAL * SPEED_MULTIPLIER)  // physics timestep

/* factors applied once per frame are given as their value per
   TUNED_FRAME_INTERVAL and rescaled to the real frame interval, so their effect
   per second does not depend on the frame rate. powf of constants folds at
   compile time */
#define TUNED_FRAME_INTERVAL 0.023f
#define PER_FRAME(factor_at_tuned_interval) powf((factor_at_tuned_interval), FRAME_INTERVAL / TUNED_FRAME_INTERVAL)

#define FLIP_RATIO PER_FRAME(0.99f)                  // flip vs pic ratio
#define INCOMPRESSIBILITY_ITERATIONS 15              // number of incompressibility iterations
#define OVERRELAXATION 1.9f                          // overrelaxation factor to speed up convergence
#define K_FACTOR 3.0f                                // stiffness factor for density correction

// particles
#define NUM_PARTICLES 400  // number of fluid particles
#define SEPARATION_ITERATIONS 1  // particle push apart passes per frame
#define RESTITUTION_FACTOR 0.2f//percentaje of velocity perserved when bouncing off a wall
#define FRICTION_FACTOR PER_FRAME(0.5f) // percentaje of conserved velocity in direction of wall

// grid
#define GRID_SIZE_X 20  // grid cells in x direction
#define GRID_SIZE_Y 20 // grid cells in y direction

// physical dimensions of led matrix in meters
#define PHYSICAL_WIDTH 0.5f
#define PHYSICAL_HEIGHT 0.5f

// visualization
#define PARTICLE_THRESHOLD 2.0f
#define LED_PERSISTENCE PER_FRAME(0.60f)  // display decay per frame
//#define PARTICLE_THRESHOLD_FOAM 5.0f  configurable with the button

#endif
