#ifndef GRID_H
#define GRID_H

#include "config.h"
#include "particle.h"
#include "utils.h"

// grid cell types
// backed by a byte rather than the default int: the solver and the grid to
// particle transfer read this array constantly, so a quarter of the memory
// traffic is worth having
enum class grid_cell_t : uint8_t { CELL_LIQUID, CELL_AIR, CELL_WALL };

class Grid {
 private:
  // the four cell bilinear stencil for one staggered velocity sample. only the
  // bottom left index is stored, the other three are one step right, up, or both
  struct TransferStencil {
    int base_index;
    float weight_00;  // bottom left
    float weight_10;  // bottom right
    float weight_11;  // top right
    float weight_01;  // top left
  };

  // one liquid cell with its solver coefficients already folded together. the
  // wall coefficients and the density correction depend only on cell types and
  // densities, neither of which changes while the solver iterates
  struct SolverCell {
    int index;
    float divergence_offset;  // drift compensation for a cell denser than rest
    float factor_left;        // OVERRELAXATION * s / sum_s, per face
    float factor_right;
    float factor_down;
    float factor_up;
  };

  // the grid shape is fixed by config.h, so these are compile time constants
  // the hot loops can fold into their index math
  static constexpr int size_x = GRID_SIZE_X;
  static constexpr int size_y = GRID_SIZE_Y;
  static constexpr int num_cells = size_x * size_y;
  static constexpr float cell_size = (PHYSICAL_WIDTH / GRID_SIZE_X > PHYSICAL_HEIGHT / GRID_SIZE_Y)
                                         ? PHYSICAL_WIDTH / GRID_SIZE_X
                                         : PHYSICAL_HEIGHT / GRID_SIZE_Y;
  static constexpr float inv_cell_size = 1.0f / cell_size;

  // vx and vy faces that touch a wall cell, built once from the wall layout
  int* wall_vx_faces;
  int* wall_vy_faces;
  int num_wall_vx_faces;
  int num_wall_vy_faces;

  float* grid_vx;           // array of vx in cell boundaries
  float* grid_vy;           // array of vy in cell boundaries
  float* grid_previous_vx;  // array of previous vx
  float* grid_previous_vy;  // array of previous vy
  // weight accumulators used in particle to grid velocity transfer
  float* vx_weight_accumulator;  // weight accumulators for vx transfer
  float* vy_weight_accumulator;  // weight accumulators for vy transfer
  grid_cell_t* cell_type;           // array of types of cell of grid
  grid_cell_t* cell_type_template;  // walls in place, everything else air, copied in each frame

  // particle spatial hash grid (for pushing particles apart)
  int p_num_x;               // number of cells in particle grid x
  int p_num_y;               // number of cells in particle grid y
  float p_inv_spacing;       // 1.0 / (2.2 * particle_radius)
  int* num_cell_particles;   // count of particles per cell
  int* first_cell_particle;  // starting index for each cell in particle list
  int* cell_particle_ids;    // flat list of particle indices sorted by cell
  int* particle_cell_ids;    // spatial hash cell of each particle, computed once per rebuild

  // particle density tracking (for drift compensation)
  float* particle_density;      // density of particles per cell
  float particle_rest_density;  // average density at rest (computed once)
  float particle_radius;        // radius of particles
  int* liquid_cell_ids;         // compact list of liquid cells for solver iteration
  int num_liquid_cells;

  SolverCell* solver_cells;  // liquid cells with precomputed solver coefficients
  int num_solver_cells;

  // bilinear stencils cached by the particle to grid transfer. particles do not
  // move between that pass and the grid to particle pass, so the stencils are
  // identical and the second pass reuses them instead of recomputing
  TransferStencil* vx_stencils;
  TransferStencil* vy_stencils;

  // per face tables for the grid to particle pass: 1 or 0 for whether the face
  // borders any non air cell, and that flag times (v - FLIP_RATIO * v_previous)
  float* vx_face_valid;
  float* vy_face_valid;
  float* vx_face_flip;
  float* vy_face_flip;

  void prepareSolverCells();
  TransferStencil computeTransferStencil(float pos_x, float pos_y) const;
  void prepareFaceSamples(const float* grid_velocity, const float* grid_previous_velocity, int neighbor_offset,
                          float* face_valid, float* face_flip) const;
  float sampleComponentToParticle(const TransferStencil& stencil, const float* face_valid, const float* face_flip,
                                  float particle_velocity) const;

 public:
  Grid();

  void markCellWalls();
  void savePreviousVelocities();
  void clearVelocitiesAndWeights();
  void initParticleBuffers(int max_particles, float particle_radius);
  void pushParticlesApart(Particle* particles, int num_particles, int num_iterations);
  void updateParticleDensity(Particle* particles, int num_particles);

  void handleCollisionsAndMarkLiquid(Particle* particles, int num_particles);

  void transferVelocitiesToGrid(Particle* particles, int num_particles);
  void normalizeGridVelocities();
  void restoreSolidCellVelocities();

  void forcingIncompressibility();

  void transferVelocitiesToParticles(Particle* particles, int num_particles);
};

#endif
