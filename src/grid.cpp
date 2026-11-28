#include "grid.h"

Grid::Grid() {
  // allocate memory for arrays
  grid_vx = new float[num_cells];
  grid_vy = new float[num_cells];
  grid_previous_vx = new float[num_cells];
  grid_previous_vy = new float[num_cells];
  vx_weight_accumulator = new float[num_cells];
  vy_weight_accumulator = new float[num_cells];
  cell_type = new grid_cell_t[num_cells];
  cell_type_template = new grid_cell_t[num_cells];
  // set to nullptr so we can check if they're valid before using
  particle_density = nullptr;
  particle_rest_density = 0.0f;
  particle_radius = 0.0f;
  liquid_cell_ids = new int[num_cells];
  num_liquid_cells = 0;
  solver_cells = new SolverCell[num_cells];
  num_solver_cells = 0;
  p_num_x = 0;
  p_num_y = 0;
  p_inv_spacing = 0.0f;
  num_cell_particles = nullptr;
  first_cell_particle = nullptr;
  cell_particle_ids = nullptr;
  particle_cell_ids = nullptr;
  vx_stencils = nullptr;
  vy_stencils = nullptr;
  // zeroed so the unsampled faces below the neighbour offset read as invalid
  vx_face_valid = new float[num_cells]();
  vy_face_valid = new float[num_cells]();
  vx_face_flip = new float[num_cells]();
  vy_face_flip = new float[num_cells]();
  wall_vx_faces = new int[num_cells];
  wall_vy_faces = new int[num_cells];
  num_wall_vx_faces = 0;
  num_wall_vy_faces = 0;

  // initialize velocities to zero
  for (int i = 0; i < num_cells; i++) {
    grid_vx[i] = 0.0f;
    grid_vy[i] = 0.0f;
    grid_previous_vx[i] = 0.0f;
    grid_previous_vy[i] = 0.0f;
  }
}

void Grid::markCellWalls() {
  // reset all to air
  for (int i = 0; i < num_cells; i++) {
    cell_type[i] = grid_cell_t::CELL_AIR;
  }

  // left wall (i = 0)
  for (int j = 0; j < size_y; j++) {
    cell_type[0 * size_y + j] = grid_cell_t::CELL_WALL;
  }

  // right wall (i = size_x - 1)
  for (int j = 0; j < size_y; j++) {
    cell_type[(size_x - 1) * size_y + j] = grid_cell_t::CELL_WALL;
  }

  // bottom wall (j = 0)
  for (int i = 0; i < size_x; i++) {
    cell_type[i * size_y + 0] = grid_cell_t::CELL_WALL;
  }

  // top wall (j = size_y - 1) -n
  for (int i = 0; i < size_x; i++) {
    cell_type[i * size_y + (size_y - 1)] = grid_cell_t::CELL_WALL;
  }

  // keep a pristine copy so each frame can reset to air with a single copy
  // instead of walking every cell and testing it for being a wall
  memcpy(cell_type_template, cell_type, num_cells * sizeof(grid_cell_t));

  // walls never move, so the faces touching them are fixed too. a vx face sits
  // between cell (i-1,j) and cell (i,j), a vy face between (i,j-1) and (i,j)
  num_wall_vx_faces = 0;
  num_wall_vy_faces = 0;

  for (int i = 0; i < size_x; i++) {

    for (int j = 0; j < size_y; j++) {

      int index = i * size_y + j;
      bool is_solid = (cell_type[index] == grid_cell_t::CELL_WALL);
      bool left_is_solid = (i > 0 && cell_type[index - size_y] == grid_cell_t::CELL_WALL);
      bool bottom_is_solid = (j > 0 && cell_type[index - 1] == grid_cell_t::CELL_WALL);

      if (is_solid || left_is_solid) {

        wall_vx_faces[num_wall_vx_faces++] = index;

      }

      if (is_solid || bottom_is_solid) {

        wall_vy_faces[num_wall_vy_faces++] = index;

      }

    }

  }
}

// save previous velocities to compute change in FLIP
void Grid::savePreviousVelocities() {
  memcpy(grid_previous_vx, grid_vx, num_cells * sizeof(float));
  memcpy(grid_previous_vy, grid_vy, num_cells * sizeof(float));
}

void Grid::clearVelocitiesAndWeights() {
  // 0.0f is all zero bits, so memset is a valid way to clear a float array
  memset(grid_vx, 0, num_cells * sizeof(float));
  memset(grid_vy, 0, num_cells * sizeof(float));
  memset(vx_weight_accumulator, 0, num_cells * sizeof(float));
  memset(vy_weight_accumulator, 0, num_cells * sizeof(float));
}

// clamps every particle back inside the walls and rebuilds the cell types in one
// pass. collisions never read cell types and marking only reads the particle's
// own position, so the two loops fuse without changing anything
void Grid::handleCollisionsAndMarkLiquid(Particle* particles, int num_particles) {
  // reset all non wall cells to air and start a fresh liquid cell list
  num_liquid_cells = 0;
  memcpy(cell_type, cell_type_template, num_cells * sizeof(grid_cell_t));

  // boundaries: one cell inward from walls
  float min_x = cell_size + particle_radius;
  float max_x = (size_x - 1) * cell_size - particle_radius;
  float min_y = cell_size + particle_radius;
  float max_y = (size_y - 1) * cell_size - particle_radius;

  for (int i = 0; i < num_particles; i++) {
    float x = particles[i].x_pos;
    float y = particles[i].y_pos;
    float vx = particles[i].vx;
    float vy = particles[i].vy;

    // bounce off the wall with RESTITUTION_FACTOR * velocity
    // FRICTION_FACTOR slows particles in direction of wall
    // the velocity is only reflected when it actually points into the wall.
    // pushParticlesApart can shove a particle past the boundary while its velocity
    // already points back inward, and reflecting that would aim it at the wall again

    // check left wall
    if (x < min_x) {
      x = min_x;
      if (vx < 0.0f) {
        vx = -vx * RESTITUTION_FACTOR;  // bounce instead of stick
      }
      vy = vy * FRICTION_FACTOR;  // apply friction to sliding
    }
    // check right wall
    if (x > max_x) {
      x = max_x;
      if (vx > 0.0f) {
        vx = -vx * RESTITUTION_FACTOR;
      }
      vy = vy * FRICTION_FACTOR;
    }
    // check bottom wall
    if (y < min_y) {
      y = min_y;
      if (vy < 0.0f) {
        vy = -vy * RESTITUTION_FACTOR;
      }
      vx = vx * FRICTION_FACTOR;
    }
    // check top wall
    if (y > max_y) {
      y = max_y;
      if (vy > 0.0f) {
        vy = -vy * RESTITUTION_FACTOR;
      }
      vx = vx * FRICTION_FACTOR;
    }

    particles[i].x_pos = x;
    particles[i].y_pos = y;
    particles[i].vx = vx;
    particles[i].vy = vy;

    // mark the cell holding this particle as liquid, clamped to the interior
    int cell_i = utils::clamp((int)(x * inv_cell_size), 1, size_x - 2);
    int cell_j = utils::clamp((int)(y * inv_cell_size), 1, size_y - 2);

    int cell_1d_index = cell_i * size_y + cell_j;
    if (cell_type[cell_1d_index] == grid_cell_t::CELL_AIR) {
      liquid_cell_ids[num_liquid_cells++] = cell_1d_index;
    }
    cell_type[cell_1d_index] = grid_cell_t::CELL_LIQUID;
  }
}

void Grid::restoreSolidCellVelocities() {
  // after transferring velocities from particles to grid, some velocity
  // may have been scattered onto faces adjacent to solid cells
  // this resets those velocities to preserve boundary conditions.
  /* these faces always hold zero between frames: the solver's wall factors are
     zero on them and nothing else writes them, so zero is the value to restore */
  for (int face = 0; face < num_wall_vx_faces; face++) {

    grid_vx[wall_vx_faces[face]] = 0.0f;

  }

  for (int face = 0; face < num_wall_vy_faces; face++) {

    grid_vy[wall_vy_faces[face]] = 0.0f;

  }
}

// computes the four cell bilinear stencil for one staggered velocity sample.
// pos_x/pos_y must already be shifted into that velocity component coordinates
inline Grid::TransferStencil Grid::computeTransferStencil(float pos_x, float pos_y) const {
  // clamp sample position to safe range (one cell away from boundaries)
  pos_x = utils::clamp(pos_x, cell_size, (size_x - 1) * cell_size);
  pos_y = utils::clamp(pos_y, cell_size, (size_y - 1) * cell_size);

  // determine which cell of the staggered velocity grid, clamped so that
  // stepping one cell right or up never leaves the array
  int cell_i = utils::clamp((int)(pos_x * inv_cell_size), 0, size_x - 2);
  int cell_j = utils::clamp((int)(pos_y * inv_cell_size), 0, size_y - 2);

  // normalized position inside that cell
  float tx = (pos_x - cell_i * cell_size) * inv_cell_size;
  float ty = (pos_y - cell_j * cell_size) * inv_cell_size;
  float sx = 1.0f - tx;
  float sy = 1.0f - ty;

  TransferStencil stencil;
  stencil.base_index = cell_i * size_y + cell_j;
  stencil.weight_00 = sx * sy;
  stencil.weight_10 = tx * sy;
  stencil.weight_11 = tx * ty;
  stencil.weight_01 = sx * ty;

  return stencil;
}

// scatters every particle velocity onto the staggered grid and caches the
// stencils so transferVelocitiesToParticles can reuse them
void Grid::transferVelocitiesToGrid(Particle* particles, int num_particles) {
  float half_cell = cell_size * 0.5f;

  for (int i = 0; i < num_particles; i++) {
    float px = particles[i].x_pos;
    float py = particles[i].y_pos;
    float p_vx = particles[i].vx;
    float p_vy = particles[i].vy;

    // vx samples live at the centers of the vertical cell faces, so shift the
    // particle down half a cell to land in their coordinate system
    TransferStencil vx_stencil = computeTransferStencil(px, py - half_cell);
    vx_stencils[i] = vx_stencil;

    int vx_index_00 = vx_stencil.base_index;
    int vx_index_10 = vx_index_00 + size_y;
    int vx_index_11 = vx_index_00 + size_y + 1;
    int vx_index_01 = vx_index_00 + 1;

    grid_vx[vx_index_00] += vx_stencil.weight_00 * p_vx;
    grid_vx[vx_index_10] += vx_stencil.weight_10 * p_vx;
    grid_vx[vx_index_11] += vx_stencil.weight_11 * p_vx;
    grid_vx[vx_index_01] += vx_stencil.weight_01 * p_vx;

    vx_weight_accumulator[vx_index_00] += vx_stencil.weight_00;
    vx_weight_accumulator[vx_index_10] += vx_stencil.weight_10;
    vx_weight_accumulator[vx_index_11] += vx_stencil.weight_11;
    vx_weight_accumulator[vx_index_01] += vx_stencil.weight_01;

    // vy samples live at the centers of the horizontal cell faces, so shift the
    // particle left half a cell instead
    TransferStencil vy_stencil = computeTransferStencil(px - half_cell, py);
    vy_stencils[i] = vy_stencil;

    int vy_index_00 = vy_stencil.base_index;
    int vy_index_10 = vy_index_00 + size_y;
    int vy_index_11 = vy_index_00 + size_y + 1;
    int vy_index_01 = vy_index_00 + 1;

    grid_vy[vy_index_00] += vy_stencil.weight_00 * p_vy;
    grid_vy[vy_index_10] += vy_stencil.weight_10 * p_vy;
    grid_vy[vy_index_11] += vy_stencil.weight_11 * p_vy;
    grid_vy[vy_index_01] += vy_stencil.weight_01 * p_vy;

    vy_weight_accumulator[vy_index_00] += vy_stencil.weight_00;
    vy_weight_accumulator[vy_index_10] += vy_stencil.weight_10;
    vy_weight_accumulator[vy_index_11] += vy_stencil.weight_11;
    vy_weight_accumulator[vy_index_01] += vy_stencil.weight_01;
  }
}

// normalize cell corner velocities dividing by the weight accumualtor
// once per cell on every cell that had a particle contributing
void Grid::normalizeGridVelocities() {


  for (int i = 0; i < num_cells; i++) {
    // only divide if some particle contributed to this cell
    if (vx_weight_accumulator[i] > 0.0f) {
      grid_vx[i] = grid_vx[i] / vx_weight_accumulator[i];
    }
    if (vy_weight_accumulator[i] > 0.0f) {
      grid_vy[i] = grid_vy[i] / vy_weight_accumulator[i];
    }
  }
}

// builds the per cell solver coefficients that stay fixed for the whole solve.
// cell types and densities are frozen once the solver starts, so the wall
// coefficients, their sum, and the density correction only need computing once
// instead of once per cell per iteration
void Grid::prepareSolverCells() {
  bool has_density = (particle_density != nullptr && particle_rest_density > 0.0f);

  num_solver_cells = 0;

  for (int cell = 0; cell < num_liquid_cells; cell++) {
    int index_i_j = liquid_cell_ids[cell];

    // s = 1 if not wall, 0 if wall
    float s_iplus1_j = (cell_type[index_i_j + size_y] != grid_cell_t::CELL_WALL) ? 1.0f : 0.0f;
    float s_iminus1_j = (cell_type[index_i_j - size_y] != grid_cell_t::CELL_WALL) ? 1.0f : 0.0f;
    float s_i_jplus1 = (cell_type[index_i_j + 1] != grid_cell_t::CELL_WALL) ? 1.0f : 0.0f;
    float s_i_jminus1 = (cell_type[index_i_j - 1] != grid_cell_t::CELL_WALL) ? 1.0f : 0.0f;

    float sum_s = s_iplus1_j + s_iminus1_j + s_i_jplus1 + s_i_jminus1;

    // walled in on all four sides, there is nowhere to push the flow
    if (sum_s == 0.0f) {
      continue;
    }

    // fold the overrelaxation and the division into the per face factors
    float scale = OVERRELAXATION / sum_s;

    SolverCell& solver_cell = solver_cells[num_solver_cells++];
    solver_cell.index = index_i_j;
    solver_cell.factor_left = s_iminus1_j * scale;
    solver_cell.factor_right = s_iplus1_j * scale;
    solver_cell.factor_down = s_i_jminus1 * scale;
    solver_cell.factor_up = s_i_jplus1 * scale;

    // drift compensation: if local density is higher than rest density,
    // add extra divergence to push particles apart and prevent volume loss
    solver_cell.divergence_offset = 0.0f;
    if (has_density) {
      float compression = particle_density[index_i_j] - particle_rest_density;
      if (compression > 0.0f) {
        solver_cell.divergence_offset = -K_FACTOR * compression;
      }
    }
  }
}

void Grid::forcingIncompressibility() {
  prepareSolverCells();

  for (int iter = 0; iter < INCOMPRESSIBILITY_ITERATIONS; iter++) {
    for (int cell = 0; cell < num_solver_cells; cell++) {
      const SolverCell& solver_cell = solver_cells[cell];

      int index_i_j = solver_cell.index;
      int index_iplus1_j = index_i_j + size_y;
      int index_i_jplus1 = index_i_j + 1;

      // velocity divergence (how much flow is leaving the cell), already
      // carrying the density correction
      float divergence = grid_vx[index_iplus1_j] - grid_vx[index_i_j] + grid_vy[index_i_jplus1] - grid_vy[index_i_j] +
                         solver_cell.divergence_offset;

      grid_vx[index_i_j] += divergence * solver_cell.factor_left;
      grid_vx[index_iplus1_j] -= divergence * solver_cell.factor_right;
      grid_vy[index_i_j] += divergence * solver_cell.factor_down;
      grid_vy[index_i_jplus1] -= divergence * solver_cell.factor_up;
    }
  }
}

// fills the per face tables the grid to particle pass samples from.
// neighbor_offset steps to the cell on the far side of the face
void Grid::prepareFaceSamples(const float* grid_velocity, const float* grid_previous_velocity, int neighbor_offset,
                              float* face_valid, float* face_flip) const {
  // the faces below neighbor_offset are never sampled, stencils start at cell 1
  for (int index = neighbor_offset; index < num_cells; index++) {

    // a sample is valid if at least one of the two cells it borders is not air.
    // if both are air then no fluid ever contributed to it
    float valid = (cell_type[index] != grid_cell_t::CELL_AIR ||
                   cell_type[index - neighbor_offset] != grid_cell_t::CELL_AIR)
                      ? 1.0f
                      : 0.0f;

    /* pic and flip share the same weights and normalization, so the blend
       (1 - r) * pic + r * (particle + correction) folds to
       sum(w * (v - r * v_previous)) / sum(w) + r * particle
       and only this one per face term needs interpolating */
    face_valid[index] = valid;
    face_flip[index] = valid * (grid_velocity[index] - FLIP_RATIO * grid_previous_velocity[index]);

  }
}

// interpolates one velocity component back to a particle and blends pic with flip
inline float Grid::sampleComponentToParticle(const TransferStencil& stencil, const float* face_valid,
                                             const float* face_flip, float particle_velocity) const {
  int index_00 = stencil.base_index;
  int index_10 = index_00 + size_y;
  int index_11 = index_00 + size_y + 1;
  int index_01 = index_00 + 1;

  // invalid samples are dropped, so the remaining weights no longer sum to one
  float valid_weight_sum = stencil.weight_00 * face_valid[index_00] + stencil.weight_10 * face_valid[index_10] +
                           stencil.weight_11 * face_valid[index_11] + stencil.weight_01 * face_valid[index_01];

  // nothing to interpolate from, particle keeps its current velocity
  if (valid_weight_sum <= 0.0f) {

    return particle_velocity;

  }

  float blended = stencil.weight_00 * face_flip[index_00] + stencil.weight_10 * face_flip[index_10] +
                  stencil.weight_11 * face_flip[index_11] + stencil.weight_01 * face_flip[index_01];

  return blended / valid_weight_sum + FLIP_RATIO * particle_velocity;
}

// interpolates the corrected grid velocities back onto the particles, reusing the
// stencils cached during the particle to grid pass
void Grid::transferVelocitiesToParticles(Particle* particles, int num_particles) {
  // vx samples sit on vertical faces between cell (i-1,j) and cell (i,j), so in
  // this column major layout the neighbouring cell is one column back
  prepareFaceSamples(grid_vx, grid_previous_vx, size_y, vx_face_valid, vx_face_flip);
  // vy samples sit on horizontal faces between cell (i,j-1) and cell (i,j)
  prepareFaceSamples(grid_vy, grid_previous_vy, 1, vy_face_valid, vy_face_flip);

  for (int i = 0; i < num_particles; i++) {

    particles[i].vx = sampleComponentToParticle(vx_stencils[i], vx_face_valid, vx_face_flip, particles[i].vx);
    particles[i].vy = sampleComponentToParticle(vy_stencils[i], vy_face_valid, vy_face_flip, particles[i].vy);

  }
}

void Grid::initParticleBuffers(int max_particles, float p_radius) {
  // the spatial hash grid is separate from the velocity grid
  // it uses spacing of 2.2 * particle_radius so particles that could
  // potentially collide (distance < 2 * radius) are in same or adjacent cells

  particle_radius = p_radius;
  p_inv_spacing = 1.0f / (2.2f * particle_radius);

  // calculate dimensions of particle grid based on physical size
  p_num_x = (int)(PHYSICAL_WIDTH * p_inv_spacing) + 1;
  p_num_y = (int)(PHYSICAL_HEIGHT * p_inv_spacing) + 1;
  int p_num_cells = p_num_x * p_num_y;

  // allocate arrays for spatial hashing
  num_cell_particles = new int[p_num_cells];
  first_cell_particle = new int[p_num_cells + 1];  // +1 for guard element
  cell_particle_ids = new int[max_particles];
  particle_cell_ids = new int[max_particles];

  // allocate particle density array (same size as velocity grid)
  particle_density = new float[num_cells];
  particle_rest_density = 0.0f;

  // bilinear stencils shared between the two velocity transfer passes
  vx_stencils = new TransferStencil[max_particles];
  vy_stencils = new TransferStencil[max_particles];
}

void Grid::pushParticlesApart(Particle* particles, int num_particles, int num_iterations) {
  // this function prevents particles from clumping together
  // it uses spatial hashing to efficiently find nearby particles
  // then pushes apart any pair closer than 2 * particle_radius

  int p_num_cells = p_num_x * p_num_y;

  // *** step 1: count particles per cell ***

  memset(num_cell_particles, 0, p_num_cells * sizeof(int));

  for (int i = 0; i < num_particles; i++) {
    float x = particles[i].x_pos;
    float y = particles[i].y_pos;

    // find which cell this particle belongs to in the spatial hash grid.
    // cached because step 3 needs the same value and positions do not move
    // in between
    int xi = utils::clamp((int)(x * p_inv_spacing), 0, p_num_x - 1);
    int yi = utils::clamp((int)(y * p_inv_spacing), 0, p_num_y - 1);
    int cell_nr = xi * p_num_y + yi;

    particle_cell_ids[i] = cell_nr;
    num_cell_particles[cell_nr]++;
  }

  // *** step 2: compute partial sums to get starting indices ***

  // after this, first_cell_particle[i] will point to where cell i's
  // particles END in the cell_particle_ids array (we fill backwards)
  int first = 0;
  for (int i = 0; i < p_num_cells; i++) {
    first += num_cell_particles[i];
    first_cell_particle[i] = first;
  }
  first_cell_particle[p_num_cells] = first;  // guard element

  // *** step 3: fill particles into cells (backwards) ***

  for (int i = 0; i < num_particles; i++) {
    int cell_nr = particle_cell_ids[i];

    // decrement first pointer and store particle id there
    first_cell_particle[cell_nr]--;
    cell_particle_ids[first_cell_particle[cell_nr]] = i;
  }

  // *** step 4: push particles apart ***

  float min_dist = 2.0f * particle_radius;
  float min_dist_squared = min_dist * min_dist;

  // local copies so the inner loop keeps them in registers
  const float inv_spacing = p_inv_spacing;
  const int num_x = p_num_x;
  const int num_y = p_num_y;
  const int* cell_starts = first_cell_particle;
  const int* sorted_ids = cell_particle_ids;

  for (int iter = 0; iter < num_iterations; iter++) {

    for (int i = 0; i < num_particles; i++) {

      float px = particles[i].x_pos;
      float py = particles[i].y_pos;

      // find which cell this particle is in
      int pxi = (int)(px * inv_spacing);
      int pyi = (int)(py * inv_spacing);

      // check this cell and all 8 neighbors (3x3 region)
      int x0 = (pxi - 1 > 0) ? pxi - 1 : 0;
      int y0 = (pyi - 1 > 0) ? pyi - 1 : 0;
      int x1 = (pxi + 1 < num_x - 1) ? pxi + 1 : num_x - 1;
      int y1 = (pyi + 1 < num_y - 1) ? pyi + 1 : num_y - 1;

      // cells y0..y1 of one column sit next to each other in the sorted id list,
      // so each column is a single contiguous run
      for (int xi = x0; (xi <= x1) && (y0 <= y1); xi++) {

        int first_idx = cell_starts[xi * num_y + y0];
        int last_idx = cell_starts[xi * num_y + y1 + 1];

        for (int j = first_idx; j < last_idx; j++) {

          int id = sorted_ids[j];

          // symmetric check: skip if we've already handled this pair, which
          // also skips the particle itself. when we processed particle 'id'
          // we already pushed it away from 'i'
          if (id <= i) {

            continue;

          }

          float qx = particles[id].x_pos;
          float qy = particles[id].y_pos;

          // vector from particle i to particle id
          float dx = qx - px;
          float dy = qy - py;
          float dist_squared = dx * dx + dy * dy;

          // skip if too far apart or exactly overlapping
          if (dist_squared > min_dist_squared || dist_squared == 0.0f) {

            continue;

          }

          // compute actual distance and push amount
          // use quakeii fast inverse sqrt to avoid expensive sqrt and division
          float invDist = utils::fastInvSqrt(dist_squared);
          float push = 0.5f * (min_dist * invDist - 1.0f);

          // scale the direction vector by push amount
          dx *= push;
          dy *= push;

          // push particles apart (each moves half the overlap distance).
          // particle i stays in px/py and is written back once below, which is
          // safe because id > i so this loop never stores to particle i
          px = px - dx;
          py = py - dy;
          particles[id].x_pos = (qx + dx);
          particles[id].y_pos = (qy + dy);

        }

      }

      particles[i].x_pos = px;
      particles[i].y_pos = py;

    }

  }
}

void Grid::updateParticleDensity(Particle* particles, int num_particles) {
  // this function computes how many particles are in each cell
  // using bilinear interpolation (same as velocity transfer)
  // the result is used for drift compensation in incompressibility solver

  float half_cell = 0.5f * cell_size;  // density samples sit at cell centers
  float max_pos_x = (size_x - 1) * cell_size;
  float max_pos_y = (size_y - 1) * cell_size;
  int max_cell_i = size_x - 2;
  int max_cell_j = size_y - 2;

  // clear density array
  for (int i = 0; i < num_cells; i++) {
    particle_density[i] = 0.0f;
  }

  // scatter particle contributions to grid using bilinear weights
  for (int i = 0; i < num_particles; i++) {
    // clamp position to valid range
    float x = utils::clamp(particles[i].x_pos, cell_size, max_pos_x);
    float y = utils::clamp(particles[i].y_pos, cell_size, max_pos_y);

    // find cell indices, shifted by half a cell because density is at cell centers
    int x0 = (int)((x - half_cell) * inv_cell_size);
    float tx = ((x - half_cell) - x0 * cell_size) * inv_cell_size;  // fractional position in cell
    int x1 = (x0 + 1 < max_cell_i) ? x0 + 1 : max_cell_i;

    int y0 = (int)((y - half_cell) * inv_cell_size);
    float ty = ((y - half_cell) - y0 * cell_size) * inv_cell_size;
    int y1 = (y0 + 1 < max_cell_j) ? y0 + 1 : max_cell_j;

    // bilinear weights
    float sx = 1.0f - tx;
    float sy = 1.0f - ty;

    // add weighted contribution to four surrounding cells. the clamps above
    // already keep every index inside the grid, so no bounds check is needed
    particle_density[x0 * size_y + y0] += sx * sy;
    particle_density[x1 * size_y + y0] += tx * sy;
    particle_density[x1 * size_y + y1] += tx * ty;
    particle_density[x0 * size_y + y1] += sx * ty;
  }

  // compute rest density on first call (when it's still zero)
  // this is the average density across all fluid cells
  if (particle_rest_density == 0.0f) {
    float sum = 0.0f;
    int num_fluid_cells = 0;

    for (int i = 0; i < num_cells; i++) {
      if (cell_type[i] == grid_cell_t::CELL_LIQUID) {
        sum += particle_density[i];
        num_fluid_cells++;
      }
    }

    if (num_fluid_cells > 0) {
      particle_rest_density = sum / num_fluid_cells;
    }
  }
}
