#pragma once

#include <string>
#include <vector>
#include <optional>
#include <cmath>

#include <grid_map_core/grid_map_core.hpp>

namespace obstacle_avoidance
{

// ---------------------------------------------------------------------------
// Traversability scoring thresholds (all tunable via ROS params)
// ---------------------------------------------------------------------------
struct TraversabilityConfig
{
  // Slope
  double slope_ok_deg   = 20.0;   // full score below this
  double slope_bad_deg  = 40.0;   // zero score above this

  // Step height
  double step_ok_m   = 0.10;     // full score below this
  double step_bad_m  = 0.25;     // zero score above this

  // Roughness (local Z variance)
  double rough_ok_m2  = 0.01;    // full score below this
  double rough_bad_m2 = 0.05;    // zero score above this

  // Combined threshold — cells below this are "obstacles"
  double obstacle_threshold = 0.3;

  // Robot inflation radius (metres) for occupancy grid
  double robot_radius = 0.35;
};

// ---------------------------------------------------------------------------
// Grid layer names — shared constants used by all nodes
// ---------------------------------------------------------------------------
namespace layers
{
  constexpr char MIN_Z[]          = "min_z";
  constexpr char MAX_Z[]          = "max_z";
  constexpr char HEIGHT[]         = "height";      // max_z - min_z (step height)
  constexpr char SLOPE[]          = "slope";       // degrees
  constexpr char ROUGHNESS[]      = "roughness";   // Z variance
  constexpr char TRAVERSABILITY[] = "traversability";
  constexpr char POINT_COUNT[]    = "point_count";
}  // namespace layers

// ---------------------------------------------------------------------------
// Utility: linear interpolation clamped to [0, 1]
// ---------------------------------------------------------------------------
inline double linear_score(double value, double ok, double bad)
{
  if (ok < bad) {
    // lower is better (e.g. slope, step height)
    if (value <= ok)  return 1.0;
    if (value >= bad) return 0.0;
    return 1.0 - (value - ok) / (bad - ok);
  } else {
    // higher is better
    if (value >= ok)  return 1.0;
    if (value <= bad) return 0.0;
    return (value - bad) / (ok - bad);
  }
}

// ---------------------------------------------------------------------------
// Compute per-cell traversability and write it into the grid map.
// Returns the number of cells scored.
// ---------------------------------------------------------------------------
inline int score_traversability(
  grid_map::GridMap & map,
  const TraversabilityConfig & cfg = TraversabilityConfig{})
{
  if (!map.exists(layers::HEIGHT) ||
      !map.exists(layers::SLOPE)  ||
      !map.exists(layers::ROUGHNESS))
  {
    return 0;
  }

  if (!map.exists(layers::TRAVERSABILITY)) {
    map.add(layers::TRAVERSABILITY, std::numeric_limits<float>::quiet_NaN());
  }

  int scored = 0;
  for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
    const grid_map::Index idx(*it);

    float height    = map.at(layers::HEIGHT,    idx);
    float slope     = map.at(layers::SLOPE,     idx);
    float roughness = map.at(layers::ROUGHNESS, idx);

    if (!std::isfinite(height) || !std::isfinite(slope) || !std::isfinite(roughness)) {
      continue;
    }

    double step_score  = linear_score(static_cast<double>(height),
                                      cfg.step_ok_m, cfg.step_bad_m);
    double slope_score = linear_score(static_cast<double>(slope),
                                      cfg.slope_ok_deg, cfg.slope_bad_deg);
    double rough_score = linear_score(static_cast<double>(roughness),
                                      cfg.rough_ok_m2, cfg.rough_bad_m2);

    map.at(layers::TRAVERSABILITY, idx) =
      static_cast<float>(slope_score * step_score * rough_score);
    ++scored;
  }
  return scored;
}

}  // namespace obstacle_avoidance
