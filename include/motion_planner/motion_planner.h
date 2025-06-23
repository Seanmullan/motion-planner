#pragma once

#include <string>

namespace motion_planner {

  /**
   * @brief Motion Planner
   */
  class MotionPlanner {
  public:
    /**
     * @brief Creates a new motion_planner
     */
    MotionPlanner();

    /**
     * @brief Plan
     */
    void plan() const;
  };

}  // namespace motion_planner
