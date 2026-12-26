#ifndef __NAV_PLAN_CONFIG_HPP__
#define __NAV_PLAN_CONFIG_HPP__

#include "nav_plan/behavior_tree.hpp"
#include <vector>

/**
 * @brief Navigation planning configuration
 * Centralized parameters for easy modification
 */
class NavPlanConfig {
public:
    // Health-related parameters
    static constexpr float HEALTH_THRESHOLD = 0.25f;  // Return to recovery at 25% HP
    
    // Target waypoints (x, y, z)
    static constexpr float RECOVERY_X = -3.06f;
    static constexpr float RECOVERY_Y = 2.79f;
    static constexpr float RECOVERY_Z = 0.0f;
    
    static constexpr float OCCUPY_X = -0.0f;
    static constexpr float OCCUPY_Y = 0.0f;
    static constexpr float OCCUPY_Z = 0.0f;
    
    // Attack and defend points (to be filled in based on field analysis)
    static constexpr float ATTACK_X = 0.0f;
    static constexpr float ATTACK_Y = 0.0f;
    static constexpr float ATTACK_Z = 0.0f;
    
    static constexpr float DEFEND_X = 0.0f;
    static constexpr float DEFEND_Y = 0.0f;
    static constexpr float DEFEND_Z = 0.0f;
    
    // ROS 2 topic names
    static const char* TOPIC_GAME_STATE;
    static const char* TOPIC_ROBOT_STATE;
    static const char* TOPIC_TARGET_POSE;
    
    /**
     * @brief Get all configured waypoints
     */
    static std::vector<Waypoint> get_waypoints() {
        return {
            Waypoint(RECOVERY_X, RECOVERY_Y, RECOVERY_Z, TargetType::RECOVERY, "recovery_point"),
            Waypoint(OCCUPY_X, OCCUPY_Y, OCCUPY_Z, TargetType::OCCUPY, "occupy_point"),
            Waypoint(ATTACK_X, ATTACK_Y, ATTACK_Z, TargetType::ATTACK, "attack_point"),
            Waypoint(DEFEND_X, DEFEND_Y, DEFEND_Z, TargetType::DEFEND, "defend_point")
        };
    }
};

#endif // __NAV_PLAN_CONFIG_HPP__
