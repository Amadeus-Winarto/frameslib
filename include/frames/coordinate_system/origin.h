#pragma once

#include <type_traits>

namespace frame_utils::coordinates
{

/**
 * @brief Concept: Origin
 * An origin defines the zero coordinates of a frame. ROS REP 105
 * (https://www.ros.org/reps/rep-0105.html#coordinate-frames) implies the
 * following origins:
 * 1. Vehicle: to be used by base_link frame
 * 2. World: to be used by odom frame and ecef frame
 * 3. Map: to be used by map frame
 */
struct Origin
{ };

template<typename T>
concept origin = std::is_base_of_v<Origin, T>;

struct Map : Origin
{ };

struct World : Origin
{ };

struct Earth : Origin
{ };

struct Vehicle : Origin
{ };

struct __ArbitraryOrigin : Origin
{ };

}
