#pragma once

#include "frames/geometry/translation.h"

namespace frame_utils::geometry
{

// An alias: a position is a translation with an arbitrary final point
template<coordinates::frame Frame>
using Position = Translation<Frame, coordinates::__ArbitraryOrigin>;

} // namespace frame_utils::geometry
