//*********************************************
// Physics Terrain
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#pragma once
#include <array>
#include <algorithm>
#include <span>
#include <vector>
#include <optional>
#include <functional>
#include <numeric>
#include <execution>
#include <memory>
#include <cstdint>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <format>
#include <type_traits>
#include <cstddef>
#include <cstring>

#include "pr/common/assert.h"
#include "pr/container/vector.h"
#include "pr/math/math.h"
#include "pr/collision/shape.h"
#include "pr/geometry/convex_hull.h"
#include "pr/geometry/exclusion_volumes.h"

namespace pr::physics::terrain
{
	// CPU terrain sampling uses double precision coordinates and derivatives end to end.
	using v2d = math::Vec2<double>;
	using v3d = math::Vec3<double>;
	using v4d = math::Vec4<double>;

	// Terrain surface materials reuse the existing collision/physics material identifier.
	using MaterialId = collision::MaterialId;
}
