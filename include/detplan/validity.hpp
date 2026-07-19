#pragma once

#include <detplan/state.hpp>
#include <functional>

namespace detplan {
using ValidityFn       = std::function<bool(const State&)>;
using MotionValidityFn = std::function<bool(const State&, const State&)>;
}  // namespace detplan
