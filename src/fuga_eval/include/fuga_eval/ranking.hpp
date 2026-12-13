#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "fuga_eval/judge.hpp"

namespace fuga_eval
{

// Race position (1 = first) of each robot, in the same order as outcomes.
//  - Only kExit is ranked: by time_s, then shorter path_length_m.
//  - Equal in both: they share the position and the next one is skipped (1, 1, 3).
//  - kTimeout, kNoStart and still running (nullopt): 0, did not finish.
// time_s counts from when each robot started moving, so a robot that is still
// running can later finish ahead of one already ranked: positions are final
// only when every robot has finished
std::vector<std::uint32_t> rank(const std::vector<std::optional<Outcome>> & outcomes);

}  // namespace fuga_eval
