#include "fuga_eval/ranking.hpp"

#include <algorithm>
#include <cstddef>
#include <utility>

std::vector<std::uint32_t> fuga_eval::rank(const std::vector<std::optional<Outcome>> & outcomes)
{
  std::vector<std::size_t> exits;
  for (std::size_t i = 0; i < outcomes.size(); ++i) {
    if (outcomes[i] && outcomes[i]->result == Result::kExit) {
      exits.push_back(i);
    }
  }

  const auto key = [&outcomes](std::size_t i) {
      return std::pair{outcomes[i]->time_s, outcomes[i]->path_length_m};
    };
  std::ranges::stable_sort(exits, {}, key);

  std::vector<std::uint32_t> ranks(outcomes.size(), 0);
  for (std::size_t k = 0; k < exits.size(); ++k) {
    const bool tie = k > 0 && key(exits[k]) == key(exits[k - 1]);
    ranks[exits[k]] = tie ? ranks[exits[k - 1]] : static_cast<std::uint32_t>(k + 1);
  }
  return ranks;
}
