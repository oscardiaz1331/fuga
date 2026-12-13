#pragma once

#include <onnxruntime_cxx_api.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "fuga_agents/policy_observation.hpp"

namespace fuga_agents::policy
{
// The ONNX policy exported by tools/fuga_rl (export_onnx.py), one step at a time:
// (obs, h, c) -> (logits, h_out, c_out). Keeps the LSTM state between steps.
class PolicyModel
{
public:
  // Throws std::runtime_error (or Ort::Exception) if the file is not a policy with
  // this observation and action count
  explicit PolicyModel(const std::string & path);

  // Logits of each action for obs; updates the LSTM state
  std::vector<float> step(const Observation & obs);
  // Start of an episode: the state goes back to zero, as in training
  void reset();

private:
  Ort::Env env_;
  Ort::Session session_{nullptr};
  Ort::MemoryInfo memory_;
  std::array<int64_t, 3> state_shape_{1, 1, 0};  // (layers, batch, hidden)
  std::vector<float> h_;
  std::vector<float> c_;
};
}  // namespace fuga_agents::policy
