#include "fuga_agents/policy_model.hpp"

#include <algorithm>
#include <stdexcept>

namespace fuga_agents::policy
{
namespace
{
std::vector<int64_t> input_shape(const Ort::Session & session, size_t index)
{
  return session.GetInputTypeInfo(index).GetTensorTypeAndShapeInfo().GetShape();
}
}  // namespace

PolicyModel::PolicyModel(const std::string & path)
: env_(ORT_LOGGING_LEVEL_WARNING, "policy_agent"),
  memory_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
{
  Ort::SessionOptions options;
  options.SetIntraOpNumThreads(1);  // Tiny network: threads only add latency
  // shortcut: CPU only. The CUDA provider needs cuDNN, which this machine lacks, and an
  // LSTM of 64 units runs in microseconds; add AppendExecutionProvider_CUDA for bigger nets
  session_ = Ort::Session(env_, path.c_str(), options);

  if (session_.GetInputCount() != 3 || session_.GetOutputCount() != 3) {
    throw std::runtime_error(path + ": expected inputs (obs, h, c) and outputs (logits, h, c)");
  }
  const auto obs = input_shape(session_, 0);
  const auto h = input_shape(session_, 1);
  if (obs.size() != 2 || obs[1] != kObsSize || h.size() != 3 || h[0] != 1) {
    throw std::runtime_error(
      path + ": observation size or LSTM layers differ from policy_observation.hpp");
  }
  const auto logits = session_.GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
  if (logits.size() != 2 || logits[1] != static_cast<int64_t>(kActions.size())) {
    throw std::runtime_error(path + ": number of actions differs from kActions");
  }
  state_shape_[2] = h[2];
  reset();
}

void PolicyModel::reset()
{
  h_.assign(state_shape_[2], 0.0f);
  c_.assign(state_shape_[2], 0.0f);
}

std::vector<float> PolicyModel::step(const Observation & obs)
{
  static constexpr const char * kInputs[] = {"obs", "h", "c"};
  static constexpr const char * kOutputs[] = {"logits", "h_out", "c_out"};
  const std::array<int64_t, 2> obs_shape{1, kObsSize};
  // CreateTensor does not copy: the tensors point into obs, h_ and c_
  std::array<Ort::Value, 3> inputs{
    Ort::Value::CreateTensor<float>(
      memory_, const_cast<float *>(obs.data()), obs.size(), obs_shape.data(), obs_shape.size()),
    Ort::Value::CreateTensor<float>(
      memory_, h_.data(), h_.size(), state_shape_.data(), state_shape_.size()),
    Ort::Value::CreateTensor<float>(
      memory_, c_.data(), c_.size(), state_shape_.data(), state_shape_.size()),
  };
  auto outputs = session_.Run(
    Ort::RunOptions{nullptr}, kInputs, inputs.data(), inputs.size(), kOutputs, 3);

  const float * logits = outputs[0].GetTensorData<float>();
  const float * h = outputs[1].GetTensorData<float>();
  const float * c = outputs[2].GetTensorData<float>();
  std::copy(h, h + h_.size(), h_.begin());
  std::copy(c, c + c_.size(), c_.begin());
  return {logits, logits + kActions.size()};
}
}  // namespace fuga_agents::policy
