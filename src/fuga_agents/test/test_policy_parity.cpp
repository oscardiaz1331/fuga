#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <string>
#include <vector>

#include "fuga_agents/policy_model.hpp"

// policy.onnx run by ONNX Runtime in C++ must give the logits PyTorch gave for the
// same observations (policy_parity.txt, written by tools/fuga_rl export_onnx.py).
// The LSTM state is carried over the whole sequence, so this also checks h/c.
TEST(PolicyParity, OnnxRuntimeMatchesPyTorch)
{
  const std::string dir = FUGA_MODELS_DIR;
  std::ifstream file(dir + "/policy_parity.txt");
  ASSERT_TRUE(file) << "Missing " << dir << "/policy_parity.txt";
  std::string comment;
  std::getline(file, comment);
  int obs_size = 0, hidden = 0, n_actions = 0, steps = 0;
  file >> obs_size >> hidden >> n_actions >> steps;
  ASSERT_EQ(obs_size, fuga_agents::policy::kObsSize);
  ASSERT_EQ(n_actions, static_cast<int>(fuga_agents::policy::kActions.size()));
  ASSERT_GT(steps, 0);

  fuga_agents::policy::PolicyModel model(dir + "/policy.onnx");
  double max_error = 0.0;
  for (int t = 0; t < steps; ++t) {
    fuga_agents::policy::Observation obs{};
    for (auto & v : obs) {
      file >> v;
    }
    std::vector<float> expected(n_actions);
    for (auto & v : expected) {
      file >> v;
    }
    ASSERT_TRUE(file) << "Truncated file at step " << t;
    const auto logits = model.step(obs);
    for (int a = 0; a < n_actions; ++a) {
      max_error = std::max(max_error, static_cast<double>(std::abs(logits[a] - expected[a])));
    }
  }
  EXPECT_LT(max_error, 1e-4) << "over " << steps << " steps";
}
