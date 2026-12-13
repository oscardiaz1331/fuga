#include <gtest/gtest.h>

#include <optional>

#include "fuga_eval/judge.hpp"

using fuga_eval::Judge;
using fuga_eval::JudgeConfig;
using fuga_eval::Outcome;
using fuga_eval::Result;

namespace
{

// 3x3 maze from (0, 0) to (3, 3); exit_margin 0.2: outside when x > 3.2
JudgeConfig config()
{
  JudgeConfig c;
  c.bounds = {0.0, 0.0, 3.0, 3.0};
  c.timeout = 100.0;
  c.start_timeout = 30.0;
  c.exit_margin = 0.2;
  c.start_threshold = 0.02;
  c.min_step = 0.001;
  return c;
}

}  // namespace

TEST(Judge, SinMoverseTerminaEnNoStart) {
  Judge judge(config());
  EXPECT_FALSE(judge.update(0.0, {0.5, 0.5}));
  EXPECT_FALSE(judge.update(30.0, {0.5, 0.5}));  // Justo en start_timeout: aun no
  const auto outcome = judge.update(30.1, {0.51, 0.5});  // 0.01 m < start_threshold
  ASSERT_TRUE(outcome);
  EXPECT_EQ(outcome->result, Result::kNoStart);
  EXPECT_DOUBLE_EQ(outcome->time_s, 0.0);
  EXPECT_TRUE(judge.finished());
}

TEST(Judge, ElCronometroEmpiezaAlMoverse) {
  Judge judge(config());
  judge.update(0.0, {0.5, 0.5});
  judge.update(10.0, {0.5, 0.5});  // Quieto 10 s: no cuenta
  EXPECT_FALSE(judge.started());
  judge.update(12.0, {1.5, 0.5});  // Empieza a moverse en t = 12
  EXPECT_TRUE(judge.started());
  const auto outcome = judge.update(15.0, {3.5, 0.5});
  ASSERT_TRUE(outcome);
  EXPECT_EQ(outcome->result, Result::kExit);
  EXPECT_DOUBLE_EQ(outcome->time_s, 3.0);
  ASSERT_TRUE(outcome->exit_point);
  EXPECT_DOUBLE_EQ(outcome->exit_point->x, 3.5);
}

TEST(Judge, ElRecorridoCuentaDesdeLaPoseInicial) {
  Judge judge(config());
  judge.update(0.0, {0.5, 0.5});
  judge.update(1.0, {1.5, 0.5});  // Primer paso de 1 m: tambien cuenta
  const auto outcome = judge.update(2.0, {3.5, 0.5});
  ASSERT_TRUE(outcome);
  EXPECT_DOUBLE_EQ(outcome->path_length_m, 3.0);
}

TEST(Judge, DentroDelMargenNoHaSalido) {
  Judge judge(config());
  judge.update(0.0, {0.5, 0.5});
  EXPECT_FALSE(judge.update(1.0, {3.2, 0.5}));   // Justo en el borde + margen
  EXPECT_TRUE(judge.update(2.0, {3.21, 0.5}));
}

TEST(Judge, SaleTambienPorAbajoYPorLaIzquierda) {
  Judge left(config());
  left.update(0.0, {0.5, 0.5});
  ASSERT_TRUE(left.update(1.0, {-0.3, 0.5}));
  Judge below(config());
  below.update(0.0, {0.5, 0.5});
  ASSERT_TRUE(below.update(1.0, {0.5, -0.3}));
}

TEST(Judge, TimeoutSiNoSale) {
  Judge judge(config());
  judge.update(0.0, {0.5, 0.5});
  judge.update(1.0, {1.0, 0.5});
  EXPECT_FALSE(judge.update(101.0, {1.5, 0.5}));  // 100 s justos: aun no
  const auto outcome = judge.update(101.5, {1.5, 0.6});
  ASSERT_TRUE(outcome);
  EXPECT_EQ(outcome->result, Result::kTimeout);
  EXPECT_DOUBLE_EQ(outcome->time_s, 100.5);
  EXPECT_FALSE(outcome->exit_point);
}

TEST(Judge, SalirYPasarseDeTiempoEnLaMismaPoseCuentaLaSalida) {
  Judge judge(config());
  judge.update(0.0, {0.5, 0.5});
  judge.update(1.0, {1.0, 0.5});
  const auto outcome = judge.update(200.0, {3.5, 0.5});
  ASSERT_TRUE(outcome);
  EXPECT_EQ(outcome->result, Result::kExit);
}

TEST(Judge, DespuesDeTerminarNoDevuelveNada) {
  Judge judge(config());
  judge.update(0.0, {0.5, 0.5});
  ASSERT_TRUE(judge.update(1.0, {3.5, 0.5}));
  EXPECT_FALSE(judge.update(2.0, {0.5, 0.5}));
  EXPECT_FALSE(judge.update(3.0, {4.5, 0.5}));
  EXPECT_TRUE(judge.finished());
}
