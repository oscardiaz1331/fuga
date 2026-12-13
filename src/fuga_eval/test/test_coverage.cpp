#include <gtest/gtest.h>

#include "fuga_eval/coverage.hpp"

using fuga_eval::CellCoverage;

TEST(CellCoverage, SinPosesEsCero) {
  const CellCoverage c(3, 3, 1.0);
  EXPECT_EQ(c.visited(), 0);
  EXPECT_DOUBLE_EQ(c.ratio(), 0.0);
}

TEST(CellCoverage, CadaCeldaCuentaUnaVez) {
  CellCoverage c(3, 3, 1.0);
  c.add({0.5, 0.5});
  c.add({0.6, 0.4});  // Misma celda
  c.add({1.5, 0.5});
  EXPECT_EQ(c.visited(), 2);
  EXPECT_DOUBLE_EQ(c.ratio(), 2.0 / 9.0);
}

TEST(CellCoverage, FueraDelLaberintoNoCuenta) {
  CellCoverage c(3, 3, 1.0);
  c.add({-0.5, 0.5});  // Oeste, ya fuera por la salida
  c.add({0.5, -0.01});
  c.add({3.0, 1.0});   // x = width: ya fuera
  c.add({1.0, 3.5});
  EXPECT_EQ(c.visited(), 0);
}

TEST(CellCoverage, BordesYTamanoDeCelda) {
  CellCoverage c(2, 2, 0.5);  // Laberinto de 1 m x 1 m
  c.add({0.0, 0.0});
  c.add({0.99, 0.99});
  EXPECT_EQ(c.visited(), 2);
  c.add({0.25, 0.75});
  c.add({0.75, 0.25});
  EXPECT_DOUBLE_EQ(c.ratio(), 1.0);
}

TEST(CellCoverage, LaberintoVacioNoDivideEntreCero) {
  CellCoverage c(0, 0, 1.0);
  c.add({0.0, 0.0});
  EXPECT_DOUBLE_EQ(c.ratio(), 0.0);
}
