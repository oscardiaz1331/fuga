#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include "fuga_eval/csv.hpp"

using fuga_eval::Meta;
using fuga_eval::Outcome;
using fuga_eval::Result;

namespace
{

Meta meta()
{
  Meta m;
  m.seed = 7;
  m.difficulty = 10;
  m.width = 5;
  m.height = 4;
  m.shortest_path = 6.5;
  return m;
}

}  // namespace

TEST(RaceCsv, FilaDeUnRobotQueSale) {
  const Outcome out{Result::kExit, 16.9, 3.85, fuga_eval::Point{-0.3, 1.5}};
  EXPECT_EQ(
    fuga_eval::race_csv_row("2026-12-13T10:00:00", "r0", "pledge", meta(), out, 1, 0.45),
    "2026-12-13T10:00:00,r0,pledge,7,5,4,10,exit,1,16.900,3.850,6.500,0.450");
}

TEST(RaceCsv, SinPuestoNiCamposOpcionales) {
  Meta m = meta();
  m.seed.reset();
  m.difficulty.reset();
  m.shortest_path.reset();
  const Outcome out{Result::kTimeout, 600.0, 42.0, std::nullopt};
  EXPECT_EQ(
    fuga_eval::race_csv_row("d", "r2", "wall_follower", m, out, 0, 1.0),
    "d,r2,wall_follower,,5,4,,timeout,,600.000,42.000,,1.000");
}

TEST(RaceCsv, MismoNumeroDeColumnasQueLaCabecera) {
  const auto columns = [](const std::string & line) {
      return std::count(line.begin(), line.end(), ',') + 1;
    };
  const Outcome out{Result::kNoStart, 0.0, 0.0, std::nullopt};
  EXPECT_EQ(
    columns(fuga_eval::race_csv_row("d", "r0", "a", meta(), out, 0, 0.0)),
    columns(fuga_eval::race_csv_header()));
}

TEST(AppendRow, EscribeLaCabeceraSoloAlCrear) {
  const auto path = std::filesystem::temp_directory_path() / "fuga_test_csv" / "races.csv";
  std::filesystem::remove_all(path.parent_path());
  fuga_eval::append_row(path.string(), "a", "h");
  fuga_eval::append_row(path.string(), "b", "h");
  std::ifstream in(path);
  std::stringstream content;
  content << in.rdbuf();
  EXPECT_EQ(content.str(), "h\na\nb\n");
  std::filesystem::remove_all(path.parent_path());
}
