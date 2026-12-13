#include <gtest/gtest.h>

#include <cstdint>
#include <optional>
#include <vector>

#include "fuga_eval/ranking.hpp"

using fuga_eval::Outcome;
using fuga_eval::rank;
using fuga_eval::Result;
using Ranks = std::vector<std::uint32_t>;

namespace
{

std::optional<Outcome> exit(double time_s, double path_length_m)
{
  return Outcome{Result::kExit, time_s, path_length_m, fuga_eval::Point{0.0, 0.0}};
}

std::optional<Outcome> timeout(double time_s = 600.0, double path_length_m = 10.0)
{
  return Outcome{Result::kTimeout, time_s, path_length_m, std::nullopt};
}

std::optional<Outcome> no_start() {return Outcome{Result::kNoStart, 0.0, 0.0, std::nullopt};}

const std::optional<Outcome> running = std::nullopt;

}  // namespace

// --- Casos limite ---

TEST(Rank, SinRobotsDevuelveVacio) {
  EXPECT_EQ(rank({}), Ranks{});
}

TEST(Rank, UnRobotQueSaleEsPrimero) {
  EXPECT_EQ(rank({exit(50.0, 12.0)}), Ranks{1});
}

TEST(Rank, MismoTamanoQueLaEntrada) {
  EXPECT_EQ(rank({running, exit(1.0, 1.0), timeout(), no_start()}).size(), 4u);
}

// --- Llegada: solo se clasifica quien sale ---

TEST(Rank, TimeoutNoSeClasifica) {
  EXPECT_EQ(rank({timeout()}), Ranks{0});
}

TEST(Rank, NoStartNoSeClasifica) {
  EXPECT_EQ(rank({no_start()}), Ranks{0});
}

TEST(Rank, EnCarreraNoSeClasifica) {
  EXPECT_EQ(rank({running}), Ranks{0});
}

TEST(Rank, NadieSaleTodosACero) {
  EXPECT_EQ(rank({timeout(), no_start(), running}), (Ranks{0, 0, 0}));
}

TEST(Rank, TimeoutMasRapidoNoAdelantaAUnoQueSale) {
  // Un timeout con menos tiempo y menos recorrido sigue sin puesto
  EXPECT_EQ(rank({timeout(5.0, 1.0), exit(500.0, 80.0)}), (Ranks{0, 1}));
}

TEST(Rank, LosNoClasificadosNoOcupanPuesto) {
  EXPECT_EQ(rank({no_start(), exit(30.0, 9.0), timeout(), exit(20.0, 9.0), running}),
    (Ranks{0, 2, 0, 1, 0}));
}

// --- Orden por tiempo ---

TEST(Rank, YaOrdenadosPorTiempo) {
  EXPECT_EQ(rank({exit(10.0, 5.0), exit(20.0, 5.0), exit(30.0, 5.0)}), (Ranks{1, 2, 3}));
}

TEST(Rank, OrdenInversoPorTiempo) {
  EXPECT_EQ(rank({exit(30.0, 5.0), exit(20.0, 5.0), exit(10.0, 5.0)}), (Ranks{3, 2, 1}));
}

TEST(Rank, DesordenadosPorTiempo) {
  EXPECT_EQ(rank({exit(20.0, 5.0), exit(30.0, 5.0), exit(10.0, 5.0)}), (Ranks{2, 3, 1}));
}

TEST(Rank, ElTiempoMandaSobreElRecorrido) {
  // Mas rapido aunque haya recorrido mucho mas
  EXPECT_EQ(rank({exit(40.0, 5.0), exit(39.9, 50.0)}), (Ranks{2, 1}));
}

TEST(Rank, DiferenciaMinimaDeTiempo) {
  EXPECT_EQ(rank({exit(10.001, 5.0), exit(10.0, 5.0)}), (Ranks{2, 1}));
}

TEST(Rank, TiempoCeroEsValido) {
  EXPECT_EQ(rank({exit(1.0, 1.0), exit(0.0, 0.0)}), (Ranks{2, 1}));
}

// --- Empates ---

TEST(Rank, EmpateDeTiempoDesempataElRecorridoMasCorto) {
  EXPECT_EQ(rank({exit(20.0, 15.0), exit(20.0, 12.0)}), (Ranks{2, 1}));
}

TEST(Rank, EmpateDeTiempoEntreTresOrdenaPorRecorrido) {
  EXPECT_EQ(rank({exit(20.0, 15.0), exit(20.0, 10.0), exit(20.0, 12.0)}), (Ranks{3, 1, 2}));
}

TEST(Rank, MismoRecorridoNoDesempataSiElTiempoDifiere) {
  EXPECT_EQ(rank({exit(21.0, 10.0), exit(20.0, 10.0)}), (Ranks{2, 1}));
}

TEST(Rank, EmpateTotalCompartenPuesto) {
  EXPECT_EQ(rank({exit(20.0, 10.0), exit(20.0, 10.0)}), (Ranks{1, 1}));
}

TEST(Rank, TrasEmpateSeSaltaElPuesto) {
  EXPECT_EQ(rank({exit(20.0, 10.0), exit(20.0, 10.0), exit(30.0, 10.0)}), (Ranks{1, 1, 3}));
}

TEST(Rank, EmpateTotalDeTres) {
  EXPECT_EQ(rank({exit(20.0, 10.0), exit(20.0, 10.0), exit(20.0, 10.0), exit(25.0, 1.0)}),
    (Ranks{1, 1, 1, 4}));
}

TEST(Rank, EmpateEnMedio) {
  EXPECT_EQ(rank({exit(10.0, 5.0), exit(20.0, 10.0), exit(20.0, 10.0), exit(30.0, 5.0)}),
    (Ranks{1, 2, 2, 4}));
}

TEST(Rank, EmpateAlFinal) {
  EXPECT_EQ(rank({exit(30.0, 5.0), exit(30.0, 5.0), exit(10.0, 5.0)}), (Ranks{2, 2, 1}));
}

TEST(Rank, DosEmpatesSeparados) {
  EXPECT_EQ(rank({exit(10.0, 5.0), exit(10.0, 5.0), exit(20.0, 5.0), exit(20.0, 5.0)}),
    (Ranks{1, 1, 3, 3}));
}

TEST(Rank, EmpateDeTiempoConUnoDesempatadoYDosIguales) {
  // Mismo tiempo: el de menos recorrido gana y los otros dos comparten segundo
  EXPECT_EQ(rank({exit(20.0, 12.0), exit(20.0, 9.0), exit(20.0, 12.0)}), (Ranks{2, 1, 2}));
}

TEST(Rank, EmpateConNoClasificadosEntreMedias) {
  EXPECT_EQ(rank({exit(20.0, 10.0), timeout(), exit(20.0, 10.0), no_start()}),
    (Ranks{1, 0, 1, 0}));
}

// --- Clasificacion provisional mientras hay robots en carrera ---

TEST(Rank, ProvisionalConRobotsEnCarrera) {
  EXPECT_EQ(rank({running, exit(40.0, 10.0), running}), (Ranks{0, 1, 0}));
}

TEST(Rank, QuienTerminaDespuesPuedeAdelantar) {
  // r1 sale antes en reloj, pero r0 empezo a moverse mas tarde y tarda menos
  const auto before = rank({running, exit(40.0, 10.0)});
  const auto after = rank({exit(35.0, 10.0), exit(40.0, 10.0)});
  EXPECT_EQ(before, (Ranks{0, 1}));
  EXPECT_EQ(after, (Ranks{1, 2}));
}
