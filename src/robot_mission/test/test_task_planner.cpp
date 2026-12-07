#include <gtest/gtest.h>

#include <algorithm>
#include <set>
#include <string>
#include <vector>

#include "robot_mission/task_planner.hpp"

using robot_mission::TaskSpec;
using robot_mission::compute_optimal_task_order;

namespace
{

int index_of(const std::vector<std::string> & order, const std::string & id)
{
  auto it = std::find(order.begin(), order.end(), id);
  return it == order.end() ? -1 : static_cast<int>(it - order.begin());
}

}  // namespace

TEST(TaskPlannerTest, InitialMissionRespectsDependenciesAndIsOptimal)
{
  // Coordenadas reais de config/stations.json da Prova 04
  std::vector<TaskSpec> tasks = {
    {"T1", "PICK",    "RACK_A", -3.90, -0.96, {}},
    {"T2", "DELIVER", "PACK_A",  0.00, -3.00, {"T1"}},
    {"T3", "PICK",    "RACK_B",  3.25, -1.24, {}},
    {"T4", "DELIVER", "PACK_A",  0.00, -3.00, {"T3"}},
    {"T5", "INSPECT", "AUDIT",   0.80, -0.80, {}},
  };

  auto plan = compute_optimal_task_order(0.0, 0.0, tasks, {});
  ASSERT_EQ(plan.order.size(), 5u);
  // Precedencias obrigatorias: T1 antes de T2 e T3 antes de T4
  EXPECT_LT(index_of(plan.order, "T1"), index_of(plan.order, "T2"));
  EXPECT_LT(index_of(plan.order, "T3"), index_of(plan.order, "T4"));
  // Comparacao com uma ordem subotima valida (T1, T2, T3, T4, T5)
  double suboptimal =
    std::hypot(-3.90, -0.96) +
    std::hypot(0.00 + 3.90, -3.00 + 0.96) +
    std::hypot(3.25 - 0.00, -1.24 + 3.00) +
    std::hypot(0.00 - 3.25, -3.00 + 1.24) +
    std::hypot(0.80 - 0.00, -0.80 + 3.00);
  EXPECT_LT(plan.total_distance, suboptimal);
}

TEST(TaskPlannerTest, DynamicReplanWithCompletedDependencyAndNewTasks)
{
  // Cenario apos t=45s: T5 e T3 concluidas; T2/T4 redirecionadas para PACK_B; T6/T7 adicionadas
  std::vector<TaskSpec> pending = {
    {"T1", "PICK",    "RACK_A", -3.90, -0.960, {}},
    {"T2", "DELIVER", "PACK_B",  1.50, -7.600, {"T1"}},
    {"T4", "DELIVER", "PACK_B",  1.50, -7.600, {"T3"}},  // T3 ja concluida!
    {"T6", "PICK",    "RACK_D",  3.25, -8.665, {}},
    {"T7", "DELIVER", "PACK_B",  1.50, -7.600, {"T6"}},
  };
  std::set<std::string> completed = {"T5", "T3"};

  auto plan = compute_optimal_task_order(3.25, -1.24, pending, completed);
  ASSERT_EQ(plan.order.size(), 5u);
  EXPECT_LT(index_of(plan.order, "T1"), index_of(plan.order, "T2"));
  EXPECT_LT(index_of(plan.order, "T6"), index_of(plan.order, "T7"));
}

TEST(TaskPlannerTest, RejectsCyclicDependencies)
{
  std::vector<TaskSpec> cyclic = {
    {"A", "PICK", "RACK_A", 0.0, 0.0, {"B"}},
    {"B", "PICK", "RACK_B", 1.0, 0.0, {"A"}},
  };
  EXPECT_THROW(compute_optimal_task_order(0.0, 0.0, cyclic, {}), std::runtime_error);
}
