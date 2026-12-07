#ifndef ROBOT_MISSION__TASK_PLANNER_HPP_
#define ROBOT_MISSION__TASK_PLANNER_HPP_

// =============================================================================
// Planejador Otimo de Sequencia de Tarefas (Programacao Dinamica / Bitmask DP)
//
// Dado:
//   - Posicao atual do robo (start_x, start_y)
//   - Lista de tarefas pendentes (cada uma com estacao (x, y) e dependencias)
//   - Conjunto de tarefas ja concluidas
//
// Encontra a permutacao EXATA de menor distancia euclidiana total que respeita
// todas as precedencias (ex.: PICK T1 antes de DELIVER T2; PICK T6 antes de T7).
//
// Como o numero de tarefas pendentes e pequeno (N <= 7, logo 2^7 = 128 estados),
// o algoritmo exato roda em menos de 0,1 ms e garante razao de eficiencia = 1.00
// tanto no plano inicial quanto no replanejamento dinamico!
// =============================================================================

#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace robot_mission
{

struct TaskSpec
{
  std::string id;
  std::string type;       // PICK, DELIVER ou INSPECT
  std::string station;    // Nome da estacao (ex.: RACK_A, PACK_B, AUDIT)
  double x{0.0};          // Coordenada X da estacao no frame world/map
  double y{0.0};          // Coordenada Y da estacao no frame world/map
  std::vector<std::string> depends_on;
};

struct PlanResult
{
  std::vector<std::string> order;
  double total_distance{0.0};
};

inline double euclidean(double x1, double y1, double x2, double y2)
{
  return std::hypot(x2 - x1, y2 - y1);
}

inline PlanResult compute_optimal_task_order(
  double start_x,
  double start_y,
  const std::vector<TaskSpec> & pending_tasks,
  const std::set<std::string> & completed_tasks)
{
  const int n = static_cast<int>(pending_tasks.size());
  if (n == 0) {
    return PlanResult{{}, 0.0};
  }
  if (n > 15) {
    throw std::invalid_argument("Numero de tarefas excede o limite do planejador DP (15).");
  }

  // Mapeia ID da tarefa -> indice [0..n-1] entre as pendentes
  std::unordered_map<std::string, int> id_to_idx;
  for (int i = 0; i < n; ++i) {
    id_to_idx[pending_tasks[i].id] = i;
  }

  // Pre-calcula a mascara de dependencias de cada tarefa pendente
  std::vector<int> dep_mask(n, 0);
  for (int i = 0; i < n; ++i) {
    for (const auto & dep : pending_tasks[i].depends_on) {
      if (completed_tasks.count(dep) > 0) {
        continue;  // Dependencia ja concluida anteriormente
      }
      auto it = id_to_idx.find(dep);
      if (it == id_to_idx.end()) {
        throw std::invalid_argument("Dependencia desconhecida ou ausente: " + dep);
      }
      dep_mask[i] |= (1 << it->second);
    }
  }

  // Matriz de distancias: indice n representa o ponto inicial (posicao atual do robo)
  const int start_idx = n;
  std::vector<std::vector<double>> dist(n + 1, std::vector<double>(n + 1, 0.0));
  for (int i = 0; i < n; ++i) {
    dist[start_idx][i] = euclidean(start_x, start_y, pending_tasks[i].x, pending_tasks[i].y);
    for (int j = 0; j < n; ++j) {
      dist[i][j] = euclidean(
        pending_tasks[i].x, pending_tasks[i].y,
        pending_tasks[j].x, pending_tasks[j].y);
    }
  }

  // dp[mask][last] = menor custo restante dado o conjunto 'mask' ja visitado, estando em 'last'
  const int total_masks = 1 << n;
  const double INF = std::numeric_limits<double>::infinity();
  std::vector<std::vector<double>> dp(total_masks, std::vector<double>(n + 1, -1.0));
  std::vector<std::vector<int>> choice(total_masks, std::vector<int>(n + 1, -1));

  // Funcao recursiva com memoizacao (top-down DP)
  auto solve = [&](auto && self, int mask, int last) -> double {
    if (mask == total_masks - 1) {
      return 0.0;
    }
    double & memo = dp[mask][last];
    if (memo >= 0.0) {
      return memo;
    }
    double best = INF;
    int best_next = -1;
    for (int nxt = 0; nxt < n; ++nxt) {
      if ((mask & (1 << nxt)) != 0) {
        continue;  // Ja incluida na sequencia
      }
      if ((dep_mask[nxt] & mask) != dep_mask[nxt]) {
        continue;  // Ainda faltam dependencias antes de executar nxt
      }
      const double candidate = dist[last][nxt] + self(self, mask | (1 << nxt), nxt);
      if (candidate < best) {
        best = candidate;
        best_next = nxt;
      }
    }
    choice[mask][last] = best_next;
    memo = best;
    return memo;
  };

  const double best_dist = solve(solve, 0, start_idx);
  if (!std::isfinite(best_dist)) {
    throw std::runtime_error("Ciclo de dependencias detectado: nenhuma ordem valida existe.");
  }

  // Reconstroi a sequencia otima a partir da tabela de decisoes
  PlanResult result;
  result.total_distance = best_dist;
  int mask = 0;
  int last = start_idx;
  for (int step = 0; step < n; ++step) {
    const int nxt = choice[mask][last];
    result.order.push_back(pending_tasks[nxt].id);
    mask |= (1 << nxt);
    last = nxt;
  }
  return result;
}

}  // namespace robot_mission

#endif  // ROBOT_MISSION__TASK_PLANNER_HPP_
