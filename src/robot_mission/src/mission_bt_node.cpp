// =============================================================================
// No ROS 2 + Arvore de Comportamentos (BehaviorTree.CPP v3)
// Projeto Final de Robotica: Planejamento de Tarefas no Galpao (Prova 04)
//
// Estrutura deste arquivo (facil de localizar na apresentacao):
//   1. MissionContext       : Comunicacao ROS 2 (servicos, topicos, Nav2, TF2)
//                             e estado compartilhado protegido por mutex.
//   2. Nos de Condicao (BT) : NeedsReplan, HasPlannedTask, IsChallengeFinished
//   3. Nos de Acao (BT)     : StartChallenge, ComputeAndSubmitPlan,
//                             CancelNavigation, AcknowledgeReplan,
//                             SelectNextTask, NavigateToStation,
//                             CompleteTask, WaitForDynamicEvent
//   4. main()               : Carrega warehouse_mission.xml, registra os nos,
//                             sobe o executor ROS 2 em thread separada e faz
//                             tick na arvore a 10 Hz.
// =============================================================================

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/loggers/abstract_logger.h>
#include <behaviortree_cpp_v3/loggers/bt_cout_logger.h>
#include <behaviortree_cpp_v3/loggers/bt_zmq_publisher.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "robot_mission/task_planner.hpp"

using json = nlohmann::json;
using namespace std::chrono_literals;

namespace robot_mission
{

enum class NavState
{
  IDLE,
  SENDING,
  ACTIVE,
  SUCCEEDED,
  ABORTED,
  CANCELED
};

// =============================================================================
// 1. Contexto compartilhado entre ROS 2 e todos os nos da Arvore de Comportamentos
// =============================================================================
class MissionContext
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  explicit MissionContext(rclcpp::Node::SharedPtr node)
  : node_(std::move(node)),
    tf_buffer_(node_->get_clock()),
    tf_listener_(tf_buffer_)
  {
    node_->declare_parameter<double>("arrival_timeout_sec", 5.0);
    node_->declare_parameter<int>("nav_max_retries", 4);
    arrival_timeout_sec_ = node_->get_parameter("arrival_timeout_sec").as_double();
    nav_max_retries_ = node_->get_parameter("nav_max_retries").as_int();

    // Publicador de comandos para o avaliador (/challenge04/commands)
    cmd_pub_ = node_->create_publisher<std_msgs::msg::String>("/challenge04/commands", 50);

    // Assinatura dos eventos do avaliador (ARRIVED, TASK_COMPLETED, DYNAMIC_CHANGE, FINISHED...)
    events_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/challenge04/events", 50,
      [this](const std_msgs::msg::String::SharedPtr msg) { on_event(*msg); });

    // Clientes de servico do avaliador
    start_client_ = node_->create_client<std_srvs::srv::Trigger>("/challenge04/start");
    get_task_client_ = node_->create_client<std_srvs::srv::Trigger>("/challenge04/get_task");

    // Cliente da Action do Nav2 (/navigate_to_pose)
    nav_client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
  }

  rclcpp::Node::SharedPtr node() const { return node_; }
  double arrival_timeout_sec() const { return arrival_timeout_sec_; }
  int nav_max_retries() const { return nav_max_retries_; }

  // Publica um comando JSON em /challenge04/commands
  void publish_command(const json & payload)
  {
    std_msgs::msg::String msg;
    msg.data = payload.dump();
    cmd_pub_->publish(msg);
  }

  // Chama um servico Trigger (/challenge04/start ou /challenge04/get_task)
  std::optional<std::pair<bool, std::string>> call_trigger(
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client,
    std::chrono::milliseconds timeout = 3000ms)
  {
    if (!client->service_is_ready()) {
      return std::nullopt;
    }
    auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
    auto future = client->async_send_request(req);
    if (future.wait_for(timeout) != std::future_status::ready) {
      return std::nullopt;
    }
    auto resp = future.get();
    return std::make_pair(resp->success, resp->message);
  }

  bool nav_server_ready() const
  {
    return nav_client_->action_server_is_ready();
  }

  bool challenge_services_ready() const
  {
    return start_client_->service_is_ready() && get_task_client_->service_is_ready();
  }

  std::optional<std::pair<bool, std::string>> call_start()
  {
    return call_trigger(start_client_);
  }

  // Consulta /challenge04/get_task e atualiza estacoes, tarefas e bloqueios
  bool refresh_mission_from_service()
  {
    auto res = call_trigger(get_task_client_);
    if (!res || !res->first) {
      return false;
    }
    try {
      const json data = json::parse(res->second);
      std::lock_guard<std::mutex> lock(mutex_);
      phase_ = data.value("phase", "INITIAL");

      stations_.clear();
      if (data.contains("stations")) {
        for (auto it = data["stations"].begin(); it != data["stations"].end(); ++it) {
          stations_[it.key()] = {it.value()["x"].get<double>(), it.value()["y"].get<double>()};
        }
      }

      completed_tasks_.clear();
      if (data.contains("completed_tasks")) {
        for (const auto & tid : data["completed_tasks"]) {
          completed_tasks_.insert(tid.get<std::string>());
        }
      }

      blocked_stations_.clear();
      if (data.contains("blocked_stations")) {
        for (const auto & st : data["blocked_stations"]) {
          blocked_stations_.insert(st.get<std::string>());
        }
      }

      tasks_.clear();
      if (data.contains("tasks")) {
        for (const auto & t : data["tasks"]) {
          TaskSpec spec;
          spec.id = t["id"].get<std::string>();
          spec.type = t["type"].get<std::string>();
          spec.station = t["station"].get<std::string>();
          if (stations_.count(spec.station) > 0) {
            spec.x = stations_[spec.station].first;
            spec.y = stations_[spec.station].second;
          }
          for (const auto & dep : t["depends_on"]) {
            spec.depends_on.push_back(dep.get<std::string>());
          }
          tasks_[spec.id] = spec;
        }
      }
      return true;
    } catch (const std::exception & exc) {
      RCLCPP_ERROR(node_->get_logger(), "Erro ao interpretar JSON de get_task: %s", exc.what());
      return false;
    }
  }

  // Obtem a pose estimada do robo (map -> chassis) via TF2 (EKF + AMCL/SLAM, sem ground truth)
  std::optional<std::pair<double, double>> get_robot_xy()
  {
    try {
      const auto tf = tf_buffer_.lookupTransform("map", "chassis", tf2::TimePointZero);
      return std::make_pair(tf.transform.translation.x, tf.transform.translation.y);
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  // Envia um objetivo (x, y) para a Action /navigate_to_pose do Nav2
  void send_nav_goal(double x, double y)
  {
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = node_->now();
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    goal.pose.pose.orientation.w = 1.0;

    uint64_t my_seq = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      my_seq = ++nav_goal_seq_;
      nav_state_ = NavState::SENDING;
    }

    auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    options.goal_response_callback =
      [this, my_seq](const GoalHandleNav::SharedPtr & handle) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (my_seq != nav_goal_seq_) {
          return;  // Callback de um objetivo antigo ja substituido
        }
        if (!handle) {
          nav_state_ = NavState::ABORTED;
          RCLCPP_WARN(node_->get_logger(), "Nav2 rejeitou o objetivo de navegacao.");
        } else {
          nav_state_ = NavState::ACTIVE;
        }
      };

    options.result_callback =
      [this, my_seq](const GoalHandleNav::WrappedResult & result) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (my_seq != nav_goal_seq_) {
          return;
        }
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          nav_state_ = NavState::SUCCEEDED;
        } else if (result.code == rclcpp_action::ResultCode::CANCELED) {
          nav_state_ = NavState::CANCELED;
        } else {
          nav_state_ = NavState::ABORTED;
        }
      };

    nav_client_->async_send_goal(goal, options);
  }

  // Cancela qualquer navegacao ativa no Nav2 (usado em replanejamento ou chegada precoce)
  void cancel_navigation()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++nav_goal_seq_;
      nav_state_ = NavState::IDLE;
    }
    if (nav_client_->action_server_is_ready()) {
      nav_client_->async_cancel_all_goals();
    }
  }

  // ---- Acesso protegido ao estado compartilhado ----
  std::mutex mutex_;
  std::unordered_map<std::string, std::pair<double, double>> stations_;
  std::unordered_map<std::string, TaskSpec> tasks_;
  std::set<std::string> completed_tasks_;
  std::set<std::string> blocked_stations_;
  std::deque<std::string> planned_queue_;

  std::string phase_{"INITIAL"};
  bool needs_replan_{false};
  bool finished_{false};
  std::string plan_accepted_phase_;
  bool replan_acked_{false};
  std::string arrived_station_;
  std::string current_task_id_;
  std::string current_station_;
  std::string last_rejected_task_;
  std::string last_rejected_reason_;

  NavState nav_state_{NavState::IDLE};
  uint64_t nav_goal_seq_{0};

private:
  // Callback que processa eventos em tempo real vindos de /challenge04/events
  void on_event(const std_msgs::msg::String & msg)
  {
    try {
      const json ev = json::parse(msg.data);
      const std::string type = ev.value("event", "");
      std::lock_guard<std::mutex> lock(mutex_);

      if (type == "ARRIVED") {
        arrived_station_ = ev.value("station", "");
        RCLCPP_INFO(
          node_->get_logger(), "[Avaliador] ARRIVED em %s (dist=%.3fm)",
          arrived_station_.c_str(), ev.value("distance_m", 0.0));
      } else if (type == "TASK_COMPLETED") {
        const std::string tid = ev.value("task_id", "");
        completed_tasks_.insert(tid);
        RCLCPP_INFO(
          node_->get_logger(), "[Avaliador] TASK_COMPLETED: %s (%s em %s)",
          tid.c_str(), ev.value("type", "").c_str(), ev.value("station", "").c_str());
      } else if (type == "TASK_REJECTED") {
        last_rejected_task_ = ev.value("task_id", "");
        last_rejected_reason_ = ev.value("reason", "");
        RCLCPP_WARN(
          node_->get_logger(), "[Avaliador] TASK_REJECTED: %s (%s)",
          last_rejected_task_.c_str(), last_rejected_reason_.c_str());
      } else if (type == "PLAN_ACCEPTED") {
        plan_accepted_phase_ = ev.value("phase", "");
        RCLCPP_INFO(
          node_->get_logger(), "[Avaliador] PLAN_ACCEPTED (%s) — eficiencia=%.3f",
          plan_accepted_phase_.c_str(), ev.value("route_efficiency_ratio", 0.0));
      } else if (type == "REPLAN_ACKNOWLEDGED") {
        replan_acked_ = true;
        RCLCPP_INFO(node_->get_logger(), "[Avaliador] REPLAN_ACKNOWLEDGED!");
      } else if (type == "DYNAMIC_CHANGE") {
        const std::string blocked = ev.value("blocked_station", "");
        if (!blocked.empty()) {
          blocked_stations_.insert(blocked);
        }
        phase_ = "DYNAMIC";
        needs_replan_ = true;
        RCLCPP_WARN(
          node_->get_logger(),
          "[Avaliador] EVENTO DINAMICO! %s interditada -> acionando replanejamento na BT!",
          blocked.c_str());
      } else if (type == "FINISHED") {
        finished_ = true;
        const double total = ev.contains("score") ? ev["score"].value("total", 0.0) : 0.0;
        const std::string comp =
          (ev.contains("score") && ev["score"].contains("components"))
          ? ev["score"]["components"].dump(2) : "{}";
        const double elapsed = ev.contains("score") ? ev["score"].value("elapsed_sec", 0.0) : 0.0;
        RCLCPP_INFO(
          node_->get_logger(),
          "\n====================================================\n"
          "  MISSAO FINALIZADA (%s) em %.2fs\n"
          "  PONTUACAO FINAL: %.2f / 30.00\n"
          "  Componentes: %s\n"
          "====================================================",
          ev.value("reason", "").c_str(), elapsed, total, comp.c_str());
      }
    } catch (const std::exception & exc) {
      RCLCPP_WARN(node_->get_logger(), "Evento JSON invalido ignorado: %s", exc.what());
    }
  }

  rclcpp::Node::SharedPtr node_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr events_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr get_task_client_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  double arrival_timeout_sec_{5.0};
  int nav_max_retries_{4};
};

// =============================================================================
// 2. Nos de Condicao da Arvore de Comportamentos
// =============================================================================

// Retorna SUCCESS quando ha evento dinamico pendente de replanejamento
class NeedsReplan : public BT::ConditionNode
{
public:
  NeedsReplan(const std::string & name, const BT::NodeConfiguration & cfg,
              std::shared_ptr<MissionContext> ctx)
  : BT::ConditionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override
  {
    std::lock_guard<std::mutex> lock(ctx_->mutex_);
    return ctx_->needs_replan_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  std::shared_ptr<MissionContext> ctx_;
};

// Retorna SUCCESS se ainda existem tarefas na fila planejada
class HasPlannedTask : public BT::ConditionNode
{
public:
  HasPlannedTask(const std::string & name, const BT::NodeConfiguration & cfg,
                 std::shared_ptr<MissionContext> ctx)
  : BT::ConditionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override
  {
    std::lock_guard<std::mutex> lock(ctx_->mutex_);
    // Remove tarefas que ja constam como concluidas
    while (!ctx_->planned_queue_.empty() &&
           ctx_->completed_tasks_.count(ctx_->planned_queue_.front()) > 0)
    {
      ctx_->planned_queue_.pop_front();
    }
    return ctx_->planned_queue_.empty() ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<MissionContext> ctx_;
};

// Retorna SUCCESS somente quando o avaliador publica FINISHED
class IsChallengeFinished : public BT::ConditionNode
{
public:
  IsChallengeFinished(const std::string & name, const BT::NodeConfiguration & cfg,
                      std::shared_ptr<MissionContext> ctx)
  : BT::ConditionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override
  {
    std::lock_guard<std::mutex> lock(ctx_->mutex_);
    return ctx_->finished_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  std::shared_ptr<MissionContext> ctx_;
};

// =============================================================================
// 3. Nos de Acao da Arvore de Comportamentos
// =============================================================================

// Aguarda Nav2 + TF2 (EKF+AMCL/SLAM) + avaliador e chama /challenge04/start
class StartChallenge : public BT::StatefulActionNode
{
public:
  StartChallenge(const std::string & name, const BT::NodeConfiguration & cfg,
                 std::shared_ptr<MissionContext> ctx)
  : BT::StatefulActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus onStart() override
  {
    RCLCPP_INFO(ctx_->node()->get_logger(),
                "[BT] Aguardando Nav2 (/navigate_to_pose), TF (map->chassis) e avaliador...");
    last_attempt_ = std::chrono::steady_clock::now() - 2s;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_attempt_ < 500ms) {
      return BT::NodeStatus::RUNNING;
    }
    last_attempt_ = now;

    if (!ctx_->nav_server_ready()) {
      RCLCPP_INFO_THROTTLE(ctx_->node()->get_logger(), *ctx_->node()->get_clock(), 3000,
                           "[BT] Aguardando servidor de navegacao Nav2 (/navigate_to_pose)...");
      return BT::NodeStatus::RUNNING;
    }
    if (!ctx_->get_robot_xy().has_value()) {
      RCLCPP_INFO_THROTTLE(ctx_->node()->get_logger(), *ctx_->node()->get_clock(), 3000,
                           "[BT] Aguardando localizacao TF map -> chassis (EKF + AMCL/SLAM)...");
      return BT::NodeStatus::RUNNING;
    }
    if (!ctx_->challenge_services_ready()) {
      RCLCPP_INFO_THROTTLE(ctx_->node()->get_logger(), *ctx_->node()->get_clock(), 3000,
                           "[BT] Aguardando servicos /challenge04/start e /challenge04/get_task...");
      return BT::NodeStatus::RUNNING;
    }

    auto start_res = ctx_->call_start();
    if (!start_res || !start_res->first) {
      RCLCPP_WARN(ctx_->node()->get_logger(),
                  "[BT] /challenge04/start ainda nao aceito (%s). Tentando novamente...",
                  start_res ? start_res->second.c_str() : "sem resposta");
      return BT::NodeStatus::RUNNING;
    }

    RCLCPP_INFO(ctx_->node()->get_logger(), "[BT] Prova iniciada: %s", start_res->second.c_str());
    return ctx_->refresh_mission_from_service() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
  }

  void onHalted() override {}

private:
  std::shared_ptr<MissionContext> ctx_;
  std::chrono::steady_clock::time_point last_attempt_;
};

// Consulta tarefas pendentes, calcula a sequencia otima (DP) e envia submit_plan
class ComputeAndSubmitPlan : public BT::StatefulActionNode
{
public:
  ComputeAndSubmitPlan(const std::string & name, const BT::NodeConfiguration & cfg,
                       std::shared_ptr<MissionContext> ctx)
  : BT::StatefulActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<bool>("is_replan", false, "true no replanejamento dinamico")};
  }

  BT::NodeStatus onStart() override
  {
    if (!submit_plan()) {
      return BT::NodeStatus::FAILURE;
    }
    sent_at_ = std::chrono::steady_clock::now();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    {
      std::lock_guard<std::mutex> lock(ctx_->mutex_);
      if (ctx_->plan_accepted_phase_ == expected_phase_) {
        return BT::NodeStatus::SUCCESS;
      }
    }
    // Se nao recebeu PLAN_ACCEPTED em 2.5s, reenvia o plano
    if (std::chrono::steady_clock::now() - sent_at_ > 2500ms) {
      if (!submit_plan()) {
        return BT::NodeStatus::FAILURE;
      }
      sent_at_ = std::chrono::steady_clock::now();
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override {}

private:
  bool submit_plan()
  {
    if (!ctx_->refresh_mission_from_service()) {
      RCLCPP_WARN(ctx_->node()->get_logger(), "[BT] Falha ao consultar /challenge04/get_task.");
      return false;
    }

    const bool is_replan = getInput<bool>("is_replan").value_or(false);
    auto pose = ctx_->get_robot_xy();
    double rx = 0.0, ry = 0.0;
    if (pose.has_value()) {
      rx = pose->first;
      ry = pose->second;
    }

    std::vector<TaskSpec> pending;
    std::set<std::string> completed;
    {
      std::lock_guard<std::mutex> lock(ctx_->mutex_);
      expected_phase_ = is_replan ? "DYNAMIC" : ctx_->phase_;
      completed = ctx_->completed_tasks_;
      for (const auto & [tid, spec] : ctx_->tasks_) {
        if (completed.count(tid) == 0) {
          pending.push_back(spec);
        }
      }
    }

    const PlanResult plan = compute_optimal_task_order(rx, ry, pending, completed);

    std::string order_str;
    for (size_t i = 0; i < plan.order.size(); ++i) {
      if (i > 0) order_str += " -> ";
      order_str += plan.order[i];
    }
    RCLCPP_INFO(
      ctx_->node()->get_logger(),
      "[BT] Plano %s otimo calculado a partir de (%.2f, %.2f): [%s] (dist=%.2fm)",
      is_replan ? "DINAMICO" : "INICIAL", rx, ry, order_str.c_str(), plan.total_distance);

    {
      std::lock_guard<std::mutex> lock(ctx_->mutex_);
      ctx_->plan_accepted_phase_.clear();
      ctx_->planned_queue_.assign(plan.order.begin(), plan.order.end());
    }

    ctx_->publish_command({{"action", "submit_plan"}, {"task_order", plan.order}});
    return true;
  }

  std::shared_ptr<MissionContext> ctx_;
  std::string expected_phase_;
  std::chrono::steady_clock::time_point sent_at_;
};

// Cancela navegacao em andamento no Nav2 antes de replanejar
class CancelNavigation : public BT::SyncActionNode
{
public:
  CancelNavigation(const std::string & name, const BT::NodeConfiguration & cfg,
                   std::shared_ptr<MissionContext> ctx)
  : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override
  {
    RCLCPP_INFO(ctx_->node()->get_logger(), "[BT] Cancelando navegacao ativa para replanejar.");
    ctx_->cancel_navigation();
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<MissionContext> ctx_;
};

// Envia replan_ack ao avaliador e aguarda REPLAN_ACKNOWLEDGED
class AcknowledgeReplan : public BT::StatefulActionNode
{
public:
  AcknowledgeReplan(const std::string & name, const BT::NodeConfiguration & cfg,
                    std::shared_ptr<MissionContext> ctx)
  : BT::StatefulActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus onStart() override
  {
    {
      std::lock_guard<std::mutex> lock(ctx_->mutex_);
      ctx_->replan_acked_ = false;
    }
    send_ack();
    sent_at_ = std::chrono::steady_clock::now();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    {
      std::lock_guard<std::mutex> lock(ctx_->mutex_);
      if (ctx_->replan_acked_) {
        ctx_->needs_replan_ = false;
        return BT::NodeStatus::SUCCESS;
      }
    }
    if (std::chrono::steady_clock::now() - sent_at_ > 2000ms) {
      send_ack();
      sent_at_ = std::chrono::steady_clock::now();
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override {}

private:
  void send_ack()
  {
    ctx_->publish_command({
      {"action", "replan_ack"},
      {"reason", "Plano atualizado pela Arvore de Comportamentos para PACK_B incluindo T6 e T7"}
    });
  }

  std::shared_ptr<MissionContext> ctx_;
  std::chrono::steady_clock::time_point sent_at_;
};

// Seleciona a proxima tarefa da fila otimizada e exporta task_id e station no Blackboard
class SelectNextTask : public BT::SyncActionNode
{
public:
  SelectNextTask(const std::string & name, const BT::NodeConfiguration & cfg,
                 std::shared_ptr<MissionContext> ctx)
  : BT::SyncActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::OutputPort<std::string>("task_id"),
      BT::OutputPort<std::string>("station")
    };
  }

  BT::NodeStatus tick() override
  {
    std::lock_guard<std::mutex> lock(ctx_->mutex_);
    while (!ctx_->planned_queue_.empty() &&
           ctx_->completed_tasks_.count(ctx_->planned_queue_.front()) > 0)
    {
      ctx_->planned_queue_.pop_front();
    }
    if (ctx_->planned_queue_.empty()) {
      return BT::NodeStatus::FAILURE;
    }
    const std::string tid = ctx_->planned_queue_.front();
    auto it = ctx_->tasks_.find(tid);
    if (it == ctx_->tasks_.end()) {
      return BT::NodeStatus::FAILURE;
    }
    setOutput("task_id", tid);
    setOutput("station", it->second.station);
    ctx_->current_task_id_ = tid;
    ctx_->current_station_ = it->second.station;
    RCLCPP_INFO(
      ctx_->node()->get_logger(), "[BT] Proxima tarefa: %s (%s) na estacao %s",
      tid.c_str(), it->second.type.c_str(), it->second.station.c_str());
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<MissionContext> ctx_;
};

// Envia comando 'navigate' ao avaliador, navega via Nav2 e aguarda ARRIVED
class NavigateToStation : public BT::StatefulActionNode
{
public:
  NavigateToStation(const std::string & name, const BT::NodeConfiguration & cfg,
                    std::shared_ptr<MissionContext> ctx)
  : BT::StatefulActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("station")};
  }

  BT::NodeStatus onStart() override
  {
    auto st_opt = getInput<std::string>("station");
    if (!st_opt || st_opt->empty()) {
      return BT::NodeStatus::FAILURE;
    }
    station_ = *st_opt;
    retries_ = 0;
    nav_succeeded_at_.reset();
    retry_after_.reset();
    nav_sent_ = false;

    {
      std::lock_guard<std::mutex> lock(ctx_->mutex_);
      // Protecao critica: NUNCA envia navigate para estacao bloqueada (ex.: PACK_A)
      if (ctx_->blocked_stations_.count(station_) > 0) {
        RCLCPP_WARN(ctx_->node()->get_logger(),
                    "[BT] Bloqueio evitado: estacao %s esta interditada!", station_.c_str());
        return BT::NodeStatus::FAILURE;
      }
      auto it = ctx_->stations_.find(station_);
      if (it == ctx_->stations_.end()) {
        RCLCPP_ERROR(ctx_->node()->get_logger(), "[BT] Estacao desconhecida: %s", station_.c_str());
        return BT::NodeStatus::FAILURE;
      }
      target_x_ = it->second.first;
      target_y_ = it->second.second;
      ctx_->arrived_station_.clear();
    }

    // Informa o avaliador qual estacao estamos indo visitar
    ctx_->publish_command({{"action", "navigate"}, {"station", station_}});
    started_at_ = std::chrono::steady_clock::now();

    // Se ja estamos dentro da zona da estacao (ex.: entregas seguidas em PACK_B),
    // aguardamos brevemente o ARRIVED imediato do avaliador antes de acionar o Nav2
    auto pose = ctx_->get_robot_xy();
    if (pose.has_value() && euclidean(pose->first, pose->second, target_x_, target_y_) <= 0.60) {
      RCLCPP_INFO(ctx_->node()->get_logger(),
                  "[BT] Robo ja esta em %s; aguardando confirmacao ARRIVED...", station_.c_str());
    } else {
      start_nav2_goal();
    }
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    NavState state = NavState::IDLE;
    bool arrived = false;
    bool blocked = false;
    {
      std::lock_guard<std::mutex> lock(ctx_->mutex_);
      arrived = (ctx_->arrived_station_ == station_);
      blocked = (ctx_->blocked_stations_.count(station_) > 0);
      state = ctx_->nav_state_;
    }

    if (blocked) {
      ctx_->cancel_navigation();
      return BT::NodeStatus::FAILURE;
    }

    // Prioridade: assim que o avaliador confirma ARRIVED, encerra a navegacao!
    if (arrived) {
      ctx_->cancel_navigation();
      return BT::NodeStatus::SUCCESS;
    }

    const auto now = std::chrono::steady_clock::now();

    // Se estavamos esperando ARRIVED sem mover e passou 1.2s, aciona o Nav2
    if (!nav_sent_) {
      if (now - started_at_ > 1200ms) {
        start_nav2_goal();
      }
      return BT::NodeStatus::RUNNING;
    }

    // Espera breve entre tentativas em caso de obstaculo dinamico cruzando o corredor
    if (retry_after_.has_value()) {
      if (now >= *retry_after_) {
        retry_after_.reset();
        start_nav2_goal();
      }
      return BT::NodeStatus::RUNNING;
    }

    if (state == NavState::SUCCEEDED) {
      if (!nav_succeeded_at_.has_value()) {
        nav_succeeded_at_ = now;
      }
      const double waited = std::chrono::duration<double>(now - *nav_succeeded_at_).count();
      if (waited >= ctx_->arrival_timeout_sec()) {
        if (retries_ < ctx_->nav_max_retries()) {
          ++retries_;
          nav_succeeded_at_.reset();
          RCLCPP_WARN(
            ctx_->node()->get_logger(),
            "[BT] Nav2 chegou mas ARRIVED nao veio (deriva de localizacao?). Tentativa %d/%d...",
            retries_, ctx_->nav_max_retries());
          ctx_->publish_command({{"action", "navigate"}, {"station", station_}});
          start_nav2_goal();
        } else {
          return BT::NodeStatus::FAILURE;
        }
      }
    } else if (state == NavState::ABORTED || state == NavState::CANCELED) {
      if (retries_ < ctx_->nav_max_retries()) {
        ++retries_;
        RCLCPP_WARN(
          ctx_->node()->get_logger(),
          "[BT] Navegacao para %s abortada (obstaculo ou recovery). Reenviando (%d/%d)...",
          station_.c_str(), retries_, ctx_->nav_max_retries());
        retry_after_ = now + 800ms;
      } else {
        RCLCPP_ERROR(ctx_->node()->get_logger(),
                     "[BT] Falha definitiva ao navegar para %s.", station_.c_str());
        return BT::NodeStatus::FAILURE;
      }
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    RCLCPP_INFO(ctx_->node()->get_logger(),
                "[BT] NavigateToStation(%s) interrompido (halt) — parando Nav2.", station_.c_str());
    ctx_->cancel_navigation();
  }

private:
  void start_nav2_goal()
  {
    nav_sent_ = true;
    RCLCPP_INFO(ctx_->node()->get_logger(),
                "[BT] Enviando objetivo Nav2 -> %s (x=%.2f, y=%.2f)",
                station_.c_str(), target_x_, target_y_);
    ctx_->send_nav_goal(target_x_, target_y_);
  }

  std::shared_ptr<MissionContext> ctx_;
  std::string station_;
  double target_x_{0.0};
  double target_y_{0.0};
  int retries_{0};
  bool nav_sent_{false};
  std::chrono::steady_clock::time_point started_at_;
  std::optional<std::chrono::steady_clock::time_point> nav_succeeded_at_;
  std::optional<std::chrono::steady_clock::time_point> retry_after_;
};

// Publica 'complete' ao avaliador e aguarda TASK_COMPLETED
class CompleteTask : public BT::StatefulActionNode
{
public:
  CompleteTask(const std::string & name, const BT::NodeConfiguration & cfg,
               std::shared_ptr<MissionContext> ctx)
  : BT::StatefulActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("task_id")};
  }

  BT::NodeStatus onStart() override
  {
    auto tid_opt = getInput<std::string>("task_id");
    if (!tid_opt || tid_opt->empty()) {
      return BT::NodeStatus::FAILURE;
    }
    task_id_ = *tid_opt;
    {
      std::lock_guard<std::mutex> lock(ctx_->mutex_);
      ctx_->last_rejected_task_.clear();
    }
    ctx_->publish_command({{"action", "complete"}, {"task_id", task_id_}});
    sent_at_ = std::chrono::steady_clock::now();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    {
      std::lock_guard<std::mutex> lock(ctx_->mutex_);
      if (ctx_->completed_tasks_.count(task_id_) > 0) {
        if (!ctx_->planned_queue_.empty() && ctx_->planned_queue_.front() == task_id_) {
          ctx_->planned_queue_.pop_front();
        }
        return BT::NodeStatus::SUCCESS;
      }
      if (ctx_->last_rejected_task_ == task_id_) {
        return BT::NodeStatus::FAILURE;
      }
    }
    if (std::chrono::steady_clock::now() - sent_at_ > 3000ms) {
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override {}

private:
  std::shared_ptr<MissionContext> ctx_;
  std::string task_id_;
  std::chrono::steady_clock::time_point sent_at_;
};

// Mantem o robo aguardando caso conclua as 5 tarefas iniciais antes dos 45s
class WaitForDynamicEvent : public BT::StatefulActionNode
{
public:
  WaitForDynamicEvent(const std::string & name, const BT::NodeConfiguration & cfg,
                      std::shared_ptr<MissionContext> ctx)
  : BT::StatefulActionNode(name, cfg), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus onStart() override
  {
    RCLCPP_INFO(ctx_->node()->get_logger(),
                "[BT] Todas as tarefas atuais concluidas; aguardando evento dinamico ou FINISHED...");
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    std::lock_guard<std::mutex> lock(ctx_->mutex_);
    if (ctx_->finished_ || ctx_->needs_replan_) {
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override {}

private:
  std::shared_ptr<MissionContext> ctx_;
};

// =============================================================================
// 3.5. Logger ROS 2 da Arvore de Comportamentos em Tempo Real (/warehouse_bt/status)
// Publica a estrutura completa da arvore + estado atual de cada no (IDLE,
// RUNNING, SUCCESS, FAILURE) + estado da missao para o visualizador grafico.
// =============================================================================
class RosTreeStatusLogger : public BT::StatusChangeLogger
{
public:
  RosTreeStatusLogger(
    const BT::Tree & tree,
    std::shared_ptr<MissionContext> ctx)
  : BT::StatusChangeLogger(tree.rootNode()),
    root_(tree.rootNode()),
    ctx_(std::move(ctx))
  {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    pub_ = ctx_->node()->create_publisher<std_msgs::msg::String>("/warehouse_bt/status", qos);
    publish_snapshot();
  }

  void callback(
    BT::Duration /*timestamp*/,
    const BT::TreeNode & node,
    BT::NodeStatus prev_status,
    BT::NodeStatus status) override
  {
    if (status != BT::NodeStatus::IDLE) {
      const std::string line =
        node.name() + ": " + BT::toStr(prev_status) + " -> " + BT::toStr(status);
      if (transitions_.empty() || transitions_.back() != line) {
        transitions_.push_back(line);
        if (transitions_.size() > 14) {
          transitions_.pop_front();
        }
      }
    }
    publish_snapshot();
  }

  void flush() override
  {
    publish_snapshot();
  }

  void publish_snapshot()
  {
    json payload;
    payload["tree"] = serialize_node(root_);
    payload["transitions"] = std::vector<std::string>(transitions_.begin(), transitions_.end());

    {
      std::lock_guard<std::mutex> lock(ctx_->mutex_);
      payload["phase"] = ctx_->phase_;
      payload["finished"] = ctx_->finished_;
      payload["needs_replan"] = ctx_->needs_replan_;
      payload["current_task"] = ctx_->current_task_id_;
      payload["current_station"] = ctx_->current_station_;
      payload["planned_queue"] = std::vector<std::string>(
        ctx_->planned_queue_.begin(), ctx_->planned_queue_.end());
      payload["completed_tasks"] = std::vector<std::string>(
        ctx_->completed_tasks_.begin(), ctx_->completed_tasks_.end());
      payload["blocked_stations"] = std::vector<std::string>(
        ctx_->blocked_stations_.begin(), ctx_->blocked_stations_.end());
    }

    std_msgs::msg::String msg;
    msg.data = payload.dump();
    pub_->publish(msg);
  }

private:
  static json serialize_node(const BT::TreeNode * node)
  {
    json j;
    if (!node) {
      return j;
    }
    j["uid"] = node->UID();
    j["name"] = node->name();
    j["registration"] = node->registrationName();
    j["type"] = BT::toStr(node->type());
    j["status"] = BT::toStr(node->status());
    json children = json::array();
    if (const auto * ctrl = dynamic_cast<const BT::ControlNode *>(node)) {
      for (const auto * child : ctrl->children()) {
        children.push_back(serialize_node(child));
      }
    } else if (const auto * dec = dynamic_cast<const BT::DecoratorNode *>(node)) {
      if (dec->child()) {
        children.push_back(serialize_node(dec->child()));
      }
    }
    j["children"] = std::move(children);
    return j;
  }

  const BT::TreeNode * root_;
  std::shared_ptr<MissionContext> ctx_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  std::deque<std::string> transitions_;
};

}  // namespace robot_mission

// =============================================================================
// 4. Ponto de entrada: registra nos na BT, carrega o XML e executa a 10 Hz
// =============================================================================
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("warehouse_bt_node");
  auto ctx = std::make_shared<robot_mission::MissionContext>(node);

  // Executor ROS 2 em thread separada para callbacks (eventos, TF, Nav2) sem travar a BT
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  // Registra todos os nos customizados na fabrica do BehaviorTree.CPP v3
  BT::BehaviorTreeFactory bt_factory;
  bt_factory.registerBuilder<robot_mission::NeedsReplan>(
    "NeedsReplan", [ctx](const std::string & n, const BT::NodeConfiguration & c) {
      return std::make_unique<robot_mission::NeedsReplan>(n, c, ctx);
    });
  bt_factory.registerBuilder<robot_mission::HasPlannedTask>(
    "HasPlannedTask", [ctx](const std::string & n, const BT::NodeConfiguration & c) {
      return std::make_unique<robot_mission::HasPlannedTask>(n, c, ctx);
    });
  bt_factory.registerBuilder<robot_mission::IsChallengeFinished>(
    "IsChallengeFinished", [ctx](const std::string & n, const BT::NodeConfiguration & c) {
      return std::make_unique<robot_mission::IsChallengeFinished>(n, c, ctx);
    });
  bt_factory.registerBuilder<robot_mission::StartChallenge>(
    "StartChallenge", [ctx](const std::string & n, const BT::NodeConfiguration & c) {
      return std::make_unique<robot_mission::StartChallenge>(n, c, ctx);
    });
  bt_factory.registerBuilder<robot_mission::ComputeAndSubmitPlan>(
    "ComputeAndSubmitPlan", [ctx](const std::string & n, const BT::NodeConfiguration & c) {
      return std::make_unique<robot_mission::ComputeAndSubmitPlan>(n, c, ctx);
    });
  bt_factory.registerBuilder<robot_mission::CancelNavigation>(
    "CancelNavigation", [ctx](const std::string & n, const BT::NodeConfiguration & c) {
      return std::make_unique<robot_mission::CancelNavigation>(n, c, ctx);
    });
  bt_factory.registerBuilder<robot_mission::AcknowledgeReplan>(
    "AcknowledgeReplan", [ctx](const std::string & n, const BT::NodeConfiguration & c) {
      return std::make_unique<robot_mission::AcknowledgeReplan>(n, c, ctx);
    });
  bt_factory.registerBuilder<robot_mission::SelectNextTask>(
    "SelectNextTask", [ctx](const std::string & n, const BT::NodeConfiguration & c) {
      return std::make_unique<robot_mission::SelectNextTask>(n, c, ctx);
    });
  bt_factory.registerBuilder<robot_mission::NavigateToStation>(
    "NavigateToStation", [ctx](const std::string & n, const BT::NodeConfiguration & c) {
      return std::make_unique<robot_mission::NavigateToStation>(n, c, ctx);
    });
  bt_factory.registerBuilder<robot_mission::CompleteTask>(
    "CompleteTask", [ctx](const std::string & n, const BT::NodeConfiguration & c) {
      return std::make_unique<robot_mission::CompleteTask>(n, c, ctx);
    });
  bt_factory.registerBuilder<robot_mission::WaitForDynamicEvent>(
    "WaitForDynamicEvent", [ctx](const std::string & n, const BT::NodeConfiguration & c) {
      return std::make_unique<robot_mission::WaitForDynamicEvent>(n, c, ctx);
    });

  const std::string bt_xml =
    ament_index_cpp::get_package_share_directory("robot_mission") +
    "/behavior_trees/warehouse_mission.xml";
  RCLCPP_INFO(node->get_logger(), "[BT] Carregando arvore: %s", bt_xml.c_str());

  auto tree = bt_factory.createTreeFromFile(bt_xml);
  // Logger no terminal: exibe cada transicao da arvore ao vivo
  BT::StdCoutLogger cout_logger(tree);
  // Logger ROS 2: publica estrutura e estado ao vivo em /warehouse_bt/status para a GUI
  robot_mission::RosTreeStatusLogger ros_logger(tree, ctx);
  // Publicador ZMQ compativel com Groot (portas 1666/1667), se o usuario quiser conectar o Groot
  std::unique_ptr<BT::PublisherZMQ> zmq_pub;
  try {
    zmq_pub = std::make_unique<BT::PublisherZMQ>(tree);
    RCLCPP_INFO(node->get_logger(), "[BT] Groot ZMQ ativo nas portas 1666/1667.");
  } catch (const std::exception & exc) {
    RCLCPP_WARN(node->get_logger(), "[BT] Groot ZMQ indisponivel: %s", exc.what());
  }

  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  while (rclcpp::ok() && status == BT::NodeStatus::RUNNING) {
    status = tree.tickRoot();
    ros_logger.publish_snapshot();
    std::this_thread::sleep_for(100ms);
  }
  ros_logger.publish_snapshot();

  RCLCPP_INFO(
    node->get_logger(), "[BT] Execucao encerrada com status: %s",
    BT::toStr(status).c_str());

  executor.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  rclcpp::shutdown();
  return status == BT::NodeStatus::SUCCESS ? 0 : 1;
}
