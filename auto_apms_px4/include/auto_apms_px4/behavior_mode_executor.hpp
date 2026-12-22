// Copyright 2024 Robin Müller
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <chrono>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <utility>

#include "auto_apms_behavior_tree/executor/behavior_spec.hpp"
#include "auto_apms_behavior_tree/executor/generic_executor_node.hpp"
#include "auto_apms_interfaces/action/start_tree_executor.hpp"
#include "auto_apms_interfaces/srv/set_behavior.hpp"
#include "auto_apms_px4/mode_registration.hpp"
#include "auto_apms_px4/vehicle_command_client.hpp"
#include "auto_apms_util/action_context.hpp"
#include "px4_ros2/components/mode.hpp"
#include "px4_ros2/components/mode_executor.hpp"
#include "px4_ros2/control/setpoint_types/direct_actuators.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace auto_apms_px4
{

/**
 * @ingroup auto_apms_px4
 * @brief Registration placeholder PX4 mode owned by a BehaviorModeExecutor.
 *
 * This mode exists only because px4_ros2 requires every mode to declare at least one setpoint type and because a
 * mode executor must own a mode. It is never meant to actively fly: whenever the executor is in charge it keeps the
 * builtin, vehicle-type-aware Loiter mode scheduled, which both provides a fixed-wing- and multicopter-safe hold and
 * prevents this mode from becoming the active setpoint source. It declares a direct-actuators setpoint type only to
 * satisfy that requirement (it needs no position estimate to be valid) but never publishes a setpoint, so it drives no
 * airframe should the mode ever become active. The mode is also where behavior completion is reported to the FMU (see
 * BehaviorModeExecutor::CompletionReaction::COMPLETE).
 */
class BehaviorOwnedMode : public px4_ros2::ModeBase
{
public:
  BehaviorOwnedMode(rclcpp::Node & node, const px4_ros2::ModeBase::Settings & settings);

  void onActivate() override {}
  void onDeactivate() override {}
  void updateSetpoint(float dt_s) override;

  /**
   * @brief Report completion of the mode to the FMU. Only takes effect while the mode is active.
   * @param result PX4 result code.
   */
  void finish(px4_ros2::Result result) { completed(result); }

private:
  std::shared_ptr<px4_ros2::DirectActuatorsSetpointType> actuator_setpoint_ptr_;
};

/**
 * @ingroup auto_apms_px4
 * @brief PX4 mode executor that runs an AutoAPMS behavior in-process when put in charge by the FMU.
 *
 * The behavior tree is built ahead of time and kept detached (see prepareTree): the potentially expensive tree
 * construction (which instantiates the ROS 2 waitables of the behavior tree nodes) happens once when the node is
 * constructed and again after every run, off the activation path. Except for the first one, trees are built on their
 * own thread, so the node keeps answering PX4 meanwhile. No behavior is ticked during a build: an
 * activation waits for it. When the owned mode is selected (RC switch, GCS or
 * `ActivateImmediately`), PX4 puts this executor in charge and `onActivate()` hands the pre-built tree to the
 * in-process executor (@p engine) via `startExecution`, so activation only recreates the lightweight execution timer
 * and starts ticking. A pilot override or failsafe triggers `onDeactivate()`, which terminates the behavior. When the
 * behavior finishes, a configurable in-charge reaction (hold/RTL/land/disarm/complete/none) is performed and a fresh
 * tree is prepared for the next activation.
 *
 * The behavior itself is built from standard AutoAPMS nodes, preferably the vehicle command nodes that talk to
 * PX4 directly (skill nodes such as GoTo additionally require the PX4 skills to be running).
 * Before starting, the executor publishes its `VehicleCommand` source component on the global blackboard (under the
 * key configured via the `AUTO_APMS_PX4_SOURCE_COMPONENT_GLOBAL_KEY` compile definition) so that ownership-aware
 * nodes (e.g. `%SendCmdSetNavState`) can attribute their commands to the executor.
 *
 * To add behavior that is specific to a system, derive from this class and host it with a node derived from
 * BehaviorModeExecutorNode.
 */
class BehaviorModeExecutor : public px4_ros2::ModeExecutorBase
{
public:
  using ExecutionResult = auto_apms_behavior_tree::TreeExecutorBase::ExecutionResult;

  /// Reaction performed when a behavior terminates or fails, using the in-charge executor API.
  enum class CompletionReaction
  {
    HOLD,      ///< Schedule the owned mode (hold position) and stay in charge.
    RTL,       ///< Return to launch.
    LAND,      ///< Land at the current position.
    DISARM,    ///< Disarm the vehicle.
    COMPLETE,  ///< Report the owned mode as completed to the FMU (relinquish charge).
    NONE       ///< Do nothing and stay in charge.
  };

  struct Config
  {
    CompletionReaction on_completion{CompletionReaction::HOLD};  ///< Reaction after the behavior succeeds.
    CompletionReaction on_failure{CompletionReaction::HOLD};     ///< Reaction after the behavior fails.
    bool defer_failsafes{false};  ///< Defer FMU failsafes while a behavior is running (in-charge privilege).
  };

  /// Default time to wait for the owned mode's nav_state to become active in requestAndVerifyActivation().
  static constexpr std::chrono::milliseconds DEFAULT_ACTIVATION_TIMEOUT{5000};

  /**
   * @brief Constructor.
   * @param owned_mode Placeholder mode owned by this executor.
   * @param settings PX4 mode executor settings (activation policy).
   * @param config_provider Callable returning the current Config (completion reactions and failsafe deferral). It is
   *   invoked at the start of every activation, so runtime parameter changes take effect on the next run. It must stay
   *   valid for the lifetime of this executor and is expected to keep any underlying parameter listener alive. The
   *   behavior to run is not part of this config; it is held internally and changed via setBehavior().
   * @param initial_spec Behavior to run initially (seeded from the node's read-only behavior parameters).
   * @param engine In-process behavior tree executor used to run the behavior.
   */
  BehaviorModeExecutor(
    BehaviorOwnedMode & owned_mode, const px4_ros2::ModeExecutorBase::Settings & settings,
    std::function<Config()> config_provider, auto_apms_behavior_tree::BehaviorSpec initial_spec,
    auto_apms_behavior_tree::GenericTreeExecutorNode & engine);

  void onActivate() override;
  void onDeactivate(DeactivateReason reason) override;

  /**
   * @brief Build the current behavior tree and keep it detached, ready to be executed on the next activation.
   *
   * Builds the tree for the currently set behavior (see setBehavior) via the in-process executor's
   * makeTreeConstructorWithBuildHandler. This is the expensive step (it instantiates the ROS 2 waitables of the
   * behavior tree nodes) and blocks until it is done. It is called once when the node is constructed (before FMU
   * registration, so a build failure prevents the mode from being registered).
   * @throw std::exception if the tree cannot be built (e.g. an invalid build request).
   */
  void prepareTree();

  /// Called on the node's thread with the outcome of setBehavior() and, on failure, the build error.
  using SetBehaviorCallback = std::function<void(bool success, const std::string & message)>;

  /**
   * @brief Verify a candidate behavior and, if valid, make it the current behavior.
   *
   * Builds the candidate behavior's tree on the build thread and returns immediately. Building validates the tree
   * structure and instantiates its nodes, so a malformed or unresolvable behavior fails here. On success the freshly
   * built tree and the candidate spec are latched together (they become what the next activation runs); on failure the
   * previously prepared tree and spec are left untouched. A candidate without a build handler gets the one that is
   * currently loaded; another build handler builds this behavior only (if the `allow_other_build_handlers` option
   * allows it).
   * @param candidate Behavior to verify and set.
   * @param on_done Receives the outcome.
   */
  void setBehavior(auto_apms_behavior_tree::BehaviorSpec candidate, SetBehaviorCallback on_done);

  /// Whether a tree is being built on the build thread or waits for it.
  bool isBuilding() const { return !builds_.empty(); }

  /**
   * @brief Request activation of the owned mode from ROS 2 and wait until it is confirmed in charge.
   *
   * Commands the FMU to switch to the owned mode and blocks until the vehicle reports the owned mode's nav_state as
   * active (i.e. this executor has been put in charge and onActivate() has run the prepared tree). Whether activation
   * is granted depends on the configured activation policy and the vehicle state (e.g. it must be armed under the
   * `armed` policy).
   * @param timeout Maximum time to wait for the owned mode to become active.
   * @return `true` if the owned mode became active within @p timeout, `false` otherwise.
   */
  bool requestAndVerifyActivation(std::chrono::milliseconds timeout = DEFAULT_ACTIVATION_TIMEOUT);

  /**
   * @brief Parse a string into a CompletionReaction.
   * @throw std::invalid_argument if the value is not a valid reaction.
   */
  static CompletionReaction reactionFromString(const std::string & str);

  /**
   * @brief Handle the termination of the behavior running on the in-process executor.
   *
   * Translates the tree execution result into a px4_ros2::Result and performs the configured completion reaction.
   * Intended to be called from the owning node's `TreeExecutorBase::onTermination` override.
   * @param result Final result of the tree execution.
   */
  void onExecutionResult(ExecutionResult result);

private:
  /**
   * @brief Build a detached behavior tree for @p spec.
   *
   * Publishes the mode-executor-active flag on the global blackboard (so the behavior tree nodes pick it up as they
   * construct) and builds the tree via the in-process executor's makeTreeConstructor.
   * @throw std::exception if the tree cannot be built.
   */
  std::unique_ptr<auto_apms_behavior_tree::Tree> buildTree(const auto_apms_behavior_tree::BehaviorSpec & spec);

  /// Queue a build of @p spec for the build thread. Its tree and spec are latched if it succeeds.
  void startBuild(auto_apms_behavior_tree::BehaviorSpec spec, SetBehaviorCallback on_done);

  /// Block until the first queued build is done, then latch its tree and report the outcome.
  void finishBuild();

  void performReaction(CompletionReaction reaction, ExecutionResult result);

  /**
   * @brief Schedule the builtin PX4 Loiter mode.
   *
   * Loiter is the vehicle-type-aware hold mode (position hold for multicopters, orbit for fixed-wing), making it the
   * safe way to hold for both airframes. It has no completion signal, so this schedule method takes no on_completed
   * callback.
   */
  void scheduleLoiter();

  rclcpp::Node & node_;
  BehaviorOwnedMode & owned_mode_;
  auto_apms_behavior_tree::GenericTreeExecutorNode & behavior_executor_;
  std::function<Config()> config_provider_;
  Config config_;  ///< Snapshot of the configuration, refreshed from config_provider_ on each activation.
  auto_apms_behavior_tree::BehaviorSpec
    current_spec_;  ///< Currently set behavior; authoritative source for what prepareTree() builds.
  VehicleCommandClient vehicle_command_client_;  ///< Used to request activation of the owned mode from ROS 2.
  /// Detached, pre-built behavior tree handed to the executor on activation (see prepareTree).
  std::unique_ptr<auto_apms_behavior_tree::Tree> prepared_tree_ptr_;

  /* Build thread. All but the build itself happens on the node's thread, so no state is shared between the two. */

  struct Build
  {
    auto_apms_behavior_tree::BehaviorSpec spec;
    SetBehaviorCallback on_done;
  };
  std::deque<Build> builds_;                  ///< The first one is running once build_ is valid.
  rclcpp::TimerBase::SharedPtr build_timer_;  ///< Starts the builds and polls for their end. Canceled while idle.
  /// Last member: its destructor joins the thread.
  std::future<std::unique_ptr<auto_apms_behavior_tree::Tree>> build_;
};

/**
 * @ingroup auto_apms_px4
 * @brief ROS 2 component that hosts a BehaviorModeExecutor and its owned mode on an in-process behavior tree executor
 * node.
 *
 * Configuration is entirely parameter driven. Registration-time parameters are read once here in the constructor and
 * are declared read only; the remaining parameters are dynamic and re-read on each activation, so they can be changed
 * at runtime (e.g. via `ros2 param set`) and take effect the next time the executor is put in charge:
 * - `activation` (string, read only): `armed`, `always` or `immediately`
 *   (see px4_ros2::ModeExecutorBase::Settings::Activation). Latched at mode registration.
 * - `mode_name` (string, read only): Registered name of the owned PX4 mode. Latched at mode registration.
 * - `on_completion` / `on_failure` (string, dynamic): Reaction after the behavior succeeds/fails
 *   (`hold`, `rtl`, `land`, `disarm`, `complete`, `none`).
 * - `defer_failsafes` (bool, dynamic): Defer FMU failsafes while a behavior is running.
 * - `behavior.build_request` / `behavior.entry_point` / `behavior.node_manifest` (dynamic): Which behavior to run.
 * - `build_handler` (string), `tick_rate` (double), `groot2_port` (int): Standard behavior tree executor parameters
 *   consumed via inherited GenericTreeExecutorNode.
 *
 * This node disables GenericTreeExecutorNode's strict unkown parameter removal via
 * TreeExecutorNodeOptions so these behavior-specific parameters can coexist on the same node.
 *
 * Registration with the FMU (a blocking operation) happens in the constructor and is delegated to a
 * ModeRegistrationHandler. Unlike a plain mode registered via ModeRegistrationFactory, the owned mode is not
 * announced on the `registered_modes` topic: a mode executor cannot be put in charge by another mode executor, so it
 * is not a target for `SendCmdSetNavState`-based orchestration from a behavior tree. Mode executors instead serve as a
 * mechanism to trigger automation from PX4 itself (RC switch, GCS, `ActivateImmediately`).
 *
 * The behavior to run is not changed through the `behavior.*` parameters (which are read only and only seed the
 * initial behavior). Instead the node offers two interfaces that both verify a new behavior by building its tree
 * before latching it (an invalid behavior is rejected and the previously set one is kept):
 * - a `~/set_behavior` service (`auto_apms_interfaces::srv::SetBehavior`): safely change the current behavior without
 *   running it.
 * - a `~/start` action (`auto_apms_interfaces::action::StartTreeExecutor`): change the behavior and trigger it from
 *   ROS 2 by requesting activation of the owned mode. A goal whose behavior does not build is aborted. Activation is
 * confirmed by waiting for the owned mode's nav_state to become active. Attached goals (`attach=true`) stay open and
 * return the tree result on termination; detached goals succeed once activation is verified.
 */
class BehaviorModeExecutorNode : public auto_apms_behavior_tree::GenericTreeExecutorNode
{
public:
  using StartAction = auto_apms_interfaces::action::StartTreeExecutor;
  using StartActionContext = auto_apms_util::ActionContext<StartAction>;
  using StartGoalHandle = rclcpp_action::ServerGoalHandle<StartAction>;
  using SetBehaviorSrv = auto_apms_interfaces::srv::SetBehavior;

  /// Creates the mode executor from the arguments of BehaviorModeExecutor's constructor.
  using ModeExecutorFactory = std::function<std::unique_ptr<BehaviorModeExecutor>(
    BehaviorOwnedMode &, const px4_ros2::ModeExecutorBase::Settings &, std::function<BehaviorModeExecutor::Config()>,
    auto_apms_behavior_tree::BehaviorSpec, auto_apms_behavior_tree::GenericTreeExecutorNode &)>;

  /// @brief Factory for @p ExecutorT, a class derived from BehaviorModeExecutor that inherits its constructor.
  template <class ExecutorT>
  static ModeExecutorFactory makeFactory()
  {
    return [](auto &&... args) { return std::make_unique<ExecutorT>(std::forward<decltype(args)>(args)...); };
  }

  /**
   * @brief Constructor.
   * @param options ROS 2 node options.
   * @param make_executor Creates the hosted mode executor. A derived node passes `makeFactory<MyExecutor>()` to host
   *   its own specialization of BehaviorModeExecutor.
   */
  explicit BehaviorModeExecutorNode(
    const rclcpp::NodeOptions & options,
    const ModeExecutorFactory & make_executor = makeFactory<BehaviorModeExecutor>());

protected:
  void onTermination(const ExecutionResult & result) override;

private:
  static px4_ros2::ModeExecutorBase::Settings::Activation activationFromString(const std::string & str);

  /* set_behavior service */
  void handleSetBehavior(
    std::shared_ptr<rclcpp::Service<SetBehaviorSrv>> service_ptr, std::shared_ptr<rmw_request_id_t> request_id_ptr,
    std::shared_ptr<SetBehaviorSrv::Request> request_ptr);

  /* StartTreeExecutor action */
  rclcpp_action::GoalResponse handleStartGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const StartAction::Goal> goal_ptr);
  rclcpp_action::CancelResponse handleStartCancel(std::shared_ptr<StartGoalHandle> goal_handle_ptr);
  void handleStartAccept(std::shared_ptr<StartGoalHandle> goal_handle_ptr);
  void activateForGoal(std::shared_ptr<StartGoalHandle> goal_handle_ptr);

  /// Why the behavior cannot be changed now, empty if it can.
  std::string reasonNotToChangeBehavior();

  std::unique_ptr<BehaviorOwnedMode> owned_mode_ptr_;
  std::unique_ptr<BehaviorModeExecutor> mode_executor_ptr_;
  ModeRegistrationHandler registration_handler_;

  rclcpp::Service<SetBehaviorSrv>::SharedPtr set_behavior_service_ptr_;
  rclcpp_action::Server<StartAction>::SharedPtr start_action_ptr_;
  StartActionContext start_action_context_;
  bool start_goal_pending_{false};  ///< A goal was accepted, but its behavior is not activated yet.
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr reject_parameters_while_building_ptr_;
};

}  // namespace auto_apms_px4
