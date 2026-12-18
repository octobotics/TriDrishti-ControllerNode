/**
 * @file i2wManager.hpp
 * @brief Declares i2wManager (node lifecycle wrapper) and i2wNode (the
 *        controller node: topics, services, control modes, UI watchdog).
 *
 * @author Priyanshu Srivastava
 * @date 2026-11-25
 */
#pragma once

#include <iostream>
#include <memory>

#include "i2w/impl.hpp"
#include "crawler_i2w_msgs/ui/joy.hpp"
#include "crawler_i2w_msgs/robot/cmd_vel.hpp"
#include "crawler_i2w_services/uirobotconnectioncheck.hpp"
#include "crawler_i2w_services/rasterManualControl.hpp"
#include "crawler_i2w_services/moveRobot.hpp"
#include "crawler_i2w_services/controlModeSwitching.hpp"
#include "logger.hpp"

#include <chrono>
#include <cstdio>
#include <ctime>
#include <string>
#include <thread>
#include <atomic>
#include <atomic>
#include <csignal>
#include <iostream>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <csignal>

#include "mcuSetting.hpp"

class i2wNode;

/**
 * @brief Owns the controller node and drives its lifecycle.
 *
 * Call the methods in this order: config(), init(), setup(), then tick()
 * repeatedly, and finally dispose(). Robot::Robot does this for the
 * application.
 */
class i2wManager
{
public:
    i2wManager();
    ~i2wManager();

    void config();
    void init();
    void setup();
    void tick();
    void dispose();

private:
    /// Node configuration (name and namespace), filled in by config().
    i2w::Config m_robotMcuConfig;
    /// The controller node. Created by init(), destroyed by dispose().
    std::unique_ptr<i2wNode> m_robotMcuNode;
};

/**
 * @brief The controller node.
 *
 * Merges joystick, mission and correction velocities into the final
 * `/cmd_vel` according to the active control mode, forwards raster-probe and
 * move-robot requests, and publishes a zero velocity while the operator UI
 * cannot be reached. All endpoints are created in OnSetup().
 */
class i2wNode final : public i2w::SystemBase
{
public:
    /**
     * @brief Source of the final `/cmd_vel`. Values match
     *        `crawler_i2w_services::ControlMode`.
     */
    enum class ControlModeType : std::uint8_t
    {
        ManualJoy = crawler_i2w_services::ControlMode::kControlModeManualJoy, ///< 0: joystick + correction (default).
        AutoMission = crawler_i2w_services::ControlMode::kControlModeAutoMission, ///< 1: `/mission/cmd_vel` + correction.
    };
    /**
     * @brief Creates the node. Endpoints are created later, in OnSetup().
     * @param config Node name, namespace and transport settings.
     */
    explicit i2wNode(i2w::Config config)
        : SystemBase(std::move(config))
    {
       LOG_INFO("i2wNode","Constructor");
    }

    /**
     * @brief Stops and joins the connection-monitor thread.
     */
    ~i2wNode()
    {
       connection_monitor_running_.store(false);
       if (connection_monitor_thread_.joinable())
       {
           connection_monitor_thread_.join();
       }
       LOG_INFO("i2wNode","Disconstructor");
    }

    i2w::LifecycleResult OnSetup() noexcept;
    i2w::LifecycleResult OnTick() noexcept;

    // publisher

    /// Publishes the final velocity on `/cmd_vel`.
    i2w::Publisher<crawler_i2w_msgs::cmd_vel> cmd_velPublisher_{};
    /// Publishes UI feedback (current velocity or limits) on `/cmd_vel_ui`.
    i2w::Publisher<crawler_i2w_msgs::cmd_vel_ui> cmd_vel_uiPublisher_;

    // subscriber

    /// Subscription to `/joy` (joystick input).
    i2w::Subscription<crawler_i2w_msgs::JoyMsgs> sub_{};
    /// Subscription to `/cmd_vel_correction`.
    i2w::Subscription<crawler_i2w_msgs::cmd_vel> cmd_vel_correction_sub_{};
    /// Subscription to `/mission/cmd_vel`.
    i2w::Subscription<crawler_i2w_msgs::cmd_vel> cmd_vel_mission_sub_{};


    // service server
    /// Server for `/move_robot_service` (forwarded to `/mcu/move_robot_service`).
    i2w::Server<crawler_i2w_services::MoveRobotRequest, crawler_i2w_services::MoveRobotResponse> move_robot_service_;
    /// Server for `/controller/control_mode` (switches the control mode).
    i2w::Server<crawler_i2w_services::ControlModeSwitchingRequest, crawler_i2w_services::ControlModeSwitchingResponse> control_mode_switching_service_;
    /// Server for `/controller/control_mode_status` (read-only mode query).
    i2w::Server<crawler_i2w_services::ControlModeStatusRequest,crawler_i2w_services::ControlModeStatusResponse> control_mode_status_service_;

    // service client
    /// Client for `/raster_linearActuator_move_service` (created, not called).
    i2w::Client<crawler_i2w_services::RasterLinearActuatorMoveRequest, crawler_i2w_services::RasterLinearActuatorMoveResponse> rasterLinearActuatorMoveClient_{};
    /// Client for `/raster_prob_stop_service` (created, not called).
    i2w::Client<crawler_i2w_services::RasterProbStopRequest, crawler_i2w_services::RasterProbStopResponse> rasterProbStopClient_{};
    /// Client for `/raster_prob_move_service` (joystick buttons B and X).
    i2w::Client<crawler_i2w_services::RasterProbMoveRequest, crawler_i2w_services::RasterProbMoveResponse> rasterProbMoveClient_{};
    /// Client for `/raster_prob_home_service` (created, not called).
    i2w::Client<crawler_i2w_services::RasterProbHomeRequest, crawler_i2w_services::RasterProbHomeResponse> rasterProbHomeClient_{};
    /// Client for `/mcu/move_robot_service`.
    i2w::Client<crawler_i2w_services::MoveRobotRequest, crawler_i2w_services::MoveRobotResponse> move_robot_client_;
    /// Client for `/ui_robot_connection_check` (created, not called).
    i2w::Client<crawler_i2w_services::UiRobotConnectionCheckRequest, crawler_i2w_services::UiRobotConnectionCheckReponse> uiRobotConnectionCheckclient_{};

    /// Final velocity published on `/cmd_vel`.
    crawler_i2w_msgs::cmd_vel cmd_vel_;
    /// Latest joystick velocity (from `/joy`).
    crawler_i2w_msgs::cmd_vel current_cmd_vel_;
    /// Latest correction velocity (from `/cmd_vel_correction`).
    crawler_i2w_msgs::cmd_vel current_cmd_vel_correction{};
    /// Latest mission velocity (from `/mission/cmd_vel`).
    crawler_i2w_msgs::cmd_vel current_cmd_vel_misssion{};
    crawler_i2w_msgs::JoyMsgs previous_joy_buttons_{};

    /// Used only by the commented-out service-based UI check.
    bool waiting_for_response_{false};
    /// `true` while the UI host answers ping. Set by the monitor thread.
    std::atomic<bool> is_ui_live_{false};
    /// Keeps the connection-monitor thread running. Cleared by the destructor.
    std::atomic<bool> connection_monitor_running_{false};
    /// Thread that calls isConnected() about once per second.
    std::thread connection_monitor_thread_{};
    /// Angular speed multiplier, 1 to 10 (angular limit = 2.5 * speed_factor).
    float speed_factor{1.0f}; // 1 second
    /// Active control mode. Changed by `/controller/control_mode`.
    ControlModeType current_mode = ControlModeType::ManualJoy;
    
    /// Used only by the commented-out service-based UI check.
    std::chrono::steady_clock::time_point next_call_{};
    /// Used only by the commented-out service-based UI check.
    std::chrono::steady_clock::time_point response_deadline_{};
    std::chrono::steady_clock::time_point next_telemetry_{};
    std::uint64_t cmd_vel_publish_count_{0};
    std::uint64_t cmd_vel_publish_errors_{0};

    void setUiLive(bool live);
    void publishCmd_Vel();
    void printTelemetryIfDue() noexcept;
    void callUiRobotConnectionCheckService();
    /// Declared but not defined or used.
    void configerLogger();
    void publishCmd_Vel_Ui(float maxLinear, float maxAngular, float linear, float angular, bool setMaxValue);
    float normalize(int16_t value, float max_output);

    // i2w service setup helper function
    bool isConnected();

    /**
     * @brief Creates a service client and stores it in @p destination.
     *
     * Uses the local plane, a 2000 ms call timeout and up to 10 outstanding
     * calls. If the client cannot be created, @p onFailure is called and
     * @p destination is left unchanged.
     *
     * @tparam RequestType  Service request type.
     * @tparam ResponseType Service response type.
     * @tparam ClientType   Type of the client member.
     * @param runtime      Runtime used to create the client.
     * @param serviceName  Name of the service to call.
     * @param destination  Member that receives the client.
     * @param onFailure    Called if the client cannot be created (may be empty).
     */
    template <typename RequestType, typename ResponseType, typename ClientType>
    void setupClient(
        i2w::RuntimeHandle &runtime,
        const std::string &serviceName,
        ClientType &destination,
        std::function<void()> onFailure) noexcept
    {

        i2w::ServiceOptions opts;
        opts.plane = i2w::EndpointPlane::Local;
        opts.max_outstanding_calls = 10;
        opts.call_timeout_ms = 2000;

        auto client = runtime.create_client<RequestType, ResponseType>(serviceName, opts);
        if (!client)
        {

            if (onFailure)
            {
                onFailure();
            }

            return;
        }

        destination = std::move(client.value());
    }

    /**
     * @brief Advertises a service server and stores it in @p serviceMember.
     *
     * Uses the local plane and reliable delivery.
     *
     * @tparam RequestT       Service request type.
     * @tparam ResponseT      Service response type.
     * @tparam ServiceMemberT Type of the server member.
     * @tparam CallbackT      Handler type, called as
     *                        `(const RequestT&, const i2w::Header&, ResponseT&)`.
     * @param topic                  Service name.
     * @param serviceMember          Member that receives the server.
     * @param callback               Request handler.
     * @param call_timeout_ms        Call timeout in ms (default 1000).
     * @param max_requests_per_spin  Requests handled per spin (default 100).
     * @param max_responses_per_spin Responses sent per spin (default 100).
     * @param server_queue_depth     Request queue depth (default 64).
     * @return `true` if the service was advertised, otherwise `false`.
     */
    template <typename RequestT, typename ResponseT, typename ServiceMemberT, typename CallbackT>
    bool advertiseService(
        const std::string &topic,
        ServiceMemberT &serviceMember,
        CallbackT &&callback,
        uint32_t call_timeout_ms = 1000,
        uint32_t max_requests_per_spin = 100,
        uint32_t max_responses_per_spin = 100,
        uint32_t server_queue_depth = 64)
    {
        i2w::ServiceOptions options;
        options.plane = i2w::EndpointPlane::Local;
        options.reliability = i2w::Reliability::Reliable;
        options.call_timeout_ms = call_timeout_ms;
        options.max_requests_per_spin = max_requests_per_spin;
        options.max_responses_per_spin = max_responses_per_spin;
        options.server_queue_depth = server_queue_depth;

        auto service = runtime().advertise_service<RequestT, ResponseT>(
            topic, std::forward<CallbackT>(callback), options);

        if (!service)
        {
            // Log("Failed to advertise service: " + topic);
            return false;
        }

        serviceMember = std::move(service.value());
        return true;
    }
};
