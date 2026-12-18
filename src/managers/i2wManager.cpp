/**
 * @file i2wManager.cpp
 * @brief Implementation of i2wManager (node lifecycle) and i2wNode
 *        (topics, services, control modes and UI watchdog).
 *
 * i2wNode merges joystick, mission and correction velocities into the final
 * `/cmd_vel` according to the active control mode, forwards raster-probe and
 * move-robot requests, and publishes a zero velocity while the operator UI
 * cannot be reached.
 *
 * @author Priyanshu Srivastava
 * @date 2026-11-25
 */

#include "managers/i2wManager.hpp"

/**
 * @brief Constructs the manager. The node is not created until init().
 */
i2wManager::i2wManager()
{
    LOG_INFO("i2wManager", "Constructor");
}

/**
 * @brief Destroys the manager and disposes of the node (see dispose()).
 */
i2wManager::~i2wManager()
{
    dispose();
    LOG_INFO("i2wManager", "Disconstructor");
}

/**
 * @brief Fills in the node configuration.
 *
 * Sets the node name to `robotMcu` and the namespace to `""`.
 *
 * @note The eCAL network profile (`config/ecal-network-udp.yaml`) is not
 *       applied: that assignment is commented out, so the node communicates
 *       on the same host only.
 */
void i2wManager::config()
{
    LOG_INFO("i2wManager", "Configuring MCU Node");

    m_robotMcuConfig.node_name = "robotMcu";
    m_robotMcuConfig.ns = "";
    // m_robotMcuConfig.transport.network_profile_file =
    //     "src/TriDrishti-ControllerNode/config/ecal-network-udp.yaml";
}

/**
 * @brief Creates the i2wNode from the configuration set by config().
 *
 * Call config() first. Calling init() again replaces the existing node.
 */
void i2wManager::init()
{

    LOG_INFO("i2wManager", "Initializing MCU Node");

    m_robotMcuNode = std::make_unique<i2wNode>(m_robotMcuConfig);
}

/**
 * @brief Runs the node's setup, which calls i2wNode::OnSetup().
 *
 * Prints an error and returns if init() has not been called. The result of
 * the setup is not checked.
 */
void i2wManager::setup()
{
    if (!m_robotMcuNode)
    {
        std::cerr << "ERROR: Node not initialized.\n";
        return;
    }

    m_robotMcuNode->Setup();
}

/**
 * @brief Runs one control cycle of the node, which calls i2wNode::OnTick().
 *
 * Does nothing if the node has not been created.
 */
void i2wManager::tick()
{
    if (!m_robotMcuNode)
        return;

    m_robotMcuNode->Tick();
}

/**
 * @brief Destroys the node, which stops and joins its connection-monitor
 *        thread.
 *
 * Safe to call more than once.
 */
void i2wManager::dispose()
{
    if (m_robotMcuNode)
    {
        std::cout << "Disposing MCU Node\n";
        m_robotMcuNode.reset();
    }
}

/**
 * @brief Creates every topic, service and client, and starts the UI
 *        connection-monitor thread.
 *
 * Subscriptions (best effort, queue depth 32, drop oldest):
 * - `/joy`: joystick input. Used only while the UI is live. Updates the manual
 *   velocity, the speed factor and the raster-probe buttons (see the table
 *   below).
 * - `/cmd_vel_correction`: correction velocity, stored for publishCmd_Vel().
 * - `/mission/cmd_vel`: mission velocity, stored for publishCmd_Vel().
 *
 * Publishers: `/cmd_vel` and `/cmd_vel_ui`.
 *
 * Service servers (reliable, 1000 ms timeout):
 * - `/move_robot_service`: if the UI is live, forwards the request to
 *   `/mcu/move_robot_service` and returns `result = true`; otherwise returns
 *   `result = false`.
 * - `/controller/control_mode`: switches between ManualJoy and AutoMission.
 *   Returns `success = 0` when the mode changed and `success = 1` when the
 *   requested mode is already active or unknown.
 * - `/controller/control_mode_status`: returns the active mode with
 *   `success = 0`. Does not change the mode.
 *
 * Service clients (2000 ms timeout): `/mcu/move_robot_service`,
 * `/ui_robot_connection_check`, `/raster_prob_home_service`,
 * `/raster_prob_move_service`, `/raster_prob_stop_service` and
 * `/raster_linearActuator_move_service`. A client that cannot be created is
 * reported and skipped.
 *
 * Joystick mapping:
 * | Input        | Action                                                   |
 * |--------------|----------------------------------------------------------|
 * | `axis2`      | linear velocity = -normalize(axis2, 10)                  |
 * | `axis0`      | angular velocity = -normalize(axis0, 2.5 * speed_factor) |
 * | deadband     | values with magnitude below 1.0 are set to 0             |
 * | `button4` (Y)| speed_factor + 1 (max 10), limits sent on `/cmd_vel_ui`  |
 * | `button0` (A)| speed_factor - 1 (min 1), limits sent on `/cmd_vel_ui`   |
 * | `button1` (B)| raster probe move right: `{id: -1, direction: true}`     |
 * | `button2` (X)| raster probe move left: `{id: 1, direction: false}`      |
 *
 * The monitor thread calls isConnected() about once per second and stores
 * the result with setUiLive(). It runs outside the tick so that a slow ping
 * cannot delay service replies.
 *
 * @return i2w::Ok() on success, or i2w::Fail() if a service could not be
 *         advertised.
 */
i2w::LifecycleResult i2wNode::OnSetup() noexcept
{
    LOG_INFO("i2wNode", "OnSetup");

    i2w::SubscriptionOptions opts;
    opts.plane = i2w::EndpointPlane::Local;
    opts.reliability = i2w::Reliability::BestEffort;
    opts.queue_depth = 32;
    opts.overflow_policy = i2w::OverflowPolicy::DropOldest;

    auto subscription = runtime().subscribe<crawler_i2w_msgs::JoyMsgs>(
        "/joy",
        [this](const i2w::Sample<crawler_i2w_msgs::JoyMsgs> &sample)
        {
            const auto previous_buttons = previous_joy_buttons_;
            previous_joy_buttons_ = sample.value;
            if (is_ui_live_)
            {
                // if (sample.value.button0) //A
                // {
                //     rasterProbHomeClient_.call({0}, static_cast<std::int64_t>(runtime().clock().now().ns), [](const i2w::Sample<crawler_i2w_services::RasterProbHomeResponse> &response)
                //                                { std::cout << "Raster Prob Home Service Response: " << (response.value.status ? "Success" : "Failure") << std::endl; });
                // }
                // if (sample.value.button4) //Y
                // {
                //     rasterProbStopClient_.call({0}, static_cast<std::int64_t>(runtime().clock().now().ns), [](const i2w::Sample<crawler_i2w_services::RasterProbStopResponse> &response)
                //                                { std::cout << "Raster Prob Stop Service Response: " << (response.value.status ? "Success" : "Failure") << std::endl; });
                // }
                if (sample.value.button1 && !previous_buttons.button1) //B
                {
                    rasterProbMoveClient_.call({-1, true}, static_cast<std::int64_t>(runtime().clock().now().ns), [](const i2w::Sample<crawler_i2w_services::RasterProbMoveResponse> &response)
                                               { std::cout << "Raster Prob Move Right Service Response: " << (response.value.status ? "Success" : "Failure") << std::endl; });
                }
                if (sample.value.button2 && !previous_buttons.button2) //X
                {
                    rasterProbMoveClient_.call({1, false}, static_cast<std::int64_t>(runtime().clock().now().ns), [](const i2w::Sample<crawler_i2w_services::RasterProbMoveResponse> &response)
                                               { std::cout << "Raster Prob Move Left Service Response: " << (response.value.status ? "Success" : "Failure") << std::endl; });
                }

                if (sample.value.button4 && !previous_buttons.button4) //Y
                {
                    speed_factor++;
                    if (speed_factor > 10)
                    {
                        speed_factor = 10;
                    }
                    publishCmd_Vel_Ui(10, 2.5 * speed_factor, 0, 0, 1);

                    std::cout << "Speed Factor: " << speed_factor << std::endl;
                }
                if (sample.value.button0 && !previous_buttons.button0)
                {
                    speed_factor--;
                    if (speed_factor < 1)
                    {
                        speed_factor = 1;
                    }

                    publishCmd_Vel_Ui(10, 2.5 * speed_factor, 0, 0, 1);

                    std::cout << "Speed Factor: " << speed_factor << std::endl;
                }

                current_cmd_vel_.linearVelocity = -normalize(sample.value.axis2, 10);
                current_cmd_vel_.angularVelocity = -normalize(sample.value.axis0, 2.5 * speed_factor);
                current_cmd_vel_.timestamp = static_cast<std::uint64_t>(runtime().clock().now().ns);

                if (current_cmd_vel_.linearVelocity > -1.0f &&
                    current_cmd_vel_.linearVelocity < 1.0f)
                {
                    current_cmd_vel_.linearVelocity = 0.0f;
                }

                if (current_cmd_vel_.angularVelocity > -1.0f &&
                    current_cmd_vel_.angularVelocity < 1.0f)
                {
                    current_cmd_vel_.angularVelocity = 0.0f;
                }


                // cmd val correction value merge

                // cmd_vel_.linearVelocity += current_cmd_vel_correction.linearVelocity;
                // cmd_vel_.angularVelocity += current_cmd_vel_correction.angularVelocity;

                // (void)publisher_.publish(cmd_vel_, static_cast<std::int64_t>(cmd_vel_.timestamp));
                // std::cout << "Published cmd_vel: linearVelocity -> " << cmd_vel_.linearVelocity << " angularVelocity -> " << cmd_vel_.angularVelocity << std::endl;
            }
        },
        opts);
    sub_ = std::move(subscription.value());

    i2w::SubscriptionOptions optsCmdVelCorrection;
    optsCmdVelCorrection.plane = i2w::EndpointPlane::Local;
    optsCmdVelCorrection.reliability = i2w::Reliability::BestEffort;
    optsCmdVelCorrection.queue_depth = 32;
    optsCmdVelCorrection.overflow_policy = i2w::OverflowPolicy::DropOldest;

    auto cmd_vel_correction_sub = runtime().subscribe<crawler_i2w_msgs::cmd_vel>(
        "/cmd_vel_correction",
        [this](const i2w::Sample<crawler_i2w_msgs::cmd_vel> &sample)
        {
            current_cmd_vel_correction = sample.value;
        },
        optsCmdVelCorrection);
    cmd_vel_correction_sub_ = std::move(cmd_vel_correction_sub.value());

    // mission cmd_vel

    auto cmd_vel_mission_sub = runtime().subscribe<crawler_i2w_msgs::cmd_vel>(
        "/mission/cmd_vel",
        [this](const i2w::Sample<crawler_i2w_msgs::cmd_vel> &sample)
        {
            current_cmd_vel_misssion = sample.value;
        },
        optsCmdVelCorrection);
    cmd_vel_mission_sub_ = std::move(cmd_vel_mission_sub.value());

    i2w::PublisherOptions cmdVelPubOpt;
    cmdVelPubOpt.plane = i2w::EndpointPlane::Local;

    auto cmd_velPublisher = runtime().advertise<crawler_i2w_msgs::cmd_vel>("/cmd_vel", cmdVelPubOpt);

    cmd_velPublisher_ = std::move(cmd_velPublisher.value());

    bool ok = advertiseService<crawler_i2w_services::MoveRobotRequest,
                               crawler_i2w_services::MoveRobotResponse>(
        "/move_robot_service",
        move_robot_service_,
        [this](const crawler_i2w_services::MoveRobotRequest &request, const i2w::Header &header,
               crawler_i2w_services::MoveRobotResponse &response)
        {
            if (is_ui_live_)
            {
                move_robot_client_.call({request.distance, request.speed}, static_cast<std::int64_t>(runtime().clock().now().ns), [](const i2w::Sample<crawler_i2w_services::MoveRobotResponse> &response)
                                        { std::cout << "Raster Prob Move Right Service Response: " << (response.value.result ? "Success" : "Failure") << std::endl; });
                response.result = true;
            }
            else
            {
                std::cout << "Ui is not avaliable, Connent to Ui First" << std::endl;
            }
        });
    if (!ok)
        return i2w::Fail();

    ok = advertiseService<crawler_i2w_services::ControlModeSwitchingRequest,
                          crawler_i2w_services::ControlModeSwitchingResponse>(
        "/controller/control_mode",
        control_mode_switching_service_,
        [this](const crawler_i2w_services::ControlModeSwitchingRequest &request, const i2w::Header &header,
               crawler_i2w_services::ControlModeSwitchingResponse &response)
        {
            LOG_INFO("ControlModeSwitching Service", "Control Mode Switching Request");
            response = {};
            response.success = 1;
            response.active_mode = static_cast<std::uint8_t>(current_mode);

            if (request.requested_mode == crawler_i2w_services::ControlMode::kControlModeManualJoy && current_mode != ControlModeType::ManualJoy)
            {
                current_mode = ControlModeType::ManualJoy;
                response.active_mode = crawler_i2w_services::ControlMode::kControlModeManualJoy;
                response.success = 0;

                LOG_INFO("ControlModeSwitching Service", "Set Control Mode to Manual Joy");
            }
            else if (request.requested_mode == crawler_i2w_services::ControlMode::kControlModeAutoMission && current_mode != ControlModeType::AutoMission)
            {
                current_mode = ControlModeType::AutoMission;
                response.active_mode = crawler_i2w_services::ControlMode::kControlModeAutoMission;
                response.success = 0;

                LOG_INFO("ControlModeSwitching Service", "Set Control Mode to Auto Mission");
            }
            else
            {
                // Keep current_mode and active_mode unchanged.
                response.success = 1U;

                LOG_ERROR("ControlModeSwitching Service", "Invalid requested control mode");
            }


            response.timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                        std::chrono::system_clock::now().time_since_epoch())
                                        .count();
        });
    if (!ok)
        return i2w::Fail();

    ok = advertiseService<
        crawler_i2w_services::ControlModeStatusRequest,
        crawler_i2w_services::ControlModeStatusResponse>(
        "/controller/control_mode_status",
        control_mode_status_service_,
        [this](
            const crawler_i2w_services::ControlModeStatusRequest&,
            const i2w::Header&,
            crawler_i2w_services::ControlModeStatusResponse& response)
        {
            response = {};
            response.success = 0U;  // Existing inverted convention: success.
            response.active_mode = static_cast<std::uint8_t>(current_mode);

            std::snprintf(
                response.message.data(), response.message.size(),
                "control mode query successful");

            response.timestamp_ns =
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::system_clock::now().time_since_epoch())
                    .count();
        });

    if (!ok)
        return i2w::Fail();

    setupClient<crawler_i2w_services::MoveRobotRequest, crawler_i2w_services::MoveRobotResponse>(
        runtime(),
        "/mcu/move_robot_service",
        move_robot_client_,
        []
        {
            std::cerr << "Failed to create client for /ui_robot_connection_check service\n";
        });

    // Setup a client for the service
    setupClient<crawler_i2w_services::UiRobotConnectionCheckRequest, crawler_i2w_services::UiRobotConnectionCheckReponse>(
        runtime(),
        "/ui_robot_connection_check",
        uiRobotConnectionCheckclient_,
        []
        {
            std::cerr << "Failed to create client for /ui_robot_connection_check service\n";
        });

    // Raster Service Client Setup

    setupClient<crawler_i2w_services::RasterProbHomeRequest, crawler_i2w_services::RasterProbHomeResponse>(
        runtime(),
        "/raster_prob_home_service",
        rasterProbHomeClient_,
        []
        {
            std::cerr << "Failed to create client for /raster_prob_home_service service\n";
        });

    setupClient<crawler_i2w_services::RasterProbMoveRequest, crawler_i2w_services::RasterProbMoveResponse>(
        runtime(),
        "/raster_prob_move_service",
        rasterProbMoveClient_,
        []
        {
            std::cerr << "Failed to create client for /raster_prob_move_service service\n";
        });

    setupClient<crawler_i2w_services::RasterProbStopRequest, crawler_i2w_services::RasterProbStopResponse>(
        runtime(),
        "/raster_prob_stop_service",
        rasterProbStopClient_,
        []
        {
            std::cerr << "Failed to create client for /raster_prob_stop_service service\n";
        });

    setupClient<crawler_i2w_services::RasterLinearActuatorMoveRequest, crawler_i2w_services::RasterLinearActuatorMoveResponse>(
        runtime(),
        "/raster_linearActuator_move_service",
        rasterLinearActuatorMoveClient_,
        []
        {
            std::cerr << "Failed to create client for /raster_linearActuator_move_service service\n";
        });

    i2w::PublisherOptions cmdVelUiPubOpt;
    cmdVelUiPubOpt.plane = i2w::EndpointPlane::Local;

    auto cmd_vel_uiPublisher = runtime().advertise<crawler_i2w_msgs::cmd_vel_ui>("/cmd_vel_ui", cmdVelUiPubOpt);

    cmd_vel_uiPublisher_ = std::move(cmd_vel_uiPublisher.value());

    connection_monitor_running_.store(true);
    connection_monitor_thread_ = std::thread([this]()
    {
        while (connection_monitor_running_.load())
        {
            // isConnected() may block for up to the ping timeout. Keep that
            // work out of the i2w control/service dispatch thread.
            setUiLive(isConnected());

            for (int attempt = 0;
                 attempt < 10 && connection_monitor_running_.load();
                 ++attempt)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
    });

    return i2w::Ok();
}

/**
 * @brief Checks whether the operator UI host answers a ping.
 *
 * Runs `ping -c 1 -W 1 192.168.0.211`, so it can block for about one
 * second. Called only from the connection-monitor thread.
 *
 * @return `true` if the ping succeeded.
 */
bool i2wNode::isConnected()
{
    std::string host = "10.0.0.4"; // operator tablet (octo-K120G3)
    // std::string host = "192.168.0.211";
    std::string command = "setsid ping -c 1 -W 1 " + host + " > /dev/null 2>&1";
    int result = system(command.c_str());
    return (result == 0);
}

/**
 * @brief Former UI connection check through `/ui_robot_connection_check`.
 *
 * The body is commented out and the function does nothing. The ping-based
 * connection-monitor thread started in OnSetup() replaced it.
 */
void i2wNode::callUiRobotConnectionCheckService()
{
    // const auto now = std::chrono::steady_clock::now();

    // // Timeout check.
    // if (waiting_for_response_ && now >= response_deadline_)
    // {
    //     waiting_for_response_ = false;
    //     setUiLive(false);
    // }

    // if (now < next_call_)
    // {
    //     return;
    // }

    // next_call_ = now + std::chrono::milliseconds(500);

    // crawler_i2w_services::UiRobotConnectionCheckRequest request;
    // request.ping = 1;
    // request.timestamp = static_cast<std::uint64_t>(runtime().clock().now().ns);

    // if (McuSetting::isWatchDogEnable)
    // {
    //     const auto result = uiRobotConnectionCheckclient_.call(
    //         request, runtime().clock().now().ns,
    //         [this](const i2w::Sample<crawler_i2w_services::UiRobotConnectionCheckReponse> &sample)
    //         {
    //             if (sample.value.pong)
    //             {
    //                 waiting_for_response_ = false;
    //                 setUiLive(true);
    //             }
    //             else
    //             {
    //                 waiting_for_response_ = false;
    //                 setUiLive(false);
    //             }

    //             std::cout << "UI Robot Connection Check Service Response: " << (sample.value.pong ? "Success" : "Failure") << std::endl;
    //         });

    //     if (!result)
    //     {
    //         waiting_for_response_ = false;
    //         setUiLive(false);
    //         return;
    //     }
    // }
    // else
    // {
    //     // std::cout << "Watchdog is disabled. Skipping UI connection check." << std::endl;
    //     waiting_for_response_ = false;
    //     setUiLive(true);
    // }

    // waiting_for_response_ = true;
    // response_deadline_ = now + std::chrono::milliseconds(1000);

    // isConnected() is executed by connection_monitor_thread_. Calling it
    // here blocks OnTick() and prevents control-mode services from replying.
}

/**
 * @brief Updates #is_ui_live_ if the value changed.
 *
 * @param live `true` if the operator UI can be reached.
 */
void i2wNode::setUiLive(bool live)
{
    if (live == is_ui_live_.load())
    {
        return;
    }

    is_ui_live_.store(live);
    // std::cout << "UI live: " << (is_ui_live_ ? "true" : "false") << std::endl;
}

/**
 * @brief Publishes a message on `/cmd_vel_ui` for the operator UI.
 *
 * @param maxLinear  Maximum linear velocity (used when @p setMaxValue is `true`).
 * @param maxAngular Maximum angular velocity (used when @p setMaxValue is `true`).
 * @param linear     Current linear velocity (used when @p setMaxValue is `false`).
 * @param angular    Current angular velocity (used when @p setMaxValue is `false`).
 * @param setMaxValue `true` to send the limits, `false` to send the current
 *                    velocity.
 *
 * @warning When @p setMaxValue is `true`, both values are written to
 *          `maxAngularValocity`, so @p maxLinear is never sent and
 *          `setMaxVelocity` stays `false`. The timestamp is always 0.
 */
void i2wNode::publishCmd_Vel_Ui(float maxLinear, float maxAngular, float linear, float angular, bool setMaxValue)
{

    crawler_i2w_msgs::cmd_vel_ui msgs;

    if (setMaxValue)
    {
        msgs.maxAngularValocity = maxLinear;
        msgs.maxAngularValocity = maxAngular;
    }
    else
    {
        msgs.angularVelocity = angular;
        msgs.linearVelocity = linear;
    }

    cmd_vel_uiPublisher_.publish(msgs, static_cast<std::int64_t>(msgs.timestamp));
}
/**
 * @brief Computes and publishes the final `/cmd_vel`, and mirrors it on
 *        `/cmd_vel_ui`.
 *
 * - ManualJoy: joystick velocity + `/cmd_vel_correction`
 * - AutoMission: `/mission/cmd_vel` + `/cmd_vel_correction`
 *
 * The payload and i2w header use the current runtime clock timestamp.
 */
void i2wNode::publishCmd_Vel()
{
    // cmd val correction value merge

    if (current_mode == i2wNode::ControlModeType::ManualJoy)
    {
        const auto now_ns = static_cast<std::uint64_t>(runtime().clock().now().ns);
        const auto joy_stamp = current_cmd_vel_.timestamp;
        const bool joy_fresh = joy_stamp != 0 && now_ns >= joy_stamp &&
                               now_ns - joy_stamp <= 500000000ULL;
        cmd_vel_.linearVelocity = joy_fresh ? current_cmd_vel_correction.linearVelocity + current_cmd_vel_.linearVelocity : 0.0f;
        cmd_vel_.angularVelocity = joy_fresh ? current_cmd_vel_correction.angularVelocity + current_cmd_vel_.angularVelocity : 0.0f;
    }

    if (current_mode == i2wNode::ControlModeType::AutoMission)
    {
        cmd_vel_.linearVelocity = current_cmd_vel_correction.linearVelocity + current_cmd_vel_misssion.linearVelocity;
        cmd_vel_.angularVelocity = current_cmd_vel_correction.angularVelocity + current_cmd_vel_misssion.angularVelocity;
    }

    cmd_vel_.timestamp = static_cast<std::uint64_t>(runtime().clock().now().ns);
    if (cmd_velPublisher_.publish(cmd_vel_, static_cast<std::int64_t>(cmd_vel_.timestamp)))
        ++cmd_vel_publish_count_;
    else
        ++cmd_vel_publish_errors_;

    publishCmd_Vel_Ui(0, 0, cmd_vel_.linearVelocity, cmd_vel_.angularVelocity, 0);

}

void i2wNode::printTelemetryIfDue() noexcept
{
    const auto now = std::chrono::steady_clock::now();
    if (now < next_telemetry_) return;
    next_telemetry_ = now + std::chrono::seconds(1);
    const auto now_ns = static_cast<std::uint64_t>(runtime().clock().now().ns);
    const auto joy_stamp = current_cmd_vel_.timestamp;
    const bool joy_fresh = joy_stamp != 0 && now_ns >= joy_stamp &&
                           now_ns - joy_stamp <= 500000000ULL;
    const double joy_age_sec = joy_stamp != 0 && now_ns >= joy_stamp
        ? static_cast<double>(now_ns - joy_stamp) * 1e-9 : -1.0;
    std::fprintf(stderr,
        "controller telemetry\n"
        "  state: mode=%s ui_live=%u joy_fresh=%u joy_age_sec=%.3f speed_factor=%.1f\n"
        "  joystick: linear=%.3f angular=%.3f\n"
        "  mission: linear=%.3f angular=%.3f\n"
        "  correction: linear=%.3f angular=%.3f\n"
        "  cmd_vel: linear=%.3f angular=%.3f timestamp_ns=%llu published=%llu publish_errors=%llu\n",
        current_mode == ControlModeType::ManualJoy ? "manual" : "auto",
        is_ui_live_.load() ? 1U : 0U, joy_fresh ? 1U : 0U, joy_age_sec,
        static_cast<double>(speed_factor),
        static_cast<double>(current_cmd_vel_.linearVelocity), static_cast<double>(current_cmd_vel_.angularVelocity),
        static_cast<double>(current_cmd_vel_misssion.linearVelocity), static_cast<double>(current_cmd_vel_misssion.angularVelocity),
        static_cast<double>(current_cmd_vel_correction.linearVelocity), static_cast<double>(current_cmd_vel_correction.angularVelocity),
        static_cast<double>(cmd_vel_.linearVelocity), static_cast<double>(cmd_vel_.angularVelocity),
        static_cast<unsigned long long>(cmd_vel_.timestamp),
        static_cast<unsigned long long>(cmd_vel_publish_count_),
        static_cast<unsigned long long>(cmd_vel_publish_errors_));
}

/**
 * @brief Runs one control cycle.
 *
 * Calls publishCmd_Vel(). If the UI is not live, publishes a zero
 * `/cmd_vel` with a fresh timestamp, so the robot stops. Sleeps 10 ms
 * before returning.
 *
 * @return Always i2w::Ok().
 */
i2w::LifecycleResult i2wNode::OnTick() noexcept
{
    callUiRobotConnectionCheckService();
    if (is_ui_live_)
    {
        publishCmd_Vel();
    }
    else
    {
        cmd_vel_.linearVelocity = 0.0f;
        cmd_vel_.angularVelocity = 0.0f;
        cmd_vel_.timestamp = static_cast<std::uint64_t>(runtime().clock().now().ns);
        if (cmd_velPublisher_.publish(cmd_vel_, static_cast<std::int64_t>(cmd_vel_.timestamp)))
            ++cmd_vel_publish_count_;
        else
            ++cmd_vel_publish_errors_;
        //      std::cout << "Published cmd_vel: linearVelocity -> " << cmd_vel_.linearVelocity << " angularVelocity -> " << cmd_vel_.angularVelocity << std::endl;

        // std::cout << "UI is not live. Stopping the robot." << std::endl;
    }
    printTelemetryIfDue();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    return i2w::Ok();
}

/**
 * @brief Scales a raw joystick axis value to a velocity.
 *
 * @param value      Raw axis value, nominally -32767 to 32767.
 * @param max_output Output at full deflection.
 * @return `value / 32767 * max_output`.
 */
float i2wNode::normalize(int16_t value, float max_output)
{

    return (static_cast<float>(value) / 32767.0f) * max_output;
}
