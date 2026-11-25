/**
 * @file main.cpp
 * @brief Entry point of the TriDrishti Controller Node (`robot_mcu_node`).
 *
 * Sets up logging, starts the Robot::Robot singleton and runs the control
 * loop until the process receives SIGINT (Ctrl+C).
 *
 * @see Robot::Robot, i2wManager, i2wNode
 *
 * @author Priyanshu Srivastava
 * @date 2026-11-25
 */

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>
#include <iostream>
#include <i2w/impl.hpp>
// #include <logger.hpp>
// #include <behaviortree_cpp/action_node.h>
// #include <behaviortree_cpp_v3/action_node.h>
#include "mcuLogger.hpp"

#include "robot/robot.hpp"

namespace
{
    /**
     * @brief Set to `true` when the process should shut down.
     *
     * Written by signalHandler() and read by the main loop in main().
     * It is atomic because the signal handler may run at any time.
     */
    std::atomic<bool> shutdownRequested{false};

    /**
     * @brief SIGINT handler that asks the main loop to stop.
     *
     * Only sets #shutdownRequested. The actual shutdown (Robot::Robot::stop())
     * happens in main() after the loop exits.
     *
     * The signal number argument is not used.
     */
    void signalHandler(int)
    {
        shutdownRequested.store(true, std::memory_order_relaxed);
    }
} // namespace

/**
 * @brief Starts the controller node and runs its control loop.
 *
 * Steps:
 * -# Installs signalHandler() for SIGINT.
 * -# Calls mcu::MCULogger::init() with the component name `"mcu"`, so logs go
 *    to `~/logs/mcu/<date>/<timestamp>.log` and to the console.
 * -# Prints the path of `ecal-network-udp.yaml` (built from the `CONFIG_DIR`
 *    compile definition). The profile is not applied by the node yet.
 * -# Gets the Robot::Robot singleton and calls Robot::Robot::start().
 * -# Calls Robot::Robot::tick() repeatedly, sleeping 2 ms between calls,
 *    until `shutdownRequested` becomes `true`.
 * -# Calls Robot::Robot::stop() to dispose of the node.
 *
 * @return 0 after a normal shutdown.
 */
int main()
{
    std::signal(SIGINT, signalHandler);

    mcu::MCULogger::init("mcu");

    auto networkProfileFilePath = std::string(CONFIG_DIR) + "/ecal-network-udp.yaml";

    std::cout << "Network Profile File Path " << networkProfileFilePath << std::endl;

    LOG_INFO("main", "Starting Robot...");

    Robot::Robot &robot = Robot::Robot::instance();
    robot.start();
    // namespace
    while (!shutdownRequested.load(std::memory_order_relaxed))
    {
        robot.tick();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    LOG_INFO("main", "Stopping Robot...");

    robot.stop();

    return 0;
}