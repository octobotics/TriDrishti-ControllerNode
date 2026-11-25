/**
 * @file robot.hpp
 * @brief Declares Robot::Robot, the application-level singleton.
 *
 * @author Priyanshu Srivastava
 * @date 2026-11-25
 */
#pragma once

#include "managers/i2wManager.hpp"
/// Application-level classes of the controller node.
namespace Robot
{

    /**
     * @brief Process-wide singleton that owns and drives the controller node.
     *
     * main() calls start() once, tick() in a loop, and stop() on shutdown.
     * Cannot be copied.
     */
    class Robot
    {
    public:
        /**
         * @brief Returns the single Robot instance, creating it on first use.
         */
        static Robot &instance();

        /// Sets up the node (see setupI2w()) and logs "Start Robot".
        void start();
        /// Disposes of the node (i2wManager::dispose()) and logs "Stop Robot".
        void stop();
        /// Runs i2wManager::config(), i2wManager::init() and i2wManager::setup().
        void setupI2w();
        /// Runs one control cycle (i2wManager::tick()).
        void tick();

    private:
        /// Private: use instance().
        Robot() = default;
        /// Private: destroyed at program exit.
        ~Robot() = default;
        /// Manager that owns the controller node.
        i2wManager m_i2w;

        Robot(const Robot &) = delete;
        Robot &operator=(const Robot &) = delete;
    };

} // namespace Robot