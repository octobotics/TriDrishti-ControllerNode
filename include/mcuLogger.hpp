/**
 * @file mcuLogger.hpp
 * @brief Declares mcu::MCULogger, which configures the shared logger.
 *
 * @author Priyanshu Srivastava
 * @date 2026-11-25
 */
#pragma once
#include <chrono>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include "logger.hpp"

/// Utilities shared by the controller node.
namespace mcu
{

/**
 * @brief Static utility that configures the shared `Logger` once at startup.
 *
 * Cannot be instantiated.
 */
class MCULogger
{
public:
    /**
     * @brief Sends all `LOG_*` output to the console and to a log file.
     *
     * Call once, from main(). The log file is
     * `~/logs/<componentName>/<DD_Mon_YYYY>/<YYYYMMDD_HHMMSS>.log` and the
     * level is DEBUG. If `HOME` is not set, logs go to the console only.
     *
     * @param componentName Name of the log folder under `~/logs`
     *                      (main() passes `"mcu"`).
     */
    static void init(const std::string& componentName = "MCU")
    {
        const char* home = std::getenv("HOME");
        if (!home) {
            LOG_ERROR("StmHalLogger", "HOME env not set, logging to console only");
            return;
        }

        auto now  = std::chrono::system_clock::now();
        auto tt   = std::chrono::system_clock::to_time_t(now);
        std::tm tm = *std::localtime(&tt);

        std::ostringstream ts, date;
        ts   << std::put_time(&tm, "%Y%m%d_%H%M%S");
        date << std::put_time(&tm, "%d_%b_%Y");

        std::string logDir  = std::string(home) + "/logs/" + componentName + "/" + date.str();
        std::string logFile = logDir + "/" + ts.str() + ".log";

        std::filesystem::create_directories(logDir);

        // configure once — all LOG_* macros across every class share this
        Logger::getInstance().configure(
            Logger::LogLevel::DEBUG,
            logFile,
            false,   // async
            "",      // prefix
            true     // also print to console
        );

        LOG_INFO("MCULogger", "Log file: " + logFile);
    }

    // Prevent instantiation — this is a pure static utility
    /// Deleted: MCULogger is not meant to be instantiated.
    MCULogger()  = delete;
    /// Deleted: MCULogger is not meant to be instantiated.
    ~MCULogger() = delete;
};

} // namespace mcu