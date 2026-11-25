/**
 * @file mcuSetting.hpp
 * @brief Declares McuSetting, the node's compile-time settings.
 *
 * @author Priyanshu Srivastava
 * @date 2026-11-25
 */
#pragma once

#include <string>

/// Compile-time settings for the controller node.
class McuSetting
{
public:
    /**
     * @brief Intended switch for the UI watchdog.
     *
     * @note Read only by commented-out code. It does not switch off the ping
     *       watchdog in i2wNode.
     */
    static constexpr bool isWatchDogEnable = true;
};