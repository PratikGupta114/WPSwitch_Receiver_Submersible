/**
 * @file LogOpt.h
 * @brief Conditional log message optimization macros based on CONFIG_LOG_MESSAGE_OPTIMIZATION_ENABLED
 */

#pragma once

#include "sdkconfig.h"

#if CONFIG_LOG_MESSAGE_OPTIMIZATION_ENABLED
  /**
   * @brief Resolves to short_str when CONFIG_LOG_MESSAGE_OPTIMIZATION_ENABLED is enabled (1),
   *        otherwise resolves to long_str.
   */
  #define LOG_MSG(short_str, long_str) short_str
#else
  #define LOG_MSG(short_str, long_str) long_str
#endif
