#ifndef RM_UTILS_LOGGER_LOGGER_HPP_
#define RM_UTILS_LOGGER_LOGGER_HPP_

#include <rm_utils/logger/logger_pool.hpp>
#include <rm_utils/logger/types.hpp>

#define IST_REGISTER_LOGGER(name, path, level)                           \
  do {                                                                   \
    ist::logger::LoggerPool::registerLogger(                             \
      name, path, ist::logger::LogLevel::level, DATE_DIR | DATE_SUFFIX); \
  } while (0)

#define IST_LOG(name, level, ...)                                     \
  do {                                                                \
    ist::logger::LoggerPool::getLogger(name).log(level, __VA_ARGS__); \
  } while (0)

#define IST_DEBUG(name, ...) IST_LOG(name, ist::logger::LogLevel::DEBUG, __VA_ARGS__)

#define IST_INFO(name, ...) IST_LOG(name, ist::logger::LogLevel::INFO, __VA_ARGS__)

#define IST_WARN(name, ...) IST_LOG(name, ist::logger::LogLevel::WARN, __VA_ARGS__)

#define IST_ERROR(name, ...) IST_LOG(name, ist::logger::LogLevel::ERROR, __VA_ARGS__)

#define IST_FATAL(name, ...) IST_LOG(name, ist::logger::LogLevel::FATAL, __VA_ARGS__)

#endif  // RM_UTILS_LOGGER_LOGGER_HPP_
