#pragma once

#include <Arduino.h>
#include <SD.h>
#include <stdarg.h>
#include "Config.h"

enum class LogLevel : uint8_t {
    Debug = 0,
    Info,
    Warn,
    Error
};

class Logger {
public:
    static Logger& instance();

    bool begin(Stream* serial, uint8_t sdCsPin, const char* logPath);
    void logf(LogLevel level, const char* component, const char* fmt, ...);
    void flush();
    const char* ramBuffer() const { return _buffer; }
    size_t ramBufferLength() const { return _len; }
    bool sdReady() const { return _sdReady; }

private:
    Logger() = default;

    void appendLine(const char* line);
    const char* levelName(LogLevel level) const;

    Stream* _serial = nullptr;
    File _file;
    bool _sdReady = false;
    bool _fileReady = false;

    char _buffer[cfg::SYSTEM_LOG_RAM_BUFFER_BYTES] = {0};
    size_t _len = 0;
};

#define LOGD(component, fmt, ...) Logger::instance().logf(LogLevel::Debug, component, fmt, ##__VA_ARGS__)
#define LOGI(component, fmt, ...) Logger::instance().logf(LogLevel::Info,  component, fmt, ##__VA_ARGS__)
#define LOGW(component, fmt, ...) Logger::instance().logf(LogLevel::Warn,  component, fmt, ##__VA_ARGS__)
#define LOGE(component, fmt, ...) Logger::instance().logf(LogLevel::Error, component, fmt, ##__VA_ARGS__)
