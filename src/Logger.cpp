#include "Logger.h"
#include <string.h>

Logger& Logger::instance() {
    static Logger logger;
    return logger;
}

bool Logger::begin(Stream* serial, uint8_t sdCsPin, const char* logPath) {
    _serial = serial;
    _len = 0;
    _buffer[0] = '\0';

    _sdReady = SD.begin(sdCsPin);
    if (_sdReady) {
        SD.mkdir(cfg::LOG_DIR);
        _file = SD.open(logPath, FILE_WRITE);
        _fileReady = static_cast<bool>(_file);
    } else {
        _fileReady = false;
    }

    logf(_sdReady && _fileReady ? LogLevel::Info : LogLevel::Warn,
         "logger",
         _sdReady && _fileReady ? "logger ready; path=%s" : "SD logger unavailable; continuing with serial/RAM buffer only",
         logPath);

    return _sdReady && _fileReady;
}

const char* Logger::levelName(LogLevel level) const {
    switch (level) {
        case LogLevel::Debug: return "DEBUG";
        case LogLevel::Info:  return "INFO";
        case LogLevel::Warn:  return "WARN";
        case LogLevel::Error: return "ERROR";
        default: return "UNK";
    }
}

void Logger::logf(LogLevel level, const char* component, const char* fmt, ...) {
    char msg[192];
    va_list args;
    va_start(args, fmt);
    vsnprintf(msg, sizeof(msg), fmt, args);
    va_end(args);

    char line[256];
    snprintf(line, sizeof(line), "%lu,%s,%s,%s\n",
             static_cast<unsigned long>(millis()), levelName(level), component, msg);

    appendLine(line);

    if (_serial) {
        _serial->print(line);
    }
    if (_fileReady) {
        _file.print(line);
    }
}

void Logger::appendLine(const char* line) {
    const size_t n = strlen(line);
    if (n >= sizeof(_buffer)) {
        return;
    }

    if (_len + n + 1 >= sizeof(_buffer)) {
        const size_t keep = sizeof(_buffer) / 2;
        if (_len > keep) {
            memmove(_buffer, _buffer + (_len - keep), keep);
            _len = keep;
        } else {
            _len = 0;
        }
        _buffer[_len] = '\0';
    }

    memcpy(_buffer + _len, line, n);
    _len += n;
    _buffer[_len] = '\0';
}

void Logger::flush() {
    if (_fileReady) {
        _file.flush();
    }
}
