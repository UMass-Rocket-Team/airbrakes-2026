#pragma once

#include <Arduino.h>
#include <SD.h>
#include "Types.h"

class SdDataLogger {
public:
    bool begin(const char* csvPath);
    void logFrame(const SensorFrame& frame, const EstimatedState& state, const ControlOutput& ctrl);
    void flush();
    bool ready() const { return _ready; }

private:
    File _file;
    bool _ready = false;
    uint32_t _rowsSinceFlush = 0;
};
