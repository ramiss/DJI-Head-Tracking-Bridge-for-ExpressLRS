// Live status serialisation (core 0): JSON for the web UI / API and a text
// summary for the USB CLI.
#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

namespace htb {
namespace status {

// Recompute rates from snapshot deltas. Call periodically (~2 Hz) from one task.
void tickRates();
// Core 0, every few seconds: reads the chip's internal temperature sensor.
void tickTemperature();

// Returns the JSON length written into buf (0 on failure).
size_t buildJson(char* buf, size_t cap);
void buildText(String& out);

}  // namespace status
}  // namespace htb
