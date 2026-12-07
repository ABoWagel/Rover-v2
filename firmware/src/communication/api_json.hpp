#pragma once
// JSON building and strict number parsing for the HTTP API. Pure C++ (no Arduino), unit-tested on a PC.
#include <cstddef>
#include "common/api_types.hpp"

// Strict: the WHOLE text must be a finite number. (Arduino's toFloat() turns garbage into 0, which would
// silently mean "go to zero".)
bool parseFloatStrict(const char* text, float& out);

// Both return the JSON length, or -1 if the buffer was too small (nothing usable in buf then).
int buildStatusJson(char* buf, size_t size, const StatusSnapshot& s);
int buildErrorJson (char* buf, size_t size, const ApiResult& r);
