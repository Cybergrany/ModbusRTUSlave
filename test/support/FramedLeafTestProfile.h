#pragma once
#include <stdint.h>

namespace ModbusRTUSlaveLeaf {
enum class Event : uint8_t { Idle, Start, Byte, Corrupt, End, Superseded };
void begin(uint8_t unit);
Event next(bool inFrame, uint8_t& value);
void coilsApplied(uint16_t first, uint16_t count);
}
