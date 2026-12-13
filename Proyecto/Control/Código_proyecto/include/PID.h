#pragma once

#include <stdint.h>

enum class PIDPreset : uint8_t
{
    Original = 0  // PID final (1a: 98/150/14.5/150)
};

class PID
{
public:
    void Reset();
    void Run(PIDPreset preset = PIDPreset::Original);
};
