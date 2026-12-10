#pragma once

#include <stdint.h>

enum class PIDPreset : uint8_t
{
    Original = 0,
    OpcionA = 1,
    OpcionB = 2
};

class PID
{
public:
    void Reset();
    void Run(PIDPreset preset = PIDPreset::Original);
};
