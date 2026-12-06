#pragma once

#include <stdint.h>

enum class PI_DPreset : uint8_t
{
    Equilibrado172 = 0,
    OpcionA = 1
};

class PI_D
{
public:
    void Reset();
    void Run(PI_DPreset preset = PI_DPreset::Equilibrado172);
};
