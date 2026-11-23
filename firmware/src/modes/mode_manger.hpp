#pragma once
#include <cstdint>

enum class RoverMode : uint8_t
{
    MANUAL,
    AUTONOMOUS
};

class ModeManger 
{
    private:
        void transitionToMode();
        void updateManual();
        void updateAutonomous();
}