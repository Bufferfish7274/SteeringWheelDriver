#ifndef DEBUG_CONTROLLER_HPP
#define DEBUG_CONTROLLER_HPP

#include "WheelDebug.hpp"

namespace steering
{

class WheelApp;

class DebugController
{
public:
    void step(WheelApp &app);

private:
    static void clearEnable(WheelApp &app);
    static void stopAndRun(WheelApp &app);
    static void runDrivers(WheelApp &app);
    static void applyGmForMode(WheelApp &app, WheelDebugMode mode);
    static void applyVesc(WheelApp &app);
    static void disableGmIfNeeded(WheelApp &app);
    static void disableVescIfNeeded(WheelApp &app);
    static float clampAbs(float value, float limit);
};

} // namespace steering

#endif
