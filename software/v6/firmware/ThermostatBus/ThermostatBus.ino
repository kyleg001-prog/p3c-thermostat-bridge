// Production P3c Test40 only. Use build.py with the supported board profile.
#if !defined(P3C) || !defined(WALL_BRIDGE) || !defined(NORMAL_CONTROLS) || !defined(AUTO_RESUME) || !defined(DEVKIT_ROUTER) || !defined(DEVKIT_TRACE_RX) || !defined(EDGE_DIAGNOSTICS) || !defined(WALL_FAN_CONTROL) || !defined(P3C_VERIFY_RECOVERY) || !defined(P3C_FAULT_TELEMETRY)
#error "Build the complete Test40 profile with build.py"
#endif
#include "BridgeApp.h"
void setup(){app::begin();}
void loop(){app::step();}
