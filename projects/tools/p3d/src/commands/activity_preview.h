//**********************************************
// P3D activity authoring preview
// Copyright (c) Rylogic Ltd 2026
//**********************************************
#pragma once
#include "src/forward.h"

// Serve newline-delimited JSON preview samples until stdin closes. 'configuration' replaces rig/gait/activity/target/tool inputs; later requests supply
// times, goal_times and optional diagnostics_only without resending them. Each request receives a pose or an explicit error.
int RunActivityPreview(std::istream& input, std::ostream& output);
