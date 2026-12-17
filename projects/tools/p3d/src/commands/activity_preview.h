//**********************************************
// P3D activity authoring preview
// Copyright (c) Rylogic Ltd 2026
//**********************************************
#pragma once
#include "src/forward.h"

// Serve newline-delimited JSON activity-preview requests until stdin closes. Each request receives a pose or an explicit error.
int RunActivityPreview(std::istream& input, std::ostream& output);
