// BNO055 offsets in the internal flash. Call from loop() only (a write takes up to ~100 ms).
#pragma once
#include "bno.h"

namespace calib_store {
bool load(Offsets* out);   // newest valid offsets, or those of the original firmware (/calib.bin)
bool save(const Offsets& o);
}
