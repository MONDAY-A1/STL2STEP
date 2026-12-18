#pragma once
#include "core.hpp"

// Evaluate the trimmed B-Rep directly. No reference model is consulted.
J quality(const Shape& shape);
// Input objects are the two quality() results, in reference, candidate order.
J qualityDelta(const J& reference, const J& candidate);
