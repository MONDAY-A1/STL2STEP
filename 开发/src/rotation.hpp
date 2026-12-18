#pragma once
#include "core.hpp"

// Return an empty shape if a single, fully sampled axial profile is not proven.
Shape rotational(const Mesh&,const Opt&,J&);
