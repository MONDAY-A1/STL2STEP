#pragma once
#include "core.hpp"
#include <TopoDS_Wire.hxx>
namespace industrial {
// R/Z meridian on actual station rings (no interpolated or sliced samples).
Shape turning(const vector<V>&rz,V origin,V axis,V radial,bool bottom,bool top,
              double eps,J&record,TopoDS_Wire (&rim)[2]);
}
