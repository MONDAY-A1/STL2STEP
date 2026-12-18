#pragma once
#include "core.hpp"
#include <Geom_BSplineSurface.hxx>

// Fit one single-valued graph. Its parameters are physical coordinates
// dot(p-origin,u), dot(p-origin,v), with no normalization to [0,1].
// Optional triangles supply soft interior guides for sparsely sampled strips.
// A non-null result may still exceed the target; inspect maxErr before use.
Handle(Geom_BSplineSurface) graphChart(const Mesh& m,const Ids& vertexIds,
    const Ids& boundaryIds,V origin,V u,V v,double tol,double& maxErr,const Ids* faces=nullptr);
