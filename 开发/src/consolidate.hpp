#pragma once
#include "domains.hpp"

namespace domains {
// Replace only unclassified mesh regions. Existing analytic supports are
// transferred as-is, with all original face ids intact.
void consolidate(const Seg& g,const Opt& o,vector<Patch>& patches);
}
