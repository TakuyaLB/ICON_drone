#pragma once
#include "utilities/common_types.h"

// Free functions operating on the data types in common_types.h. Kept separate so
// common_types.h stays a pure data-structure header.
namespace utilities
{
  // Human-readable, greppable label for a PlanResult (used in FAIL logs).
  const char* toString(PlanResult r);
}
