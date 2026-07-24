#include "utilities/common_functions.h"

namespace utilities
{
  const char* toString(PlanResult r)
  {
    switch (r) {
    case PlanResult::Unknown:       return "unknown";
    case PlanResult::Success:       return "success";
    case PlanResult::MapNotReady:   return "map not ready";
    case PlanResult::InvalidStart:  return "invalid start";
    case PlanResult::InvalidGoal:   return "invalid goal";
    case PlanResult::Unreachable:   return "unreachable";
    case PlanResult::Timeout:       return "timeout";
    case PlanResult::InternalError: return "internal error";
    }
    return "unrecognized";
  }
}
