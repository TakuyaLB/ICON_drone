#include "px4_interface/topic_name.h"
#include <cassert>

struct LegacyMessage {};
struct VersionZero { static constexpr unsigned MESSAGE_VERSION = 0; };
struct VersionOne { static constexpr unsigned MESSAGE_VERSION = 1; };

int main()
{
  const std::string name = "/fmu/out/vehicle_command_ack";
  assert(px4_interface::topic_name<LegacyMessage>(name) == name);
  assert(px4_interface::topic_name<VersionZero>(name) == name);
  assert(px4_interface::topic_name<VersionOne>(name) == name + "_v1");
}
