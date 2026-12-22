#pragma once

#include <string>

namespace px4_interface {
namespace detail {
template<typename Message>
constexpr auto message_version(int) -> decltype(Message::MESSAGE_VERSION)
{
  return Message::MESSAGE_VERSION;
}

// Older px4_msgs releases do not declare MESSAGE_VERSION.
template<typename Message>
constexpr unsigned message_version(...)
{
  return 0;
}
} // namespace detail

template<typename Message>
std::string topic_name(const std::string& base)
{
  const auto version = detail::message_version<Message>(0);
  return version == 0 ? base : base + "_v" + std::to_string(version);
}
} // namespace px4_interface
