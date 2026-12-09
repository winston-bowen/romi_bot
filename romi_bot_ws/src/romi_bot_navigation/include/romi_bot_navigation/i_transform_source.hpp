#pragma once

#include "romi_bot_navigation/geometry.hpp"

#include <cstdint>
#include <optional>
#include <string>

namespace romi_bot_navigation
{

// Where the robot's frames are: its TF tree.
class ITransformSource
{
public:
  virtual ~ITransformSource() = default;
  // The pose of source_frame in target_frame at stamp_ns (nanoseconds). Nothing
  // when the tree has none for that time.
  virtual std::optional<Transform> lookup(
    const std::string & target_frame, const std::string & source_frame, std::int64_t stamp_ns) = 0;
};

}  // namespace romi_bot_navigation
