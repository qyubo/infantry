#pragma once

namespace robot::motors
{
// Call from serialized startup before CAN initialization.
// Returns false if a motor or its receive callback cannot be registered.
bool register_chassis() noexcept;
} // namespace robot::motors
