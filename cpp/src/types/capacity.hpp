#pragma once

#include <cstddef>

namespace aidin_hand2
{

// Capacity of the internal fixed-size buffers, the Gen2 sizes
// The public API sizes every array from HandDescription
inline constexpr std::size_t kActuatorCount          = 16;
inline constexpr std::size_t kJointCount             = 21;
inline constexpr std::size_t kActiveJointCount       = 16;

// The passive joint of each finger
inline constexpr std::size_t kPassiveJointCount      = 5;

inline constexpr std::size_t kFingerCount           = 5;
inline constexpr std::size_t kTactileTaxelsPerFinger = 17;
inline constexpr std::size_t kPalmTactileCount       = 58;
inline constexpr std::size_t kPalm1UpperCount        = 20;
inline constexpr std::size_t kPalm1LowerCount        = 20;
inline constexpr std::size_t kPalm2Count             = 18;

// Thumb, index, middle, ring and baby, then the palm
inline constexpr std::size_t kTaxelCapacity          = kFingerCount * kTactileTaxelsPerFinger + kPalmTactileCount;

// The CAN frames the hand sends, in canfd::StateFrame order
inline constexpr std::size_t kFrameCapacity          = 12;

// What the SDK sends each cycle, the command
inline constexpr std::size_t kTransmitCapacity       = 1;

}  // namespace aidin_hand2
