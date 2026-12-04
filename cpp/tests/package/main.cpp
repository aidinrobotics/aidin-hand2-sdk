// A kinematics call into the packaged library, and an Exception out of it caught by its code
#include <cstdio>
#include <vector>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

int main()
{
  const HandDescription& description = get_description(HandModel::Gen2);
  const std::vector<double> joint =
      fk_actuator_to_joint(HandModel::Gen2, std::vector<int>(description.actuator_count, 0));

  HandManager manager;
  Hand hand = manager.create(HandConfig{"can0", HandSide::Right, HandModel::Gen2});
  try {
    hand.run();  // never connected
  } catch (const Exception& error) {
    if (error.code() != error_code::kNotConnected) {
      std::printf("FAIL: run() before connect() threw %s, not E202\n", error.what());
      return 1;
    }
    std::printf("package_consumer: SDK %s, %zu joints, joint 0 at %.3f rad, %s caught\n", kVersionString,
                joint.size(), joint[0], error.what());
    return 0;
  }
  std::printf("FAIL: run() before connect() did not throw\n");
  return 1;
}
