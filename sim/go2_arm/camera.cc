// Read Gazebo's camera stream and publish position targets for this demo.
#include <ignition/transport/Node.hh>
#include <ignition/msgs/image.pb.h>
#include <ignition/msgs/double.pb.h>
#include <iostream>
#include <map>
#include <string>

void frame(const ignition::msgs::Image &image) {
  if (image.data().size() == 768 * 640 * 3)
    std::cout.write(image.data().data(), image.data().size()).flush();
}

int main() {
  ignition::transport::Node node;
  std::map<std::string, ignition::transport::Node::Publisher> joints;
  for (auto name : {"arm_yaw", "arm_shoulder", "arm_elbow", "arm_wrist",
                    "finger_1_joint", "finger_2_joint", "finger_3_joint"})
    joints.emplace(name, node.Advertise<ignition::msgs::Double>(
                             std::string("/go2_arm/") + name));
  if (!node.Subscribe("/arm_overview", frame)) return 1;
  std::string name;
  double angle;
  while (std::cin >> name >> angle) {
    ignition::msgs::Double msg;
    msg.set_data(angle);
    joints.at(name).Publish(msg);
  }
}
