"""Short-lived ROS fixture for the read-only browser smoke test."""
import os
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField, Image


def main():
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or os.environ.get("ROS_DOMAIN_ID") != "194":
        raise SystemExit("Use the isolated local test domain (194)")
    rclpy.init()
    node = rclpy.create_node("maqs_test_sensors")
    pose = Odometry()
    pose.pose.pose.position.z = .32
    pose.pose.pose.orientation.w = 1.
    scan = PointCloud2()
    scan.header.frame_id = "base_link"
    scan.width, scan.height, scan.point_step = 30000, 1, 12
    scan.row_step = scan.width * scan.point_step
    scan.fields = [PointField(name=k, offset=i*4, datatype=7, count=1) for i,k in enumerate("xyz")]
    xyz = np.random.default_rng(42).uniform([-3,-3,-.32],[3,3,-.30],(scan.width,3))
    xyz[:5000,0] = 2.
    xyz[:5000,2] = np.linspace(-.32,1.7,5000)
    scan.data = xyz.astype("<f4").tobytes()
    image = Image(height=720,width=1280,step=3840,encoding="rgb8")
    pixels = np.zeros((720,1280,3),dtype=np.uint8)
    pixels[:,:,0] = np.linspace(0,255,1280)
    pixels[:,:,1] = np.linspace(0,255,720)[:,None]
    pixels[:,:,2] = 150
    image.data = pixels.tobytes()
    sources = [(node.create_publisher(type(m),topic,1),m) for m,topic in [
        (pose,"/utlidar/robot_odom"),(scan,"/utlidar/cloud_base"),(image,"/camera/image_raw")]]
    for _ in range(100):
        if all(pub.get_subscription_count() for pub,_ in sources):
            break
        time.sleep(.1)
    print("Subscribers:", [pub.get_subscription_count() for pub,_ in sources], flush=True)
    for _ in range(240):
        for publisher,msg in sources:
            publisher.publish(msg)
        time.sleep(.1)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
