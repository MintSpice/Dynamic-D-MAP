#!/usr/bin/env python3
"""Publish a bag's compressed RGB camera frames for RViz's Image display."""

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import CompressedImage, Image


def main():
    rospy.init_node("dynamic03_camera_decode")
    input_topic = rospy.get_param("~input_topic", "/camera/color/image_raw/compressed")
    output_topic = rospy.get_param("~output_topic", "/dynamic03/camera/image_raw")
    publisher = rospy.Publisher(output_topic, Image, queue_size=1)

    def decode(message):
        frame = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            rospy.logwarn_throttle(5, "Could not decode RGB camera frame")
            return
        image = Image()
        image.header = message.header
        image.height, image.width = frame.shape[:2]
        image.encoding = "bgr8"
        image.is_bigendian = 0
        image.step = image.width * 3
        image.data = frame.tobytes()
        publisher.publish(image)

    rospy.Subscriber(
        input_topic,
        CompressedImage,
        decode,
        queue_size=1,
        buff_size=16 * 1024 * 1024,
    )
    rospy.spin()


if __name__ == "__main__":
    main()
