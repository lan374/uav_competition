#!/usr/bin/env python3

import os
import threading
import time

import rospy
import rospkg
from sensor_msgs.msg import Image

import cv2
from cv_bridge import CvBridge, CvBridgeError

# OpenCV may set a missing bundled font directory during import.
font_directory = '/usr/share/fonts/truetype/dejavu'
if (not os.path.isdir(os.environ.get('QT_QPA_FONTDIR', ''))
        and os.path.isdir(font_directory)):
    os.environ['QT_QPA_FONTDIR'] = font_directory

w = 360
h = 240
latest_image = None
image_lock = threading.Lock()


def callback(msg):
    global latest_image
    try:
        image = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
    except CvBridgeError as error:
        rospy.logwarn_throttle(5, 'Image conversion failed: %s', error)
        return
    with image_lock:
        latest_image = image



def detect_faces(image, detector):
    # Detect at camera resolution so small faces survive display resizing.
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    gray = cv2.equalizeHist(gray)
    faces = detector.detectMultiScale(
        gray, scaleFactor=1.1, minNeighbors=5, minSize=(30, 30))
    annotated = image.copy()
    for x, y, width, height in faces:
        cv2.rectangle(annotated, (x, y), (x + width, y + height),
                      (0, 255, 0), 2)
    cv2.putText(annotated, 'Faces: {}'.format(len(faces)), (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    return annotated


def main():
    global bridge
    rospy.init_node('face_tracker', anonymous=True)
    package_path = rospkg.RosPack().get_path('rmtt_tracker')
    default_model = os.path.join(package_path, 'config',
                                 'haarcascade_frontalface_default.xml')
    model_path = rospy.get_param('~face_model_path', default_model)
    if not os.path.isfile(model_path):
        rospy.logfatal('Face model file does not exist: %s', model_path)
        return
    detector = cv2.CascadeClassifier(model_path)
    if detector.empty():
        rospy.logfatal('Cannot load face model: %s', model_path)
        return
    rospy.loginfo('Face detection model loaded: %s', model_path)
    bridge = CvBridge()
    # Preserve the USB camera topic used for local testing.
    subscriber = rospy.Subscriber('/image_raw', Image, callback, queue_size=1)
    try:
        while not rospy.is_shutdown():
            with image_lock:
                image = latest_image
            if image is None:
                time.sleep(0.03)
                continue
            annotated = detect_faces(image, detector)
            cv2.imshow('Frame', cv2.resize(annotated, (w, h)))
            # All GUI calls, including event processing, run on the main thread.
            key = cv2.waitKey(30) & 0xff
            if key in (27, ord('q')):
                rospy.signal_shutdown('Image window closed by keyboard')
    finally:
        subscriber.unregister()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
