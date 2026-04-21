#!/home/robotcar/anaconda3/envs/opencv-4-5-4/bin/python3.10
# coding=utf-8

import rospy
import cv2
import numpy as np
import signal, sys
from sensor_msgs.msg import Image

frame = np.zeros(shape=(480, 640, 3), dtype="uint8")


# Image消息类型转numpy类型
def imgmsg_to_cv2_bgr8(img_msg):
    dtype = np.dtype("uint8")
    dtype = dtype.newbyteorder('>' if img_msg.is_bigendian else '<')
    image_opencv = np.ndarray(shape=(img_msg.height, img_msg.width, 3), dtype=dtype, buffer=img_msg.data)
    if img_msg.is_bigendian == (sys.byteorder == 'little'):
        image_opencv = image_opencv.byteswap().newbyteorder()
    return image_opencv


# numpy类型Image转消息类型
def cv2_to_imgmsg_bgr8(cv_image):
    img_msg = Image()
    img_msg.height = cv_image.shape[0]
    img_msg.width = cv_image.shape[1]
    img_msg.encoding = "bgr8"
    img_msg.is_bigendian = 0
    img_msg.data = cv_image.tostring()
    img_msg.step = len(img_msg.data) // img_msg.height
    return img_msg


def signal_handler(signal, frame):
    rospy.signal_shutdown("end")
    sys.exit(0)


class Ar_read:
    def __init__(self):
        self.sub = rospy.Subscriber("/usb_cam/image_raw",Image, self.on_image)
        self.pub = rospy.Publisher('/qr/image_raw',Image,queue_size=10)
        self.qrcoder = cv2.QRCodeDetector()


    def on_image(self, msg):
        global frame
        image = imgmsg_to_cv2_bgr8(msg)
        r,g,b = cv2.split(image)
        frame = cv2.merge([b,g,r])	#反转rgb通道
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        # qr检测并解码
        codeinfo, points, straight_qrcode = self.qrcoder.detectAndDecode(frame)  
        if points is not None:
            # 绘制qr的检测结果
            cv2.drawContours(frame, [np.int32(points)], 0, (0, 0, 255), 2)
        print("qrcode :", codeinfo)
        cv2.imshow("view", frame)
        cv2.waitKey(1)
        self.pub.publish(cv2_to_imgmsg_bgr8(frame))


rospy.init_node('ar_read', disable_signals=True)
ar_read = Ar_read()
rospy.spin()
signal.signal(signal.SIGINT,signal_handler)




 














