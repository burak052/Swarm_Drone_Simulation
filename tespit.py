#!/usr/bin/env python
# -*- coding: UTF-8 -*-

from time import sleep
import time
import rospy
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
import sys
class YuzTespit():
    
    def __init__(self):
        self.node_name = "yuz_tespit"
        rospy.init_node(self.node_name)

        self.bridge = CvBridge()
        self.sinyal=0
        rospy.Subscriber("/webcam1/image_raw1", Image, self.func, queue_size=1)

        rospy.loginfo("Goruntu alindi!")

    def func(self, ros_goruntu):


        cv_goruntu = self.bridge.imgmsg_to_cv2(ros_goruntu, "bgr8")

        islenmis_goruntu = self.tespit(cv_goruntu)
        cv2.line(islenmis_goruntu,(0,240),(640,240),(255,255,0),9)
        cv2.imshow('Yuz Tespiti', islenmis_goruntu)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            rospy.signal_shutdown('kapatiliyor...')

    def tespit(self, cv_goruntu):

        gri_goruntu = cv2.cvtColor(cv_goruntu, cv2.COLOR_BGR2GRAY)
        face_cascade = cv2.CascadeClassifier("/home/omer/catkin_ws/src/opencv_uygulama/scripts/otopar1.xml")
        faces = face_cascade.detectMultiScale(cv_goruntu, 1.1, 3)
        font = cv2.FONT_HERSHEY_SIMPLEX
        org = (20, 20)
        color = (255, 255, 0)
        for (x, y, w, h) in faces:
            
            a = (x + w) / 2
            b = (y + h) / 2
            yazi = "insan"
            
            
            cv2.rectangle(cv_goruntu, (x, y), (x + w, y + h), (255, 0, 0), 3)
            cv2.putText(cv_goruntu, yazi, org, font, 1, color, 2, cv2.LINE_AA)
            print("x konumu {} , y konumu {}".format(a, b))
		

            if (a>0 and a<640 and b>0 and b<=240):
                print("hedef yukarida")
            if (a>0 and a<640 and b>240 and b<480):
                print("hedef asagida")
	
            if len(faces) !=0:
                self.sinyal=1
            
            else:
                self.sinyal=0
            
            return cv_goruntu


def main(args):
    try:
        YuzTespit()
        rospy.spin()
        

    except KeyboardInterrupt:
        print('Kapatiliyor!')
        cv2.DestroyAllWindows()


if __name__ == '__main__':
    main(sys.argv)