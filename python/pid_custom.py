import multiprocessing as mp
from multiprocessing import Queue
import cvzone
from numpy import power, sin, cos, pi
from cvzone.ColorModule import ColorFinder
import cv2
import serial
import math
from tkinter import *
from time import time

# -----Both programs(Servo Control and Ball Tracker) in one -------------------------
"""
For running both programs simultaneously we can use multithreading or multiprocessing
"""

# Define servo angles and set a value
servo1_angle = 0
servo2_angle = 0
servo3_angle = 0
all_angle = 0

# Definitions needed by pid controller
e_x_old = 0
e_y_old = 0
e_x_i = 0
e_y_i = 0
time_old = time()

def ball_track(key1, queue):
    camera_port = 0
    cap = cv2.VideoCapture(camera_port,cv2.CAP_DSHOW)
    cap.set(3, 1280)
    cap.set(4, 720)

    get, img = cap.read()
    h, w, _ = img.shape

    if key1:
        print('Ball tracking is initiated')

    myColorFinder = ColorFinder(False)  # if you want to find the color and calibrate the program we use this *(Debugging)
    hsvVals = {'hmin': 160, 'smin': 100, 'vmin': 20, 'hmax': 179, 'smax': 255, 'vmax': 255}
    center_point = [640, 340, 20] # center point of the plate, calibrated


    while True:
        get, img = cap.read()
        imgColor, mask = myColorFinder.update(img, hsvVals)
        imgContour, countours = cvzone.findContours(img, mask)

        if countours:

            data = round((countours[0]['center'][0] - center_point[0]) / 10), \
                   round((h - countours[0]['center'][1] - center_point[1]) / 10), \
                   round(int(countours[0]['area'] - center_point[2])/100)

            queue.put(data)
            '''print("The got coordinates for the ball are :", data)'''
        else:
            data = 'nil' # returns nil if we cant find the ball
            queue.put(data)

        imgStack = cvzone.stackImages([imgContour], 1, 1)
        # imgStack = cvzone.stackImages([img,imgColor, mask, imgContour],2,0.5) #use for calibration and correction
        cv2.imshow("Image", imgStack)
        cv2.waitKey(1)

def servo_control(key2, queue):
    port_id = 'COM6'
    # initialise serial interface
    arduino = serial.Serial(port=port_id, baudrate=250000, timeout=0.1)
    if key2:
        print('Servo controls are initiated')


    def all_angle_assign(angle_passed1,angle_passed2,angle_passed3):
        global servo1_angle, servo2_angle, servo3_angle
        servo1_angle = math.radians(float(angle_passed1))
        servo2_angle = math.radians(float(angle_passed2))
        servo3_angle = math.radians(float(angle_passed3))
        write_servo()

    root = Tk()
    root.resizable(0, 0)

    def writeCoord():

        corrd_info = queue.get()

        if corrd_info == 'nil': # Checks if the output is nil
            print('cant find the ball :(')
        else:
            ball_dis = power(((corrd_info[0]) ** 2 + (corrd_info[1]) ** 2),
                             0.5)  # Finding distance from center to the ball.
            print('The position of the ball and distance from center : ', corrd_info[0], corrd_info[1], ball_dis)

            if (ball_dis < 30) and (0 < corrd_info[2] < 100):  # Check if ball is on the plate.

                # Function for ball to go in a circle.
                def circle(r, f):
                    global e_x, e_y, k_p, k_i, k_d
                    cir = [r * sin(2*pi*time()*f), r * cos(2*pi*time()*f)]
                    e_x = cir[0] - corrd_info[0]
                    e_y = cir[1] - corrd_info[1]
                    k_p = 0.3
                    k_i = 0.05
                    k_d = 0.3
                    ball_fail = power(((e_x) ** 2 + (e_y) ** 2), 0.5)
                    print('Total Fail:', ball_fail)

                # Function for ball to balance on center of the plate.
                def center():
                    global e_x, e_y, k_p, k_i, k_d
                    e_x = - corrd_info[0]
                    e_y = - corrd_info[1]
                    k_p = 0.3
                    k_i = 0.05
                    k_d = 0.43
                    ball_fail = power(((e_x) ** 2 + (e_y) ** 2), 0.5)
                    print('Total Fail:', ball_fail)

                # Function for ball to go in a square pattern.
                def square(cor, f):
                    global e_x, e_y, k_p, k_i, k_d
                    cir = [sin(2 * pi * time() * f), cos(2 * pi * time() * f)]
                    if cir[0] > 0 and cir[1] > 0:
                        ref_info = [cor, cor]
                    if cir[0] > 0 and cir[1] < 0:
                        ref_info = [-cor, cor]
                    if cir[0] < 0 and cir[1] < 0:
                        ref_info = [-cor, -cor]
                    if cir[0] < 0 and cir[1] > 0:
                        ref_info = [cor, -cor]
                    e_x = ref_info[0] - corrd_info[0]
                    e_y = ref_info[1] - corrd_info[1]
                    k_p = 0.3
                    k_i = 0.13
                    k_d = 0.4
                    ball_fail = power(((e_x) ** 2 + (e_y) ** 2), 0.5)
                    print('Total Fail:', ball_fail)

                # Function for our Pid controller.
                def PID(limit):
                    global s1, s2, s3, time_old, e_x_old, e_y_old, e_x_i, e_y_i
                    s1_p = (-e_x) * k_p
                    s2_p = (e_x - e_y) * k_p
                    s3_p = (e_x * 0.64 + e_y) * k_p

                    e_x_i += (e_x) * (time() - time_old) * k_i
                    e_y_i += (e_y) * (time() - time_old) * k_i
                    s1_i = (-e_x_i)
                    s2_i = (e_x_i - e_y_i)
                    s3_i = (e_x_i * 0.64 + e_y_i)

                    e_x_d = (e_x_old - e_x) / (time() - time_old) * k_d
                    e_y_d = (e_y_old - e_y) / (time() - time_old) * k_d
                    s1_d = (-e_x_d)
                    s2_d = (e_x_d - e_y_d)
                    s3_d = (e_x_d * 0.64 + e_y_d)

                    time_old = time()
                    e_x_old = e_x
                    e_y_old = e_y

                    s1 = s1_p - s1_d + s1_i
                    s2 = s2_p - s2_d + s2_i
                    s3 = s3_p - s3_d + s3_i

                    if s1 >= limit:
                        s1 = limit
                    if s2 >= limit:
                        s2 = limit
                    if s3 >= limit:
                        s3 = limit

                    if s1 <= -limit:
                        s1 = -limit
                    if s2 <= -limit:
                        s2 = -limit
                    if s3 <= -limit:
                        s3 = -limit

                # ---- Choose what bal will do ----
                # circle(10, 0.2)
                square(10, 0.1)
                # center()
                PID(45)

                all_angle_assign(s1,s2,s3)
            else:  # If ball is found but not on the plate servos wil go to level position
                all_angle_assign(0,0,0)

    def write_arduino(data):
        print('The angles send to the arduino : ', data)

        arduino.write(bytes(data, 'utf-8'))

    def write_servo():
        ang1 = servo1_angle
        ang2 = servo2_angle
        ang3 = servo3_angle

        angles: tuple = (round(math.degrees(ang1), 1),
                         round(math.degrees(ang2), 1),
                         round(math.degrees(ang3), 1))

        write_arduino(str(angles))

    while key2:
        writeCoord()

    root.mainloop()  # running loop

if __name__ == '__main__':

    queue = Queue()  # The queue is done inorder for the communication between the two processes.
    key1 = 1  # just two dummy arguments passed for the processes
    key2 = 2
    p1 = mp.Process(target = ball_track, args=(key1, queue))  # initiate ball tracking process
    p2 = mp.Process(target = servo_control, args=(key2, queue))  # initiate servo controls
    p1.start()
    p2.start()
    p1.join()
    p2.join()