import multiprocessing as mp
from multiprocessing import Queue
import cvzone
from numpy import sin, cos, pi, arctan, roots, exp, mean, absolute, angle, conj, power, degrees
from cvzone.ColorModule import ColorFinder
import cv2
import serial
import math
from tkinter import *
from time import time
import matplotlib
matplotlib.use('GTK3Agg')
import matplotlib.pyplot as plt
'''from PyQt6.QtWidgets import QApplication, QWidget, QSlider, QLabel
from PyQt6.QtCore import Qt
import sys'''
# -------------------------
import kivy
from kivy.app import App
from kivy.uix.floatlayout import FloatLayout
from kivy.properties import StringProperty
from kivy.clock import Clock
from threading import Thread
import serial
# from queue import Queue
from kivy_garden.graph import MeshLinePlot
from kivy.core.window import Window
from kivy.config import Config

# -------------------------------------------Both programs(Servo Control and Ball Tracker) in one -------------------------------------------
"""
For running both programs simultaneously we can use multithreading or multiprocessing
"""
global k_p, k_i, k_d
global s1, s2, s3
global reff_info, corrd_info0, corrd_info1
reff_info = [0, 0]
corrd_info0 = 0
corrd_info1 = 0
k_p = 1
k_i = 1
k_d = 1
global e_x_old, e_y_old, time_old, s1_i_old, s2_i_old, s3_i_old, e_x_i_old, e_y_i_old
e_x_old = 0
e_y_old = 0
time_old = 0
s1_i_old = 0
s2_i_old = 0
s3_i_old = 0
e_x_i_old = 0
e_y_i_old = 0
global t
t = 1

global time_start
time_start = time()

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

        global corrd_info0, corrd_info1

        if countours:

            data = round((countours[0]['center'][0] - center_point[0]) / 10), \
                   round((h - countours[0]['center'][1] - center_point[1]) / 10), \
                   round(int(countours[0]['area'] - center_point[2])/100)

            corrd_info0 = data[0]
            corrd_info1 = data[1]

            '''print("The got coordinates for the ball are :", corrd_info[0], corrd_info[1])'''
        else:
            data = 'nil' # returns nil if we cant find the ball
            corrd_info0 = data[0]
            corrd_info1 = data[1]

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
        """
        Here in this function we get both coordinate and servo control, it is an ideal place to implement the controller
        """

        global e_x_old, e_y_old, time_old, s1_i_old, s2_i_old, s3_i_old, e_x_i_old, e_y_i_old
        global time_start, k_p, k_i, k_d, corrd_info0, corrd_info1
        e_x_i = 0
        e_y_i = 0
        global t

        if corrd_info0 or corrd_info1 == 'nil': # Checks if the output is nil
            print('cant find the ball :(')
        else:
            print('The position of the ball : ', corrd_info0, corrd_info1)

            ball_dis = power(((corrd_info0) ** 2 + (corrd_info1) ** 2), 0.5)

            '''if (corrd_info[0] == 0 and corrd_info[1] < 0):
                ball_angle = 270
            elif (corrd_info[0] == 0 and corrd_info[1] > 0):
                ball_angle = 90
            elif (corrd_info[1] == 0 and corrd_info[0] < 0):
                ball_angle = 180
            elif (corrd_info[1] == 0 and corrd_info[0] > 0):
                ball_angle = 0
            elif (not(corrd_info[1] == 0 and corrd_info[0] == 0)):
                angle_ = 0
                if (corrd_info[0] > 0 and corrd_info[1] > 0):
                    angle = 0
                if (corrd_info[0] < 0 and corrd_info[1] > 0):
                    angle = 90
                if (corrd_info[0] < 0 and corrd_info[1] < 0):
                    angle = 180
                if (corrd_info[0] < 0 and corrd_info[1] < 0):
                    angle = 270
                ball_angle_kv = degrees(arctan(corrd_info[1] / corrd_info[0]))
            ball_angle = ball_angle_kv + angle_

            ball_vector = (ball_dis, ball_angle)
            print('Ball distance from center and angle: ', ball_vector)'''


            if (ball_dis < 30):


                '''plt.axis([-28, 28, -28, 28])
                y = corrd_info[1]
                x = corrd_info[0]
                plt.plot(x,y)
                plt.show()'''



                '''r = 10
                f = 0.2
                cir = [r * sin(2*pi*time()*f), r * cos(2*pi*time()*f)]
                e_x = cir[0] - corrd_info[0]
                e_y = cir[1] - corrd_info[1]
                k_p = 0.4
                k_i = 1
                k_d = 0.3
                print('Fail:', e_x, e_y)'''


                '''r = 10
                f = 0.4
                cir = [r * sin(2 * pi * time() * f), r * cos(2 * pi * time() * f)]
                e_x = cir[0] - corrd_info[0]
                e_y = cir[1] - corrd_info[1]
                k_p = 0.3
                k_i = 2.5
                k_d = 0.5'''


                e_x = - corrd_info0
                e_y = - corrd_info1
                '''k_p = 0.3
                k_i = 1
                k_d = 0.3'''



                s1_p = (-e_x)* k_p
                s2_p = (e_x - e_y)* k_p
                s3_p = (e_x * 0.64 + e_y)* k_p


                '''e_x_i = (e_x_old - e_x) * (time()-time_old) * k_i
                e_y_i = (e_y_old - e_y) * (time()-time_old) * k_i
                s1_i = (-e_x_i)
                s2_i = (e_x_i - e_y_i)
                s3_i = (e_x_i * 0.64 + e_y_i)'''


                e_x_i = e_x_i + (e_x) * (time() - time_old) * k_i
                e_y_i = e_y_i + (e_y) * (time() - time_old) * k_i
                s1_i = (-e_x_i)
                s2_i = (e_x_i - e_y_i)
                s3_i = (e_x_i * 0.64 + e_y_i)
                '''e_x_i_old = e_x_i
                e_y_i_old = e_y_i'''

                print('integrator: ', e_x_i, e_y_i)

                print('time is: ', time(), time_old)
                e_x_d = (e_x_old - e_x)/(time()-time_old+t) * k_d
                e_y_d = (e_y_old - e_y)/(time()-time_old+t) * k_d
                s1_d = (-e_x_d)
                s2_d = (e_x_d - e_y_d)
                s3_d = (e_x_d * 0.64 + e_y_d)

                t = 0



                time_old = time()
                e_x_old = e_x
                e_y_old = e_y

                s1 = s1_p - s1_d + s1_i
                s2 = s2_p - s2_d + s2_i
                s3 = s3_p - s3_d + s3_i

                if s1 >= 45:
                    s1 = 45
                if s2 >= 45:
                    s2 = 45
                if s3 >= 45:
                    s3 = 45

                if s1 <= -45:
                    s1 = -45
                if s2 <= -45:
                    s2 = -45
                if s3 <= -45:
                    s3 = -45


                all_angle_assign(s1,s2,s3)
            else:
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

class pid(FloatLayout):
    # ----- Real Time Plotting List -----
    plot_1_list = []
    plot_2_list = []
    plot_3_list = []
    setpoint_list = []
    actual_list = []

    # ----- System Control Variables -----
    lit_button = None
    coms_on = False
    serial_read = False

    # ----- Tuning Variables -----
    p_val = 0.5
    i_val = 1
    d_val = 0.5

    # ---------- Init ----------
    # Initialize Kivy window, setup realtime
    # graphs, schedule update intervals, and
    # initialize the queue
    def __init__(self):
        super(pid, self).__init__()
        Window.clearcolor = (.14, .18, .2, 1)


        # Create Mesh Line Plots
        self.plot = MeshLinePlot()
        self.plot2 = MeshLinePlot()
        self.plot3 = MeshLinePlot()
        self.setpoint_plot = MeshLinePlot()
        self.act_pos_plot = MeshLinePlot()

        # Add line plots to graph
        self.ids.graph_1.add_plot(self.plot)
        self.ids.graph_2.add_plot(self.plot2)
        self.ids.graph_3.add_plot(self.plot3)
        self.ids.pos_graph.add_plot(self.setpoint_plot)
        self.ids.pos_graph.add_plot(self.act_pos_plot)

        # Assign colors to line plots
        self.plot.color = [0, 1, 0, 1]
        self.plot2.color = [1,0,0,1]
        self.plot3.color = [0,0,1,1]
        self.setpoint_plot.color = [0,1,0,1]
        self.act_pos_plot.color = [1,0,0,1]

        # Schedule Intervals
        self.graph_clock = Clock.schedule_interval(self.get_plot_points, (1 / 10))
        self.graph_clock.cancel()
        self.slider_clock = Clock.schedule_interval(self.pid_listener, (1 / 30))
        '''self.slider_clock.cancel()'''

        self.q = Queue()


    # ---------- End Init ----------


    # ---------- PID Listener ----------
    # Checks to see if slider PID values have changed
    # If they have, send new value via serial
    def pid_listener(self, other):

        # Check P Value:
        if(self.p_val != float(self.ids.p_slider.value)):
            self.p_val = self.ids.p_slider.value

        # Check I Value:
        if(self.i_val != float(self.ids.i_slider.value)):
            self.i_val = self.ids.i_slider.value

        # Check D Value:
        if(self.d_val != float(self.ids.d_slider.value)):
            self.d_val = self.ids.d_slider.value

        global k_p, k_i, k_d
        k_p = self.p_val/100
        k_i = self.i_val/100
        k_d = self.d_val/100
        print('K values: ',k_p, k_i, k_d)
    # ---------- End PID Listener ----------



    # ---------- Reset All ----------
    # Resets to starter PID parameters
    # and centers values
    def reset_all(self):
        # Reset Slider Values:
        self.ids.p_slider.value = 100
        self.ids.i_slider.value = 100
        self.ids.d_slider.value = 100

    # ---------- End Reset All ----------


    # ---------- Get Plot Points ----------
    # Clock scheduled method that checks queue
    # for new data points, and adds it to the
    # real time graphs
    def get_plot_points(self, other):
        # Reset error plots every 2000 data points
        '''global s1, s2, s3, corrd_info, reff_info
        s1 = 10
        s2 = 15
        s3 = 12
        corrd_info = [12, 16]
        reff_info = [10, 13]'''
        print('The got coordinates for the ball are 111111 :', corrd_info0, corrd_info1)
        if (len(self.plot_1_list) > 2000):
            self.plot_1_list = []
            self.plot_2_list = []
            self.plot_3_list = []

        # Reset position plots every 1000 data points
        if (len(self.actual_list)) > 1000:
            self.actual_list = []
            self.setpoint_list = []

        # If the queue has data, append it to the plot lists
        while True:
            self.plot_1_list.append(float(s1))                                     # servo 1 degrees
            self.plot_2_list.append(float(s2))                                     # servo 2 degrees
            self.plot_3_list.append(float(s3))                                     # servo 3 degrees
            self.setpoint_list.append((float(0),float(0)))                                   # reference point
            self.actual_list.append((float(corrd_info0), float(corrd_info1)))            # ball position
            print("The got coordinates for the ball are 222222 :", corrd_info0, corrd_info1)

        # Append plot lists to mesh line plots
        self.plot.points = [(i, j) for i, j in enumerate(self.plot_1_list)]
        self.plot2.points = [(i, j) for i, j in enumerate(self.plot_2_list)]
        self.plot3.points = [(i, j) for i, j in enumerate(self.plot_3_list)]
        self.act_pos_plot.points = list(self.actual_list)
        self.setpoint_plot.points = self.setpoint_list[:]
    # ---------- End Get Plot Points ----------


    # ---------- Toggle Tabs ----------
    # Switches between position and error graphs
    def toggle_tabs(self):
        if self.ids.tab_panel.current_tab == self.ids.error_tab:
            self.ids.tab_panel.switch_to(self.ids.pos_tab)
        else: self.ids.tab_panel.switch_to(self.ids.error_tab)
    # ---------- End Toggle Tabs ----------

class pidApp(App):
    def build(self):
        return pid()


if __name__ == '__main__':

    queue = Queue() # The queue is done inorder for the communication between the two processes.
    key1 = 1 # just two dummy arguments passed for the processes
    key2 = 1
    p1 = mp.Process(target= ball_track, args=(key1, queue)) # initiate ball tracking process
    p2 = mp.Process(target=servo_control,args=(key2, queue)) # initiate servo controls
    '''p2 = mp.Process(target= pidApp, args=(App))'''
    p1.start()
    p2.start()
    '''p2.start()'''
    mainApp = pidApp()
    mainApp.run()
    p1.join()
    p2.join()
    '''p2.join()'''