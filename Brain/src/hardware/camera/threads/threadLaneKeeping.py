import cv2
import threading
import base64
import picamera2
import time
import numpy as np

from src.utils.messages.allMessages import (
    mainCamera,
    serialCamera,
    Recording,
    Record,
    Brightness,
    Contrast,
)
from src.utils.messages.messageHandlerSender import messageHandlerSender
from src.utils.messages.messageHandlerSubscriber import messageHandlerSubscriber
from src.templates.threadwithstop import ThreadWithStop
from src.utils.messages.allMessages import StateChange
from src.utils.messages.allMessages import SteerMotor
from src.utils.messages.messageHandlerSubscriber import messageHandlerSubscriber
from lane import Lane
from src.statemachine.systemMode import SystemMode

class threadLaneKeeping(ThreadWithStop):
    def __init__(self, queuesList, logger, debugger):
        super(threadLaneKeeping, self).__init__(pause=0.001)
        self.queuesList = queuesList
        self.logger = logger
        self.debugger = debugger

        self.steerSender =  messageHandlerSender(self.queuesList, SteerMotor)
        self.subscribe()

    
    def subscribe(self):

        #subscribe to serial camera
        self.serialCameraSubscriber = messageHandlerSubscriber(
                self.queuesList, serialCamera, "lastOnly", True)
        
        self.stateChangeSubscriber = messageHandlerSubscriber( 
            self.queuesList, StateChange, "lastOnly", True)
        
    def thread_work(self):
        '''
        Process the image
        '''

        encodedImg = self.serialCameraSubscriber.receive()


        if encodedImg is not None:
            try:
                imgBytes = base64.b64decode(encodedImg)
                npArr = np.frombuffer(imgBytes, np.uint8)
                frame = cv2.imdecode(npArr, cv2.IMREAD_COLOR)

                if frame is not None:
                    lane = Lane(orig_frame=frame)
                    lane.get_line_markings()
                    lane.perspective_transform()
                    lane.calculate_histogram(plot=False)

                    # Wrap in a try-except or check fits to ensure lanes were actually found
                    try:
                        left_fit, right_fit = lane.get_lane_line_indices_sliding_windows()
                        error = lane.calculate_car_position()

                        # --- CONVERT ERROR TO STEERING ---
                        # Kp is your 'aggressiveness'. Start small (e.g., 0.5)
                        Kp = 0.5 
                        steering_angle = error * Kp

                        # Clamp the value so you don't break the servo (usually max 25 degrees)
                        steering_angle = max(-25, min(25, steering_angle))

                        # Send the command to the car
                        self.steeringSender.send(steering_angle)

                    except Exception as e:
                        # If sliding windows fail (lane lost), stop steering or go straight
                        self.steeringSender.send(0.0) 
                        if self.debugger:
                            print(f"Lanes lost: {e}")
                  
                    


            except Exception as e:
                print(f"Lane keeping error: {e}")




    
