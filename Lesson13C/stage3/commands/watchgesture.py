import commands2
from wpilib import Timer
import mediapipe as mp
import cv2
import constants as k


class WatchGesture(commands2.Command):
    def __init__(self,
                 camera,
                 gestures = ['Thumb_Up','Thumb_Down']
                 ):
        super().__init__()
        self.camera = camera
        self.gestures_i_want = set(gestures)
        BaseOptions = mp.tasks.BaseOptions
        self.GestureRecognizer = mp.tasks.vision.GestureRecognizer
        GestureRecognizerOptions = mp.tasks.vision.GestureRecognizerOptions
        VisionRunningMode = mp.tasks.vision.RunningMode

        self.options = GestureRecognizerOptions(
            base_options=BaseOptions(
                model_asset_path='resources/gesture_recognizer.task'),
            running_mode=VisionRunningMode.IMAGE,
            num_hands=2,
        )

    def _is_frame_new(self, frame, index):
        now = Timer.getFPGATimestamp()
        # check if person hasn't made recognizable gesture for too long
        if (now - self.starting_time) > k.MAX_GESTURE_TIME:
            self.failed = True
            return False
        # check if we have gotten no new frames for too long
        if frame is None or index == self.last_frame_index:
            if (now - self.last_frame_time) > k.STALE_CAMERA_TIME:
                self.failed = True
            return False
        # update times
        self.last_frame_time = now
        self.last_frame_index = index
        self.failed = False
        return True
    
    def initialize(self):
        self.failed = False
        self.finished = False # True if any gesture found
        self.gestures = None # list of what was found
        self.recognizer = self.GestureRecognizer.create_from_options(
            self.options
        ) 
        _, self.last_frame_index = self.camera.get_latest_frame()
        self.starting_time = Timer.getFPGATimestamp()
        self.last_frame_time = self.starting_time + 0

    def execute(self):
        frame, frame_index = self.camera.get_latest_frame()

        # check for stale camera
        if not self._is_frame_new(frame, frame_index):
            return

        # get the image and look for hand gestures
        mp_image = mp.Image(
            image_format=mp.ImageFormat.SRGB,
            data = cv2.cvtColor(frame,
                                cv2.COLOR_BGR2RGB)
        )
        result = self.recognizer.recognize(mp_image)
        # make a set of the gestures found
        answers = set([_[0].category_name for _ in result.gestures])

        # are any gestures what we are looking for?
        self.finished = not answers.isdisjoint(self.gestures_i_want)
        
        if self.finished:
            self.gestures = list(answers & self.gestures_i_want)

    def end(self, interrupted):
        self.recognizer.close()

    def isFinished(self):
        return self.finished or self.failed

