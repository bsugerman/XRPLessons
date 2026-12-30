import mediapipe as mp
import glob

BaseOptions = mp.tasks.BaseOptions
GestureRecognizer = mp.tasks.vision.GestureRecognizer
GestureRecognizerOptions = mp.tasks.vision.GestureRecognizerOptions
VisionRunningMode = mp.tasks.vision.RunningMode

options = GestureRecognizerOptions(
    base_options=BaseOptions(model_asset_path="gesture_recognizer.task"),
    running_mode=VisionRunningMode.IMAGE,
    num_hands=2,
)

images = glob.glob('*.jpg')

with GestureRecognizer.create_from_options(options) as recognizer:
    # Synchronous single-image call (stateless across images)
    for image in images:
        mp_image = mp.Image.create_from_file(image)
        result = recognizer.recognize(mp_image)
        answer = 'Thumb_Up' in set([_[0].category_name for _ in result.gestures])
        print(image,answer)

