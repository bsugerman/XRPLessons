Directions to calibrate any camera

* Print the charuco.pdf full size on letter paper. 

* run your camera and take at least 20 images of the PDF. Use a
lot of different angles, put the grid in all the corners, make it
big and small. Basically you want to make sure there is a black or white
square covering every pixel at least two times.

* put all your images in the `calibration_images/` folder

* run `python calib.py` and it will spit out something like this:
```
Camera matrix:
 [[704.54797376   0.         390.96341743]
 [  0.         704.44027258 292.26461797]
 [  0.           0.           1.        ]]
Distortion [k1, k2, p1, p2, k3]: [-0.14400603  0.5187061  -0.00155325  0.002074   -0.61130379]
Horizontal FOV: 59.81 deg
Vertical FOV:   46.66 deg
```

You can use the Camera Matrix and Distortion coefficients with OpenCV
to undistort the image and do some basic pose estimation.  