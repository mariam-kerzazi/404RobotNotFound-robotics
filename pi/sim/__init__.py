"""A small 2D simulator: test the robot's driving rules on the laptop, without the robot.

world.py  - a room made of walls and items (bottles, cups), and "how far until I hit something".
robot.py  - a fake robot that answers the same calls as the real serial link and IMU,
            plus a fake clock so a 2-minute run takes well under a second.

No GPU and no AI: the fake bottle detector just checks what is inside the camera's view.
"""
