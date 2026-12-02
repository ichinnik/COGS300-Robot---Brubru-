Pre-hard-coded maze wall-follow version

Open this MyRobot-V1_PreHardcoded folder in Arduino IDE. Its sketch files are separate from the current MyRobot-V1 sketch. Use MyRobotControl_PreHardcoded/MyRobotControl.pde for the matching Processing controller.

Restored behavior: generic right-wall PD following, front-wall inside turns, right-wall outside-corner recovery, the first right turn at the front threshold, a fixed 400 mm straight run after that turn, and straight-through behavior at the next right-side opening. The final gradual corner uses the right-wall controller.

This copy uses the earlier encoder-based OUTSIDE_TURN_DEG setting (85 degrees) and the encoder calibration values in Encoder.ino.
