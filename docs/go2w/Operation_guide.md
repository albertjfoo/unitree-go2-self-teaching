# Operation Guide

Source: https://support.unitree.com/home/en/Go2-W_developer/Operation_guide

---

Product Manual

Download

Button Description

Go2-W will automatically stand up after powering on. Pushing the joystick will allow it to move. The default mode is sports mode - low speed. At this time, you can use the following remote control commands to control Go2-W.

Button	Effect
Left Joystick	Push forward/backward	Move forward/backward
Push left/right	Move sideways
Right Joystick	Push forward/backward	Look up/down
Push left/right	Turn left/right
Posture Switching
Damping Mode (Soft Emergency Stop)	L2 + B
Roll Over	L2 + X
Lock Posture 1: Lock joints when standing
Lock Posture 2: Press again to lie down	L2 + A
High-Speed Motion Mode	L2 + START
Terrain Mode	→ + START
Climbing Mode	R1 + X
Inverted Walk	1. First click L1 + A to enter pre-preparation;
2. Hold R2 without releasing: The robot dog will invert head down; Release R2: The robot dog returns to normal state
Rotating Inversion	1. First click L1 + A to enter pre-preparation;
2.  Hold ← then press ↑ to rotate counterclockwise;  Hold → then press ↑ to rotate clockwise; Press ↓ to return to normal state; Press ↑ to enter and maintain inverted state
Concept description
Concept	Description
Sports mode/walking	The default mode when the machine is turned on. Push the joystick to move and pass through obstacles to a certain extent.
High-speed motion mode	High-speed, with the ability to pass through rough terrain and small obstacles.

Description:
- Maximum speed: [vx, vy, vyaw] = [3.0, 0.6, 1.0] m/s.
- The maximum passable obstacle height does not exceed 5 cm.
- Try not to pass through high obstacles at very high speeds.
- The speed gear will automatically reduce when it detects that it is on a slope
- Stairs are not supported in this mode, and it is not recommended to use high-speed gear to rush down stairs.
- Pay attention to operating safety when in high-speed state.
Terrain mode	Low speed, capable of passing stairs and irregular ground

Description:
- Maximum speed: [vx, vy vyaw] = [0.7, 0.5, 1.0] m/s.
- Can move freely on stairs and complex terrain, but due to the large size of the wheels, it is necessary to avoid using lateral movement to pass obstacles to avoid wheel wear.
Climbing mode	Low speed, can climb over regular high platforms or walls

Description:
- The height is not higher than 70 cm, and the wall width is not less than 15 cm. It is recommended to use a height of no more than 50cm, otherwise there is a risk of bumping the robot.
‒ During operation, you need to ensure that the robot dog is facing the platform or wall, and keep the joystick command until the climb is completed.
‒ In this mode, the speed is very slow to ensure safety.
‒ The platform and the wall need to be regular rectangles. The platform with slopes or undulations may make the robot dog unable to find the force point, resulting in failure to climb.
‒ Do not touch the robot dog in this mode to prevent the robot dog from misjudging external contact as a wall.
Inverted mode	Low speed, inverted or standing:
‒ After entering the inverted or standing state, the robot can be operated by the joystick, which supports forward and backward and turning, but does not support lateral movement.
‒ In the normal state, you can push the stick to move freely.
‒ Because the wheels are heavy, try to avoid inverting for a long time. (no more than 1 minute)
‒ Inverted mode has certain terrain adaptability (slightly uneven ground, go down stairs, etc.)
