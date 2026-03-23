# About Go2-W

Source: https://support.unitree.com/home/en/Go2-W_developer/about_Go2-W

---

Specifications comparison
Model		Go2-EDU	Go2-W
Rendering			
Mechanical parameters	Standing size	70cmx31cmx40cm	70cm x 43cm x 50cm
	Power-off and lying-down dimensions	76cmx31cmx20cm	
	Material	Aluminum alloy + high-strength engineering plastic	Aluminum alloy + high-strength engineering plastic
	Weight with battery	About 15kg	About 18kg
Electrical parameters	Power supply voltage	28V~33.6V	28V~33.6V
	Maximum working power	About 3000W	About 3000W
Performance parameters	Load	About 8kg (limit ~12kg)	About 8kg (limit ~12kg)
	Movement speed	0~3.7m/s (limit ~5m/s)	0~2.5m/s
	Maximum climbing drop	About 16cm	＜ 70cm
	Maximum climbing slope angle	40°	35°
	Basic computing power	8-core high-performance CPU	8-core high-performance CPU
Joint parameters	Aluminum alloy precision joint motor	12	16
	Knee joint internal wiring	Yes	Yes
	Joint heat pipe auxiliary heat dissipation	Yes	Yes
	Ultra-large joint movement space	Body: -48~48° Thigh: -200~90° Calf: -156~-48°	
	Maximum joint torque[1]	About 45N.m	About 45N.m
Sensor configuration	Ultra-wide-angle 4D laser radar	Yes	Yes
	Wireless vector positioning companion module	Yes	No
	Wide-angle camera 120°	Yes	Yes
	Foot end force sensor	Yes	Yes
Function list	Basic sports, dance, etc.	Yes	Yes
	Automatic retractable handle	No	No
	Intelligent OTA upgrade	Yes	Yes
	APP HD image transmission	Yes	Yes
	APP basic remote control	Yes	Yes
	APP data viewing	Yes	Yes
	APP graphical programming	Yes	No
	Handheld remote control	Yes	Yes
	Front lighting (3W)	Yes	No
	Wi-Fi 6 dual-band wireless 802.11ax	Yes	Yes
	Bluetooth 5.2/4.2/2.1	Yes	Yes
	4G module	Yes, CN/GB	Yes, CN/GB
	Voice interaction and command	Yes	No
	Voice intercom	Yes	Yes
	Music playback (speaker 3W)	Yes	Yes
	Intelligent companion	Yes	No
	Object detection and obstacle avoidance	Yes	No
	Secondary development[2]	Yes	Yes
	High computing power module	Optional 40-100Tops computing power	Optional 40-100Tops computing power
	Battery type	Long battery life (15000mAh)	Long battery life (15000mAh)
	Battery life	2-4h	1.5-3h
	Charger	Fast charging (33.6V 9A)	Fast charging (33.6V 9A)
	Warranty period	1 year	1 year

[1] There are 16 joint motors with different maximum torques. This is the maximum torque of the largest joint motor.
[2] For detailed functions, please refer to the secondary development manual.
[3] Go2-W does not support offline voice. You can access the Unitree Go App-BenBendog to communicate with Go2-W and issue commands.

Accessories list
	
	
	

			
Two-hand remote control	GO2-W long-life battery
15000mAh	Go2-W charger (fast charge 9A)	Go2-W charging station
			
			
Docking station (Orin NX 16GB)	Remote control with screen, dual camera set	Servo robot arm	Remote control with screen, dual camera set + 3 in 1
			
Vision Realsense D435i	3D radar (MID360)	16-line navigation 3D radar (Hesai XT16)	Protective bracket - small
Hardware architecture
Part Name

GO2-W








Back load mounting hole diagram: Unit: mm


Electrical Interface

Power interface

DC 28.8V output, connected to the BAT input of the Orin NX 16GB high computing module.

Ethernet interface

Standard RJ45 interface, connected to User PC/Orin NX 16GB, RJ45 Ethernet interface.

SBUS interface

Used for communication connection on the universal remote control, this interface does not provide power output, interface definition (from left to right): NC/GND/SBUS.

Lidar

The head 4D LiDAR-L1 adopts Unitree's self-developed 4D radar technology (3D position + 1D grayscale). It can achieve 21,600 high-speed laser ranging sampling per second, obtain three-dimensional information of the surrounding environment in real time, and can be used for motion obstacle avoidance, and can cope with various complex road conditions!

Unitree 4D LiDAR	
Model	L1
Size	75 (width) x75 (depth) x65 (height) mm
Power supply voltage	12V DC
Laser wavelength	905nm
FOV	360°*90°
Indicator light
Color
	Status
	Meaning

	Green light breathing	Booting
	Green light always on	Booting completed
	Blue light flashes slowly	Motor & IMU calibration in progress
	Yellow light flashes slowly	Low battery warning, will automatically climb down within 10 minutes
	Red light flashes slowly	System abnormality, boot failure, hardware failure, need to contact after-sales
	Red light flashes quickly	Motor & IMU calibration failed
	White light is always on	Front searchlight (3w)
Camera

The head camera supports 720p, 25fps, 180p, 25fps dual streams. The camera has 1080P (HD) 30fps or 720p 60fps high-definition shooting capabilities, aperture F2.2, and field of view 120°. App high-definition image transmission is possible. In an undisturbed and unobstructed environment, the camera can ensure smooth 720p 60fps high-definition image transmission.

Joint serial number and joint limit

Like animals, the body (Trunk) and limbs (Leg) of the quadruped robot are symmetrical. The four legs are divided into two groups according to the front and back.

Except for the front and back differences, the coordinate system and joint range of motion of these two groups are the same.

Leg and joint numbers:
Leg 0: FR, right front leg
Leg 1: FL, left front leg
Leg 2: RR, right hind leg
Leg 3: RL, left hind leg
Joint 0: Hip, body joint
Joint 1: Thigh, thigh joint
Joint 2: Calf, calf joint
e.g. FR_thigth: right front leg thigh joint
Joint limits:
Body joint: -48°~48°
Thigh joint: 0° in vertical direction, positive in forward direction, -260°~30° for hind leg, -200°~90° for front leg
Calf joint: -156°~-48°
Coordinate system, joint rotation axis and joint zero point

The rotation axis of the fuselage joint is the x-axis, the rotation axis of the thigh joint and the calf joint is the y-axis, and the positive direction of rotation conforms to the right-hand rule.

When all joints are at zero degrees, the coordinate systems are as shown above. Red is the x-axis, green is the y-axis, and blue is the z-axis. Due to the limit of the calf joint, it cannot actually reach this position. Here it is only to indicate the zero point position. It can be seen that the initial posture of each joint coordinate system is the same, but the position and rotation axis are different.

Robot Specifications
Dimensions
Parameters	Specifications
Bare length, width and height (standing)	70cm*43cm*50cm
Weight with battery	About 18kg
Degrees of freedom	16
Maximum speed	0~2.5m/s
Environment
Parameters	Specifications
Operating temperature	5℃-35℃, operate in good weather
Slope	+/- 35°
Maximum step height	＜70cm
Lighting	3W searchlight
Battery related
Specifications	
Battery model	BT2-06
Battery weight	2.5kg
Battery capacity	15000mAh, 432Wh
Rated voltage	DC 28.8V
Charging limit voltage	DC 33.6V
Running time	1.5-3h
Charging method	Fast charging/charging pile
Charging current	9A
Charging time	1h"15
Internal related
Specifications	
Processing chip	8-core processor
4G	Built-in patch SIM card
Wi-Fi	WiFi 6 dual-band wireless 802.11x
Bluetooth	5.2/4.2/2.1
Storage space	64G
Output power	DC 28.8V (battery voltage)
Connection	RJ45 Ethernet port
External mounting
Docking station
Specifications	
Model	Orin NX 16GB
Power supply voltage range	16-60V DC
Computing power	Supports up to 100Tops computing power
Expansion interface	USB3.0-Type A X1, USB3.0-Type C X1, USB2.0-Type C X1, Gigabit Ethernet port (standard RJ45) X2, 100M Ethernet (GH1.25-4PIN) X1, M8 aviation plug interface X1
LiDAR

Go2-W is compatible with two types of LiDARs, MID-360 and Hesai XT16 LiDARs can be used for Slam navigation.

Specifications		
Model	MID-360 LiDAR	XT-16 LiDAR
Dimensions	65mm*65mm*60mm	Φ100.0 / 103.0 mm*76mm
Power supply voltage range	9-27V DC	9-36V DC
Laser wavelength	905nm	905nm
FOV	Horizontal 360°, vertical -7°~52°	Horizontal field of view 360°, vertical field of view 30° (-15°~+15°)
Depth camera
Specifications	
Model	D435i
Dimensions	124mm*29mm*26mm
Minimum depth distance	0.105 meters
Depth image resolution	1280*720 @ 30fps; 848*480 @ 90 fps
Depth field of view	86°*57° (±3°)
Servo arm
Specifications
	
	
	

Model	D1		
Weight	About 2.37kg		
Degrees of freedom	6		
Load	500g (ideal weight)		
Maximum arm span	550mm (without claw clamp)
670mm (with claw clamp)		
Power requirement	24V 2.5A (MAX 5A)		
Interface	DC5.5-2.1		
Motor type	Servo		
Power	60W		
Control interface	Control communication interface RJ45 (ETH)		
Joint parameters	Joint	Range of motion	Maximum speed
	J2	±90°	
	J3	±90°	
	J4	±135°	
	J5	±90°	
	J6	±135°	
Remote controller with screen
Specifications
	

Remote control	
Camera display device	5.5-inch 1080P high-definition high-brightness LCD touch screen
System configuration	Android 9.0 2G running memory, 16G storage space
Size (antenna folded)	189mm* 138mm*41 mm
Weight	850 g
Battery capacity and type:	10200 mAh 7.4V 2S ion battery
Fast charging protocol:	PD 20W
Charging time:	5 hours (20W fast charging)
Operating endurance:	13 hours
Function interface	Video output: standard HDMI*Industry version only External device: USB-A Charging: Type-C Firmware upgrade: Upgrade port (bottom GH1.25 4Pin) File transfer: Type-C/USB-A Mobile network: SIM card slot External storage: TF card slot/USB-A Tripod fixation: 1/4 threaded hole
Camera angle of view	FOV 120°
Dual camera	
Product size	106mm*25mm*41mm
Weight	108g
Power consumption	3W
Searchlight power	8W
Luminous flux	1W/120~140lm
Searchlight type	Transparent
3-in-1 remote control with screen
Specifications
	

Size	270mm*143mm*133mm
Weight	690g±10g
Supply voltage range	16-60V
Brightness	3000lm
Beam angle	15°
Power	Lighting: 30W; Megaphone: 30W; Red and blue: 10W
Effective sound transmission distance	500M
Maximum sound transmission distance	800M
Maximum sound pressure	130dB
Audio format	mp3/wav/m4a/flac/aac
Control method	app (remote control)
Function	Real-time shouting Recording upload Audio playback Text-to-speech Lighting flashing Lighting always on Lighting brightness adjustment Red and blue flashing Red and blue flashing mode switching
