# Quick Start

Source: https://support.unitree.com/home/en/Go2-W_developer/Quick_Start

---

This article describes how to use unitree_sdk2 to develop Go2-W robots.

Environment Dependencies
System Environment

It is recommended to develop on Ubuntu 20.04. Development on Mac and Windows is not supported yet, and development on the built-in computer of Go2-W is not supported.

Network Environment

The network card in the user's computer that communicates with the Go2-W robot needs to be set to the 123 network segment, and the IP address of the network card is recommended to be set to 192.168.123.222 ("222" can be changed to other). It is not allowed to set the IP address of the network card to 192.168.123.161, which is the IP address of the built-in computer of the Go2-W robot.

Installation and Compilation

The following description assumes that the working directory is the user's home directory.

Installing unitree_sdk2

Download the unitree_sdk2 compressed package and unzip it to your home directory. Open a terminal and execute the following commands in sequence to install unitree_sdk2:

cd ~/unitree_sdk2/
mkdir build
cd build
cmake ..
sudo make install

Or install it to a specified directory:

cd ~/unitree_sdk2/
mkdir build
cd build
cmake .. -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics
sudo make install

Note

In the above command, CMAKE_INSTALL_PREFIX is used to specify that unitree_sdk2 will be installed in the /opt/unitree_robotics directory. If you want to install unitree_sdk2 in another directory, just modify this path.

Example Compilation

Open a terminal and execute the following commands in sequence to compile the example:

cd ~/unitree_sdk2
mkdir build
cd build
cmake ..
make

After running the make command above, if the progress reaches 100% and there is no error, it means that the compilation is successful.

If the make command is successfully executed, the generated routine will be in the build/bin directory. The binary files corresponding to the successfully compiled routines are shown in green characters in the figure below.

Note

Since unitree_sdk2 will be continuously updated, the executable file in the above picture may be different from the latest one.

Configure the network environment

When running the routine, the control command will be sent from the user's computer to the Go2-W robot's built-in computer through the LAN, so before that, some necessary configuration steps need to be taken to form a LAN between the two computers.

Configuration steps:

Connect the Go2-W robot with one end of the network cable and the user's computer with the other end, and turn on the computer's USB Ethernet to configure it. The IP address of the robot dog's onboard computer is 192.168.123.161, so the computer's USB Ethernet address needs to be set to the same network segment as the robot dog, such as entering 192.168.123.222 in Address ("222" can be changed to other).
 

To test whether the user's computer is connected to the Go2-W robot's built-in computer, you can enter ping 192.168.123.161 in the terminal for testing. If the following figure appears, the connection is successful.

Check the network card name corresponding to the 123 network segment
Use the ifconfig command to check the network card name of the 123 network segment, as shown in the figure below:

As shown in the figure above, the network card name corresponding to the ip 192.168.123.222 is enxf8e43b808e06. The user needs to remember this name, as it will be used as a required parameter when running the routine.

Run routines

After successful compilation, there will be binary files corresponding to routines such as low_level, high_level, and wireless in the unitree_sdk2_/build/bin folder. Among them, routines related to Go2-W control are named starting with go2w_, and other routines such as remote controllers and fault information are universal on Go2-W.

First, use the app to put the robot into a horizontal standing state (stand on the remote controller L2+A, then press start). Make sure there are no obstacles within 2m of the robot's area. Run:

cd ~/unitree_sdk2/build/bin
./go2w_sport_test enxf8e43b808e06

You will be prompted to enter list to get the test options

Input "list " to list all test option ...

After entering list and pressing Enter, all test options will be prompted

list
damp, id: 0
stand_up, id: 1
stand_down, id: 2
move, id: 3
stop_move, id: 4
speed_level, id: 5
switch_gait, id: 6
get_state, id: 7
recovery, id: 8
balance, id: 9

Enter the corresponding string or ID according to the prompt and press Enter to test the corresponding function. For example, enter damp or 0 and press Enter, and the robot will enter the damping state. It should be noted that each input will only make one request.
