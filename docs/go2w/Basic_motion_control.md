# Basic Motion Control

Source: https://support.unitree.com/home/en/Go2-W_developer/Basic_motion_control

---

This article introduces how to use unitree_sdk2 to call the underlying interface to develop the Go2-W robot. The relevant code file is go2w_stand_example.cpp in the unitree_sdk2/example/go2w path. In this example, it will demonstrate how to call the underlying interface to control the Go2-W robot to stand, move back and forth for a certain distance, and then lie down. If you have any questions, please contact Unitree Technical Support Department for help!

Environment Dependencies
System environment

It is recommended to use the Ubuntu 20.04 system for development. Development on Mac and Windows systems is currently not supported, and development on the built-in computer of Go2 is also not supported.

Network environment

It is necessary to set the network card in the user's computer that communicates with the Go2 robot under the 123 network segment, and the recommended IP address of the network card is 192.168.123.222 ("222" can be changed to other). It is not allowed to set the IP address of the network card to 192.168.123.161, which is the built-in computer IP address of the Go2 robot.

Installation and Compilation

The following description assumes that the working directory is the user's home directory

Install unitree_sdk2

Download the unitree_sdk2 package and extract it to the user's home directory. Open a terminal and execute the following commands in sequence to install unitree_sdk2:

cd ~/unitree_sdk2/
mkdir build
cd build
cmake ..
sudo make install

Or install unitree_sdk2 to a specified directory:

cd ~/unitree_sdk2/
mkdir build
cd build
cmake .. -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics
sudo make install

note

In the commands above, CMAKE_INSTALL_PREFIX is used to specify that unitree_sdk2 should be installed in the /opt/unitree_robotics directory. If you want to install unitree_sdk2 in a different directory, you can modify this path accordingly.

Routine Compilation

Open a terminal and execute the following commands in sequence to compile the routine:

cd ~/unitree_sdk2
mkdir build
cd build
cmake ..
make

After running the make command in the previous section, if the progress reaches 100% and there are no errors, it means that the compilation is successful.

If the make command is successfully executed, the generated routine will be in the build directory. The binary file corresponding to the successfully compiled routine is shown in green characters in the following figure.

注意

Since unitree_sdk2 is continually updated, the executable files shown in the image may differ from the latest versions.

Configure network environment

When running the routine, control commands will be sent from the user's computer to the built-in computer of the Go2 robot through the local area network. Therefore, before this, necessary configuration steps need to be taken to form a local area network between these two computers.

Configuration steps:

Connect one end of the network cable to the Go2 robot, and the other end to the user's computer. Turn on the USB Ethernet of the computer and configure it. The IP address of the onboard computer of the machine dog is 192.168.123.161, so it is necessary to set the USB Ethernet address of the computer to the same network segment as the machine dog. For example, entering 192.168.123.222 ("222" can be changed to other) in the Address field.
 

To test whether the user's computer is properly connected to the built-in computer of the Go2 robot, you can enter ping 192.168.123.161 in the terminal for testing. The connection is successful when something similar to the following appears.

View the network card names corresponding to the 123 network segment

View the network card names of the 123 network segment through the ifconfig command, as shown in the following figure:

As shown in the above figure, the network card name corresponding to the IP address 192.168.123.222 is enxf8e43b808e06. Users need to remember this name as it will be a necessary parameter when running the routine.

Routine Run

After successful compilation, the unitree_go2_sdk/build folder will contain binary files corresponding to routines such as low_level, high_level, and wireless. These routines can generally be divided into high-level control routines and low-level control routines. For more details, please refer to the "Routine References" section. Below to run low_leve routine is an example, which is a low-level control routine that controls the right front leg of the Go2 robot to swing regularly.

Close operation and control services

Before running this routine, it is necessary to first shut down the main operation control service (sport_mode) of Go2. You can click on the corresponding service to close in App Settings Service Status. You can also close a service by calling the service status switch interface.

note

The reason why the main operation control service (sport/mode) needs to be shut down first is because the underlying control routines are also equivalent to an operation control service, and they all send control instructions to Go2. If multiple operation controls exist at the same time, the Go2 robot will receive two or more control instructions at the same time, causing chaos and causing the robot dog to lose control. Therefore, before running the underlying control routine, it is necessary to ensure that the corresponding service is in a closed state.

Run Routine

Open a terminal and execute the following commands in sequence to run the routine. Note: The string "enxf8e43b808e06" in the second command line needs to be replaced by the name of the network card corresponding to the 123 network segment on the user's computer.

cd ~/unitree_sdk2/build/bin/
sudo ./stand_example_go2w enxf8e43b808e06

note

This routine will cause the Go2 robot's legs to swing. To protect the robot, the robot's four legs should be suspended before running this routine.

Preview of running results

If the terminal interface shows a screen similar to the following figure, it indicates successful operation.

At this point, the robot's right front calf will oscillate regularly.

Program Analysis

This section will explain the program in the source code file stand_example_go2w.cpp corresponding to the example program in this article.
First, focus on the main function header

Custom custom;
custom.InitRobotStateClient();
while(custom.queryServiceStatus("wheeled_sport"))
{
std::cout<<"Try to deactivate the service: "<<"wheeled_sport"<<std::endl;
custom.activateService("wheeled_sport",0);
sleep(1);
}
custom.Init();

First, create an object custom of the Custom class. custom is a custom class, in which all the logic of this example program is written. Next, call the InitRobotStateClient() function of the custom object. Next, the queryServiceStatus function will be called to query the operation control service wheeled_sport of go2w. If this operation control service exists, the activateService function will be called to stop the operation control service. Only after the operation control service is stopped can it continue. The definition of the InitRobotStateClient function can also be found in the cpp code file:

void Custom::InitRobotStateClient()
{
rsc.SetTimeout(10.0f);
rsc.Init();
}

rsc is an object of the RobotStateClient class. Calling the ServiceSwitch method of this object can turn off or on a certain operation control service, but some initialization settings are required before that. Set the service call timeout to 10 s by calling SetTimeout(10.0f). At the same time, initialize it through the Init() function. Next, after initializing rsc, query the status of the corresponding service by calling the queryServiceStatus() function:

int Custom::queryServiceStatus(const std::string& serviceName)
{
    std::vector<ServiceState> serviceStateList;
    int ret,serviceStatus;
    ret = rsc.ServiceList(serviceStateList);
    size_t i, count=serviceStateList.size();
    for (i=0; i<count; i++)
    {
        const ServiceState& serviceState = serviceStateList[i];
        if(serviceState.name == serviceName)
        {
            if(serviceState.status == 0)
            {
                std::cout << "name: " << serviceState.name <<" is activate"<<std::endl;
                serviceStatus = 1;
            }
            else
            {
                std::cout << "name:" << serviceState.name <<" is deactivate"<<std::endl;
                serviceStatus = 0;
            } 
        }    
    }
    return serviceStatus;
    
}

In this function, the service status that the user needs to query is sent through the parameter serviceName. In this example, the "wheeled_sport" service needs to be queried. If the service is running at this time, it will return 1, and if the service is closed at this time, it will return 0. If the service is running, call the activateService() function to close it. This function is defined as:

void Custom::activateService(const std::string& serviceName,int activate)
{
float ret = rsc.ServiceSwitch(serviceName, activate);
}

The first parameter is the name of the service to be set, and the second parameter is the state to be set (0 means closed, 1 means started).
Next, call the Init function for formal initialization.

void Custom::Init()
{
    InitLowCmd();

    /*create publisher*/
    lowcmd_publisher.reset(new ChannelPublisher<unitree_go::msg::dds_::LowCmd_>(TOPIC_LOWCMD));
    lowcmd_publisher->InitChannel();

    /*create subscriber*/
    lowstate_subscriber.reset(new ChannelSubscriber<unitree_go::msg::dds_::LowState_>(TOPIC_LOWSTATE));
    lowstate_subscriber->InitChannel(std::bind(&Custom::LowStateMessageHandler, this, std::placeholders::_1), 1);

    /*loop publishing thread*/
    lowCmdWriteThreadPtr = CreateRecurrentThreadEx("writebasiccmd", UT_CPU_ID_NONE, 2000, &Custom::LowCmdWrite, this);
}

In this function, first call the InitLowCmd() function to initialize the unitree_go::msg::dds_::LowCmd_ type structure low_cmd. At the same time, initialize the lowcmd_publisher and lowstate_subscriber classes. After initialization, you can call the Write() function of lowcmd_publisher to send the control command to the Go2-W robot to control the robot. Before that, you need to obtain the status information of the Go2-W robot. In the lowstate_subscriber object, bind the LowStateMessageHandler function in the Custom class as a callback function. That is, every time Go2-W sends out a robot status information, it will trigger a call to the LowStateMessageHandler function. The user can only form a control command and send it to the robot after adding some custom user logic to the obtained robot status information. In the example, a multi-thread is created through the CreateRecurrentThreadEx() function to perform related processing. In this example, the LowCmdWrite method of the Custom class is bound as the thread function. The 2000 in the parameter indicates the time interval for running this thread function. 2000 means running the LowCmdWrite function at a time interval of 2 ms (i.e. 500 hz).
For the LowCmdWrite function

void Custom::LowCmdWrite()
{
    if(_percent_4<1)
    {
        std::cout<<"Read sensor data example: "<<std::endl;
        std::cout<<"Joint 0 pos: "<<low_state.motor_state()[0].q()<<std::endl;
        std::cout<<"Imu accelerometer : "<<"x: "<<low_state.imu_state().accelerometer()[0]<<" y: "<<low_state.imu_state().accelerometer()[1]<<" z: "<<low_state.imu_state().accelerometer()[2]<<std::endl;
        std::cout<<"Foot force "<<low_state.foot_force()[0]<<std::endl;
        std::cout<<std::endl;
    }
    if((_percent_4 == 1) && ( done == false))
    {
        std::cout<<"The example is done! "<<std::endl;
        std::cout<<std::endl;
        done = true;
    }

    motiontime++;
    if(motiontime>=500)
    {
        if(firstRun)
        {
            for(int i = 0; i < 12; i++)
            {
                _startPos[i] = low_state.motor_state()[i].q();
            }
            firstRun = false;
        }

        _percent_1 += (float)1 / _duration_1;
        _percent_1 = _percent_1 > 1 ? 1 : _percent_1;
        if (_percent_1 < 1)
        {
            for (int j = 0; j < 12; j++)
            {
                low_cmd.motor_cmd()[j].q() = (1 - _percent_1) * _startPos[j] + _percent_1 * _targetPos_1[j];
                low_cmd.motor_cmd()[j].dq() = 0;
                low_cmd.motor_cmd()[j].kp() = Kp;
                low_cmd.motor_cmd()[j].kd() = Kd;
                low_cmd.motor_cmd()[j].tau() = 0;
            }
        
        }
        if ((_percent_1 == 1)&&(_percent_2 < 1))
        {
            _percent_2 += (float)1 / _duration_2;
            _percent_2 = _percent_2 > 1 ? 1 : _percent_2;

            for (int j = 0; j < 12; j++)
            {
                low_cmd.motor_cmd()[j].q() = (1 - _percent_2) * _targetPos_1[j] + _percent_2 * _targetPos_2[j];
                low_cmd.motor_cmd()[j].dq() = 0;
                low_cmd.motor_cmd()[j].kp() = Kp;
                low_cmd.motor_cmd()[j].kd() = Kd;
                low_cmd.motor_cmd()[j].tau() = 0;
            }
        }

        if ((_percent_1 == 1)&&(_percent_2 == 1)&&(_percent_3<1))
        {
            _percent_3 += (float)1 / _duration_3;
            _percent_3 = _percent_3 > 1 ? 1 : _percent_3;

            for (int j = 0; j < 12; j++)
            {
                low_cmd.motor_cmd()[j].q() =  _targetPos_2[j];
                low_cmd.motor_cmd()[j].dq() = 0;
                low_cmd.motor_cmd()[j].kp() = Kp;
                low_cmd.motor_cmd()[j].kd() = Kd;
                low_cmd.motor_cmd()[j].tau() = 0;
            }
            if(_percent_3<0.4)
            {
                for (int j = 12; j < 16; j++)
                {
                    low_cmd.motor_cmd()[j].q() =  0;
                    low_cmd.motor_cmd()[j].kp() = 0;
                    low_cmd.motor_cmd()[j].dq() = 3;

                    low_cmd.motor_cmd()[j].kd() = Kd;
                    low_cmd.motor_cmd()[j].tau() = 0;
                }
                            
            }
            else if((_percent_3>=0.4)&&(_percent_3<0.8))
            {
                for (int j = 12; j < 16; j++)
                {
                    low_cmd.motor_cmd()[j].q() =  0;
                    low_cmd.motor_cmd()[j].kp() = 0;
                    low_cmd.motor_cmd()[j].dq() = -3;

                    low_cmd.motor_cmd()[j].kd() = Kd;
                    low_cmd.motor_cmd()[j].tau() = 0;
                }
                            
            }
            else if(_percent_3>=0.8)
            {
                for (int j = 12; j < 16; j++)
                {
                    low_cmd.motor_cmd()[j].q() =  0;
                    low_cmd.motor_cmd()[j].kp() = 0;
                    low_cmd.motor_cmd()[j].dq() = 0;

                    low_cmd.motor_cmd()[j].kd() = Kd;
                    low_cmd.motor_cmd()[j].tau() = 0;
                } 
            }
            
        }
        if ((_percent_1 == 1)&&(_percent_2 == 1)&&(_percent_3==1)&&((_percent_4<=1)))
        {
            _percent_4 += (float)1 / _duration_4;
            _percent_4 = _percent_4 > 1 ? 1 : _percent_4;
            for (int j = 0; j < 12; j++)
            {
                low_cmd.motor_cmd()[j].q() = (1 - _percent_4) * _targetPos_2[j] + _percent_4 * _targetPos_3[j];
                low_cmd.motor_cmd()[j].dq() = 0;
                low_cmd.motor_cmd()[j].kp() = Kp;
                low_cmd.motor_cmd()[j].kd() = Kd;
                low_cmd.motor_cmd()[j].tau() = 0;
            }
        }
        low_cmd.crc() = crc32_core((uint32_t *)&low_cmd, (sizeof(unitree_go::msg::dds_::LowCmd_)>>2)-1);
    
        lowcmd_publisher->Write(low_cmd);
    }
   
}

In this function, the logic of making the Go2-W robot stand up, move back and forth for a certain distance, and finally lie down is mainly written. This function is a bit long, so let's focus on the main content.
When this function is running, motiontime will increase automatically, and the main logic will be executed only when it increases to 500. This is because in the custom.Init() function, after the Custom::LowStateMessageHandler callback function is bound by the lowstate_subscriber->InitChannel() function, this callback function will start immediately. Next, after the thread function Custom::LowCmdWrite is bound by the CreateRecurrentThreadEx() function, this thread will also start immediately. The above process takes a very short time, and in LowCmdWrite, the current joint angle information of the robot must be obtained before the correct angle interpolation can be performed. Therefore, the role of the motiontime increasing to 500 is to delay for a certain period of time, that is, the next logical processing can be performed only after the robot's state information can be updated.

Variable	Description
_percent_1	Control Go2-W joints to collapse
_percent_2	Control Go2-W to stand
_percent_3	Control Go2-W to move forward and backward
_percent_4	Control Go2-W to lie down

In the process of the Go2-W robot standing up, reciprocating a certain distance, and finally lying down, the program mainly controls the corresponding process through four variables. That is, _percent_1, _percent_2, _percent_3, and _percent_4, and their functions are shown in the above table. When these variables are 0, it means that the corresponding action has not started yet. When they are between 0 and 1, it means that the action is in progress. When the variable is equal to 1, it means that the action execution is completed. Since the logic of this part of the code is relatively long, it will not be repeated in this article. Here is a part of the content for explanation.

if ((_percent_1 == 1)&&(_percent_2 == 1)&&(_percent_3<1))
        {
            _percent_3 += (float)1 / _duration_3;
            _percent_3 = _percent_3 > 1 ? 1 : _percent_3;

            for (int j = 0; j < 12; j++)
            {
                low_cmd.motor_cmd()[j].q() =  _targetPos_2[j];
                low_cmd.motor_cmd()[j].dq() = 0;
                low_cmd.motor_cmd()[j].kp() = Kp;
                low_cmd.motor_cmd()[j].kd() = Kd;
                low_cmd.motor_cmd()[j].tau() = 0;
            }
            if(_percent_3<0.4)
            {
                for (int j = 12; j < 16; j++)
                {
                    low_cmd.motor_cmd()[j].q() =  0;
                    low_cmd.motor_cmd()[j].kp() = 0;
                    low_cmd.motor_cmd()[j].dq() = 3;
                    low_cmd.motor_cmd()[j].kd() = Kd;
                    low_cmd.motor_cmd()[j].tau() = 0;
                }
                            
            }
            else if((_percent_3>=0.4)&&(_percent_3<0.8))
            {
                for (int j = 12; j < 16; j++)
                {
                    low_cmd.motor_cmd()[j].q() =  0;
                    low_cmd.motor_cmd()[j].kp() = 0;
                    low_cmd.motor_cmd()[j].dq() = -3;
                    low_cmd.motor_cmd()[j].kd() = Kd;
                    low_cmd.motor_cmd()[j].tau() = 0;
                }
                            
            }
            else if(_percent_3>=0.8)
            {
                for (int j = 12; j < 16; j++)
                {
                    low_cmd.motor_cmd()[j].q() =  0;
                    low_cmd.motor_cmd()[j].kp() = 0;
                    low_cmd.motor_cmd()[j].dq() = 0;
                    low_cmd.motor_cmd()[j].kd() = Kd;
                    low_cmd.motor_cmd()[j].tau() = 0;
                } 
            }
            
        }

For the if statement at the top:

if ((_percent_1 == 1)&&(_percent_2 == 1)&&(_percent_3<1))

This if statement indicates that the next part of the logic can be performed only after the robot has completed Go2-W joint folding (_percent_1) and Go2-W standing (_percent_2).

_percent_3 += (float)1 / _duration_3;
_percent_3 = _percent_3 > 1 ? 1 : _percent_3;

As the program progresses, _percent_3 will increase to control the progress of the Go2-W forward and backward action. You can see that the _duration_3 variable controls the duration of this action. Users can adjust the value of the _duration_3 variable to control the duration of this action.

for (int j = 0; j < 12; j++)
{
low_cmd.motor_cmd()[j].q() = _targetPos_2[j];
low_cmd.motor_cmd()[j].dq() = 0;
low_cmd.motor_cmd()[j].kp() = Kp;
low_cmd.motor_cmd()[j].kd() = Kd;
low_cmd.motor_cmd()[j].tau() = 0;
}

This statement controls the first 12 joints of Go2-W to maintain a specific angle. Because when the Go2-W wheels rotate, we hope that the robot's torso can remain motionless, thereby maintaining the stability of the robot.

if(_percent_3<0.4)
{
for (int j = 12; j < 16; j++)
{
low_cmd.motor_cmd()[j].q() = 0;
low_cmd.motor_cmd()[j].kp() = 0;
low_cmd.motor_cmd()[j].dq() = 3;
low_cmd.motor_cmd()[j].kd() = Kd;
low_cmd.motor_cmd()[j].tau() = 0;
}
}

This statement sets the four wheels of the Go2-W robot to rotate at the desired speed of 3 rad/s. Under the action of friction, the robot can move forward. The duration of this action is performed when _percent_3<0.4. The user can also adjust the duration of the robot's forward movement by adjusting this if statement. The remaining if statements are similar to the above functions, so this article will not go into details. Finally, after a series of processing, the control command is sent to the Go2-w robot by calling the Write method of the lowcmd_publisher object, thus completing the control of the Go2-W robot.

low_cmd.crc() = crc32_core((uint32_t *)&low_cmd, (sizeof(unitree_go::msg::dds_::LowCmd_)>>2)-1);
lowcmd_publisher->Write(low_cmd);
