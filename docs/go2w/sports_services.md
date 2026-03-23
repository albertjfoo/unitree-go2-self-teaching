# Sports Services Interface

Source: https://support.unitree.com/home/en/Go2-W_developer/sports_services

---

High-level control interface
How to call the high-level control interface

The high-level interface of Go2w is compatible with Go2. You can send speed control and other motion instructions to Go2w by calling Go2's sport_client.

#include <unitree/robot/go2/sport/sport_client.hpp>
#include <unistd.h>

int main(int argc, char **argv)
{
if (argc < 2)
{
std::cout << "Usage: " << argv[0] << " networkInterface" << std::endl;
exit(-1);
}
unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
//argv[1] is passed in from the terminal and is the name of the network card connected to the robot

//Create sport client object
unitree::robot::go2::SportClient sport_client;
sport_client.SetTimeout(10.0f);//Timeout
sport_client.Init();

sport_client.StandUp(); //Standing
sleep(3);//delay 3s
sport_client.StandDown(); //lie down
sleep(3);

return 0;
}
Introduction to high-level motion control interface
Function name	Damp
Function prototype	int32_t Damp()
Function overview	Enter damping state.
Parameter	None
Return value	Returns 0 if the call is successful, otherwise returns the relevant error code.
Remark	All motor joints stop moving and enter damping state. This mode has the highest priority and is used for emergency stop in sudden situations.
Function name	BalanceStand
Function prototype	int32_t BalanceStand()
Function overview	Unlock.
Parameter	None
Return value	Returns 0 if the call is successful, otherwise returns a related error code.
Remark	Unlock the joint motors and switch from normal standing mode to balanced standing mode. In this mode, the body posture and height will always remain balanced and will not be affected by the terrain.
Function name	StopMove
Function prototype	int32_t StopMove()
Function overview	Stop the current action and restore most instructions to default values.
Parameter	None
Return value	Returns 0 if the call is successful, otherwise returns a related error code.
Remark	Stop the current movement and restore the robot's internal movement parameters to default values.
Function Name	StandUp
Function Prototype	int32_t StandUp()
Function Overview	Joint lock, stand up.
Parameter	None
Return Value	Returns 0 if the call is successful, otherwise returns the relevant error code.
Remark	The robot dog stands normally, and the motor joints remain locked. Compared with the balanced standing mode, the robot dog's posture in this mode will not always remain balanced. The default standing height is 0.44m. If the robot is on a steep slope, this interface will not respond.
Function Name	StandDown
Function Prototype	int32_t StandDown()
Function Overview	Joint lock, stand down.
Parameter	None
Return Value	Returns 0 if the call is successful, otherwise returns a related error code.
Remark	The robot dog lies down, and the motor will enter the standby state after lying down. For safety, the robot must be in the standing lock or damping state before this interface responds
Function Name	RecoveryStand
Function Prototype	int32_t RecoveryStand()
Function Overview	Recover standing.
Parameter	None
Return Value	Returns 0 if the call is successful, otherwise returns a related error code.
Remark	Recover from falling or lying down state to balanced standing state. Regardless of whether it falls over or not, it will recover to stand up. The robot needs to be in a damping or lying state for this interface to respond
Function name	Move
Function prototype	int32_t Move(float vx, float vy, float vyaw)
Function overview	Move.
Parameter	Unit (m/s)
Default mode:  
  vx: Default gear [-1.5~1.5], High speed gear [-2.5, 2.5]    
  vy: [-0.6~0.6]    
  vyaw: [-1.0~1.0]
Stair climbing mode:    
  vx: [-0.7~0.7]   
  vy: [-0.5~0.5]    
  vyaw: [-1.0~1.0]
Climbing height mode:    
  vx: [-0.5~0.5]
  vy: [-0.4~0.4]   
  vyaw: [-0.6~0.6]
Return value	Returns 0 if the call is successful, otherwise returns the relevant error code.
Remarks	Controls the movement speed. The set speed is the speed expressed in the body coordinate system.
Function name	SwitchGait
Function prototype	int32_t SwitchGait(int d)
Function overview	Switch gait.
Parameter	d: Gait enumeration value, ranging from 0 to 2, 0 is the default mode, 1 is the stair climbing mode (terrain walking mode), and 2 is the height climbing mode
Return value	Returns 0 if the call is successful, otherwise returns the relevant error code.
Remarks	Default mode: high speed, capable of passing terrain no higher than 5cm, but does not support more complex terrain.
Stair climbing mode (terrain walking): capable of passing complex terrain such as stairs.
Climbing mode: capable of climbing over regular platforms or walls with a height of no more than 70 cm and a width of no less than 15 cm
Function name	SpeedLevel
Function prototype	int32_t SpeedLevel(int level)
Function overview	Set the speed gear.
Parameter	level: speed gear enumeration value, with a value of -1 for slow speed, 0 for normal speed, and 1 for fast speed.
Return value	Returns 0 if the call is successful, otherwise returns the relevant error code.
Remark	Speed ​​level is only effective in default mode
Function name	GetState
Function prototype	int32_t GetState(const std::vectorstd::string& _vector, std::map<std::string, std::string>& _map);
Function overview	Get the current state of the robot, including:
speedLevel: speed level
gait gait type
Parameter	_vector: vector reference of robot state name; _map: map reference of state name and corresponding value.
Return value	Return 0 if the call is successful, otherwise return the relevant error code.
Remark	state_map["speedLevel"] Speed ​​gear:    0: Default speed    1: High speed
state_map["gait"] Gait type:    0: Default mode    1: Stair climbing mode    2: Height climbing mode    3: Inverted mode   -1: Standing lock state   -2: Lie down state   -3: Damping state
For specific usage, please refer to Go2w's high-level control routines
