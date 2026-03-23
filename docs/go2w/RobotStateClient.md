# RobotStateClient Interface

Source: https://support.unitree.com/home/en/Go2-W_developer/RobotStateClient

---

RobotStateClient class

RobotStateClient is a client provided by the device state service. Through RobotClient, it is convenient to control the internal services of Go2-W, obtain service status, device status, and system resource usage information through RPC (some functional interfaces are not yet open).

List of interface error codes:
Error number	Error description	Remarks
5201	Service switch execution error	Server return
5202	The service is protected and cannot be turned on or off	Server return
Class and interface description:
Class Name	Creation and Deconstruction
RobotStateClient	explicit RobotStateClient(); ~RobotStateClient();
Function Name	ServiceSwitch
Function Prototype	int32_t ServiceSwitch(const std::string& name, int32_t swit)
Function Overview	Service Switch
Parameter	name: Service name
switch: Switch, with values of 1 on and 0 off
Return Value	If the call is successful, 0 will be returned. Otherwise, relevant error codes will be returned
Remarks	
Function Name	SetReportFreq
Function Prototype	int32_t SetReportFreq(int32_t interval, int32_t duration)
Function Overview	Set the frequency of service status reporting
Parameter	interval: Set the reporting time interval in seconds< BR>duration: Set the duration in seconds
Return Value	If the call is successful, 0 will be returned. Otherwise, relevant error codes will be returned
Note	Currently, the app's service status function is used and the refresh frequency is set
Service Name List
Service Name	Description
Wheeled_Sport	Main motion control service
basic_ service	underlying service
net_ switcher	Net switch
ota_ box	OTA firmware upgrade service
unitree_ lidar	Radar Services
video_ hub	Video Source Service
webrtc_ bridge	webrtc communication service
