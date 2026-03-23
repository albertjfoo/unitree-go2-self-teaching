# High Motion Control

Source: https://support.unitree.com/home/en/Go2-W_developer/High_motion_control

---

本文介绍如何使用 Unitree SDK2 来调用 Go2w 的高层控制接口。

高层控制例程运行测试

高层的例程文件位于 unitree_sdk2/example/go2w/go2w_sport_client.cpp。编译运行：

./go2w_sport_test [机器人网卡名]

会提示输入list来获取测试选项

Input "list " to list all test option ...

输入 list 并回车后会提示所有的测试选项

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

根据提示输入对应的字符串或id并回车即可实现对应功能的测试，例如输入 damp 或 0 回车，机器人就会进入阻尼状态。需要注意的是，每一次输入只会进行一次请求。

高层控制例程解析

该例程序首先对测试用的接口进行枚举：

// 测试选项
struct TestOption
{
    std::string name; // 名称
    int id;           // id
};

const vector<TestOption> option_list =
    {{"damp", 0},        // 阻尼
     {"stand_up", 1},    // 站立锁定
     {"stand_down", 2},  // 趴下
     {"move", 3},        // 速度控制
     {"stop_move", 4},   // 停止运动
     {"speed_level", 5}, // 速度档位
     {"switch_gait", 6}, // 步态切换
     {"get_state", 7},   // 获取状态
     {"recovery", 8},    // 恢复站立
     {"balance", 9}};    // 平衡站立

接着实现了一个捕获终端输入的类，根据终端输入的内容确定待测试的功能

class UserInterface
{
public:
    UserInterface(){};
    ~UserInterface(){};

    void terminalHandle()
    {
        std::string input;
        std::getline(std::cin, input);

        // 如果输入的是 list 则输出所有的测试选项名称和id
        if (input.compare("list") == 0)
        {
            for (TestOption option : option_list)
            {
                std::cout << option.name << ", id: " << option.id << std::endl;
            }
        }

        // 如果输入的名名称或id在枚举的测试选项中，则记录测试选项名称和id
        for (TestOption option : option_list)
        {
            if (input.compare(option.name) == 0 || ConvertToInt(input) == option.id)
            {
                test_option_->id = option.id;
                test_option_->name = option.name;
                std::cout << "Test: " << test_option_->name << ", test_id: " << test_option_->id << std::endl;
            }
        }
    };

    // 待测试的功能选项
    TestOption *test_option_;
};

在主函数中

int main(int argc, char **argv)
{   
    // 初始化 dds
    if (argc < 2)
    {
        std::cout << "Usage: " << argv[0] << " networkInterface" << std::endl;
        exit(-1);
    }
    unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);


    // 待测试的选项
    TestOption test_option;
    test_option.id = 1;

    // 初始化sportclient
    unitree::robot::go2::SportClient sport_client;
    sport_client.SetTimeout(20.0f);
    sport_client.Init();

    // 初始化用户终端
    UserInterface user_interface;
    // 将user_interface.test_option_ 指向 test_option，用于传递终端输入的结果
    user_interface.test_option_ = &test_option; 

    std::cout << "Input \"list \" to list all test option ..." << std::endl;
    long res_count = 0;
    while (1)
    {
        auto time_start_trick = std::chrono::high_resolution_clock::now();
        static const constexpr auto dt = std::chrono::microseconds(20000); // 50Hz
        
        // 等待终端输入，并解析
        user_interface.terminalHandle();

        int res = 1;
        if (test_option.id == 0)
        {
            res = sport_client.Damp();
        }
        else if (test_option.id == 1)
        {
            res = sport_client.StandUp();
        }
        else if (test_option.id == 2)
        {
            res = sport_client.StandDown();
        }
        else if (test_option.id == 3)
        {   
            // 此处为调用一次 Move 指令，机器人会移动1s后停下
            // 如果循环调用 Move 则可以持续移动，1s 中内无Move请求，机器人会自动停下。
            res = sport_client.Move(0.5, 0, 0);
        }
        else if (test_option.id == 4)
        {
            res = sport_client.StopMove();
        }
        else if (test_option.id == 5)
        {
            res = sport_client.SpeedLevel(1);
        }
        else if (test_option.id == 6)
        {
            res = sport_client.SwitchGait(1);
        }
        else if (test_option.id == 7)
        {
            std::map<std::string, std::string> state_map;
            std::vector<std::string> state_name = {"speedLevel", "gait "};
            res = sport_client.GetState(state_name, state_map);
            std::cout << "Speed level: " << state_map["speedLevel"] << ", Gait: " << state_map["gait"] << std::endl;
        }
        else if (test_option.id == 8)
        {
            res = sport_client.RecoveryStand();
        }
        else if (test_option.id == 9)
        {
            res = sport_client.BalanceStand();
        }

        // 输出请求结果
        if (res < 0)
        {
            res_count += 1;
            std::cout << "Request error for: " << option_list[test_option.id].name << ", code: " << res << ", count: " << res_count << std::endl;
        }
        else
        {
            res_count = 0;
            std::cout << "Request successed: " << option_list[test_option.id].name << ", code: " << res << std::endl;
        }
        std::this_thread::sleep_until(time_start_trick + dt);
    }
    return 0;
}
