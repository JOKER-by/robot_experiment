#include <iostream>
#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include <iomanip>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/common/time/time_tool.hpp>
#include <unitree/common/thread/thread.hpp>

using namespace unitree::common;
using namespace unitree::robot;

#define TOPIC_LOWSTATE "rt/lowstate"

class SensorReader
{
public:
    explicit SensorReader(){}
    ~SensorReader(){}

    void Init();
    void Start();
    
private:
    void LowStateMessageHandler(const void* messages);
    void PrintSensorData();

private:
    unitree_go::msg::dds_::LowState_ low_state{};  // default init

    /*subscriber*/
    ChannelSubscriberPtr<unitree_go::msg::dds_::LowState_> lowstate_subscriber;

    /*Print thread*/
    ThreadPtr printThreadPtr;
    
    int print_count = 0;
    float print_interval = 0.1; // Print every 0.1 seconds (10 Hz)
};

void SensorReader::Init()
{
    /*create subscriber*/
    lowstate_subscriber.reset(new ChannelSubscriber<unitree_go::msg::dds_::LowState_>(TOPIC_LOWSTATE));
    lowstate_subscriber->InitChannel(std::bind(&SensorReader::LowStateMessageHandler, this, std::placeholders::_1), 1);
    
    std::cout << "Sensor reader initialized. Waiting for data..." << std::endl;
}

void SensorReader::Start()
{
    /*loop printing thread*/
    int interval_us = (int)(print_interval * 1000000);
    printThreadPtr = CreateRecurrentThreadEx("printsensordata", UT_CPU_ID_NONE, interval_us, &SensorReader::PrintSensorData, this);
}

void SensorReader::LowStateMessageHandler(const void* message)
{
    low_state = *(unitree_go::msg::dds_::LowState_*)message;
}

void SensorReader::PrintSensorData()
{
    print_count++;
    
    std::cout << "\n========== Sensor Data (Count: " << print_count << ") ==========" << std::endl;
    
    // Print all motor states (20 motors)
    std::cout << "\n--- Motor States (20 motors) ---" << std::endl;
    for(int i = 0; i < 20; i++)
    {
        std::cout << "Motor[" << std::setw(2) << i << "]: "
                  << "q=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.motor_state()[i].q()
                  << ", dq=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.motor_state()[i].dq()
                  << ", tau=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.motor_state()[i].tau_est()
                  << ", mode=" << (int)low_state.motor_state()[i].mode()
                  << ", temperature=" << (int)low_state.motor_state()[i].temperature()
                  << std::endl;
    }
    
    // Print IMU state
    std::cout << "\n--- IMU State ---" << std::endl;
    std::cout << "Accelerometer: "
              << "x=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.imu_state().accelerometer()[0]
              << ", y=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.imu_state().accelerometer()[1]
              << ", z=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.imu_state().accelerometer()[2]
              << std::endl;
    
    std::cout << "Gyroscope: "
              << "x=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.imu_state().gyroscope()[0]
              << ", y=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.imu_state().gyroscope()[1]
              << ", z=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.imu_state().gyroscope()[2]
              << std::endl;
    
    std::cout << "Quaternion: "
              << "w=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.imu_state().quaternion()[0]
              << ", x=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.imu_state().quaternion()[1]
              << ", y=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.imu_state().quaternion()[2]
              << ", z=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.imu_state().quaternion()[3]
              << std::endl;
    
    std::cout << "RPY (Roll-Pitch-Yaw): "
              << "roll=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.imu_state().rpy()[0]
              << ", pitch=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.imu_state().rpy()[1]
              << ", yaw=" << std::setw(8) << std::fixed << std::setprecision(4) << low_state.imu_state().rpy()[2]
              << std::endl;
    
    std::cout << "Temperature: " << (int)low_state.imu_state().temperature() << " °C" << std::endl;
    
    // Print foot force (4 feet)
    std::cout << "\n--- Foot Force (4 feet) ---" << std::endl;
    for(int i = 0; i < 4; i++)
    {
        std::cout << "Foot[" << i << "]: " << std::setw(8) << std::fixed << std::setprecision(4) << low_state.foot_force()[i] << std::endl;
    }
    
    // Print battery state (BMS)
    std::cout << "\n--- Battery State (BMS) ---" << std::endl;
    std::cout << "Current: " << std::setw(8) << std::fixed << std::setprecision(4) << low_state.bms_state().current() << " mA" << std::endl;
    std::cout << "SOC: " << std::setw(8) << std::fixed << std::setprecision(2) << (int)low_state.bms_state().soc() << " %" << std::endl;
    std::cout << "Status: " << std::setw(8) << (int)low_state.bms_state().status() << std::endl;
    std::cout << "Cycle: " << std::setw(8) << low_state.bms_state().cycle() << std::endl;
    std::cout << "Power Voltage: " << std::setw(8) << std::fixed << std::setprecision(4) << low_state.power_v() << " V" << std::endl;
    std::cout << "Power Current: " << std::setw(8) << std::fixed << std::setprecision(4) << low_state.power_a() << " A" << std::endl;
    
    std::cout << "==========================================\n" << std::endl;
}

int main(int argc, const char** argv)
{
    if (argc < 2)
    {
        std::cout << "Usage: " << argv[0] << " networkInterface" << std::endl;
        exit(-1); 
    }

    ChannelFactory::Instance()->Init(0, argv[1]);

    SensorReader reader;
    reader.Init();
    
    // Wait a bit for data to arrive
    sleep(1);
    
    reader.Start();
    
    std::cout << "Sensor reader started. Press Ctrl+C to stop." << std::endl;
    
    while (1)
    {
        sleep(10);
    }

    return 0;
}

