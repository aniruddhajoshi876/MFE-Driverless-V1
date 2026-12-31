//responsible for communicating with Linux SocketCAN to transmit and receive raw CAN frames.
#pragma once
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <unistd.h>
#include <exception>
#include <string>
#include <stdexcept>
#include <cstring>
#include <stdint.h>
#include <cstdio>
#include <sys/time.h>
#include <array>
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include "fs_msgs/msg/control_command.hpp"

struct CanFrame
{
    uint8_t len;
    uint8_t data[8];
    uint32_t id;
};

class CanDriver
{
public:
    explicit CanDriver(const std::string& iBus);
    ~CanDriver();
    int transmit(uint32_t iId, uint8_t* iData, uint8_t iLen);
    int receive(CanFrame& iMessage);

private:
    int mSocket;

};

