#include "../include/mfe_can/can_interface.hpp"

class CanNode : public rclcpp::Node
{
public:
    explicit CanNode() : rclcpp::Node("can_node"), mCanDriver(this->declare_parameter<std::string>("can_interface", "vcan0"))
    {
        /*
            1. subscribe to /control/command topic  
            2. turn its messages into can frames and transmit through vcan
            3. observe it in savvyCAN
        */  
        startRxAsync();
    }
    ~CanNode()
    {
        running = false;
        
        if (rxThread.joinable())
        {
            rxThread.join();
        }
        
    }
    std::mutex dataMutex;
    CanFrame mCanMessage={};

private:
    CanDriver mCanDriver;

    std::shared_ptr<rclcpp::Subscription<fs_msgs::msg::ControlCommand>> ControlCommand_Sub;
    

    std::thread rxThread;
    std::atomic<bool> running{false};
    
    void startRxAsync()
    {
        running = true;
        rxThread = std::thread(&CanNode::rxAsyncloop, this);
        
    }


    //runs in a seperate thread
    void rxAsyncloop()
    {
        while (running)
        {
            {
                std::lock_guard<std::mutex> lock(dataMutex);
                mCanDriver.receive(mCanMessage);

            }
        }
    }

    void processMessage(const CanFrame& frame);
};

int main()
{
    rclcpp::init(0, nullptr);
    CanNode wCanNode;

    while (1)
    {
    }

    return 0;
}