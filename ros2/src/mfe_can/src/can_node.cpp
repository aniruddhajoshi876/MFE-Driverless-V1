#include "../include/mfe_can/can_interface.hpp"

class CanNode : public rclcpp::Node
{
public:
    explicit CanNode() : rclcpp::Node("can_node"), mCanDriver("vcan0")
    {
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
            std::lock_guard<std::mutex> lock(dataMutex);
            mCanDriver.receive(mCanMessage);
            mCanMessage.rxMessageCount++;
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
        {
        std::lock_guard<std::mutex> lock(wCanNode.dataMutex);
        printf("Rx Message Count: %u\n", wCanNode.mCanMessage.rxMessageCount);
        }
        sleep(1);
    }

    return 0;
}