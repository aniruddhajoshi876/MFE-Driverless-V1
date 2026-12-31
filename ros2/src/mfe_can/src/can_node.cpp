#include "../include/mfe_can/can_interface.hpp"

class CanNode : public rclcpp::Node
{
public:
    explicit CanNode() : rclcpp::Node("can_node"), mCanDriver("vcan0")
    {
        startRxAsync();
    }
    ~CanNode();
    std::mutex dataMutex;
    CanFrame mCanMessage={};

private:
    CanDriver mCanDriver;
    

    std::thread rxThread;
    std::atomic<bool> running{false};
    
    void startRxAsync()
    {
        rxThread = std::thread(&CanNode::rxAsyncloop, this);
        running = true;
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
    CanNode wCanNode;

    while (1)
    {
        std::lock_guard<std::mutex> lock(wCanNode.dataMutex);
        printf("Rx Message Count: %u", wCanNode.mCanMessage.rxMessageCount);
        std::lock_guard<std::mutex> unlock(wCanNode.dataMutex);
        sleep(1);
    }

    return 0;
}