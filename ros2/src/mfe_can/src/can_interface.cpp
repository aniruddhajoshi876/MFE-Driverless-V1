#include "../include/mfe_can/can_interface.hpp"

CanDriver::CanDriver(const std::string& iBus)
{
    struct sockaddr_can addr;
    struct ifreq ifr;

    mSocket = socket(PF_CAN, SOCK_RAW, CAN_RAW);

    strcpy(ifr.ifr_name, iBus.c_str());
    ioctl(mSocket, SIOCGIFINDEX, &ifr);

    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if ((bind(mSocket, (struct sockaddr *)&addr, sizeof(addr))) == -1)
    {
        throw std::runtime_error("Failed to bind CAN socket");
    }

    //set read timeout
    struct timeval timeout{};
    timeout.tv_sec = 0;
    timeout.tv_usec = 5000;

    if (setsockopt(mSocket, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)))
    {
        throw std::runtime_error("Failed to set read timeout");
    }
    
    printf("CAN interface %s initialized\r\n", iBus.c_str());
}

CanDriver::~CanDriver()
{
    close(mSocket);
    printf("Socket closed\r\n");
}

int CanDriver::transmit(uint32_t iId, uint8_t* iData, uint8_t iLen)
{
    struct can_frame frame ={};
    frame.can_id = iId;
    frame.len = iLen;
    memcpy(frame.data, iData, iLen);

    int nbytes = write(mSocket, &frame, sizeof(struct can_frame));

    if (nbytes == -1)
    {
        return -1;
    }

    return 0;
}

int CanDriver::receive(CanFrame& iMessage)
{
    struct can_frame frame;

    int nbytes = read(mSocket, &frame, sizeof(struct can_frame));

    if (nbytes < 0) {
            // perror("can raw socket read error");
            return 1;
    }

    /* paranoid check ... */
    if (static_cast<uint32_t> (nbytes) < sizeof(struct can_frame)) {
            fprintf(stderr, "read: incomplete CAN frame\n");
            return 1;
    }

    iMessage =
    {
        .id = frame.can_id,
        .len = frame.len,
    };
    memcpy(iMessage.data, frame.data, frame.len);
    std::string str(reinterpret_cast<const char*>(frame.data), frame.len);
    
    printf("Id: %u, Data: %s, Len: %d\r\n", frame.can_id, str.c_str(), frame.len);
    return 0;
}


