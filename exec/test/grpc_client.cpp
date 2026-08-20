#include <grpcpp/grpcpp.h>

#include <iostream>
#include <memory>
#include <string>

#include "robot_control.grpc.pb.h"

using grpc::Channel;
using grpc::ClientContext;
using grpc::Status;

class RobotStatusClient {
public:
    RobotStatusClient(std::shared_ptr<Channel> channel)
        : stub_(WLRobot::RobotModelService::NewStub(channel)) {}

    bool GetGAEStatus()
    {
        // 请求
        WLRobot::Header request;

        request.set_identification("client");
        request.set_localip("127.0.0.1");
        request.set_type(0);
        request.set_macaddress("00:11:22:33:44:55");

        // 回复
        WLRobot::GAERobotStatus reply;
        ClientContext context;
        Status status = stub_->GetGAEStatus(&context, request, &reply);

        if (!status.ok()) {std::cout << "RPC failed: " << status.error_message() << std::endl;
            return false;
        }

        std::cout << "========== GAE Status ==========" << std::endl;
        if (reply.has_model_info()) {
            const WLRobot::RobotModel& model = reply.model_info();

            std::cout << "Model ID      : " << model.id() << '\n';
            std::cout << "Model Name    : " << model.name() << '\n';
            std::cout << "Version       : " << model.version() << '\n';
            std::cout << "Description   : " << model.description() << '\n';
            std::cout << "Bone Version  : " << model.bone_version() << '\n';
        } else {
            std::cout << "Model Info    : not set\n";
        }
        std::cout << "State         : " << WLRobot::GAERobotStatus_State_Name(reply.state()) << " (" << static_cast<int>(reply.state()) << ")\n";
        std::cout << "Hand Type     : " << reply.hand_type() << '\n';
        std::cout << "================================\n";
        return true;
    }

private:
    std::unique_ptr<WLRobot::RobotModelService::Stub> stub_;
};

int main()
{
    RobotStatusClient client(grpc::CreateChannel("192.168.7.159:50051", grpc::InsecureChannelCredentials()));
    client.GetGAEStatus();
    return 0;
}