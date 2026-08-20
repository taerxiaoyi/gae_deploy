#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include <grpcpp/grpcpp.h>
#include "robot_control.grpc.pb.h"

struct GAERobotStatusShared {
    mutable std::mutex mutex;
    WLRobot::GAERobotStatus status;
};

class RobotControlServiceImpl final
    : public WLRobot::RobotModelService::Service {
public:
    explicit RobotControlServiceImpl(
        std::shared_ptr<GAERobotStatusShared> gae_robot_status)
        : gae_robot_status_(std::move(gae_robot_status))
    {
    }
    grpc::Status GetGAEStatus(grpc::ServerContext* context, const WLRobot::Header* request, WLRobot::GAERobotStatus* reply) override
    {
        (void)context;
        (void)request;

        std::lock_guard<std::mutex> lock(gae_robot_status_->mutex);
        reply->CopyFrom(gae_robot_status_->status);

        return grpc::Status::OK;
    }
    
private:
    std::shared_ptr<GAERobotStatusShared> gae_robot_status_;
};

int main()
{
    std::shared_ptr<GAERobotStatusShared> gae_robot_status = nullptr;
    std::shared_ptr<RobotControlServiceImpl> robot_control_service = nullptr;

    gae_robot_status = std::make_shared<GAERobotStatusShared>();
    robot_control_service = std::make_shared<RobotControlServiceImpl>(gae_robot_status);
    std::string address = "0.0.0.0:50051";
    grpc::ServerBuilder builder;
    builder.AddListeningPort( address, grpc::InsecureServerCredentials() );
    builder.RegisterService( robot_control_service.get() );
    std::unique_ptr<grpc::Server> server( builder.BuildAndStart() );
    std::cout << "Server listening on " << address << std::endl;
    std::thread server_thread([server = std::move(server)]() mutable { server->Wait(); });

    {
        std::lock_guard<std::mutex> lock(gae_robot_status->mutex);
        auto& status = gae_robot_status->status;

        auto* model_info = status.mutable_model_info();

        model_info->set_id(0);
        model_info->set_name("o1_eman");
        model_info->set_version("1.0.0");
        model_info->set_description("description");
        model_info->set_bone_version("bone_version");

        status.set_state(WLRobot::GAERobotStatus_State_IDLE);
        status.set_hand_type(0);
    }

    while (true)
    {
       sleep(10);
    }
    
}