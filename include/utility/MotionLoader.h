// include/utility/MotionLoader.h
#pragma once

#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <algorithm>
#include <cmath>
#include <Eigen/Dense>
#include "utility/logger.h"

namespace utility {

// 🔥 从 Unitree 复制的 yawQuaternion 函数
inline Eigen::Quaternionf yawQuaternion(const Eigen::Quaternionf& q) {
    float yaw = std::atan2(2.0f * (q.w() * q.z() + q.x() * q.y()), 
                           1.0f - 2.0f * (q.y() * q.y() + q.z() * q.z()));
    float half_yaw = yaw * 0.5f;
    Eigen::Quaternionf ret(std::cos(half_yaw), 0.0f, 0.0f, std::sin(half_yaw));
    return ret.normalized();
}

/* Unitree CSV Motion File Loader */
class MotionLoader {
public:
    // MotionLoader(const std::string& motion_file, float fps = 50.0f)
    MotionLoader(const std::string& motion_file, float fps = 60.0f)
        : dt(1.0f / fps)
    {
        auto data = _read_csv(motion_file);
        
        num_frames = data.size();
        duration = num_frames * dt;
        
        for (int i = 0; i < num_frames; ++i) {
            // CSV 格式: x, y, z, qx, qy, qz, qw, q0, q1, .. ., q28
            root_positions.push_back(Eigen::VectorXf::Map(data[i].data(), 3));
            root_quaternions.push_back(Eigen::Quaternionf(
                data[i][6],  // w
                data[i][3],  // x
                data[i][4],  // y
                data[i][5]   // z
            ));
            dof_positions.push_back(Eigen::VectorXf::Map(data[i].data() + 7, data[i].size() - 7));
        }
        dof_velocities = _compute_raw_derivative(dof_positions);
        
        update(0.0f);
        
        FRC_INFO("[MotionLoader] Loaded " << num_frames << " frames, duration=" << duration << "s");
    }

    void update(float time) {
        float phase = std::clamp(time / duration, 0.0f, 1.0f);
        index_0_ = std::round(phase * (num_frames - 1));
        index_1_ = std::min(index_0_ + 1, num_frames - 1);
        blend_ = std::round((time - index_0_ * dt) / dt * 1e5f) / 1e5f;
    }

    void reset(const Eigen::Quaternionf& robot_root_quat) {
        update(0.0f);
        auto init_to_anchor = yawQuaternion(this->root_quaternion()).toRotationMatrix();
        auto world_to_anchor = yawQuaternion(robot_root_quat).toRotationMatrix();
        world_to_init_ = world_to_anchor * init_to_anchor.transpose();
    }

    Eigen::VectorXf joint_pos() {
        return dof_positions[index_0_] * (1 - blend_) + dof_positions[index_1_] * blend_;
    }

    Eigen::VectorXf root_position() {
        return root_positions[index_0_] * (1 - blend_) + root_positions[index_1_] * blend_;
    }

    Eigen::VectorXf joint_vel() {
        return dof_velocities[index_0_] * (1 - blend_) + dof_velocities[index_1_] * blend_;
    }

    Eigen::Quaternionf root_quaternion() {
        return root_quaternions[index_0_].slerp(blend_, root_quaternions[index_1_]);
    }

    float dt;
    int num_frames;
    float duration;

    std::vector<Eigen::VectorXf> root_positions;
    std::vector<Eigen::Quaternionf> root_quaternions;
    std::vector<Eigen::VectorXf> dof_positions;
    std::vector<Eigen::VectorXf> dof_velocities;

    Eigen::Matrix3f world_to_init_;

private:
    int index_0_;
    int index_1_;
    float blend_;

    // std::vector<Eigen::VectorXf> _compute_raw_derivative(const std::vector<Eigen::VectorXf>& data) {
    //     std::vector<Eigen::VectorXf> derivative;
    //     for(int i = 0; i < data.size() - 1; ++i) {
    //         derivative.push_back((data[i + 1] - data[i]) / dt);
    //     }
    //     derivative.push_back(derivative.back());
    //     return derivative;
    // }

    std::vector<Eigen::VectorXf> _compute_raw_derivative(const std::vector<Eigen::VectorXf>& data)
        {
            std::vector<Eigen::VectorXf> derivative(data.size());
            
            // 内部点使用中心差分
            for(int i = 1; i < data.size() - 1; ++i) {
                derivative[i] = (data[i+1] - data[i-1]) / (2.0 * dt);
            }
            
            // 边界使用单侧差分
            derivative[0] = (data[1] - data[0]) / dt;  // 前向
            derivative.back() = (data.back() - data[data.size()-2]) / dt;  // 后向
            
            return derivative;
        }

    std::vector<std::vector<float>> _read_csv(const std::string& filename) {
        std::vector<std::vector<float>> data;
        std::ifstream file(filename);
        if (!file.is_open()) {
            FRC_ERROR("[MotionLoader] Failed to open:  " << filename);
            throw std::runtime_error("Failed to open motion file: " + filename);
        }

        std::string line;
        while (std::getline(file, line)) {
            std::vector<float> row;
            std::stringstream ss(line);
            std::string value;
            while (std::getline(ss, value, ',')) {
                try {
                    row.push_back(std::stof(value));
                } catch (const std::invalid_argument& e) {
                    FRC_WARN("[MotionLoader] Invalid value:  " << value);
                }
            }
            if (!row.empty()) {
                data.push_back(row);
            }
        }
        file.close();
        return data;
    }
};

} // namespace utility