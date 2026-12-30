// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <chrono>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "fast_lio_sam/ros/laser_mapping_node.hpp"

namespace {

constexpr std::size_t kNumExecutorThreads{2};   // one per callback group of the node
constexpr std::chrono::milliseconds kCheckPeriod{50};       // for a failed start

}  // namespace

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);       // SIGINT and SIGTERM shut ROS down
    const rclcpp::Logger logger = rclcpp::get_logger("laserMapping");
    std::shared_ptr<fast_lio_sam::ros::LaserMappingNode> node;
    try {
        node = std::make_shared<fast_lio_sam::ros::LaserMappingNode>(rclcpp::NodeOptions());
    } catch (const std::invalid_argument &error) {
        RCLCPP_FATAL(logger, "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                      kNumExecutorThreads);
    executor.add_node(node);
    std::thread spinner([&executor] { executor.spin(); });
    while (rclcpp::ok() && !node->failed()) {
        rclcpp::sleep_for(kCheckPeriod);
    }
    executor.cancel();
    spinner.join();

    const int exit_code = node->failed() ? 1 : 0;
    // Finish context shutdown while keeping the signal handlers installed.
    rclcpp::contexts::get_global_default_context()->shutdown("closing");
    executor.remove_node(node);
    node.reset();
    rclcpp::shutdown();
    return exit_code;
}
