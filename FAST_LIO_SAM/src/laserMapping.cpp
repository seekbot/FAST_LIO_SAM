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
#include <atomic>
#include <csignal>
#include <memory>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>

#include "fast_lio_sam/ros/laser_mapping_node.hpp"

namespace {

// Set by the signal handler, in any thread
std::atomic<int> exit_signal{0};
std::atomic<bool> shutdown_request{false};      // cancels waiting saves
static_assert(std::atomic<int>::is_always_lock_free &&
              std::atomic<bool>::is_always_lock_free);

// May interrupt any thread, therefore only sets the flags
void SigHandle(int sig) {
    exit_signal = sig;
    shutdown_request = true;
}

}  // namespace

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    const rclcpp::Logger logger = rclcpp::get_logger("laserMapping");
    std::shared_ptr<fast_lio_sam::ros::LaserMappingNode> node;
    try {
        node = std::make_shared<fast_lio_sam::ros::LaserMappingNode>(
            rclcpp::NodeOptions(), shutdown_request);
    } catch (const std::invalid_argument &error) {
        RCLCPP_FATAL(logger, "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }

    std::signal(SIGINT, SigHandle);
    std::signal(SIGTERM, SigHandle);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    rclcpp::WallRate rate(5000);
    int exit_code = 0;
    try {
        while (exit_signal == 0 && rclcpp::ok()) {
            executor.spin_some();
            rate.sleep();
        }
    } catch (const std::runtime_error &error) {
        RCLCPP_FATAL(logger, "%s", error.what());
        exit_code = 1;
    }
    if (exit_signal != 0) {
        RCLCPP_WARN(logger, "catch sig %d", exit_signal.load());
    }

    executor.remove_node(node);
    node.reset();       // finishes the scan in progress, before ROS shuts down
    rclcpp::shutdown();
    return exit_code;
}
