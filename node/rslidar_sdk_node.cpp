/*********************************************************************************************************************
Copyright (c) 2020 RoboSense
All rights reserved

By downloading, copying, installing or using the software you agree to this license. If you do not agree to this
license, do not download, install, copy or use the software.

License Agreement
For RoboSense LiDAR SDK Library
(3-clause BSD License)

Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following
disclaimer in the documentation and/or other materials provided with the distribution.

3. Neither the names of the RoboSense, nor Suteng Innovation Technology, nor the names of other contributors may be used
to endorse or promote products derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*********************************************************************************************************************/

#include "manager/node_manager.hpp"
#include "manager/recording_state.hpp"  // Metrolla: recording playback under the driver contract

#include <rs_driver/macro/version.hpp>
#include <signal.h>
#include <cstdlib>

#ifdef ROS_FOUND
#include <ros/ros.h>
#include <ros/package.h>
#elif ROS2_FOUND
#include <rclcpp/rclcpp.hpp>
#endif

using namespace robosense::lidar;

#ifdef ROS2_FOUND
std::mutex g_mtx;
std::condition_variable g_cv;
static volatile sig_atomic_t g_stop = 0;  ///< set by sigHandler, so a signal before main waits is not lost
#endif

static void sigHandler(int sig)
{
  RS_MSG << "RoboSense-LiDAR-Driver is stopping....." << RS_REND;

#ifdef ROS_FOUND
  ros::shutdown();
#elif ROS2_FOUND
  g_stop = 1;
  g_cv.notify_all();
#endif
}

int main(int argc, char** argv)
{
  signal(SIGINT, sigHandler);  ///< bind ctrl+c signal with the sigHandler function
  signal(SIGTERM, sigHandler);  ///< and docker stop / systemd stop: without it the node never leaves main and is killed

  RS_TITLE << "********************************************************" << RS_REND;
  RS_TITLE << "**********                                    **********" << RS_REND;
  RS_TITLE << "**********    RSLidar_SDK Version: v" << RSLIDAR_VERSION_MAJOR 
    << "." << RSLIDAR_VERSION_MINOR 
    << "." << RSLIDAR_VERSION_PATCH << "     **********" << RS_REND;
  RS_TITLE << "**********                                    **********" << RS_REND;
  RS_TITLE << "********************************************************" << RS_REND;

#ifdef ROS_FOUND
  ros::init(argc, argv, "rslidar_sdk_node", ros::init_options::NoSigintHandler);
#elif ROS2_FOUND
  // sigHandler handles SIGINT and SIGTERM. rclcpp's own handlers would shut ROS down from another
  // thread while the point cloud thread still publishes; main stops the driver first, then ROS.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
#endif

  std::string config_path;

#ifdef RUN_IN_ROS_WORKSPACE
   config_path = ros::package::getPath("rslidar_sdk");
#else
   config_path = (std::string)PROJECT_PATH;
#endif

   config_path += "/config/config.yaml";

#ifdef ROS_FOUND
  ros::NodeHandle priv_hh("~");
  std::string path;
  priv_hh.param("config_path", path, std::string(""));
#elif ROS2_FOUND
  std::shared_ptr<rclcpp::Node> nd = rclcpp::Node::make_shared("param_handle");
  std::string path = nd->declare_parameter<std::string>("config_path", "");
  // Metrolla: recording playback under the driver contract (docs/METROLLA_DRIVER_CONTRACT.md).
  // Both parameters are off by default; the contract sets them only with RECORDING_FILE. With
  // metrolla_recording the pcap source is paced at the capture's own frame rate, its loops are
  // counted and the end of a single play is logged once; recording_state_file is where that
  // state is written. METROLLA_RECORDING_STARTED_AT is the start time the contract wrote there.
  {
    const bool recording = nd->declare_parameter<bool>("metrolla_recording", false);
    const std::string state_file = nd->declare_parameter<std::string>("recording_state_file", "");
    const char* started_at = std::getenv("METROLLA_RECORDING_STARTED_AT");
    metrolla::RecordingState::Get().Configure(recording, state_file, started_at ? started_at : "");
  }
#endif

#if defined(ROS_FOUND) || defined(ROS2_FOUND)
  if (!path.empty())
  {
    config_path = path;
  }
#endif

  YAML::Node config;
  try
  {
    config = YAML::LoadFile(config_path);
    RS_INFO << "--------------------------------------------------------" << RS_REND;
    RS_INFO << "Config loaded from PATH:" << RS_REND;
    RS_INFO << config_path << RS_REND;
    RS_INFO << "--------------------------------------------------------" << RS_REND;
  }
  catch (...)
  {
    RS_ERROR << "The format of config file " << config_path << " is wrong. Please check (e.g. indentation)." << RS_REND;
    return -1;
  }

  std::shared_ptr<NodeManager> demo_ptr = std::make_shared<NodeManager>();
  demo_ptr->init(config);
  demo_ptr->start();

  RS_MSG << "RoboSense-LiDAR-Driver is running....." << RS_REND;

#ifdef ROS_FOUND
  ros::spin();
#elif ROS2_FOUND
  std::unique_lock<std::mutex> lck(g_mtx);
  while (!g_stop)  // re-checked every 200 ms: a notify from the signal handler can be missed
  {
    g_cv.wait_for(lck, std::chrono::milliseconds(200));
  }
  lck.unlock();
  demo_ptr.reset();  ///< stop the driver and its threads while ROS is still up
  rclcpp::shutdown();
#endif

  return 0;
}
