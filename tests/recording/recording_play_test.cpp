// Plays a capture through the node's own source (src/source/source_driver.hpp: rs_driver's reader
// and decoder, the Metrolla frame-rate pass, loop count and end of play) without ROS: the clouds go
// to a sink that prints one line each. tests/unit/test_recording_play.py reads them.
// Needs rs_driver (the submodule), libpcap and yaml-cpp.
//
//   recording_play_test CONFIG.yaml SECONDS RECORDING(0|1) [STATE_FILE]
//
// CONFIG.yaml is a file the contract rendered (docker/rslidar_env.py), with pcap_path pointed at
// the test's capture. RECORDING 1 is the node's -p metrolla_recording:=true.
// rs_driver's headers use uint8_t etc. and rely on an earlier include of <cstdint> (in the node:
// the ROS headers); without ROS it comes first here.
#include <cstdint>

#include "source/source_driver.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <thread>

using namespace robosense::lidar;

class Sink : public DestinationPointCloud
{
public:
  void sendPointCloud(const LidarPointCloudMsg& msg) override
  {
    const double wall = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    std::printf("CLOUD %.6f %.6f %zu %u %u\n", wall, msg.timestamp, msg.points.size(), msg.height, msg.width);
    std::fflush(stdout);
  }
};

int main(int argc, char** argv)
{
  if (argc < 4)
  {
    return 2;
  }
  const bool recording = std::atoi(argv[3]) != 0;
  metrolla::RecordingState::Get().Configure(recording, argc > 4 ? argv[4] : "", "2026-12-04T23:10:05Z");
  YAML::Node config = YAML::LoadFile(argv[1]);
  {
    std::shared_ptr<SourceDriver> source = std::make_shared<SourceDriver>(SourceType::MSG_FROM_PCAP);
    source->init(config["lidar"][0]);
    source->regPointCloudCallback(std::make_shared<Sink>());
    source->start();
    std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<long>(std::atof(argv[2]) * 1000)));
    source->stop();
  }
  std::printf("DONE loops=%llu ended=%d\n", static_cast<unsigned long long>(metrolla::RecordingState::Get().Loops()),
              metrolla::RecordingState::Get().Ended() ? 1 : 0);
  return 0;
}
