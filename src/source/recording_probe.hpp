// Metrolla: the frame rate of a recording, measured before it is played under the driver contract
// (RECORDING_FILE, docs/METROLLA_DRIVER_CONTRACT.md "Recording playback"). Not vendor code. Used
// only when the node is started with -p metrolla_recording:=true.
//
// Why: rs_driver's pcap reader (src/rs_driver, driver/input/input_pcap.hpp) never reads the
// capture's own time. It sleeps at each frame boundary so that a frame takes 100 ms / pcap_rate
// (millisec_to_delay_ = DELAY_CALC_BASE / play_rate, a whole number of milliseconds), i.e. it
// plays 10 frames a second at pcap_rate 1 whatever the sensor's frame rate was. A capture of a
// sensor at 20 Hz would play at half speed. So the first clouds of the file are decoded here once
// with rs_driver itself (its own reader and decoder, at the reader's fastest rate, stamped with
// the sensor's clock from the packets), the frame period is the median spacing of their stamps,
// and the play uses the pcap_rate that gives that period. The same pass shows whether rs_driver
// can make a point cloud of the file at all (wrong lidar_type, no DIFOP: none).
#pragma once

// The standard headers first: rs_driver's headers use std::shared_ptr, uint8_t etc. and rely on
// earlier includes for them (in the node: the ROS headers).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "msg/rs_msg/lidar_point_cloud_msg.hpp"

#include <rs_driver/api/lidar_driver.hpp>

namespace metrolla
{
struct RecordingProbe
{
  bool opened = false;      // rs_driver could open the file
  size_t clouds = 0;        // point clouds rs_driver decoded in this pass
  bool file_end = false;    // the pass reached the end of the file
  double period = 0;        // seconds per frame (the packets' own clock); 0: not measurable
  unsigned delay_ms = 0;    // the reader's delay per frame for that period; 0: not measurable
  float pcap_rate = 1.0f;   // the pcap_rate that gives delay_ms (1.0 when not measurable)
  std::string reported;     // what rs_driver reported, "NAME xN, ..." ("" for nothing)
};

// The reader's delay per frame is (uint64_t)(100.0f / pcap_rate) milliseconds; pcap_rate must be
// above 0 and at most 10 (input_pcap.hpp: MIN_PLAY_RATE, MAX_PLAY_RATE, DELAY_CALC_BASE). The rate
// returned puts the quotient half a millisecond above the wanted whole number, so the truncation
// lands on it (100 ms must not become 99).
inline float PcapRateForDelay(unsigned delay_ms)
{
  return 100.0f / (static_cast<float>(delay_ms) + 0.5f);
}

// The frame period of a list of cloud stamps (seconds, in order): the median spacing, without the
// first cloud (it starts where the file starts, anywhere in a frame). 0 when there are fewer than
// two spacings to judge by or the median is outside 10 ms .. 1 s (what the reader can pace).
inline double FramePeriod(const std::vector<double>& stamps)
{
  std::vector<double> gaps;
  for (size_t i = 2; i < stamps.size(); ++i)
  {
    gaps.push_back(stamps[i] - stamps[i - 1]);
  }
  if (gaps.size() < 2)
  {
    return 0;
  }
  std::sort(gaps.begin(), gaps.end());
  const double median = gaps[gaps.size() / 2];
  if (!(median >= 0.010 && median <= 1.0))
  {
    return 0;
  }
  return median;
}

// Decode the start of the recording with rs_driver itself: up to want_clouds clouds, the end of
// the file, or timeout_ms, whichever comes first.
inline RecordingProbe ProbeRecording(robosense::lidar::RSDriverParam param, size_t want_clouds = 14,
                                     unsigned timeout_ms = 20000)
{
  using robosense::lidar::Error;
  RecordingProbe out;
  param.input_param.pcap_rate = 10.0f;  // the reader's fastest: 10 ms a frame
  param.input_param.pcap_repeat = false;
  param.decoder_param.use_lidar_clock = true;  // the packets' own time, whatever the play uses

  std::mutex mutex;
  std::vector<double> stamps;
  std::map<std::string, size_t> reported;
  bool file_end = false;
  // One cloud, handed out again and again: rs_driver clears it on the way out.
  std::shared_ptr<LidarPointCloudMsg> cloud = std::make_shared<LidarPointCloudMsg>();

  {
    robosense::lidar::LidarDriver<LidarPointCloudMsg> driver;
    driver.regPointCloudCallback([&cloud]() { return cloud; },
                                 [&mutex, &stamps](std::shared_ptr<LidarPointCloudMsg> msg) {
                                   std::lock_guard<std::mutex> lock(mutex);
                                   stamps.push_back(msg->timestamp);
                                 });
    driver.regExceptionCallback([&mutex, &reported, &file_end](const Error& error) {
      std::lock_guard<std::mutex> lock(mutex);
      if (error.error_code == robosense::lidar::ERRCODE_PCAPEXIT)
      {
        file_end = true;
        return;
      }
      ++reported[error.toString()];
    });
    if (!driver.init(param))
    {
      return out;
    }
    out.opened = true;
    driver.start();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    auto end_seen = std::chrono::steady_clock::time_point::max();
    while (std::chrono::steady_clock::now() < deadline)
    {
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (stamps.size() >= want_clouds)
        {
          break;
        }
        if (file_end && end_seen == std::chrono::steady_clock::time_point::max())
        {
          end_seen = std::chrono::steady_clock::now();
        }
      }
      // After the end of the file the packets still queued are decoded: wait for them.
      if (end_seen != std::chrono::steady_clock::time_point::max() &&
          std::chrono::steady_clock::now() - end_seen > std::chrono::milliseconds(300))
      {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    driver.stop();
  }

  out.clouds = stamps.size();
  out.file_end = file_end;
  std::ostringstream names;
  for (const auto& item : reported)
  {
    names << (names.tellp() > 0 ? ", " : "") << item.first << " x" << item.second;
  }
  out.reported = names.str();
  out.period = FramePeriod(stamps);
  if (out.period > 0)
  {
    out.delay_ms = static_cast<unsigned>(std::lround(out.period * 1000.0));
    out.pcap_rate = PcapRateForDelay(out.delay_ms);
  }
  return out;
}

}  // namespace metrolla
