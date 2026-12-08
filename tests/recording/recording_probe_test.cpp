// Runs rs_driver's own pcap reader and decoder over a capture the way the node does before it
// plays a recording (src/source/recording_probe.hpp), and prints what came out;
// tests/unit/test_recording_reader.py reads it. Needs rs_driver (the submodule) and libpcap, no ROS.
//
//   recording_probe_test probe LIDAR_TYPE FILE MSOP_PORT DIFOP_PORT   -> a line "PROBE key=value ..."
//   recording_probe_test math                                         -> the rate arithmetic
#include "source/recording_probe.hpp"

#include <cstdint>
#include <cstdlib>
#include <iostream>

int main(int argc, char** argv)
{
  const std::string mode = argc > 1 ? argv[1] : "";
  if (mode == "math")
  {
    // The reader computes (uint64_t)(100.0f / pcap_rate): the rate for a delay must give it back.
    for (unsigned delay = 10; delay <= 1000; ++delay)
    {
      const float rate = metrolla::PcapRateForDelay(delay);
      if (!(rate > 0.0f && rate <= 10.0f) || static_cast<uint64_t>(100.0f / rate) != delay)
      {
        std::cout << "MATH bad delay " << delay << " rate " << rate << std::endl;
        return 1;
      }
    }
    std::cout << "MATH delays 10..1000 ok" << std::endl;
    std::cout << "MATH period " << metrolla::FramePeriod({ 0.03, 0.1, 0.2, 0.3, 0.4 }) << " "
              << metrolla::FramePeriod({ 0.0, 0.05, 0.1, 0.15, 0.2, 0.9 }) << " "
              << metrolla::FramePeriod({ 0.0, 0.1, 0.2 }) << " " << metrolla::FramePeriod({}) << " "
              << metrolla::FramePeriod({ 5.0, 5.0, 5.0, 5.0, 5.0 }) << " "
              << metrolla::FramePeriod({ 0.0, 2.0, 4.0, 6.0, 8.0 }) << " "
              << metrolla::FramePeriod({ 9.0, 0.1, 0.2, 0.3, 0.0, 0.1, 0.2 }) << std::endl;
    return 0;
  }
  if (mode != "probe" || argc != 6)
  {
    return 2;
  }
  robosense::lidar::RSDriverParam param;
  param.input_type = robosense::lidar::InputType::PCAP_FILE;
  param.lidar_type = robosense::lidar::strToLidarType(argv[2]);
  param.input_param.pcap_path = argv[3];
  param.input_param.msop_port = static_cast<uint16_t>(std::atoi(argv[4]));
  param.input_param.difop_port = static_cast<uint16_t>(std::atoi(argv[5]));
  // The vendor config's decoder settings, as the contract leaves them.
  param.decoder_param.wait_for_difop = true;
  param.decoder_param.min_distance = 0.2f;
  param.decoder_param.max_distance = 200.0f;
  param.decoder_param.ts_first_point = true;
  const metrolla::RecordingProbe probe = metrolla::ProbeRecording(param);
  std::cout << "PROBE opened=" << probe.opened << " clouds=" << probe.clouds << " file_end=" << probe.file_end
            << " period=" << probe.period << " delay_ms=" << probe.delay_ms << " pcap_rate=" << probe.pcap_rate
            << " reported=[" << probe.reported << "]" << std::endl;
  return 0;
}
