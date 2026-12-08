// Drives src/manager/recording_state.hpp (the playback state of a recording) with injected times
// and prints one line per step; tests/unit/test_recording_state.py reads them. No ROS, no rs_driver.
#include "manager/recording_state.hpp"

#include <fstream>
#include <iostream>
#include <sstream>

using metrolla::RecordingState;
using Clock = RecordingState::Clock;

static std::string slurp(const std::string& path)
{
  std::ifstream in(path);
  if (!in)
  {
    return "none";
  }
  std::stringstream text;
  text << in.rdbuf();
  std::string out = text.str();
  while (!out.empty() && out.back() == '\n')
  {
    out.pop_back();
  }
  return out;
}

static Clock::time_point at(Clock::time_point t0, int ms)
{
  return t0 + std::chrono::milliseconds(ms);
}

int main(int argc, char** argv)
{
  if (argc != 2)
  {
    return 2;
  }
  const std::string dir = argv[1];
  const std::string started = "2026-12-04T23:10:05Z";
  const Clock::time_point t0 = Clock::now();

  {  // not a recording under the contract: nothing is counted as written, nothing logged
    RecordingState s;
    s.Configure(false, dir + "/off.json", started);
    s.OnRewind();
    s.OnFileEnd(at(t0, 0));
    s.Poll(false, at(t0, 5000));
    std::cout << "disabled " << slurp(dir + "/off.json") << " enabled=" << s.Enabled() << " ended=" << s.Ended()
              << std::endl;
  }
  {  // a loop: one write per loop, at most once a second
    RecordingState s;
    const std::string path = dir + "/loop.json";
    s.Configure(true, path, started);
    s.Poll(true, at(t0, 0));
    std::cout << "no-loop-yet " << slurp(path) << std::endl;
    s.OnRewind();
    s.Poll(true, at(t0, 1));
    std::cout << "after-loop-1 " << slurp(path) << std::endl;
    s.OnRewind();
    s.Poll(true, at(t0, 500));
    std::cout << "rate-limited " << slurp(path) << std::endl;
    s.Poll(false, at(t0, 1100));
    std::cout << "after-a-second " << slurp(path) << std::endl;
    s.OnRewind();
    s.OnRewind();
    s.OnRewind();
    s.Poll(true, at(t0, 2200));
    std::cout << "burst " << slurp(path) << " loops=" << s.Loops() << " ended=" << s.Ended() << std::endl;
  }
  {  // a single play: the end is logged once, after the last cloud, and written once
    RecordingState s;
    const std::string path = dir + "/once.json";
    s.Configure(true, path, started);
    s.Poll(true, at(t0, 0));
    s.OnFileEnd(at(t0, 10));
    s.Poll(true, at(t0, 20));  // the packets still queued give one more cloud
    s.Poll(false, at(t0, 100));
    std::cout << "before-quiet " << slurp(path) << " ended=" << s.Ended() << std::endl;
    s.Poll(false, at(t0, 330), 1796685065);  // 300 ms after the last cloud
    std::cout << "ended " << slurp(path) << std::endl;
    s.OnRewind();
    s.Poll(false, at(t0, 5000), 1796685999);
    s.Poll(true, at(t0, 9000), 1796685999);
    std::cout << "still-ended " << slurp(path) << std::endl;
  }
  {  // no RECORDING_STATE_FILE: the end is still logged, nothing is written
    RecordingState s;
    s.Configure(true, "", "");
    s.OnRewind();
    s.Poll(true, at(t0, 0));
    s.OnFileEnd(at(t0, 10));
    s.Poll(false, at(t0, 400));
    std::cout << "no-file ended=" << s.Ended() << std::endl;
  }
  std::cout << "rfc3339 " << metrolla::Rfc3339Utc(0) << std::endl;
  return 0;
}
