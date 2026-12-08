// Metrolla: the playback state of a recording played under the driver contract
// (RECORDING_FILE / RECORDING_STATE_FILE, docs/METROLLA_DRIVER_CONTRACT.md "Recording playback").
// Not vendor code. Used only when the node is started with -p metrolla_recording:=true (the
// contract does that for a recording); without it nothing here runs and the vendor's pcap mode is
// unchanged.
//
// rs_driver's pcap reader (src/rs_driver, driver/input/input_pcap.hpp, the vendor's submodule, not
// changed) tells its user two things through the exception callback: ERRCODE_PCAPREPEAT each time
// it reaches the end of the file and opens it again (pcap_repeat true), and ERRCODE_PCAPEXIT when
// it reaches the end and stops (pcap_repeat false). SourceDriver::putException passes both here:
// a rewind is one complete play; the end of a single play is logged once, "recording ended (played
// once)", after the last cloud has been published. The node stays up either way.
//
// The state file is the one every Metrolla driver image writes:
//   {"state": "playing"|"ended", "loops_done": N, "started_at": "<RFC 3339 UTC>",
//    "ended_at": "<only when ended>"}
// written atomically (a temporary file in the same directory, fsync, rename): by the contract at
// start (playing, 0), here after each loop (at most once a second) and once at the end.
#pragma once

#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <iostream>
#include <mutex>
#include <string>

namespace metrolla
{
inline std::string Rfc3339Utc(std::time_t when)
{
  std::tm tm_utc{};
  gmtime_r(&when, &tm_utc);
  char text[32];
  std::strftime(text, sizeof(text), "%Y-%m-%dT%H:%M:%SZ", &tm_utc);
  return text;
}

class RecordingState
{
public:
  using Clock = std::chrono::steady_clock;

  static RecordingState& Get()
  {
    static RecordingState state;
    return state;
  }

  // enabled: the node plays a recording under the contract. path: RECORDING_STATE_FILE ("" writes
  // nothing). started_at: the time the contract wrote the first state before the node started.
  void Configure(bool enabled, const std::string& path, const std::string& started_at)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled_ = enabled;
    path_ = path;
    started_at_ = started_at.empty() ? Rfc3339Utc(std::time(nullptr)) : started_at;
  }

  bool Enabled()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return enabled_;
  }

  // The reader reached the end of the file and opened it again: one more complete play.
  void OnRewind()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++loops_;
  }

  // The reader reached the end of the file and stopped (a single play).
  void OnFileEnd(Clock::time_point now = Clock::now())
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!file_end_)
    {
      file_end_ = true;
      last_activity_ = now;
    }
  }

  // Called by the cloud thread about every millisecond; published: a cloud was just published.
  // After a loop it writes "playing" with the count, at most once a second (a burst of short
  // loops is written as one). After the file's end, once no cloud has come for kQuiet (the packets
  // still queued are decoded first), it logs the end once and writes "ended".
  void Poll(bool published, Clock::time_point now = Clock::now(), std::time_t wall = std::time(nullptr))
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!enabled_ || ended_)
    {
      return;
    }
    if (published)
    {
      last_activity_ = now;
    }
    if (file_end_)
    {
      if (now - last_activity_ >= kQuiet)
      {
        ended_ = true;
        std::cout << "recording ended (played once)" << std::endl;
        if (!path_.empty())
        {
          WriteLocked("ended", loops_ + 1, Rfc3339Utc(wall));
        }
      }
      return;
    }
    if (path_.empty() || loops_ == written_loops_)
    {
      return;
    }
    if (wrote_once_ && now - last_write_ < std::chrono::seconds(1))
    {
      return;
    }
    WriteLocked("playing", loops_, "");
    written_loops_ = loops_;
    last_write_ = now;
    wrote_once_ = true;
  }

  uint64_t Loops()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return loops_;
  }

  bool Ended()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return ended_;
  }

private:
  void WriteLocked(const char* state, uint64_t loops, const std::string& ended_at)
  {
    std::string body = std::string("{\"state\": \"") + state + "\", \"loops_done\": " + std::to_string(loops) +
                       ", \"started_at\": \"" + started_at_ + "\"";
    if (!ended_at.empty())
    {
      body += ", \"ended_at\": \"" + ended_at + "\"";
    }
    body += "}\n";
    const std::string::size_type slash = path_.rfind('/');
    const std::string dir = slash == std::string::npos ? "." : path_.substr(0, slash);
    const std::string base = slash == std::string::npos ? path_ : path_.substr(slash + 1);
    const std::string tmp = dir + "/." + base + "." + std::to_string(getpid()) + ".tmp";
    FILE* out = std::fopen(tmp.c_str(), "w");
    bool ok = out != nullptr;
    if (ok)
    {
      ok = std::fwrite(body.data(), 1, body.size(), out) == body.size();
      ok = std::fflush(out) == 0 && ok;
      ok = fsync(fileno(out)) == 0 && ok;
      ok = std::fclose(out) == 0 && ok;
    }
    ok = ok && chmod(tmp.c_str(), 0644) == 0 && std::rename(tmp.c_str(), path_.c_str()) == 0;
    if (!ok)
    {
      std::remove(tmp.c_str());
      if (!warned_)
      {
        std::cerr << "rslidar-driver: cannot write the recording state file " << path_ << std::endl;
        warned_ = true;
      }
    }
  }

  static constexpr std::chrono::milliseconds kQuiet{ 300 };

  std::mutex mutex_;
  bool enabled_ = false;
  std::string path_;
  std::string started_at_;
  uint64_t loops_ = 0;
  uint64_t written_loops_ = 0;
  bool wrote_once_ = false;
  bool file_end_ = false;
  bool ended_ = false;
  bool warned_ = false;
  Clock::time_point last_activity_{};
  Clock::time_point last_write_{};
};

}  // namespace metrolla
