// Remembers the servos' last pulses in a small file, as hobby servos can't tell where they are.
// One line per servo: channel and pulse width in us. tools/pose_arm.py uses the same file.
#pragma once

#include <fcntl.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>

namespace rasptank_hardware
{

using ServoPulses = std::map<int, double>;  // channel: us

// "~/" at the start means the home directory. Empty if that isn't known.
inline std::string expand_home(const std::string & path)
{
  if (path.rfind("~/", 0) != 0) {
    return path;
  }
  const char * home = std::getenv("HOME");
  return home && *home ? std::string(home) + path.substr(1) : std::string();
}

// What the file says, without lines that make no sense. Empty if there is no file.
inline ServoPulses load_pulses(const std::string & path)
{
  ServoPulses out;
  std::ifstream file(path);
  std::string line;
  while (std::getline(file, line)) {
    std::istringstream words(line);
    int channel = -1;
    double us = 0.0;
    if (words >> channel >> us && channel >= 0 && channel <= 15 && us >= 400.0 && us <= 2600.0) {
      out[channel] = us;
    }
  }
  return out;
}

// Replaces the file in one go, so that a power cut leaves the old or the new one. Returns whether it worked.
inline bool save_pulses(const std::string & path, const ServoPulses & pulses)
{
  std::error_code ignored;
  std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ignored);
  std::ostringstream text;
  for (const auto & [channel, us] : pulses) {
    text << channel << ' ' << us << '\n';
  }
  const std::string data = text.str(), fresh = path + ".new";
  const int fd = ::open(fresh.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
  if (fd < 0) {
    return false;
  }
  bool ok = ::write(fd, data.data(), data.size()) == static_cast<ssize_t>(data.size());
  ok = ::fsync(fd) == 0 && ok;
  ok = ::close(fd) == 0 && ok;
  return ok && std::rename(fresh.c_str(), path.c_str()) == 0;
}

}  // namespace rasptank_hardware
