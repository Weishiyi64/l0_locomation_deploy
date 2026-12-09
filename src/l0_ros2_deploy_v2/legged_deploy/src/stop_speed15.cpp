#include "stop_speed15.h"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sstream>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

extern char** environ;

namespace {
using Clock = std::chrono::steady_clock;
constexpr int kPlanReplyTimeoutMs = 180;

void waitFor(int fd, short event, Clock::time_point deadline) {
  while (true) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline-Clock::now()).count();
    if (left <= 0) throw std::runtime_error("Speed15 worker timed out");
    pollfd status{fd,event,0};
    const auto result = poll(&status,1,static_cast<int>(left));
    if (result > 0 && (status.revents & event)) return;
    if (result < 0 && errno == EINTR) continue;
    throw std::runtime_error(result == 0 ? "Speed15 worker timed out" : "Speed15 worker disconnected");
  }
}

template <class Range>
void append(std::ostream& stream, const Range& values) {
  stream << '[';
  bool comma = false;
  for (const auto x : values) {
    if (!std::isfinite(x)) throw std::runtime_error("Speed15 observation is nonfinite");
    if (comma) stream << ',';
    stream << x;
    comma = true;
  }
  stream << ']';
}

void appendObservation(std::ostream& stream, const StopSpeed15::Observation& obs) {
  append(stream,obs.imu); stream << ',';
  append(stream,obs.gyro); stream << ',';
  append(stream,obs.joints); stream << ',';
  append(stream,obs.velocity);
}

YAML::Node checkedReply(const std::string& data) {
  const auto reply = YAML::Load(data);
  if (!reply["ok"].as<bool>())
    throw std::runtime_error("Speed15 worker: " + reply["error"].as<std::string>());
  return reply;
}
}  // namespace

StopSpeed15::StopSpeed15(const std::string& folder, const std::vector<std::string>& names) {
  const auto calibration = YAML::LoadFile(folder + "/enhanced/data/upright_interpolation_v1/amp1124_stand.json");
  if (calibration["policy_name"].as<std::string>() != "l0_v5_amp_1124" ||
      calibration["joint_names"].as<std::vector<std::string>>() != names)
    throw std::runtime_error("Speed15 AMP calibration/joint order mismatch");
  stand_ = calibration["representative_frame"]["q_stand_rad"].as<std::array<double,21>>();
  int sockets[2];
  if (socketpair(AF_UNIX,SOCK_STREAM | SOCK_CLOEXEC,0,sockets) != 0)
    throw std::runtime_error("Could not create Speed15 worker socket");
  posix_spawn_file_actions_t actions;
  int code = posix_spawn_file_actions_init(&actions);
  if (code == 0) {
    code = posix_spawn_file_actions_adddup2(&actions,sockets[1],STDIN_FILENO);
    if (!code) code = posix_spawn_file_actions_adddup2(&actions,sockets[1],STDOUT_FILENO);
    const char* python = std::getenv("L0_STOP_SPEED15_PYTHON");
    if (!python || !*python) python = "/usr/bin/python3";
#ifdef LEGGED_QA_STOP_WORKER
    const std::string script = LEGGED_QA_STOP_WORKER;
#else
    const std::string script = std::string(CMAKE_CURRENT_SOURCE_DIR) + "/scripts/stop_speed15_worker.py";
#endif
    char* argv[]{const_cast<char*>(python),const_cast<char*>("-B"),
                 const_cast<char*>(script.c_str()),const_cast<char*>(folder.c_str()),
                 nullptr};
    if (!code) code = posix_spawnp(&pid_,python,&actions,nullptr,argv,environ);
    posix_spawn_file_actions_destroy(&actions);
  }
  ::close(sockets[1]);
  fd_ = sockets[0];
  if (code != 0) {
    close();
    throw std::runtime_error("Could not launch Speed15 worker");
  }
  try { (void)checkedReply(receive(12000)); }
  catch (...) { close(); throw; }
}

StopSpeed15::~StopSpeed15() { close(); }

void StopSpeed15::close() {
  if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
  if (pid_ > 0) {
    kill(pid_,SIGKILL);
    while (waitpid(pid_,nullptr,0) < 0 && errno == EINTR) {}
    pid_ = -1;
  }
}

std::string StopSpeed15::receive(int timeout_ms) {
  const auto deadline = Clock::now()+std::chrono::milliseconds(timeout_ms);
  std::string line;
  char buffer[4096];
  while (line.size() < 512*1024) {
    waitFor(fd_,POLLIN,deadline);
    const auto count = recv(fd_,buffer,sizeof(buffer),MSG_DONTWAIT);
    if (count < 0 && (errno == EINTR || errno == EAGAIN)) continue;
    if (count <= 0) break;
    line.append(buffer,static_cast<std::size_t>(count));
    if (line.back()=='\n') return line;
  }
  throw std::runtime_error("Invalid or oversized Speed15 reply");
}

std::string StopSpeed15::exchange(const std::string& request, int timeout_ms) {
  const auto deadline = Clock::now()+std::chrono::milliseconds(timeout_ms);
  try {
    for (std::size_t offset = 0; offset < request.size();) {
      waitFor(fd_,POLLOUT,deadline);
      const auto count = send(fd_,request.data()+offset,request.size()-offset,MSG_DONTWAIT | MSG_NOSIGNAL);
      if (count < 0 && (errno == EINTR || errno == EAGAIN)) continue;
      if (count <= 0) throw std::runtime_error("Speed15 worker send failed");
      offset += static_cast<std::size_t>(count);
    }
    return receive(timeout_ms);
  } catch (...) {
    // A timeout can leave a partial line or an outstanding response. Retire this stream.
    close();
    throw;
  }
}

StopReferenceFp16::Plan StopSpeed15::plan(const StopReferenceFp16::Entry& entry,
    const Observation& observation, bool stationary, bool box_braking,
    const std::string& motion_id, int reference_frame) {
  std::ostringstream request;
  request << std::setprecision(10) << "[\"plan\",[";
  append(request,entry[0]); request << ',';
  append(request,entry[1]); request << ',';
  append(request,entry[2]); request << "],";
  appendObservation(request,observation);
  request << ',' << (stationary ? "true" : "false")
          << ',' << (box_braking ? "true" : "false")
          << ",\"" << motion_id << "\"," << reference_frame << "]\n";
  const auto reply = checkedReply(exchange(request.str(),kPlanReplyTimeoutMs));
  const auto rows = reply["rows"];
  const auto count = reply["lower_frames"].as<int>();
  if (!rows.IsSequence() || rows.size() < 2 || rows.size() > 400 || count < 10 || count > 228)
    throw std::runtime_error("Speed15 invalid row count");
  std::vector<StopReferenceFp16::Row> values;
  values.reserve(rows.size());
  for (const auto& row : rows) values.push_back(row.as<StopReferenceFp16::Row>());
  const int boundary = reply["boundary"].as<int>();
  const int support = reply["support"].as<int>();
  const auto speed = reply["gate_speed"].as<double>();
  const int ticks = reply["gate_ticks"].as<int>();
  if (boundary != -1 && (boundary < 2 || boundary+4 >= count || support < 0 || support > 1 ||
      !((speed == .14 && ticks == 3) || (speed == .30 && ticks == 1))))
    throw std::runtime_error("Speed15 invalid swing gate");
  auto plan = StopReferenceFp16::boundRows(values,count,0.,boundary);
  plan.support_side = support;
  plan.gate_speed = speed;
  plan.gate_ticks = ticks;
  plan.path = reply["path"].as<std::string>();
  plan.timing_factor = reply["timing_factor"].as<double>();
  plan.kneeling_tracker = reply["kneeling_tracker"].as<bool>(false);
  if (!std::isfinite(plan.timing_factor) || plan.timing_factor < 1. || plan.timing_factor > 4.2)
    throw std::runtime_error("Speed15 invalid timing factor");
  return plan;
}

bool StopSpeed15::ready(const StopReferenceFp16::Row& command, const Observation& observation,
    const StopReferenceFp16::Row& boundary, int support, double speed_limit,
    bool yoga_gate, bool allow_unloaded_swing, bool allow_settled_mismatch) {
  std::ostringstream request;
  request << std::setprecision(10) << "[\"gate\",";
  append(request,command); request << ',';
  appendObservation(request,observation);
  request << ','; append(request,boundary);
  request << ',' << support << ',' << speed_limit << ',' << (yoga_gate ? "true" : "false")
          << ',' << (allow_unloaded_swing ? "true" : "false")
          << ',' << (allow_settled_mismatch ? "true" : "false") << "]\n";
  return checkedReply(exchange(request.str(),30))["ready"].as<bool>();
}
