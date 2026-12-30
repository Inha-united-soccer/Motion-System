#include "ros/simulation.h"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <ifaddrs.h>
#include <net/if.h>

#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {
volatile std::sig_atomic_t stopping = 0;

void requireFixture() {
  const auto enabled = [](const char *key) {
    const char *value = std::getenv(key);
    return value && std::string(value) == "1";
  };
  if (!enabled("INHA_STUDIO_VIRTUAL_MOTION") || !enabled("ROS_LOCALHOST_ONLY") ||
      !std::filesystem::exists("/.dockerenv"))
    throw std::runtime_error("Studio motion requires an isolated simulation container");
  ifaddrs *list = nullptr;
  if (getifaddrs(&list) != 0) throw std::runtime_error("Cannot inspect network interfaces");
  bool loopback = false, external = false;
  for (auto p = list; p; p = p->ifa_next) {
    if (p->ifa_flags & IFF_LOOPBACK) loopback = true;
    else external = true;
  }
  freeifaddrs(list);
  if (!loopback) throw std::runtime_error("No loopback interface");
  if (!external) return;  // Single-robot fixture with Docker --network none.
  // Studio matches have a private team bridge. Check both the match mounts
  // and network isolation before initializing ROS.
  const char *team = std::getenv("VIRTUAL_K1_TEAM");
  const char *runtime = std::getenv("VIRTUAL_K1_RUST_RUNTIME");
  if (!team || (std::string(team) != "red" && std::string(team) != "blue") ||
      !runtime || std::string(runtime) != "/opt/inha-rust-runtime" ||
      !std::filesystem::is_regular_file("/run-config/build-provenance.json") ||
      !std::filesystem::is_regular_file("/opt/inha-rust-runtime/player-adapter"))
    throw std::runtime_error("Missing Studio player runtime");
  bool player_bus = false;
  for (const auto &entry : std::filesystem::directory_iterator("/bus")) {
    const auto name = entry.path().filename().string();
    if (name.size() >= 7 && name.front() == 'r' && name.compare(name.size()-5, 5, ".sock") == 0 &&
        name.find_first_not_of("0123456789", 1) == name.size()-5 &&
        std::filesystem::is_socket(entry.symlink_status())) player_bus = true;
  }
  if (!player_bus) throw std::runtime_error("Studio player bus not found");
  std::ifstream routes("/proc/net/route");
  if (!routes) throw std::runtime_error("No route information");
  std::string line;
  while (std::getline(routes, line)) {
    std::istringstream fields(line);
    std::string iface, dest;
    fields >> iface >> dest;
    if (dest == "00000000") throw std::runtime_error("Unisolated simulation network");
  }
}

}  // namespace

int main(int argc, char** argv) {
  try {
    requireFixture();
    // 가상 경기에서는 첫 관절 명령의 DDS 전송 대기가 센서 콜백을 막지 않게 한다.
    // 이 프로세스의 발행 방식만 지정한다. Reliable과 큐 깊이는 그대로 둔다.
    if (::setenv("RMW_FASTRTPS_PUBLICATION_MODE", "ASYNCHRONOUS", 1) != 0)
      throw std::runtime_error("Could not set virtual motion DDS publication mode");
    // 종료 신호를 직접 처리해 ROS가 살아 있는 동안 마지막 힘 없음과 DAMP 요청을 보낸다.
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    for (const int sig : {SIGINT, SIGTERM, SIGHUP}) std::signal(sig, [](int) { stopping = 1; });
    const auto share = ament_index_cpp::get_package_share_directory("inha_studio_motion");
    std::filesystem::current_path(share);
    auto sim = std::make_shared<Simulation>(loadConfig(), loadTopicNames());
    try {
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(sim);
      // 벽시계는 종료 신호를 확인하는 데만 쓴다. /clock이 멈춰도 종료할 수 있다.
      while (rclcpp::ok() && !stopping) executor.spin_once(std::chrono::milliseconds(20));
    } catch (...) {
      if (rclcpp::ok()) sim->stop();
      throw;
    }
    if (rclcpp::ok()) sim->stop();
    sim.reset();
    if (rclcpp::ok()) rclcpp::shutdown();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Virtual K1 motion: " << error.what() << std::endl;
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
