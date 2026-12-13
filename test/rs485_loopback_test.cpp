#include "rs485_loopback.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

namespace {

int read_ftdi_latency_timer_ms(const std::string& dev_path) {
  const auto slash = dev_path.find_last_of('/');
  const std::string dev_name = (slash == std::string::npos) ? dev_path : dev_path.substr(slash + 1);
  const std::string sysfs1 = "/sys/bus/usb-serial/devices/" + dev_name + "/latency_timer";
  std::ifstream ifs(sysfs1);
  if (!ifs.is_open()) {
    const std::string sysfs2 = "/sys/class/tty/" + dev_name + "/device/latency_timer";
    ifs.open(sysfs2);
  }
  int val = -1;
  if (ifs.is_open()) {
    ifs >> val;
  }
  return val;
}

bool parse_int(const std::string& text, int& out) {
  if (text.empty()) return false;
  char* end = nullptr;
  const long val = std::strtol(text.c_str(), &end, 10);
  if (end == text.c_str() || *end != '\0') return false;
  out = static_cast<int>(val);
  return true;
}

void print_usage(const char* argv0) {
  std::printf(
      "Usage: %s <port_a> <port_b> [baudrate=6000000] [iterations=200] "
      "[mode=pingpong|oneway] [turnaround_us=0] [packet_len=default]\n"
      "Options:\n"
      "  -l, --packet-len <bytes>  Set packet length in bytes (%zu..%zu; "
      "0 = default %zuB req / %zuB rsp)\n"
      "  -h, --help                Show this help message\n"
      "\n"
      "  Connect port_a and port_b RS485 buses together (A<->A, B<->B).\n"
      "  Sends CRC32-verified special packets from port_a to port_b\n"
      "  and measures both one-way (A->B) and round-trip (A->B->A) latency.\n",
      argv0,
      rs485_test::LoopbackPacket::kMinPacketSize,
      rs485_test::LoopbackPacket::kMaxPacketSize,
      rs485_test::LoopbackPacket::kReqSize,
      rs485_test::LoopbackPacket::kRspSize);
}

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> positional;
  int packet_len_arg = 0;
  bool packet_len_from_flag = false;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      print_usage(argv[0]);
      return 0;
    }
    if (arg == "-l" || arg == "--packet-len" || arg == "--packet_len" || arg == "--length") {
      if (i + 1 >= argc || !parse_int(argv[i + 1], packet_len_arg)) {
        std::fprintf(stderr, "Invalid or missing value for %s\n", arg.c_str());
        print_usage(argv[0]);
        return 1;
      }
      packet_len_from_flag = true;
      ++i;
      continue;
    }
    const std::string prefixes[] = {"--packet-len=", "--packet_len=", "--length="};
    bool matched_prefix = false;
    for (const auto& prefix : prefixes) {
      if (arg.rfind(prefix, 0) == 0) {
        if (!parse_int(arg.substr(prefix.size()), packet_len_arg)) {
          std::fprintf(stderr, "Invalid value for %s\n", arg.c_str());
          print_usage(argv[0]);
          return 1;
        }
        packet_len_from_flag = true;
        matched_prefix = true;
        break;
      }
    }
    if (matched_prefix) continue;
    positional.push_back(arg);
  }

  if (positional.size() < 2) {
    print_usage(argv[0]);
    return 1;
  }

  const std::string port_a_path = positional[0];
  const std::string port_b_path = positional[1];
  int baudrate = 6000000;
  int iterations = 200;
  std::string mode = "pingpong";
  int turnaround_us = 0;

  if (positional.size() >= 3 && !parse_int(positional[2], baudrate)) {
    std::fprintf(stderr, "Invalid baudrate: %s\n", positional[2].c_str());
    return 1;
  }
  if (positional.size() >= 4 && !parse_int(positional[3], iterations)) {
    std::fprintf(stderr, "Invalid iterations: %s\n", positional[3].c_str());
    return 1;
  }
  if (positional.size() >= 5) {
    mode = positional[4];
  }
  if (positional.size() >= 6 && !parse_int(positional[5], turnaround_us)) {
    std::fprintf(stderr, "Invalid turnaround_us: %s\n", positional[5].c_str());
    return 1;
  }
  if (positional.size() >= 7 && !packet_len_from_flag) {
    if (!parse_int(positional[6], packet_len_arg)) {
      std::fprintf(stderr, "Invalid packet_len: %s\n", positional[6].c_str());
      return 1;
    }
  }

  if (baudrate <= 0) {
    std::fprintf(stderr, "baudrate must be > 0\n");
    return 1;
  }
  if (iterations <= 0) {
    std::fprintf(stderr, "iterations must be > 0\n");
    return 1;
  }
  if (turnaround_us < 0) {
    std::fprintf(stderr, "turnaround_us must be >= 0\n");
    return 1;
  }

  size_t req_packet_len = rs485_test::LoopbackPacket::kReqSize;
  size_t rsp_packet_len = rs485_test::LoopbackPacket::kRspSize;
  if (packet_len_arg != 0) {
    if (packet_len_arg < static_cast<int>(rs485_test::LoopbackPacket::kMinPacketSize) ||
        packet_len_arg > static_cast<int>(rs485_test::LoopbackPacket::kMaxPacketSize)) {
      std::fprintf(
          stderr,
          "packet_len must be between %zu and %zu bytes (or 0 for default %zuB req / %zuB rsp)\n",
          rs485_test::LoopbackPacket::kMinPacketSize,
          rs485_test::LoopbackPacket::kMaxPacketSize,
          rs485_test::LoopbackPacket::kReqSize,
          rs485_test::LoopbackPacket::kRspSize);
      return 1;
    }
    req_packet_len = static_cast<size_t>(packet_len_arg);
    rsp_packet_len = static_cast<size_t>(packet_len_arg);
  }

  const bool ping_pong = (mode != "oneway");
  const int64_t turnaround_ns = static_cast<int64_t>(turnaround_us) * 1000LL;

  motor_rt::configure_process_rt_memory();

  motor::LinuxSerialTransport port_a;
  motor::LinuxSerialTransport port_b;
  if (!port_a.open(port_a_path.c_str(), baudrate)) {
    std::fprintf(stderr, "Failed to open port_a %s at %d bps\n", port_a_path.c_str(), baudrate);
    return 1;
  }
  if (!port_b.open(port_b_path.c_str(), baudrate)) {
    std::fprintf(stderr, "Failed to open port_b %s at %d bps\n", port_b_path.c_str(), baudrate);
    return 1;
  }

  const int lat_a = read_ftdi_latency_timer_ms(port_a_path);
  const int lat_b = read_ftdi_latency_timer_ms(port_b_path);
  if (lat_a > 1 || lat_b > 1) {
    std::printf(
        "[WARN] FTDI latency_timer is >1 ms (port_a=%d ms, port_b=%d ms). "
        "Run scripts/setup_serial.sh to set 1 ms!\n",
        lat_a, lat_b);
  }

  const int ncpu = motor_rt::get_online_cpu_count();
  const int cpu_a = (ncpu >= 8) ? 4 : -1;
  const int cpu_b = (ncpu >= 8) ? 5 : -1;

  // Estimate wire transfer time (10 bits/byte) to avoid false timeouts on larger packets or lower baudrates.
  const double wire_bytes = ping_pong
                                ? static_cast<double>(req_packet_len + rsp_packet_len)
                                : static_cast<double>(req_packet_len);
  const double wire_ms = wire_bytes * 10.0 * 1000.0 / static_cast<double>(baudrate);
  const int timeout_ms = std::max(
      20, static_cast<int>(wire_ms * 4.0) + static_cast<int>(turnaround_ns / 1000000LL) + 20);

  std::printf(
      "RS485 Dual-Port Loopback Test: %s <-> %s @ %d bps | mode=%s | iters=%d | "
      "pkt_len(req=%zuB, rsp=%zuB) | ASYNC_LOW_LATENCY(A=%s, B=%s) | FTDI latency_timer(A=%dms, B=%dms)\n",
      port_a_path.c_str(), port_b_path.c_str(), baudrate,
      ping_pong ? "pingpong" : "oneway", iterations,
      req_packet_len, rsp_packet_len,
      port_a.low_latency_enabled() ? "ON" : "off",
      port_b.low_latency_enabled() ? "ON" : "off",
      lat_a, lat_b);

  const auto res = rs485_test::run_dual_port_loopback(
      port_a, port_b, iterations, ping_pong, turnaround_ns, timeout_ms, 1000000, 80, cpu_a, cpu_b,
      req_packet_len, rsp_packet_len);

  std::printf(
      "\n=== RS485 Dual-Port Loopback Report (%s <-> %s) ===\n"
      "  Packet Length  : req=%zu B, rsp=%zu B\n"
      "  Valid / Total  : %zu / %d (timeouts=%d, crc_err=%d, seq_mismatch=%d)\n"
      "  One-Way (A->B) : min=%.1f us, mean=%.1f us, p95=%.1f us, p99=%.1f us, max=%.1f us\n",
      port_a_path.c_str(), port_b_path.c_str(),
      res.req_packet_len, res.rsp_packet_len,
      res.one_way.valid_count, res.iterations, res.timeouts, res.crc_errors, res.seq_mismatches,
      res.one_way.min_us, res.one_way.mean_us, res.one_way.p95_us,
      res.one_way.p99_us, res.one_way.max_us);

  if (ping_pong) {
    std::printf(
        "  Ping-Pong RTT  : min=%.1f us, mean=%.1f us, p95=%.1f us, p99=%.1f us, max=%.1f us\n",
        res.round_trip.min_us, res.round_trip.mean_us, res.round_trip.p95_us,
        res.round_trip.p99_us, res.round_trip.max_us);
  }
  std::printf("=========================================================\n");

  return (res.one_way.valid_count == 0) ? 2 : 0;
}
