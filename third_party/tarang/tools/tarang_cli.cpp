/// @file tarang_cli.cpp
/// @brief Scriptable command-line front-end for TarangConnect-LN modules.
///
/// Usage: tarang_cli [options] <command> [args...]   (run with --help)

#include "tarang/tarang.hpp"

#include <atomic>
#include <csignal>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace tarang;
using namespace std::chrono;

std::atomic<bool> g_interrupted{false};

void on_signal(int) { g_interrupted = true; }

const char* kUsage = R"(tarang_cli - configure and test TarangConnect-LN LoRa modules

Usage: tarang_cli [options] <command> [args...]

Options:
  -p, --port PATH       serial port (default /dev/ttyUSB0)
  -b, --baud RATE       initial UART rate (default 9600)
      --no-auto-baud    do not scan other UART rates if the module is silent
      --sim             use the built-in module simulator instead of a port
  -v, --verbose         print every raw frame sent/received
      --log-dir DIR     also write raw/app logs to DIR
  -h, --help            show this help

Commands:
  ports                          list candidate serial ports
  params                         describe every parameter and its values
  info                           identity, configuration and link quality
  get <param>                    read one parameter (e.g. get data_rate)
  set <param>=<value>... [--no-save]
                                 write parameters; by default runs
                                 flash write -> restart -> verify
  save                           flash write (persist current values)
  restart                        software restart
  factory-reset --yes            restore defaults, save and restart
  send <text> [--hex] [--to EUI] [--timeout MS]
                                 transmit one payload and report ACK/NACK
  listen [--seconds N]           print received data until Ctrl+C / N s
  ping [--count N] [--interval MS] [--size N] [--to EUI]
                                 send numbered packets, report delivery stats
  raw <hex>                      write raw bytes, print frames for 1.5 s

Examples:
  tarang_cli info
  tarang_cli set data_rate="SF9 / BW125" pan_id=1234 power=20
  tarang_cli set role=ROOT
  tarang_cli send "hello" --to 3C:C1:F6:05:00:00:00:02
  tarang_cli raw "2B 05 02 00 00 0B"
)";

/// Prints raw traffic when --verbose is given.
class TraceListener : public DeviceListener {
 public:
  void on_bytes_sent(const Bytes& b) override { std::cerr << "  >> " << to_hex(b) << "\n"; }
  void on_frame_received(const Frame& f) override {
    std::cerr << "  << " << to_hex(f.encode()) << "  (" << to_string(f.type()) << ")\n";
  }
  void on_bytes_discarded(const Bytes& b) override { std::cerr << "  ?? dropped " << to_hex(b) << "\n"; }
};

/// Prints received data and unexpected frames.
class PrintListener : public DeviceListener {
 public:
  void on_data_received(const RxPacket& p) override {
    std::ostringstream line;
    line << clock_time(p.time) << "  RX" << (p.multicast ? "(mc)" : "") << " from " << (p.source ? p.source->to_string() : std::string("peer")) << "  ["
         << p.data.size() << " B] " << to_hex(p.data);
    if (is_printable(p.data)) line << "  \"" << std::string(p.data.begin(), p.data.end()) << "\"";
    std::cout << line.str() << std::endl;
    ++received;
  }
  void on_unsolicited_frame(const Frame& f) override {
    std::cout << clock_time(std::chrono::system_clock::now()) << "  " << to_string(f.type()) << "  "
              << to_hex(f.encode()) << std::endl;
  }
  void on_connection_changed(bool connected, const std::string& reason) override {
    if (!connected && reason != "disconnected") std::cerr << "link down: " << reason << std::endl;
  }
  void on_module_started() override {
    std::cout << clock_time(std::chrono::system_clock::now()) << "  module booted (TarangNetStart)" << std::endl;
  }
  std::atomic<int> received{0};
};

struct Options {
  std::string port = "/dev/ttyUSB0";
  int baud = 9600;
  bool auto_baud = true;
  bool sim = false;
  bool verbose = false;
  std::string log_dir;
  std::vector<std::string> args;
};

Options parse_options(int argc, char** argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto value = [&]() -> std::string {
      if (i + 1 >= argc) throw std::invalid_argument(a + " needs a value");
      return argv[++i];
    };
    if (a == "-h" || a == "--help") {
      std::cout << kUsage;
      std::exit(EXIT_SUCCESS);
    } else if (a == "-p" || a == "--port") {
      o.port = value();
    } else if (a == "-b" || a == "--baud") {
      o.baud = std::stoi(value());
    } else if (a == "--no-auto-baud") {
      o.auto_baud = false;
    } else if (a == "--sim") {
      o.sim = true;
    } else if (a == "-v" || a == "--verbose") {
      o.verbose = true;
    } else if (a == "--log-dir") {
      o.log_dir = value();
    } else {
      o.args.push_back(a);
    }
  }
  if (o.args.empty()) throw std::invalid_argument("no command given (see --help)");
  return o;
}

/// Extracts "--flag value" from args; returns empty if absent.
std::string take_flag(std::vector<std::string>& args, const std::string& flag) {
  for (auto it = args.begin(); it != args.end(); ++it) {
    if (*it == flag) {
      if (it + 1 == args.end()) throw std::invalid_argument(flag + " needs a value");
      std::string v = *(it + 1);
      args.erase(it, it + 2);
      return v;
    }
  }
  return {};
}

bool take_switch(std::vector<std::string>& args, const std::string& flag) {
  for (auto it = args.begin(); it != args.end(); ++it) {
    if (*it == flag) {
      args.erase(it);
      return true;
    }
  }
  return false;
}

void print_config(const ModuleConfig& config) {
  for (const auto* spec : config_params()) {
    const auto value = config.find(spec->id);
    std::cout << "  " << std::left << std::setw(24) << spec->name << std::setw(12) << spec->key
              << (value ? spec->format(*value) : "?") << "\n";
  }
}

void cmd_params() {
  for (const auto& spec : all_params()) {
    std::cout << spec.key << "  (" << command_label(spec.id) << ", "
              << (spec.kind == ValueKind::Action ? "action" : spec.writable ? "R/W" : "R") << ")  " << spec.name
              << "\n    " << spec.summary << "\n";
    if (!spec.help.empty()) std::cout << "    " << spec.help << "\n";
    if (spec.is_config() && spec.kind == ValueKind::Enum) {
      for (const auto& o : spec.options) {
        std::cout << "      0x" << to_hex(static_cast<std::uint8_t>(o.value)) << "  " << o.label
                  << (o.value == spec.default_value ? "  (default)" : "") << "\n";
      }
    } else if (spec.is_config()) {
      std::cout << "      range " << spec.format(spec.min_value) << " .. " << spec.format(spec.max_value)
                << ", default " << spec.format(spec.default_value) << "\n";
    }
    std::cout << "\n";
  }
}

void cmd_info(TarangDevice& device) {
  const auto info = device.read_info();
  std::cout << "Port              " << device.port_name() << " @ " << device.baud_rate() << " bps\n"
            << "Firmware          " << info.firmware_version << "\n"
            << "Hardware          " << info.hardware_version << "\n"
            << "EUI               " << info.eui.to_string() << "\n"
            << "Configuration:\n";
  print_config(device.read_config());
  try {
    const auto q = device.read_link_quality();
    std::cout << "Last packet       \"" << q.raw << "\"";
    if (!q.valid()) {
      std::cout << "  (no packet received yet)";
    } else {
      std::cout << "  RSSI " << *q.rssi_dbm << " dBm";
      if (q.snr_db) std::cout << "  SNR " << *q.snr_db << " dB";
    }
    std::cout << "\n";
  } catch (const Error& e) {
    std::cout << "Last packet       (unavailable: " << e.what() << ")\n";
  }
}

void cmd_get(TarangDevice& device, const std::vector<std::string>& args) {
  if (args.size() != 2) throw std::invalid_argument("usage: get <param>");
  const auto* spec = find_param(args[1]);
  if (!spec || !spec->readable) throw std::invalid_argument("unknown or unreadable parameter '" + args[1] + "'");
  const auto raw = device.read_raw(spec->id);
  std::cout << spec->key << " = ";
  switch (spec->kind) {
    case ValueKind::Eui: std::cout << Eui::from_bytes(raw).to_string(); break;
    case ValueKind::Ascii:
    case ValueKind::LinkQuality: std::cout << '"' << std::string(raw.begin(), raw.end()) << '"'; break;
    default: std::cout << spec->format(spec->decode(raw));
  }
  std::cout << "   [raw " << to_hex(raw) << "]\n";
}

void cmd_set(TarangDevice& device, std::vector<std::string> args) {
  const bool no_save = take_switch(args, "--no-save");
  if (args.size() < 2) throw std::invalid_argument("usage: set <param>=<value>... [--no-save]");
  const auto current = device.read_config();
  auto desired = current;
  for (std::size_t i = 1; i < args.size(); ++i) {
    const auto eq = args[i].find('=');
    if (eq == std::string::npos) throw std::invalid_argument("expected <param>=<value>, got '" + args[i] + "'");
    const auto* spec = find_param(args[i].substr(0, eq));
    if (!spec || !spec->is_config()) {
      throw std::invalid_argument("'" + args[i].substr(0, eq) + "' is not a writable parameter (see 'params')");
    }
    desired.set(spec->id, spec->parse(args[i].substr(eq + 1)));
  }
  const auto changes = desired.diff(current);
  if (changes.empty()) {
    std::cout << "Nothing to change.\n";
    return;
  }
  if (no_save) {
    for (const auto id : changes) {
      device.write_value(id, desired.get(id));
      std::cout << "wrote " << spec_for(id).key << " = " << spec_for(id).format(desired.get(id))
                << " (volatile; not saved)\n";
    }
    return;
  }
  const auto result = device.apply(desired, current, [](const std::string& m) { std::cout << m << "\n"; });
  print_config(result.verified);
  if (!result.ok()) {
    std::string bad;
    for (const auto id : result.mismatched) bad += " " + spec_for(id).key;
    throw ProtocolError("read-back differs for:" + bad);
  }
  std::cout << "OK: " << result.written.size() << " parameter(s) saved and verified.\n";
}

void cmd_send(TarangDevice& device, std::vector<std::string> args) {
  const bool hex = take_switch(args, "--hex");
  const auto to = take_flag(args, "--to");
  const auto timeout_text = take_flag(args, "--timeout");
  if (args.size() != 2) throw std::invalid_argument("usage: send <text> [--hex] [--to EUI] [--timeout MS]");
  const Bytes payload = hex ? parse_hex(args[1]) : Bytes(args[1].begin(), args[1].end());
  const auto config = device.read_config();
  std::optional<Eui> destination;
  if (!to.empty()) destination = Eui::parse(to);
  if (config.role() == Role::Root && !destination) {
    throw std::invalid_argument("module is ROOT: give a destination with --to EUI");
  }
  if (config.role() == Role::Slave && destination) {
    std::cerr << "warning: module is SLAVE; sending a ROOT frame anyway as requested\n";
  }
  const auto timeout = timeout_text.empty()
                           ? recommended_send_timeout(config.data_rate(), payload.size(), config.confirm_messages())
                           : milliseconds(std::stoi(timeout_text));
  const auto result =
      device.send(payload, destination, SendOptions{timeout, expects_send_status(config.confirm_messages(), destination)});
  std::cout << "TX [" << payload.size() << " B] -> " << to_string(result.outcome);
  if (result.status_code) std::cout << " (status 0x" << to_hex(*result.status_code) << ")";
  std::cout << " after " << result.latency.count() << " ms";
  if (result.outcome == SendResult::Outcome::Timeout && config.confirm_messages()) {
    std::cout << " - not acknowledged by the receiver";
  } else if (result.outcome != SendResult::Outcome::Sent) {
    std::cout << (config.confirm_messages() ? " (receiver-acknowledged)" : " (local transmit status)");
  } else {
    std::cout << " (broadcast: no status with Confirm enabled)";
  }
  std::cout << "\n";
  std::this_thread::sleep_for(milliseconds(300));  // let any immediate reply print
  if (!result.ok()) throw Error("transmission " + to_string(result.outcome));
}

void cmd_listen(std::vector<std::string> args, PrintListener& printer) {
  const auto seconds_text = take_flag(args, "--seconds");
  const auto limit = seconds_text.empty() ? 0 : std::stoi(seconds_text);
  std::cout << "Listening" << (limit ? " for " + std::to_string(limit) + " s" : " (Ctrl+C to stop)") << "...\n";
  const auto start = steady_clock::now();
  while (!g_interrupted && (limit == 0 || steady_clock::now() - start < seconds(limit))) {
    std::this_thread::sleep_for(milliseconds(100));
  }
  std::cout << printer.received << " packet(s) received.\n";
}

void cmd_ping(TarangDevice& device, std::vector<std::string> args) {
  const auto count_text = take_flag(args, "--count");
  const auto interval_text = take_flag(args, "--interval");
  const auto size_text = take_flag(args, "--size");
  const auto to = take_flag(args, "--to");
  const int count = count_text.empty() ? 10 : std::stoi(count_text);
  const int interval = interval_text.empty() ? 1000 : std::stoi(interval_text);
  const std::size_t size = size_text.empty() ? 16 : static_cast<std::size_t>(std::stoi(size_text));
  const auto config = device.read_config();
  std::optional<Eui> destination;
  if (!to.empty()) destination = Eui::parse(to);
  if (config.role() == Role::Root && !destination) throw std::invalid_argument("module is ROOT: use --to EUI");

  // "lost" = no status at all (a confirmed unicast that was not acknowledged).
  int ack = 0, nack = 0, lost = 0;
  long long total_ms = 0;
  for (int i = 1; i <= count && !g_interrupted; ++i) {
    std::string text = "PING " + std::to_string(i) + " ";
    while (text.size() < size) text.push_back(static_cast<char>('a' + text.size() % 26));
    text.resize(size);
    const Bytes payload(text.begin(), text.end());
    const auto timeout = recommended_send_timeout(config.data_rate(), payload.size(), config.confirm_messages());
    const auto r = device.send(payload, destination,
                               SendOptions{timeout, expects_send_status(config.confirm_messages(), destination)});
    if (r.ok()) {
      ++ack;
      total_ms += r.latency.count();
    } else if (r.outcome == SendResult::Outcome::Nack) {
      ++nack;
    } else {
      ++lost;
    }
    std::cout << "#" << i << "  " << to_string(r.outcome) << "  " << r.latency.count() << " ms\n";
    if (i < count) std::this_thread::sleep_for(milliseconds(interval));
  }
  const int sent = ack + nack + lost;
  std::cout << "\n" << sent << " sent, " << ack << " ACK, " << nack << " NACK, " << lost << " timeout";
  if (sent) std::cout << "  (" << (100 * ack / sent) << "% success";
  if (ack) std::cout << ", avg " << total_ms / ack << " ms";
  if (sent) std::cout << ")";
  std::cout << "\n";
}

void cmd_raw(TarangDevice& device, const std::vector<std::string>& args) {
  if (args.size() < 2) throw std::invalid_argument("usage: raw <hex bytes>");
  std::string joined;
  for (std::size_t i = 1; i < args.size(); ++i) joined += args[i] + " ";
  device.send_raw(parse_hex(joined));
  std::this_thread::sleep_for(milliseconds(1500));
}

}  // namespace

int main(int argc, char** argv) {
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  try {
    auto options = parse_options(argc, argv);
    auto& args = options.args;
    const auto& command = args[0];

    if (command == "ports") {
      for (const auto& p : SerialPort::list_ports()) std::cout << p << "\n";
      return EXIT_SUCCESS;
    }
    if (command == "params") {
      cmd_params();
      return EXIT_SUCCESS;
    }

    std::unique_ptr<Transport> transport;
    if (options.sim) {
      transport = std::make_unique<SimulatedTransport>();
    } else {
      transport = std::make_unique<SerialPort>(options.port, options.baud);
    }
    TarangDevice device(std::move(transport));
    auto printer = std::make_shared<PrintListener>();
    if (options.verbose) device.add_listener(std::make_shared<TraceListener>());
    if (!options.log_dir.empty()) device.add_listener(std::make_shared<FileLogger>(options.log_dir));
    device.add_listener(printer);

    const int baud = device.connect(options.auto_baud);
    if (baud != options.baud) std::cerr << "note: module answered at " << baud << " bps\n";

    if (command == "info") {
      cmd_info(device);
    } else if (command == "get") {
      cmd_get(device, args);
    } else if (command == "set") {
      cmd_set(device, args);
    } else if (command == "save") {
      device.flash_write();
      std::cout << "Saved to flash.\n";
    } else if (command == "restart") {
      device.restart();
      std::cout << "Restarted.\n";
    } else if (command == "factory-reset") {
      if (!take_switch(args, "--yes")) throw std::invalid_argument("factory-reset erases the configuration; add --yes");
      print_config(device.factory_reset([](const std::string& m) { std::cout << m << "\n"; }));
    } else if (command == "send") {
      cmd_send(device, args);
    } else if (command == "listen") {
      cmd_listen(args, *printer);
    } else if (command == "ping") {
      cmd_ping(device, args);
    } else if (command == "raw") {
      cmd_raw(device, args);
    } else {
      throw std::invalid_argument("unknown command '" + command + "' (see --help)");
    }
    device.remove_listener(printer);  // a normal disconnect is not a "link down"
    device.disconnect();
    return EXIT_SUCCESS;
  } catch (const std::invalid_argument& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 2;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return EXIT_FAILURE;
  }
}
