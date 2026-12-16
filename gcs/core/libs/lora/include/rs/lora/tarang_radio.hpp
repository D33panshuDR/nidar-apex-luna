#pragma once
/// @file tarang_radio.hpp
/// @brief TarangRadio on any tarang byte transport (tests use tarang's module simulator). Production code uses
/// make_tarang_radio(sched, port, ...) from radio.hpp, which opens a serial port.

#include <functional>
#include <memory>

#include <tarang/transport.hpp>

#include "rs/lora/radio.hpp"

namespace rs::lora {

/// Opens a fresh transport for every (re)connection.
using TransportFactory = std::function<std::unique_ptr<tarang::Transport>()>;

/// @param name shown in logs and status (the port path)
std::unique_ptr<ILoraRadio> make_tarang_radio(IScheduler& sched, TransportFactory transport, std::string name,
                                              std::map<std::string, std::string> settings, std::shared_ptr<ILogger> log);

}  // namespace rs::lora
