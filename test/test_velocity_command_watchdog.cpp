// Copyright (c) 2021, Davide
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <iostream>
#include <limits>
#include <stdexcept>

#include "rtde_controller/velocity_command_watchdog.h"

namespace
{
void require(bool condition, const char *message)
{
  if (!condition) {throw std::runtime_error(message);}
}
void invalid(double timeout, double rate)
{
  try {
    VelocityCommandWatchdog watchdog(timeout, rate);
    (void)watchdog;
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("Invalid timing configuration accepted");
}
}  // namespace

int main()
{
  using namespace std::chrono_literals;
  try {
    const VelocityCommandWatchdog::Clock::time_point t{};
    VelocityCommandWatchdog watchdog;
    require(!watchdog.armed(), "Startup must wait for a successful command");
    require(watchdog.commandAge(t + 10s)==0., "Unarmed command age must be unavailable/zero");
    require(!watchdog.expired(t + 10s, true), "Idle startup must not time out");
    watchdog.successfulCommand(t);
    require(watchdog.armed(), "Successful speed command must arm watchdog");
    require(!watchdog.expired(t + 49ms, true), "Bounded command gap rejected");
    require(std::abs(watchdog.commandAge(t + 49ms)-.049)<1e-12,
            "Reported command gap must be measured, not the configured limit");
    require(watchdog.expired(t + 50ms, true), "Timeout boundary must expire");
    require(watchdog.expired(t + 80ms, true), "Late arrival must see old expired timestamp first");
    require(!watchdog.expired(t + 80ms, false), "Position/trajectory/freedrive must be exempt");
    watchdog.reset();
    require(watchdog.commandAge(t + 80ms)==0., "Reset must clear reported command age");
    require(!watchdog.armed() && !watchdog.expired(t + 10s, true),
                "Gate handoff reset must disarm watchdog");
    watchdog.successfulCommand(t + 10s);
    watchdog.successfulCommand(t + 10s + 30ms);
    require(!watchdog.expired(t + 10s + 79ms, true), "Successful commands must renew timeout");
    require(watchdog.expired(t + 10s + 80ms, true), "Renewed deadline failed");

    VelocityCommandWatchdog slow(0.02, 50.0);
    slow.successfulCommand(t);
    require(!slow.expired(t + 19ms, true) && slow.expired(t + 20ms, true),
                "Supported lower-rate timeout inconsistent");
    invalid(0.001, 500.0);
    invalid(0.0, 500.0);
    invalid(-0.1, 500.0);
    invalid(1.01, 500.0);
    invalid(std::numeric_limits<double>::quiet_NaN(), 500.0);
    invalid(std::numeric_limits<double>::infinity(), 500.0);
    invalid(0.05, 0.0);
    invalid(0.05, -500.0);
    invalid(0.05, std::numeric_limits<double>::quiet_NaN());
    invalid(0.05, std::numeric_limits<double>::infinity());
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
