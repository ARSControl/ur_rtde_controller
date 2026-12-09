#include "rtde_controller/host_velocity_identity.h"
#include "rtde_controller/velocity_command_watchdog.h"
#include <cstdlib>
#include <iostream>
#include <limits>

#define CHECK(x) do { if (!(x)) { std::cerr << #x << '\n'; return EXIT_FAILURE; } } while (false)

int main() {
  using Message = arspain_interfaces::msg::IdentifiedJointVelocity;
  HostVelocityIdentity owner("host");
  Message command;
  command.schema_version = 1;
  command.controller_session = "controller-A";
  command.clock_id = "host";
  command.mode = "FREE";
  command.mode_epoch = 0; // Initial unarmed/admittance-only FREE is valid.
  command.sequence = command.cycle_id = 1;
  command.publication_begin_ns = 100;
  command.velocity.fill(0.1);
  CHECK(owner.accept(command, 101, 50) == nullptr);
  CHECK(owner.identified() && !owner.legacy());
  CHECK(owner.accept(command, 102, 50) != nullptr); // Duplicate never renews.
  command.sequence = command.cycle_id = 2;
  command.publication_begin_ns = 102;
  CHECK(owner.accept(command, 103, 50) == nullptr); // Identical velocity, distinct identity.
  command.mode = "ON_PATH";
  command.sequence = command.cycle_id = 3;
  CHECK(owner.accept(command, 104, 50) != nullptr); // Mode change needs a new epoch.
  command.mode_epoch = 1;
  CHECK(owner.accept(command, 104, 50) == nullptr);
  command.controller_session = "controller-B";
  command.sequence = command.cycle_id = 4;
  CHECK(owner.accept(command, 105, 50) != nullptr); // No takeover while gate is open.
  owner.reopen(200);
  CHECK(owner.accept(command, 201, 50) != nullptr); // Undelivered pre-resume message.
  command.publication_begin_ns = 200;
  CHECK(owner.accept(command, 201, 50) != nullptr); // Same-tick resume is excluded.
  command.publication_begin_ns = 201;
  CHECK(owner.accept(command, 200, 50) != nullptr); // Future host timestamp.
  CHECK(owner.accept(command, 251, 50) != nullptr); // Expired command.
  command.clock_id = "other-host";
  CHECK(owner.accept(command, 202, 50) != nullptr);
  command.clock_id = "host";
  command.velocity[2] = std::numeric_limits<double>::quiet_NaN();
  CHECK(owner.accept(command, 202, 50) != nullptr);
  command.velocity[2] = 0.1;
  CHECK(owner.accept(command, 202, 50) == nullptr);
  owner.reopen(300);
  CHECK(owner.legacy());
  command.publication_begin_ns = 301;
  CHECK(owner.accept(command, 302, 50) != nullptr);
  VelocityCommandWatchdog watchdog(0.05, 500.0);
  const auto begin = VelocityCommandWatchdog::Clock::time_point{};
  CHECK(!watchdog.expiredDuringCall(begin, begin + std::chrono::milliseconds(49)));
  CHECK(watchdog.expiredDuringCall(begin, begin + std::chrono::milliseconds(50)));
  watchdog.successfulCommand(begin);
  CHECK(watchdog.expiredDuringCall(begin + std::chrono::milliseconds(49),
                                  begin + std::chrono::milliseconds(51)));
  CHECK(watchdog.expiredDuringCall(begin + std::chrono::milliseconds(2), begin));
  return EXIT_SUCCESS;
}
