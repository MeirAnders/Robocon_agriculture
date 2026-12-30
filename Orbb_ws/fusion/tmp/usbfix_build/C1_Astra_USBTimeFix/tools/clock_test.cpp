// Standalone smoke test of the installed header. No device is opened.
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <time.h>
#include <usb_cam/utils.hpp>

static std::int64_t micros(clockid_t id)
{
  timespec t{};
  if (clock_gettime(id, &t) != 0) std::exit(3);
  return static_cast<std::int64_t>(t.tv_sec) * 1000000 + t.tv_nsec / 1000;
}

int main()
{
  // A fixed near-boundary input tests the carry through a second.
  const timeval frame{17, 999998};
  const auto stamp = usb_cam::utils::calc_img_timestamp(frame, 1000007);
  if (stamp.tv_sec != 19 || stamp.tv_nsec != 5000) return 4;
  // Use paired clock reads to include VM scheduling time in the bounds.
  for (int i = 0; i < 6; ++i) {
    const auto lo = micros(CLOCK_REALTIME);
    const auto shift = usb_cam::utils::get_epoch_time_shift_us();
    const auto m = micros(CLOCK_MONOTONIC);
    const auto hi = micros(CLOCK_REALTIME);
    if (hi < lo || hi - lo > 5000) continue;
    if (shift + m < lo - 5 || shift + m > hi + 5) {
      std::cerr << "Clock conversion mismatch, microseconds: " << shift + m - lo << "\n";
      return 5;
    }
    std::cout << "Clock conversion and rollover: PASS\n";
    return 0;
  }
  std::cerr << "Clock read was interrupted repeatedly. Retry when the VM is idle.\n";
  return 6;
}
