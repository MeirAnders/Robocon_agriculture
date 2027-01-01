#include <iostream>
#include <ctime>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#ifdef CLOCK_MONOTONIC
#undef CLOCK_MONOTONIC
#endif
#define CLOCK_MONOTONIC 1
namespace stub {
static int us;
struct timeval { std::int64_t tv_sec, tv_usec; };
struct timespec { std::int64_t tv_sec, tv_nsec; };
void gettimeofday(timeval* p, void*) { *p={1798544000,us}; }
void clock_gettime(int, timespec* p) { *p={12345,987654000}; }
namespace old {
inline time_t get_epoch_time_shift_us()
{
  struct timeval epoch_time;
  struct timespec monotonic_time;

  gettimeofday(&epoch_time, NULL);
  clock_gettime(CLOCK_MONOTONIC, &monotonic_time);

  const int64_t uptime_us =
    monotonic_time.tv_sec * 1000000 + static_cast<int64_t>(
    std::round(monotonic_time.tv_nsec / 1000.0));
  const int64_t epoch_us =
    epoch_time.tv_sec * 1000000 + epoch_time.tv_usec / 1000.0;

  return static_cast<time_t>(epoch_us - uptime_us);
}

/// @brief Calculate image timestamp from buffer time and epoch time shift.
/// In this, the buffer time is first converted into microseconds before the epoch time shift,
/// which is to be given in microseconds is added to it. Afterwards it is split into seconds
/// and nanoseconds for the image timestamp.
inline timespec calc_img_timestamp(const timeval & buffer_time, const time_t & epoch_time_shift_us)
{
  timespec img_timestamp;

  int64_t buffer_time_us = (buffer_time.tv_sec * 1000000) + buffer_time.tv_usec;
  buffer_time_us += epoch_time_shift_us;

  img_timestamp.tv_sec = (buffer_time_us / 1000000);
  img_timestamp.tv_nsec = (buffer_time_us % 1000000) * 1000;

  return img_timestamp;
}

}
namespace fixed {
inline time_t get_epoch_time_shift_us()
{
  struct timeval epoch_time;
  struct timespec monotonic_time;

  gettimeofday(&epoch_time, NULL);
  clock_gettime(CLOCK_MONOTONIC, &monotonic_time);

  const int64_t uptime_us =
    monotonic_time.tv_sec * 1000000 + static_cast<int64_t>(
    std::round(monotonic_time.tv_nsec / 1000.0));
  const int64_t epoch_us =
    epoch_time.tv_sec * 1000000 + epoch_time.tv_usec;

  return static_cast<time_t>(epoch_us - uptime_us);
}

/// @brief Calculate image timestamp from buffer time and epoch time shift.
/// In this, the buffer time is first converted into microseconds before the epoch time shift,
/// which is to be given in microseconds is added to it. Afterwards it is split into seconds
/// and nanoseconds for the image timestamp.
inline timespec calc_img_timestamp(const timeval & buffer_time, const time_t & epoch_time_shift_us)
{
  timespec img_timestamp;

  int64_t buffer_time_us = (buffer_time.tv_sec * 1000000) + buffer_time.tv_usec;
  buffer_time_us += epoch_time_shift_us;

  img_timestamp.tv_sec = (buffer_time_us / 1000000);
  img_timestamp.tv_nsec = (buffer_time_us % 1000000) * 1000;

  return img_timestamp;
}


}
}
int main(){
  long long worst=0;
  for(stub::us=0;stub::us<1000000;++stub::us){
    std::int64_t want=(1798544000LL-12345)*1000000LL+stub::us-987654;
    auto a=stub::old::get_epoch_time_shift_us();
    auto b=stub::fixed::get_epoch_time_shift_us();
    // The faulty mixed double conversion can round up by one microsecond.
    if(b!=want || (want-a > stub::us-stub::us/1000) ||
       (want-a < stub::us-stub::us/1000-1)) return 1;
    if(want-a>worst) worst=want-a;
    auto t=stub::fixed::calc_img_timestamp(stub::timeval{12345,987654},b);
    if(t.tv_sec!=1798544000LL || t.tv_nsec!=1000LL*stub::us) return 2;
  }
  std::cout<<"PASS 1,000,000 mocked startup phases. Maximum old error "<<worst<<" us. Fixed error 0 us for these inputs.\n";
  return 0;
}
