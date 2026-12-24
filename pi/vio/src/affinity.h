// affinity.h - Keeps threads on fixed cores (Pi Zero 2 W: 4 x Cortex-A53).
// Threads inherit the creating thread's cores, so pinning the caller just
// before a library starts its threads places those threads too.
#pragma once
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <initializer_list>

namespace vio {

inline int onlineCores() {
  const long n = sysconf(_SC_NPROCESSORS_ONLN);
  return n > 0 ? static_cast<int>(n) : 1;
}

// Pins the calling thread; false (and no change) if a core does not exist.
inline bool pinThisThread(std::initializer_list<int> cores) {
  cpu_set_t set;
  CPU_ZERO(&set);
  const int n = onlineCores();
  for (int c : cores) {
    if (c >= n) return false;
    CPU_SET(c, &set);
  }
  return pthread_setaffinity_np(pthread_self(), sizeof(set), &set) == 0;
}

inline void unpinThisThread() {
  cpu_set_t set;
  CPU_ZERO(&set);
  for (int c = 0; c < onlineCores(); ++c) CPU_SET(c, &set);
  pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
}

// The calling thread runs behind the others on the same cores.
inline void lowerThisThread() { setpriority(PRIO_PROCESS, static_cast<id_t>(syscall(SYS_gettid)), 10); }

}  // namespace vio
