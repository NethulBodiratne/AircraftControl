// aircraft-vio: the Pi Zero 2 W program. See docs/vio.md.
//   aircraft-vio [-c /etc/aircraft-vio.conf] [--uart /dev/ttyX]
#include <csignal>
#include <malloc.h>
#include <cstdio>
#include <cstring>
#include <string>

#include "app.h"

namespace {
vio::App* gApp = nullptr;
void onSignal(int) {
  if (gApp) gApp->stop();
}
}  // namespace

int main(int argc, char** argv) {
  std::string confPath = "/etc/aircraft-vio.conf";
  std::string uart;
  for (int i = 1; i < argc; ++i) {
    if ((!std::strcmp(argv[i], "-c") || !std::strcmp(argv[i], "--config")) && i + 1 < argc) confPath = argv[++i];
    else if (!std::strcmp(argv[i], "--uart") && i + 1 < argc) uart = argv[++i];
    else {
      std::fprintf(stderr, "usage: %s [-c config] [--uart device]\n", argv[0]);
      return 2;
    }
  }
  // Fixed heap behaviour: blocks up to 4 MB come from the heap and freed
  // memory stays with the program, so frame-sized buffers (here and inside
  // Basalt) never go back and forth to the kernel with page faults.
  mallopt(M_MMAP_THRESHOLD, 4 << 20);
  mallopt(M_TRIM_THRESHOLD, 32 << 20);
  vio::Config cfg;
  std::string err;
  if (!cfg.load(confPath, &err)) std::fprintf(stderr, "[vio] %s; using defaults\n", err.c_str());
  if (!uart.empty()) cfg.uart = uart;
  vio::App app(cfg);
  if (!app.open(&err)) {
    std::fprintf(stderr, "[vio] %s\n", err.c_str());
    return 1;
  }
  gApp = &app;
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  app.loop();
  return 0;
}
