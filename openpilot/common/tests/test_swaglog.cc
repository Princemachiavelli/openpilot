#include <cstdlib>
#include <cstring>
#include <string>

#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

#include "common/hardware/hw.h"
#include "common/swaglog.h"
#include "common/tests/native_test.h"
#include "nlohmann/json.hpp"

void test_swaglog() {
  setenv("MANAGER_DAEMON", "swaglog_test", 1);
  setenv("DONGLE_ID", "test_dongle_id", 1);
  setenv("CLEAN", "1", 1);

  const std::string path = Path::swaglog_ipc();
  unlink(path.c_str());
  int sock = socket(AF_UNIX, SOCK_DGRAM, 0);
  CHECK(sock >= 0);
  struct timeval timeout = {.tv_sec = 5, .tv_usec = 0};
  CHECK(setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
  struct sockaddr_un addr = {.sun_family = AF_UNIX};
  strncpy(addr.sun_path, path.c_str(), sizeof(addr.sun_path) - 1);
  CHECK(bind(sock, (struct sockaddr*)&addr, sizeof(addr)) == 0);

  LOGD("native-cpp-log");

  char buffer[4096] = {};
  const int size = recv(sock, buffer, sizeof(buffer), 0);
  CHECK(size > 1);
  CHECK(buffer[0] == CLOUDLOG_DEBUG);
  const auto message = nlohmann::json::parse(std::string(buffer + 1, size - 1), nullptr, false);
  CHECK(!message.is_discarded());
  CHECK(message.value("levelnum", -1) == CLOUDLOG_DEBUG);
  CHECK(message.value("msg", std::string()) == "native-cpp-log");
  CHECK(message.value("funcname", std::string()) == "test_swaglog");
  CHECK(message.value("filename", std::string()).find("test_swaglog.cc") != std::string::npos);
  CHECK(message["ctx"].value("daemon", std::string()) == "swaglog_test");
  CHECK(message["ctx"].value("dongle_id", std::string()) == "test_dongle_id");
  CHECK(message["ctx"].value("dirty", true) == false);

  CHECK(close(sock) == 0);
  CHECK(unlink(path.c_str()) == 0);
}

int main() {
  return run_native_test(test_swaglog);
}
