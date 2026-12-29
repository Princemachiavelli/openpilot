#include "tools/cabana/routes.h"

#include <chrono>
#include <cstdlib>
#include <ctime>
#include <thread>

#include "nlohmann/json.hpp"
#include "tools/replay/py_tools.h"

namespace routes {

std::pair<bool, int> checkApiResponse(const std::string &result) {
  if (result.empty()) return {false, 500};
  auto doc = nlohmann::json::parse(result, nullptr, false);
  if (doc.is_discarded()) return {false, 500};
  if (doc.is_object() && doc.contains("error") && doc["error"].is_string()) {
    return {false, doc["error"].get<std::string>() == "unauthorized" ? 401 : 500};
  }
  return {true, 0};
}

int64_t nowUnixMs() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

int64_t parseIsoToUnixMs(const std::string &s) {
  std::string bytes = s;
  if (!bytes.empty() && (bytes.back() == 'Z' || bytes.back() == 'z')) bytes.pop_back();
  int millis = 0;
  auto dot = bytes.find('.');
  if (dot != std::string::npos) {
    std::string frac = bytes.substr(dot + 1);
    bytes = bytes.substr(0, dot);
    while (frac.size() < 3) frac.push_back('0');
    millis = std::atoi(frac.substr(0, 3).c_str());
  }
  std::tm tm{};
  const char *ret = strptime(bytes.c_str(), "%Y-%m-%dT%H:%M:%S", &tm);
  if (!ret) ret = strptime(bytes.c_str(), "%Y-%m-%d %H:%M:%S", &tm);
  if (!ret) return 0;
  time_t secs = timegm(&tm);
  if (secs == static_cast<time_t>(-1)) return 0;
  return static_cast<int64_t>(secs) * 1000 + millis;
}

std::string formatUnixMs(int64_t ms) {
  time_t secs = static_cast<time_t>(ms / 1000);
  std::tm tm{};
  localtime_r(&secs, &tm);
  char buf[64];
  std::strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm);
  return buf;
}

std::vector<DeviceInfo> parseDevices(const std::string &json) {
  std::vector<DeviceInfo> devices;
  auto doc = nlohmann::json::parse(json, nullptr, false);
  if (!doc.is_discarded() && doc.is_array()) {
    for (const auto &device : doc) {
      if (device.is_object()) {
        devices.push_back({device.value("dongle_id", std::string())});
      }
    }
  }
  return devices;
}

std::vector<RouteInfo> parseRoutes(const std::string &json, bool preserved) {
  std::vector<RouteInfo> items;
  auto doc = nlohmann::json::parse(json, nullptr, false);
  if (!doc.is_discarded() && doc.is_array()) {
    for (const auto &route : doc) {
      if (!route.is_object()) continue;
      RouteInfo info;
      info.name = route.value("fullname", std::string());
      if (preserved) {
        info.start_ms = parseIsoToUnixMs(route.value("start_time", std::string()));
        info.end_ms = parseIsoToUnixMs(route.value("end_time", std::string()));
      } else {
        info.start_ms = static_cast<int64_t>(route.value("start_time_utc_millis", 0.0));
        info.end_ms = static_cast<int64_t>(route.value("end_time_utc_millis", 0.0));
      }
      items.push_back(std::move(info));
    }
  }
  return items;
}

void fetchDevices(DevicesCallback callback) {
  std::thread([callback = std::move(callback)]() {
    std::string result = PyTools::getDevices();
    auto [success, error_code] = checkApiResponse(result);
    callback(success ? parseDevices(result) : std::vector<DeviceInfo>{}, success, error_code);
  }).detach();
}

void fetchRoutes(const std::string &dongle_id, int period_days, RoutesCallback callback) {
  const bool preserved = period_days == -1;
  int64_t start_ms = 0, end_ms = 0;
  if (!preserved) {
    end_ms = nowUnixMs();
    start_ms = end_ms - static_cast<int64_t>(period_days) * 24LL * 60LL * 60LL * 1000LL;
  }

  std::thread([dongle_id, start_ms, end_ms, preserved, callback = std::move(callback)]() {
    std::string result = PyTools::getDeviceRoutes(dongle_id, start_ms, end_ms, preserved);
    auto [success, error_code] = checkApiResponse(result);
    callback(success ? parseRoutes(result, preserved) : std::vector<RouteInfo>{}, success, error_code);
  }).detach();
}

}  // namespace routes
