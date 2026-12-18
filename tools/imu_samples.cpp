// Decode a recorded session only. No USB devices are opened.
// Usage: imu_samples capture.lhraw profiles.json|- SERIAL... > samples.csv
#include <cstdio>
#include <fstream>
#include "lh/input_sink.hpp"
#include "openvr/imu_fallback.hpp"
#include "raw_capture.hpp"
#include "usb_transport.hpp"

struct Samples final : lh::InputSinkBase {
  double host = 0;
  lh::openvr::ImuFallback filters;
  Samples(const std::vector<std::string>& ids, std::map<std::string, imu::GyroProfile> profiles)
      : filters(ids, std::move(profiles)) {}

  void OnImu(const lh::DeviceId& id, const lh::ImuSample& sample) override {
    filters.Observe(id, sample, false, host);
    auto o = filters.Read(id, host);
    if (!o) return;
    const auto& q = o->attitude;
    const auto& a = o->acceleration;
    std::printf("%s,%.12f,%.12f,%d,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g\n",
                id.c_str(), host, o->time, int(o->ready), q.w(), q.x(), q.y(), q.z(),
                a[0], a[1], a[2], o->spin);
  }
};

int main(int argc, char** argv) try {
  if (argc < 4) {
    std::fprintf(stderr, "usage: imu_samples capture.lhraw profiles.json|- SERIAL...\n");
    return 2;
  }
  lh::usb::RawCaptureReader reader;
  if (!reader.Open(argv[1])) throw std::runtime_error("cannot open capture");
  std::map<std::string, imu::GyroProfile> profiles;
  if (std::string(argv[2]) != "-") {
    std::ifstream file(argv[2]);
    profiles = imu::ReadProfiles(file);
  }
  Samples sink(std::vector<std::string>(argv+3, argv+argc), std::move(profiles));
  lh::usb::ReportDecoder decoder(&sink);
  if (!reader.ReadAll([&](const auto& ep) { decoder.AddEndpoint(ep); },
                      [&](const auto& report) {
                        sink.host = report.hostTime;
                        decoder.OnReport(report);
                      })) throw std::runtime_error("capture decoding failed");
  return std::fflush(stdout) || std::ferror(stdout) ? 1 : 0;
} catch (const std::exception& e) {
  std::fprintf(stderr, "%s\n", e.what());
  return 1;
}
