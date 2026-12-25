#include "rs_lidar/reader.hpp"

#include <chrono>
#include <cstdlib>
#include <iostream>

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "Usage: " << argv[0] << " <pcap_path> [lidar_type=RSE1]\n";
    return 1;
  }

  rs_lidar::ReaderConfig cfg;
  cfg.pcap_path = argv[1];
  cfg.lidar_type = (argc >= 3) ? argv[2] : "RSE1";
  cfg.pcap_rate = 100.0f;  // Fast replay for testing
  cfg.max_distance = 50.0f;

  rs_lidar::LidarReader reader(cfg);
  reader.start();

  std::size_t frame_count = 0;
  std::size_t total_points = 0;
  auto t0 = std::chrono::steady_clock::now();

  while (auto frame = reader.read(1000)) {
    ++frame_count;
    total_points += frame->size();
    if (frame_count <= 5 || frame_count % 20 == 0) {
      std::cout << "frame seq=" << frame->seq
                << " points=" << frame->size()
                << " ts=" << frame->timestamp << "\n";
    }
  }

  auto elapsed = std::chrono::duration<double>(
                     std::chrono::steady_clock::now() - t0)
                     .count();
  std::cout << "Done: " << frame_count << " frames, "
            << total_points << " points in " << elapsed << " s\n";

  if (reader.has_error()) {
    std::cerr << "Reader error: " << reader.last_error() << "\n";
    return 1;
  }
  return 0;
}
