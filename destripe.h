#pragma once

#include <filesystem>
#include <map>
#include <opencv2/core/mat.hpp>
#include <string>
#include <vector>

/**
 * @brief Removes the fixed vertical stripes of the MSU-GS VIS sensors
 *
 * Every sensor column has its own small offset and gain error. Both are corrected with fixed tables, every pixel on its own.
 */
class Destripe {
public:
  /**
   * @brief Loads the tables of one satellite
   *
   * @param path File with the tables of all supported satellites
   * @param satellite Satellite name, same as in the affine config
   */
  Destripe(const std::filesystem::path& path, const std::string& satellite);

  /**
   * @brief Corrects the three raw channels of one sensor half in place
   *
   * @param index Index of the tables, same as the affine index (e.g. L3VIS1)
   * @param channels Vector of 3 raw input channels
   */
  void apply(const std::string& index, std::vector<cv::Mat>& channels) const;

private:
  struct ChannelTable {
    float black;
    std::vector<float> offset;
    std::vector<float> gain;
  };

  struct SensorTable {
    cv::Size size;
    std::vector<ChannelTable> channels;
  };

private:
  std::map<std::string, SensorTable> mTables;
};
