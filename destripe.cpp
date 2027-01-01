#include "destripe.h"

#ifdef __APPLE__
#include <json/json.h>
#else
#include <jsoncpp/json/json.h>
#endif

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>

// Calibration rows at the top of the image, these stay unchanged
static constexpr int CALIBRATION_ROWS = 512;

// SatDump stores the 10-bit samples multiplied by 64
static constexpr int SAMPLE_SCALE = 64;
static constexpr int SATURATED = 1023 * SAMPLE_SCALE;

static std::vector<float> readColumns(const Json::Value& values, int width, const std::string& name) {
  if (!values.isArray() || static_cast<int>(values.size()) != width) {
    throw std::runtime_error("Destripe table " + name + " is damaged: expected " + std::to_string(width) + " columns");
  }

  std::vector<float> columns;
  columns.reserve(width);
  for (const auto& value : values) {
    columns.push_back(value.asFloat());
  }
  return columns;
}

Destripe::Destripe(const std::filesystem::path& path, const std::string& satellite) {
  std::ifstream file(path);
  if (!file.is_open()) {
    throw std::runtime_error("Can't open the destripe tables " + path.string() + "! Did you link destripe.json next to config.json?");
  }

  Json::Value json;
  file >> json;

  for (const std::string half : {"VIS1", "VIS2"}) {
    const std::string index = satellite + half;
    if (!json.isMember(index)) {
      throw std::runtime_error("No destripe tables available for satellite '" + satellite + "'! Run without --destripe on");
    }

    const Json::Value& sensor = json[index];
    SensorTable table;
    table.size = cv::Size(sensor["width"].asInt(), sensor["height"].asInt());

    for (const std::string channel : {"CH1", "CH2", "CH3"}) {
      const Json::Value& values = sensor[channel];
      const std::string name = index + " " + channel;

      ChannelTable channelTable;
      channelTable.black = values["black"].asFloat();
      channelTable.offset = readColumns(values["offset"], table.size.width, name + " offset");
      channelTable.gain = readColumns(values["gain"], table.size.width, name + " gain");
      if (std::any_of(channelTable.gain.begin(), channelTable.gain.end(), [](float gain) {
            return !(gain > 0);
          })) {
        throw std::runtime_error("Destripe table " + name + " is damaged: gain must be positive");
      }
      table.channels.push_back(channelTable);
    }

    mTables[index] = table;
  }
}

void Destripe::apply(const std::string& index, std::vector<cv::Mat>& channels) const {
  const SensorTable& table = mTables.at(index);

  // Check everything first
  for (size_t i = 0; i < channels.size(); i++) {
    const cv::Mat& image = channels[i];
    const std::string name = index + " channel " + std::to_string(i + 1);

    if (image.empty()) {
      throw std::runtime_error("Can't destripe " + name + ": image is missing or damaged");
    }
    if (image.size() != table.size) {
      throw std::runtime_error("Can't destripe " + name + ": image is " + std::to_string(image.cols) + "x" + std::to_string(image.rows) + ", expected " + std::to_string(table.size.width) + "x" + std::to_string(table.size.height));
    }
    if (image.type() != CV_16UC1) {
      throw std::runtime_error("Can't destripe " + name + ": image is not 16-bit greyscale");
    }

    // Original samples are multiples of 64, corrected ones are not
    for (int y = 0; y < image.rows; y++) {
      const ushort* row = image.ptr<ushort>(y);
      if (std::any_of(row, row + image.cols, [](ushort sample) {
            return sample % SAMPLE_SCALE != 0;
          })) {
        throw std::runtime_error("Can't destripe " + name + ": image was already destriped or edited, original SatDump output is needed");
      }
    }
  }

  std::cout << "Destriping " << index << "..." << std::endl;

  for (size_t i = 0; i < channels.size(); i++) {
    const ChannelTable& t = table.channels[i];

    for (int y = CALIBRATION_ROWS; y < channels[i].rows; y++) {
      ushort* row = channels[i].ptr<ushort>(y);

      for (int x = 0; x < channels[i].cols; x++) {
        // Missing and saturated samples stay unchanged
        if (row[x] == 0 || row[x] >= SATURATED) {
          continue;
        }

        const float sample = static_cast<float>(row[x]) / SAMPLE_SCALE;
        const float corrected = t.black + (sample - t.black - t.offset[x]) / t.gain[x];
        row[x] = static_cast<ushort>(std::clamp(std::nearbyint(corrected * SAMPLE_SCALE), 1.0f, SATURATED - 1.0f));
      }
    }
  }
}
