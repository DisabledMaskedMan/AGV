#ifndef MID360_OBSTACLE_AVOIDANCE_MULTI_ROI_HPP_
#define MID360_OBSTACLE_AVOIDANCE_MULTI_ROI_HPP_

#include <algorithm>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "roi_bounds.hpp"

namespace mid360_obstacle_avoidance
{
inline constexpr std::size_t kMaxRoiCount = 8;

inline bool contains(const RoiBounds & roi, float x, float y, float z)
{
  return x >= static_cast<float>(roi.min_x) && x <= static_cast<float>(roi.max_x) &&
         y >= static_cast<float>(roi.min_y) && y <= static_cast<float>(roi.max_y) &&
         z >= static_cast<float>(roi.min_z) && z <= static_cast<float>(roi.max_z);
}

inline bool contains_any(const std::vector<RoiBounds> & rois, float x, float y, float z)
{
  return std::any_of(rois.begin(), rois.end(), [=](const RoiBounds & roi) {
    return contains(roi, x, y, z);
  });
}

// Extra ROIs use an ASCII-only scalar so ROS 2 can declare them as a string
// while the existing YAML writer can preserve all unrelated lines/comments.
inline std::string encode_extra_rois(const std::vector<RoiBounds> & rois)
{
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::setprecision(std::numeric_limits<double>::max_digits10);
  for (std::size_t i = 1; i < rois.size(); ++i) {
    if (i != 1) {out << ';';}
    const auto & r = rois[i];
    out << r.min_x << ',' << r.max_x << ',' << r.min_y << ',' << r.max_y << ',' << r.min_z << ',' << r.max_z;
  }
  return out.str();
}

inline std::vector<RoiBounds> decode_extra_rois(const std::string & encoded)
{
  std::vector<RoiBounds> result;
  if (encoded.empty()) {return result;}
  std::istringstream input(encoded);
  input.imbue(std::locale::classic());
  std::string item;
  while (std::getline(input, item, ';')) {
    if (result.size() >= kMaxRoiCount - 1 || item.empty()) {
      throw std::invalid_argument("Invalid extra ROI list or too many regions");
    }
    std::istringstream values(item);
    values.imbue(std::locale::classic());
    RoiBounds roi{};
    double * fields[] = {&roi.min_x, &roi.max_x, &roi.min_y, &roi.max_y, &roi.min_z, &roi.max_z};
    for (std::size_t i = 0; i < 6; ++i) {
      if (!(values >> *fields[i])) {throw std::invalid_argument("Invalid extra ROI coordinate");}
      if (i != 5) {
        char comma = 0;
        if (!(values >> comma) || comma != ',') {throw std::invalid_argument("Invalid extra ROI separator");}
      }
    }
    values >> std::ws;
    if (!values.eof()) {throw std::invalid_argument("Unexpected extra ROI data");}
    std::string error;
    if (!validate_roi_bounds(roi, error)) {throw std::invalid_argument(error);}
    result.push_back(roi);
  }
  if (encoded.back() == ';') {throw std::invalid_argument("Trailing ROI separator");}
  return result;
}
}  // namespace mid360_obstacle_avoidance
#endif
