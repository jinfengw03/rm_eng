#ifndef RM_ENG_AUTO_CONTROL_URDF_UPDATER_HPP
#define RM_ENG_AUTO_CONTROL_URDF_UPDATER_HPP

#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>

namespace urdf_updater {

inline std::string formatVec3(double a, double b, double c) {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(6) << a << " " << b << " " << c;
  return oss.str();
}

inline bool replaceXmlAttribute(
  std::string& tag,
  const std::string& attr_name,
  const std::string& new_value)
{
  const std::string needle = attr_name + "=\"";
  const std::size_t pos = tag.find(needle);
  if (pos == std::string::npos) {
    return false;
  }
  const std::size_t val_start = pos + needle.size();
  const std::size_t val_end = tag.find('"', val_start);
  if (val_end == std::string::npos) {
    return false;
  }
  tag.replace(val_start, val_end - val_start, new_value);
  return true;
}

inline bool updateMineJointOriginInUrdf(
  const std::string& urdf_xml,
  const std::string& joint_name,
  double x,
  double y,
  double z,
  double roll,
  double pitch,
  double yaw,
  std::string& out_xml,
  std::string* err_msg = nullptr)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
      !std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw))
  {
    if (err_msg) {
      *err_msg = "URDF origin xyz/rpy values must be finite";
    }
    return false;
  }

  const std::string name_attr = "name=\"" + joint_name + "\"";
  std::size_t search_pos = 0;
  std::size_t joint_start = std::string::npos;

  while ((search_pos = urdf_xml.find("<joint", search_pos)) != std::string::npos) {
    const std::size_t open_end = urdf_xml.find('>', search_pos);
    if (open_end == std::string::npos) {
      break;
    }
    const std::string open_tag = urdf_xml.substr(search_pos, open_end - search_pos + 1);
    if (open_tag.find(name_attr) != std::string::npos) {
      joint_start = search_pos;
      break;
    }
    search_pos = open_end + 1;
  }

  if (joint_start == std::string::npos) {
    if (err_msg) {
      *err_msg = "Joint '" + joint_name + "' not found in URDF";
    }
    return false;
  }

  const std::size_t joint_end = urdf_xml.find("</joint>", joint_start);
  if (joint_end == std::string::npos) {
    if (err_msg) {
      *err_msg = "Closing </joint> tag missing for '" + joint_name + "'";
    }
    return false;
  }

  const std::size_t origin_start = urdf_xml.find("<origin", joint_start);
  if (origin_start == std::string::npos || origin_start > joint_end) {
    if (err_msg) {
      *err_msg = "<origin> tag not found inside joint '" + joint_name + "'";
    }
    return false;
  }

  const std::size_t origin_end = urdf_xml.find('>', origin_start);
  if (origin_end == std::string::npos || origin_end > joint_end) {
    if (err_msg) {
      *err_msg = "Malformed <origin> tag inside joint '" + joint_name + "'";
    }
    return false;
  }

  std::string origin_tag = urdf_xml.substr(origin_start, origin_end - origin_start + 1);
  if (!replaceXmlAttribute(origin_tag, "xyz", formatVec3(x, y, z)) ||
      !replaceXmlAttribute(origin_tag, "rpy", formatVec3(roll, pitch, yaw)))
  {
    if (err_msg) {
      *err_msg = "<origin> tag is missing xyz or rpy attribute";
    }
    return false;
  }

  out_xml = urdf_xml;
  out_xml.replace(origin_start, origin_end - origin_start + 1, origin_tag);
  return true;
}

}  // namespace urdf_updater

#endif  // RM_ENG_AUTO_CONTROL_URDF_UPDATER_HPP
