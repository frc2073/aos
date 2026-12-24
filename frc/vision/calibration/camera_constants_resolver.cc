#include "frc/vision/calibration/camera_constants_resolver.h"

#include <filesystem>
#include <set>
#include <utility>
#include <vector>

#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/ascii.h"
#include "absl/strings/str_cat.h"

#include "aos/flatbuffer_merge.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/util/file.h"

namespace frc::vision {
namespace {

// Returns the node name for a placement, falling back to the default.
std::string_view PlacementNodeName(const calibration::CameraPlacement &placement,
                                   std::string_view default_node_name) {
  if (placement.has_node_name() && !placement.node_name()->empty()) {
    return placement.node_name()->string_view();
  }
  return default_node_name;
}

// Builds the CameraCalibration for one placement.
flatbuffers::Offset<calibration::CameraCalibration> BuildCalibration(
    flatbuffers::FlatBufferBuilder *fbb,
    const calibration::CameraPlacement &placement, std::string_view node_name,
    const std::optional<std::string> &serial,
    const calibration::CameraIntrinsics *intrinsics,
    const CameraStreamSettings *stream_settings) {
  const auto node_name_offset = fbb->CreateString(node_name);
  const auto fixed_extrinsics_offset =
      placement.has_fixed_extrinsics()
          ? aos::RecursiveCopyFlatBuffer(placement.fixed_extrinsics(), fbb)
          : flatbuffers::Offset<calibration::TransformationMatrix>();
  const auto turret_extrinsics_offset =
      placement.has_turret_extrinsics()
          ? aos::RecursiveCopyFlatBuffer(placement.turret_extrinsics(), fbb)
          : flatbuffers::Offset<calibration::TransformationMatrix>();
  const auto serial_offset =
      serial.has_value() ? fbb->CreateString(*serial)
                         : flatbuffers::Offset<flatbuffers::String>();

  flatbuffers::Offset<flatbuffers::Vector<float>> intrinsics_offset;
  flatbuffers::Offset<flatbuffers::Vector<float>> dist_coeffs_offset;
  flatbuffers::Offset<flatbuffers::String> camera_id_offset;
  if (intrinsics != nullptr) {
    ABSL_CHECK(intrinsics->has_intrinsics() &&
               intrinsics->intrinsics()->size() == 9u)
        << ": Intrinsics for camera serial " << serial.value_or("")
        << " must have 9 values.";
    intrinsics_offset = fbb->CreateVector(intrinsics->intrinsics()->data(),
                                          intrinsics->intrinsics()->size());
    if (intrinsics->has_dist_coeffs()) {
      dist_coeffs_offset = fbb->CreateVector(intrinsics->dist_coeffs()->data(),
                                             intrinsics->dist_coeffs()->size());
    }
    if (intrinsics->has_camera_id()) {
      camera_id_offset = fbb->CreateString(intrinsics->camera_id());
    }
  } else {
    // An ideal camera: principal point in the center of the image, nominal
    // focal length, and no distortion.
    ABSL_CHECK(stream_settings != nullptr &&
               stream_settings->has_image_width() &&
               stream_settings->has_image_height())
        << ": default_camera_stream_settings must set image_width and "
           "image_height to build default intrinsics.";
    const float width = stream_settings->image_width();
    const float height = stream_settings->image_height();
    const float focal_length = kDefaultFocalLengthImageWidths * width;
    const std::vector<float> camera_matrix = {
        focal_length, 0.0f, width / 2.0f,  //
        0.0f, focal_length, height / 2.0f,  //
        0.0f, 0.0f, 1.0f};
    intrinsics_offset = fbb->CreateVector(camera_matrix);
    dist_coeffs_offset = fbb->CreateVector(std::vector<float>(5, 0.0f));
  }

  calibration::CameraCalibration::Builder builder(*fbb);
  builder.add_node_name(node_name_offset);
  builder.add_team_number(placement.team_number());
  builder.add_camera_number(placement.camera_number());
  builder.add_intrinsics(intrinsics_offset);
  if (!fixed_extrinsics_offset.IsNull()) {
    builder.add_fixed_extrinsics(fixed_extrinsics_offset);
  }
  if (!turret_extrinsics_offset.IsNull()) {
    builder.add_turret_extrinsics(turret_extrinsics_offset);
  }
  if (!dist_coeffs_offset.IsNull()) {
    builder.add_dist_coeffs(dist_coeffs_offset);
  }
  if (!camera_id_offset.IsNull()) {
    builder.add_camera_id(camera_id_offset);
  }
  if (!serial_offset.IsNull()) {
    builder.add_camera_serial(serial_offset);
  }
  if (intrinsics != nullptr) {
    builder.add_calibration_timestamp(intrinsics->calibration_timestamp());
    builder.add_reprojection_error(intrinsics->reprojection_error());
  }
  return builder.Finish();
}

}  // namespace

const TeamAndCameraConstants *FindRobotCameraConstants(
    const CameraConstantsList &list, int team, std::string_view robot_name) {
  if (!list.has_constants()) {
    return nullptr;
  }
  for (const TeamAndCameraConstants *entry : *list.constants()) {
    ABSL_CHECK(entry->has_robot_name());
    if (static_cast<int>(entry->team()) == team &&
        entry->robot_name()->string_view() == robot_name) {
      return entry;
    }
  }
  return nullptr;
}

std::string SanitizeCameraSerial(std::string_view serial) {
  std::string result(absl::StripAsciiWhitespace(serial));
  for (char &c : result) {
    if (!absl::ascii_isalnum(c) && c != '.' && c != '_' && c != '-') {
      c = '_';
    }
  }
  return result;
}

std::optional<std::string> FindCameraSerial(std::string_view video_device,
                                            std::string_view sysfs_root) {
  std::error_code ec;
  // /dev/videoa is a udev symlink to /dev/videoN.
  const std::filesystem::path device =
      std::filesystem::canonical(std::filesystem::path(video_device), ec);
  if (ec) {
    ABSL_LOG(INFO) << "No camera at " << video_device << ": " << ec.message();
    return std::nullopt;
  }

  // /sys/class/video4linux/videoN/device is the USB interface.  The serial
  // lives on the USB device above it, so walk up until we find one.
  std::filesystem::path sysfs_device = std::filesystem::canonical(
      std::filesystem::path(sysfs_root) / "class" / "video4linux" /
          device.filename() / "device",
      ec);
  if (ec) {
    ABSL_LOG(WARNING) << "No sysfs entry for " << device << ": "
                      << ec.message();
    return std::nullopt;
  }
  const std::filesystem::path root =
      std::filesystem::canonical(std::filesystem::path(sysfs_root), ec);
  for (std::filesystem::path dir = sysfs_device;
       !dir.empty() && dir != root && dir != dir.root_path();
       dir = dir.parent_path()) {
    std::optional<std::string> serial =
        aos::util::MaybeReadFileToString((dir / "serial").string());
    if (serial.has_value()) {
      std::string sanitized = SanitizeCameraSerial(*serial);
      if (sanitized.empty()) {
        break;
      }
      return sanitized;
    }
  }
  ABSL_LOG(WARNING) << "Camera at " << video_device << " (" << device
                    << ") has no USB serial number.";
  return std::nullopt;
}

std::optional<aos::FlatbufferDetachedBuffer<calibration::CameraIntrinsics>>
LoadCameraIntrinsicsFile(std::string_view path) {
  std::optional<std::string> contents = aos::util::MaybeReadFileToString(path);
  if (!contents.has_value()) {
    return std::nullopt;
  }
  aos::FlatbufferDetachedBuffer<calibration::CameraIntrinsics> intrinsics(
      aos::JsonToFlatbuffer<calibration::CameraIntrinsics>(*contents));
  ABSL_CHECK_GT(intrinsics.span().size(), 0u)
      << ": Failed to parse intrinsics " << path;
  return intrinsics;
}

std::optional<aos::FlatbufferDetachedBuffer<calibration::CameraIntrinsics>>
LoadCameraIntrinsics(std::string_view intrinsics_dir, int team,
                     std::string_view serial) {
  return LoadCameraIntrinsicsFile(
      absl::StrCat(intrinsics_dir, "/", team, "/", serial, ".json"));
}

aos::FlatbufferDetachedBuffer<CameraConstants> ResolveCameraConstants(
    const CameraConstants &constants, std::string_view default_node_name,
    const CameraSerialLookup &serial_lookup,
    const CameraIntrinsicsLookup &intrinsics_lookup) {
  flatbuffers::FlatBufferBuilder fbb;
  fbb.ForceDefaults(true);

  std::set<std::pair<std::string, int>> seen;
  std::vector<flatbuffers::Offset<calibration::CameraCalibration>>
      calibrations;
  if (constants.has_calibration()) {
    for (const calibration::CameraCalibration *calibration :
         *constants.calibration()) {
      seen.emplace(calibration->has_node_name()
                       ? calibration->node_name()->str()
                       : std::string(),
                   calibration->camera_number());
      calibrations.push_back(aos::RecursiveCopyFlatBuffer(calibration, &fbb));
    }
  }

  if (constants.has_placement()) {
    for (const calibration::CameraPlacement *placement :
         *constants.placement()) {
      const std::string_view node_name =
          PlacementNodeName(*placement, default_node_name);
      const int camera_number = placement->camera_number();
      ABSL_CHECK(seen.emplace(std::string(node_name), camera_number).second)
          << ": Camera " << camera_number << " on " << node_name
          << " is listed more than once in the camera constants.";

      const std::optional<std::string> serial = serial_lookup(camera_number);
      std::optional<
          aos::FlatbufferDetachedBuffer<calibration::CameraIntrinsics>>
          intrinsics;
      if (serial.has_value()) {
        intrinsics = intrinsics_lookup(*serial);
      }
      if (intrinsics.has_value()) {
        ABSL_LOG(INFO) << "Camera " << camera_number << " on " << node_name
                       << " is serial " << *serial
                       << ", using its calibrated intrinsics.";
      } else if (serial.has_value()) {
        ABSL_LOG(WARNING) << "Camera " << camera_number << " on " << node_name
                          << " is serial " << *serial
                          << ", which has no intrinsics file.  Using default "
                             "intrinsics for an ideal camera.";
      } else {
        ABSL_LOG(WARNING) << "No camera serial found for camera "
                          << camera_number << " on " << node_name
                          << ".  Using default intrinsics for an ideal camera.";
      }

      calibrations.push_back(BuildCalibration(
          &fbb, *placement, node_name, serial,
          intrinsics.has_value() ? &intrinsics->message() : nullptr,
          constants.default_camera_stream_settings()));
    }
  }

  const auto calibrations_offset = fbb.CreateVector(calibrations);
  const auto stream_settings_offset =
      constants.has_default_camera_stream_settings()
          ? aos::RecursiveCopyFlatBuffer(
                constants.default_camera_stream_settings(), &fbb)
          : flatbuffers::Offset<CameraStreamSettings>();

  // The placements are deliberately left out: every one of them is now a
  // calibration entry, so publishing them too would just repeat the data.
  CameraConstants::Builder builder(fbb);
  builder.add_calibration(calibrations_offset);
  if (!stream_settings_offset.IsNull()) {
    builder.add_default_camera_stream_settings(stream_settings_offset);
  }
  fbb.Finish(builder.Finish());
  return fbb.Release();
}

std::optional<std::string> ValidateCameraConstants(
    const CameraConstants &constants, int team, int num_cameras) {
  std::set<std::pair<std::string, int>> seen;
  if (constants.has_calibration()) {
    for (const calibration::CameraCalibration *calibration :
         *constants.calibration()) {
      const std::string node_name = calibration->has_node_name()
                                        ? calibration->node_name()->str()
                                        : std::string();
      if (!seen.emplace(node_name, calibration->camera_number()).second) {
        return absl::StrCat("Camera ", calibration->camera_number(), " on '",
                            node_name, "' is listed more than once.");
      }
    }
  }
  if (constants.has_placement()) {
    for (const calibration::CameraPlacement *placement :
         *constants.placement()) {
      const int camera_number = placement->camera_number();
      // An empty node name means "the node vision_constants_sender runs on",
      // which is "orin" on every robot today.
      const std::string node_name(PlacementNodeName(*placement, "orin"));
      if (camera_number < 0 || camera_number >= num_cameras) {
        return absl::StrCat("Placement camera_number ", camera_number,
                            " must be in [0, ", num_cameras, ").");
      }
      if (placement->team_number() != team) {
        return absl::StrCat("Placement for camera ", camera_number,
                            " has team_number ", placement->team_number(),
                            " but is used by team ", team, ".");
      }
      if (!placement->has_fixed_extrinsics() ||
          !placement->fixed_extrinsics()->has_data() ||
          placement->fixed_extrinsics()->data()->size() != 16u) {
        return absl::StrCat("Placement for camera ", camera_number,
                            " needs fixed_extrinsics with 16 values.");
      }
      if (placement->has_turret_extrinsics() &&
          (!placement->turret_extrinsics()->has_data() ||
           placement->turret_extrinsics()->data()->size() != 16u)) {
        return absl::StrCat("Placement for camera ", camera_number,
                            " has turret_extrinsics without 16 values.");
      }
      if (!seen.emplace(node_name, camera_number).second) {
        return absl::StrCat("Camera ", camera_number, " on '", node_name,
                            "' is listed more than once.");
      }
    }
  }
  return std::nullopt;
}

}  // namespace frc::vision
