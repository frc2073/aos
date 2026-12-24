#include <string>
#include <vector>

#include "absl/flags/flag.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/ascii.h"
#include "absl/strings/str_split.h"

#include "aos/configuration.h"
#include "aos/events/shm_event_loop.h"
#include "aos/init.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/network/team_number.h"
#include "aos/util/file.h"
#include "frc/vision/calibration/camera_constants_resolver.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_constants_list_generated.h"

ABSL_FLAG(std::string, config, "aos_config.json", "Path to the AOS config.");
ABSL_FLAG(std::string, constants_path, "constants.json",
          "Path to the constant file");
ABSL_FLAG(std::vector<std::string>, camera_devices,
          std::vector<std::string>({"/dev/videoa", "/dev/videob", "/dev/videoc",
                                    "/dev/videod"}),
          "Video device for each camera number, in order.  These must match "
          "the --viddevice each camera_readerN is started with.  Used to find "
          "the serial number of the camera behind each placement.");
ABSL_FLAG(std::string, intrinsics_dir, "intrinsics",
          "Directory of <team>/<camera serial>.json intrinsics files, from "
          "frc/vision/constants/intrinsics.  The robot's team number from "
          "the constants picks the subdirectory.");

int main(int argc, char **argv) {
  aos::InitGoogle(&argc, &argv);

  const auto config =
      aos::configuration::ReadConfig(absl::GetFlag(FLAGS_config));
  aos::ShmEventLoop event_loop(&config.message());

  std::optional<std::string> robotname =
      aos::util::MaybeReadFileToString("robotname");
  if (!robotname.has_value()) {
    ABSL_LOG(ERROR) << "Failed to read robotname file 'robotname': ";
    return 1;
  }

  *robotname = std::string(absl::StripAsciiWhitespace(*robotname));
  if (robotname->empty()) {
    ABSL_LOG(ERROR) << "robotname file was empty/whitespace.";
    return 1;
  }

  const uint16_t team_number = aos::network::GetTeamNumber();
  const aos::FlatbufferDetachedBuffer<frc::vision::CameraConstantsList>
      constants_list =
          aos::JsonFileToFlatbuffer<frc::vision::CameraConstantsList>(
              absl::GetFlag(FLAGS_constants_path));
  ABSL_CHECK_GT(constants_list.span().size(), 0u)
      << ": Failed to parse " << absl::GetFlag(FLAGS_constants_path);
  const frc::vision::TeamAndCameraConstants *robot_constants =
      frc::vision::FindRobotCameraConstants(constants_list.message(),
                                            team_number, *robotname);
  ABSL_CHECK(robot_constants != nullptr && robot_constants->has_data())
      << ": There was no match for team " << team_number << " robot "
      << *robotname
      << ". Check the constants.json file for the robot that is missing.";

  const std::vector<std::string> camera_devices =
      absl::GetFlag(FLAGS_camera_devices);
  const std::string intrinsics_dir = absl::GetFlag(FLAGS_intrinsics_dir);
  const int team = robot_constants->team();
  const aos::FlatbufferDetachedBuffer<frc::vision::CameraConstants> resolved =
      frc::vision::ResolveCameraConstants(
          *robot_constants->data(), event_loop.node()->name()->string_view(),
          [&camera_devices](int camera_number) -> std::optional<std::string> {
            if (camera_number < 0 ||
                camera_number >= static_cast<int>(camera_devices.size())) {
              ABSL_LOG(WARNING) << "No --camera_devices entry for camera "
                                << camera_number;
              return std::nullopt;
            }
            return frc::vision::FindCameraSerial(camera_devices[camera_number]);
          },
          [&intrinsics_dir, team](std::string_view serial) {
            return frc::vision::LoadCameraIntrinsics(intrinsics_dir, team,
                                                     serial);
          });

  aos::Sender<frc::vision::CameraConstants> sender =
      event_loop.MakeSender<frc::vision::CameraConstants>("/constants");
  sender.CheckOk(sender.Send(resolved));
  return 0;
}
