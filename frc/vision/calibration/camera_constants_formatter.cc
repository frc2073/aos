#include <filesystem>
#include <set>

#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "absl/strings/numbers.h"

#include "aos/flatbuffers.h"
#include "aos/init.h"
#include "aos/json_to_flatbuffer.h"
#include "aos/util/file.h"
#include "frc/vision/calibration/camera_constants_resolver.h"
#include "frc/vision/camera_constants_list_generated.h"

// Usage: camera_constants_formatter <in.json> <out.json> [file.json...]
//
// Validates the camera constants in <in.json> and writes a formatted version
// to <out.json>.  Any further arguments are files from
// frc/vision/constants/placements/<team> or intrinsics/<team>, which are
// checked against the team their directory names.
int main(int argc, char **argv) {
  ::aos::InitGoogle(&argc, &argv);

  ABSL_CHECK(argc >= 3)
      << ": Expected input and output json files to be passed in.";

  aos::FlatbufferDetachedBuffer<frc::vision::CameraConstantsList> constants =
      aos::JsonFileToFlatbuffer<frc::vision::CameraConstantsList>(argv[1]);

  // Make sure the file is valid json before we output a formatted version.
  ABSL_CHECK(constants.span().size() > 0 &&
             constants.message().constants() != nullptr)
      << ": Failed to parse " << std::string(argv[1]);

  for (const frc::vision::TeamAndCameraConstants *entry :
       *constants.message().constants()) {
    ABSL_CHECK(entry->has_data())
        << ": No data for team " << entry->team() << " robot "
        << (entry->has_robot_name() ? entry->robot_name()->string_view() : "");
    const std::optional<std::string> error =
        frc::vision::ValidateCameraConstants(*entry->data(), entry->team());
    ABSL_CHECK(!error.has_value())
        << ": Bad camera constants for team " << entry->team() << " robot "
        << (entry->has_robot_name() ? entry->robot_name()->string_view() : "") << ": " << *error;
  }

  std::set<int> teams;
  for (const frc::vision::TeamAndCameraConstants *entry :
       *constants.message().constants()) {
    teams.insert(entry->team());
  }

  for (int i = 3; i < argc; ++i) {
    const std::filesystem::path path(argv[i]);
    // Both kinds of files live in a directory named after their team:
    // placements/<team>/<name>.json and intrinsics/<team>/<serial>.json.
    const std::string kind =
        path.parent_path().parent_path().filename().string();
    const std::string team_dir = path.parent_path().filename().string();
    int team;
    ABSL_CHECK(absl::SimpleAtoi(team_dir, &team))
        << ": " << path << " must be in a directory named after a team number, "
        << kind << "/<team>/.";
    ABSL_CHECK(teams.contains(team))
        << ": " << path << " is for team " << team
        << ", which has no robot in the camera constants.";

    if (kind == "placements") {
      const aos::FlatbufferDetachedBuffer<
          frc::vision::calibration::CameraPlacement>
          placement = aos::JsonFileToFlatbuffer<
              frc::vision::calibration::CameraPlacement>(path.string());
      ABSL_CHECK_GT(placement.span().size(), 0u)
          << ": Failed to parse placement " << path;
      ABSL_CHECK_EQ(placement.message().team_number(), team)
          << ": Placement " << path << " has team_number "
          << placement.message().team_number() << " but is in the directory for "
          << "team " << team << ".";
      continue;
    }

    ABSL_CHECK_EQ(kind, "intrinsics")
        << ": Don't know how to check " << path
        << ", expected placements/<team>/ or intrinsics/<team>/.";
    const std::string serial = path.stem().string();
    ABSL_CHECK_EQ(serial, frc::vision::SanitizeCameraSerial(serial))
        << ": Intrinsics file " << path
        << " must be named <serial>.json, using only [A-Za-z0-9._-].";
    std::optional<aos::FlatbufferDetachedBuffer<
        frc::vision::calibration::CameraIntrinsics>>
        intrinsics = frc::vision::LoadCameraIntrinsicsFile(path.string());
    ABSL_CHECK(intrinsics.has_value()) << ": Failed to read " << path;
    ABSL_CHECK(intrinsics->message().has_intrinsics() &&
               intrinsics->message().intrinsics()->size() == 9u)
        << ": " << path << " needs 9 intrinsics values.";
    ABSL_CHECK(intrinsics->message().has_dist_coeffs())
        << ": " << path << " needs dist_coeffs.";
  }

  aos::util::WriteStringToFileOrDie(
      std::string(argv[2]),
      aos::FlatbufferToJson(constants, {.multi_line = true}));

  return 0;
}
