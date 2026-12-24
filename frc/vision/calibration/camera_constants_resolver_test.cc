#include "frc/vision/calibration/camera_constants_resolver.h"

#include <filesystem>
#include <map>

#include "absl/strings/str_cat.h"
#include "gtest/gtest.h"

#include "aos/json_to_flatbuffer.h"
#include "aos/testing/tmpdir.h"
#include "aos/util/file.h"

namespace frc::vision::testing {
namespace {

constexpr std::string_view kExtrinsics = R"({
  "data": [1, 0, 0, 0.1, 0, 1, 0, 0.2, 0, 0, 1, 0.3, 0, 0, 0, 1]
})";

aos::FlatbufferDetachedBuffer<CameraConstants> MakeConstants(
    std::string_view json) {
  aos::FlatbufferDetachedBuffer<CameraConstants> result(
      aos::JsonToFlatbuffer<CameraConstants>(json));
  EXPECT_GT(result.span().size(), 0u) << json;
  return result;
}

std::string PlacementJson(int camera_number, int team = 971) {
  return absl::StrCat(R"({"team_number": )", team, R"(, "camera_number": )",
                      camera_number, R"(, "fixed_extrinsics": )", kExtrinsics,
                      "}");
}

aos::FlatbufferDetachedBuffer<calibration::CameraIntrinsics> TestIntrinsics() {
  return aos::JsonToFlatbuffer<calibration::CameraIntrinsics>(R"({
    "intrinsics": [900, 0, 640, 0, 901, 400, 0, 0, 1],
    "dist_coeffs": [0.1, 0.2, 0.3, 0.4, 0.5],
    "camera_id": "26-01",
    "reprojection_error": 0.25
  })");
}

const calibration::CameraCalibration *FindCamera(
    const CameraConstants &constants, int camera_number) {
  for (const calibration::CameraCalibration *calibration :
       *constants.calibration()) {
    if (calibration->camera_number() == camera_number) {
      return calibration;
    }
  }
  return nullptr;
}

// Legacy calibrations pass through, and placements pick up the intrinsics for
// the serial of the camera on their port.
TEST(CameraConstantsResolverTest, ResolvesPlacements) {
  const auto constants = MakeConstants(absl::StrCat(
      R"({
    "calibration": [{"node_name": "orin", "camera_number": 0,
                     "intrinsics": [1, 0, 0, 0, 1, 0, 0, 0, 1]}],
    "placement": [)",
      PlacementJson(1), ",", PlacementJson(2), R"(],
    "default_camera_stream_settings": {"image_width": 1280,
                                       "image_height": 800}
  })"));
  const std::map<int, std::string> serials = {{1, "ABC123"}, {2, "NOFILE"}};

  const auto resolved = ResolveCameraConstants(
      constants.message(), "orin",
      [&serials](int camera_number) -> std::optional<std::string> {
        auto it = serials.find(camera_number);
        if (it == serials.end()) return std::nullopt;
        return it->second;
      },
      [](std::string_view serial)
          -> std::optional<
              aos::FlatbufferDetachedBuffer<calibration::CameraIntrinsics>> {
        if (serial == "ABC123") return TestIntrinsics();
        return std::nullopt;
      });

  ASSERT_EQ(resolved.message().calibration()->size(), 3u);
  // The placements are folded into calibration, not published separately.
  EXPECT_FALSE(resolved.message().has_placement());
  EXPECT_TRUE(resolved.message().has_default_camera_stream_settings());

  const calibration::CameraCalibration *legacy =
      FindCamera(resolved.message(), 0);
  ASSERT_NE(legacy, nullptr);
  EXPECT_EQ(legacy->intrinsics()->Get(0), 1.0f);

  const calibration::CameraCalibration *calibrated =
      FindCamera(resolved.message(), 1);
  ASSERT_NE(calibrated, nullptr);
  EXPECT_EQ(calibrated->node_name()->string_view(), "orin");
  EXPECT_EQ(calibrated->team_number(), 971);
  EXPECT_EQ(calibrated->camera_serial()->string_view(), "ABC123");
  EXPECT_EQ(calibrated->camera_id()->string_view(), "26-01");
  EXPECT_EQ(calibrated->intrinsics()->Get(0), 900.0f);
  EXPECT_EQ(calibrated->dist_coeffs()->size(), 5u);
  EXPECT_FLOAT_EQ(calibrated->reprojection_error(), 0.25f);
  ASSERT_EQ(calibrated->fixed_extrinsics()->data()->size(), 16u);
  EXPECT_FLOAT_EQ(calibrated->fixed_extrinsics()->data()->Get(3), 0.1f);

  // No intrinsics for this serial, so it gets an ideal camera.
  const calibration::CameraCalibration *uncalibrated =
      FindCamera(resolved.message(), 2);
  ASSERT_NE(uncalibrated, nullptr);
  EXPECT_EQ(uncalibrated->camera_serial()->string_view(), "NOFILE");
  EXPECT_FLOAT_EQ(uncalibrated->intrinsics()->Get(0),
                  kDefaultFocalLengthImageWidths * 1280);
  EXPECT_FLOAT_EQ(uncalibrated->intrinsics()->Get(2), 640.0f);
  EXPECT_FLOAT_EQ(uncalibrated->intrinsics()->Get(5), 400.0f);
  for (float coefficient : *uncalibrated->dist_coeffs()) {
    EXPECT_EQ(coefficient, 0.0f);
  }
}

TEST(CameraConstantsResolverTest, Validate) {
  EXPECT_EQ(ValidateCameraConstants(
                MakeConstants(absl::StrCat(R"({"placement": [)",
                                           PlacementJson(0), ",",
                                           PlacementJson(3), "]}"))
                    .message(),
                971),
            std::nullopt);
  // Wrong team.
  EXPECT_NE(ValidateCameraConstants(
                MakeConstants(absl::StrCat(R"({"placement": [)",
                                           PlacementJson(0, 254), "]}"))
                    .message(),
                971),
            std::nullopt);
  // Camera number out of range.
  EXPECT_NE(ValidateCameraConstants(
                MakeConstants(absl::StrCat(R"({"placement": [)",
                                           PlacementJson(4), "]}"))
                    .message(),
                971),
            std::nullopt);
  // Duplicate between calibration and placement.
  EXPECT_NE(
      ValidateCameraConstants(
          MakeConstants(absl::StrCat(
                            R"({"calibration": [{"node_name": "orin",
                                 "camera_number": 1}], "placement": [)",
                            PlacementJson(1), "]}"))
              .message(),
          971),
      std::nullopt);
  // Missing extrinsics.
  EXPECT_NE(
      ValidateCameraConstants(
          MakeConstants(
              R"({"placement": [{"team_number": 971, "camera_number": 0}]})")
              .message(),
          971),
      std::nullopt);
}

TEST(CameraConstantsResolverTest, SanitizeSerial) {
  EXPECT_EQ(SanitizeCameraSerial("ABC-12_3.x"), "ABC-12_3.x");
  EXPECT_EQ(SanitizeCameraSerial(" Arducam 01/2\n"), "Arducam_01_2");
}

// Builds a fake sysfs tree and /dev symlink and checks we find the serial on
// the USB device above the video4linux interface.
TEST(CameraConstantsResolverTest, FindCameraSerial) {
  const std::filesystem::path root =
      std::filesystem::path(aos::testing::TestTmpDir()) / "find_serial";
  std::filesystem::remove_all(root);
  const std::filesystem::path sys = root / "sys";
  const std::filesystem::path usb_device =
      sys / "devices" / "platform" / "usb1" / "1-2";
  const std::filesystem::path interface = usb_device / "1-2:1.0";
  std::filesystem::create_directories(interface / "video4linux" / "video3");
  aos::util::WriteStringToFileOrDie((usb_device / "serial").string(),
                                    "SN 0042\n");
  std::filesystem::create_directories(sys / "class" / "video4linux");
  std::filesystem::create_directory_symlink(
      interface / "video4linux" / "video3",
      sys / "class" / "video4linux" / "video3");
  std::filesystem::create_directory_symlink(
      interface, interface / "video4linux" / "video3" / "device");

  const std::filesystem::path dev = root / "dev";
  std::filesystem::create_directories(dev);
  aos::util::WriteStringToFileOrDie((dev / "video3").string(), "");
  std::filesystem::create_symlink("video3", dev / "videoa");

  EXPECT_EQ(FindCameraSerial((dev / "videoa").string(), sys.string()),
            "SN_0042");
  EXPECT_EQ(FindCameraSerial((dev / "videob").string(), sys.string()),
            std::nullopt);
}

TEST(CameraConstantsResolverTest, LoadCameraIntrinsics) {
  const std::filesystem::path dir =
      std::filesystem::path(aos::testing::TestTmpDir()) / "intrinsics";
  std::filesystem::create_directories(dir / "971");
  aos::util::WriteStringToFileOrDie((dir / "971" / "ABC123.json").string(),
                                    aos::FlatbufferToJson(TestIntrinsics()));

  auto intrinsics = LoadCameraIntrinsics(dir.string(), 971, "ABC123");
  ASSERT_TRUE(intrinsics.has_value());
  EXPECT_EQ(intrinsics->message().camera_id()->string_view(), "26-01");
  EXPECT_FALSE(LoadCameraIntrinsics(dir.string(), 971, "OTHER").has_value());
  // Another team's robot doesn't see team 971's intrinsics.
  EXPECT_FALSE(LoadCameraIntrinsics(dir.string(), 254, "ABC123").has_value());
}

}  // namespace
}  // namespace frc::vision::testing
