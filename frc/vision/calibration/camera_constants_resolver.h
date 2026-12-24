#ifndef FRC_VISION_CALIBRATION_CAMERA_CONSTANTS_RESOLVER_H_
#define FRC_VISION_CALIBRATION_CAMERA_CONSTANTS_RESOLVER_H_

#include <functional>
#include <optional>
#include <string>
#include <string_view>

#include "aos/flatbuffers.h"
#include "frc/vision/calibration_generated.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_constants_list_generated.h"

// Turns the placement + intrinsics style of camera constants into the
// CameraCalibration list that the rest of the vision stack consumes.
//
// A CameraConstants entry may list cameras in either (or both) of two ways:
//  * `calibration`: legacy, fully specified CameraCalibration entries.  These
//    are passed through untouched.
//  * `placement`: just the extrinsics + camera number.  The intrinsics come
//    from frc/vision/constants/intrinsics/<team>/<serial>.json, where <team>
//    is the robot's team number and <serial> is the USB serial number of the
//    camera found plugged into that camera number's port.  If no camera or no intrinsics file is found, nominal intrinsics
//    for an ideal, distortion-free camera are used instead.
namespace frc::vision {

// Focal length, in multiples of the image width, used when no intrinsics are
// known for a camera.  0.75 is roughly the middle of the lenses we have
// calibrated, and corresponds to a ~67 degree horizontal field of view.
inline constexpr double kDefaultFocalLengthImageWidths = 0.75;

// Returns the entry in `list` matching `team` and `robot_name`, or nullptr.
const TeamAndCameraConstants *FindRobotCameraConstants(
    const CameraConstantsList &list, int team, std::string_view robot_name);

// Returns `serial` with every character that isn't safe in a file name
// ([A-Za-z0-9._-]) replaced by '_'.  This matches what udev reports as
// ID_SERIAL_SHORT for serials containing spaces.
std::string SanitizeCameraSerial(std::string_view serial);

// Returns the (sanitized) USB serial number of the camera behind
// `video_device` (e.g. /dev/videoa, which udev symlinks to /dev/videoN), or
// nullopt if the device doesn't exist or has no serial.  `sysfs_root` is only
// overridden for tests.
std::optional<std::string> FindCameraSerial(std::string_view video_device,
                                            std::string_view sysfs_root = "/sys");

// Returns the intrinsics in `path`, or nullopt if there is no such file.  Dies
// if the file exists but doesn't parse.
std::optional<aos::FlatbufferDetachedBuffer<calibration::CameraIntrinsics>>
LoadCameraIntrinsicsFile(std::string_view path);

// Returns the intrinsics in `<intrinsics_dir>/<team>/<serial>.json`, or nullopt
// if there is no such file.  Dies if the file exists but doesn't parse.
std::optional<aos::FlatbufferDetachedBuffer<calibration::CameraIntrinsics>>
LoadCameraIntrinsics(std::string_view intrinsics_dir, int team,
                     std::string_view serial);

// Returns the serial number of the camera plugged in for a camera number, or
// nullopt if there isn't one.
using CameraSerialLookup =
    std::function<std::optional<std::string>(int camera_number)>;
// Returns the intrinsics for a camera serial number, or nullopt if unknown.
using CameraIntrinsicsLookup = std::function<
    std::optional<aos::FlatbufferDetachedBuffer<calibration::CameraIntrinsics>>(
        std::string_view serial)>;

// Returns a copy of `constants` with a CameraCalibration appended to
// `calibration` for every entry in `placement`, and `placement` itself left
// out.  `default_node_name` fills in placements with no node_name.  Dies if
// two cameras end up with the same node and camera number.
aos::FlatbufferDetachedBuffer<CameraConstants> ResolveCameraConstants(
    const CameraConstants &constants, std::string_view default_node_name,
    const CameraSerialLookup &serial_lookup,
    const CameraIntrinsicsLookup &intrinsics_lookup);

// Checks the parts of `constants` that the JSON schema can't: that each
// placement has fixed extrinsics (16 values), a camera number in
// [0, num_cameras), and a team number matching `team`, and that no node and
// camera number is listed twice across `calibration` and `placement`.  Legacy
// `calibration` entries are otherwise left alone.  Returns an error
// description, or nullopt if everything is fine.
std::optional<std::string> ValidateCameraConstants(
    const CameraConstants &constants, int team, int num_cameras = 4);

}  // namespace frc::vision

#endif  // FRC_VISION_CALIBRATION_CAMERA_CONSTANTS_RESOLVER_H_
