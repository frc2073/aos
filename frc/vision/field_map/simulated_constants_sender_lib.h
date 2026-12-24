#ifndef FRC_VISION_FIELD_MAP_SIMULATED_CONSTANTS_SENDER_LIB_H_
#define FRC_VISION_FIELD_MAP_SIMULATED_CONSTANTS_SENDER_LIB_H_

#include <string_view>

#include "absl/log/absl_check.h"

#include "aos/events/simulated_event_loop.h"
#include "aos/json_to_flatbuffer.h"
#include "frc/vision/calibration/camera_constants_resolver.h"
#include "frc/vision/camera_constants_generated.h"
#include "frc/vision/camera_constants_list_generated.h"
#include "frc/vision/field_map/field_map_constants_sender_lib.h"

namespace frc::vision::swerve_localizer {

class SimulatedConstantsSender {
 public:
  SimulatedConstantsSender(aos::SimulatedEventLoopFactory *factory, int team,
                           const std::string_view constants_path,
                           std::string_view robot_name = "blackbeard") {
    for (const aos::Node *node : factory->nodes()) {
      std::unique_ptr<aos::EventLoop> event_loop =
          factory->MakeEventLoop("constants_sender", node);
      const aos::FlatbufferDetachedBuffer<CameraConstantsList> list =
          aos::JsonFileToFlatbuffer<CameraConstantsList>(constants_path);
      const TeamAndCameraConstants *robot_constants =
          FindRobotCameraConstants(list.message(), team, robot_name);
      ABSL_CHECK(robot_constants != nullptr && robot_constants->has_data())
          << ": There was no match for team " << team << " robot "
          << robot_name << " in " << constants_path;
      // There are no cameras plugged in during simulation, so cameras listed
      // by placement get the default intrinsics.
      const aos::FlatbufferDetachedBuffer<CameraConstants> resolved =
          ResolveCameraConstants(
              *robot_constants->data(),
              node != nullptr ? node->name()->string_view() : "",
              [](int) { return std::nullopt; },
              [](std::string_view) { return std::nullopt; });
      aos::Sender<CameraConstants> sender =
          event_loop->MakeSender<CameraConstants>("/constants");
      sender.CheckOk(sender.Send(resolved));
    }
  }
};

class SimulatedFieldMapSender {
 public:
  SimulatedFieldMapSender(aos::SimulatedEventLoopFactory *factory,
                          const std::string_view field_map_json_path) {
    aos::FlatbufferDetachedBuffer<FieldMap> field_map =
        aos::JsonFileToFlatbuffer<FieldMap>(field_map_json_path);

    for (const aos::Node *node : factory->nodes()) {
      std::unique_ptr<aos::EventLoop> event_loop =
          factory->MakeEventLoop("field_constants_sender", node);
      SendFieldMap(event_loop.get(), &field_map.message(), "simulated_map");
    }
  }
};

}  // namespace frc::vision::swerve_localizer

#endif  // FRC_VISION_FIELD_MAP_SIMULATED_CONSTANTS_SENDER_LIB_H_
