load("@bazel_lib//lib:run_binary.bzl", "run_binary")

# Validates constants.json file and outputs a formatted version.
# `team_files` are the placements/<team>/*.json and intrinsics/<team>/*.json
# files, which are validated against their team directory too.
# TODO(austin): Make this generic
def camera_constants_json(name, src, out, team_files = []):
    run_binary(
        name = name,
        tool = Label("//frc/vision/calibration:camera_constants_formatter"),
        srcs = [src] + team_files,
        outs = [out],
        args = ["$(location %s)" % (src)] + ["$(location %s)" % (out)] +
               ["$(location %s)" % (f) for f in team_files],
        visibility = ["//visibility:public"],
    )
