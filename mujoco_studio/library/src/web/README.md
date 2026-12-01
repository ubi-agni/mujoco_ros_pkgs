# Vendored web UI pieces

Browser UI codec and headless Dear ImGui session of the stock MuJoCo Studio
web viewer.

- Source: `mujoco/studio/web/` in the `mujoco-studio` 4.0.1 sdist
  (`ui_codec.{h,cc}`, `headless_ui_session.{h,cc}`, `logging.h`).
- Pin: 4.0.1. The wire format must match the prebuilt WASM client
  (`mujoco-studio-wasm`) of the same version.
- Local changes: a provenance comment after the license header, and the
  repository `clang-format` style. `headless_ui_session` is driven by
  `studio/web/web_ui_port.cc` instead of Python.
- Not ported: upstream's `ui_codec_test.cc` and `headless_ui_session_test.cc`.
  They need Dear ImGui types that are private to `libmujoco_studio`.
  `mujoco_ros`'s `studio_web_ui_port_test` checks the wire bytes instead.

## Update procedure

1. Copy the new files from the sdist over these.
2. Re-add the provenance comment with the new pin and run `clang-format -i`.
3. Keep `studio/web/web_ui_port.cc` in step with the new session API.
4. Follow the update steps in `mujoco_ros/third_party/mujoco_studio_web/README.md`.
