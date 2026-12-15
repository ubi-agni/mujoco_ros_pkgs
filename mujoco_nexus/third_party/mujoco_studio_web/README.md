# mujoco_studio_web

Browser state payload codec shared with the stock web client
(`mujoco-studio-wasm`).

- Source: `mujoco/studio/web/state_payload.{h,cc}` in the `mujoco-studio`
  4.1.0 sdist.
- Pin: 4.1.0. The wire format must match the prebuilt WASM client of the same
  version.
- Local changes: a provenance comment after the license header, and the
  repository `clang-format` style (the commit hook reformats all C++ files).
  Code and wire format are unchanged from upstream.

Used by the web viewer listener (`mujoco_nexus/src/studio/web/`), which serves
the browser client of the same version. The listener checks at startup that
the host MuJoCo library is 4.1.0.

## Update procedure

1. Download the new `mujoco-studio` sdist and copy the two files over these.
2. Re-add the provenance comment with the new pin and run `clang-format -i`
   with the repository `.clang-format`.
3. Bump `mujoco-studio-wasm` to the same version.
4. Change `kWebClientVersion` in `asset_probe.hpp` and update the pip pins in
   the docs.
5. Update the `ui_codec`, `headless_ui_session` and `logging.h` copies in
   `mujoco_studio/library/src/web/` (see its README).
6. Run `web_payload_test`, then the other web viewer tests.
