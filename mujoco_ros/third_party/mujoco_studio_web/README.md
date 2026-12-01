# mujoco_studio_web

Browser state payload codec shared with the stock web client
(`mujoco-studio-wasm`).

- Source: `mujoco/studio/web/state_payload.{h,cc}` in the `mujoco-studio`
  4.0.1 sdist.
- Pin: 4.0.1. The wire format must match the prebuilt WASM client of the same
  version.
- Local changes: a provenance comment after the license header, and the
  repository `clang-format` style (the commit hook reformats all C++ files).
  Code and wire format are unchanged from upstream.

## Update procedure

1. Download the new `mujoco-studio` sdist and copy the two files over these.
2. Re-add the provenance comment with the new pin and run `clang-format -i`
   with the repository `.clang-format`.
3. Bump `mujoco-studio-wasm` to the same version.
4. Run `web_payload_test`.
