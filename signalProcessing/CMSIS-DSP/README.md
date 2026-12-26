# CMSIS-DSP (minimal in-tree copy)

This directory holds only the parts of Arm's CMSIS-DSP library that the
firmware build compiles or includes. It replaces the former
`signalProcessing/CMSIS_5` git submodule (the whole CMSIS_5 umbrella
repository), of which the firmware used nothing but these files.

- Upstream repository: https://github.com/ARM-software/CMSIS_5
- Tag: `5.9.0` (CMSIS-DSP 1.10.0)
- Commit: `2b7495b8535bdcb306dac29b9ded4cfb679d7e5c`
- License: Apache-2.0, see `LICENSE.txt` (copied from `CMSIS/DSP/LICENSE.txt`)

All files are byte-for-byte copies of the upstream files at that commit,
unmodified. No Sonar fixes have been applied to them.

| File here | Upstream path (under `CMSIS/DSP/`) | SHA-256 |
|---|---|---|
| `Include/arm_math_memory.h` | `Include/arm_math_memory.h` | `d5916539a16ad055c84a5bb5d5399fedd4a491e2c44a113dcce8ebb6dc7c089b` |
| `Include/arm_math_types.h` | `Include/arm_math_types.h` | `4c8451b4da0085ef63ef23db08c8dcf13dc2cc96c6bc4d3c584762d4aa75be5b` |
| `Include/dsp/controller_functions.h` | `Include/dsp/controller_functions.h` | `218d4f938dac3e88d216da628fe697f3e96391af7fa8fd9c5cde6603e003ec3a` |
| `Include/dsp/none.h` | `Include/dsp/none.h` | `ca27e36ba16457d2a9abc1f13e2e0f249ad6ba4642efc446aa2faeb5ace0a257` |
| `Include/dsp/utils.h` | `Include/dsp/utils.h` | `d775160cbb13e8a9da1e694a4829372865c94450b16103e480afd8b77b2f611c` |
| `Source/ControllerFunctions/arm_pid_init_f32.c` | `Source/ControllerFunctions/arm_pid_init_f32.c` | `b2c066d500f43525195b3c5efa727c195fa991c1dc48f8567d931b4817376b4f` |
| `LICENSE.txt` | `LICENSE.txt` | `b40930bbcf80744c86c46a12bc9da056641d722716c378f5659b9e555ef833e1` |
| `gcc.cmake` | `gcc.cmake` | `280461c3ff3dc5392bf309c92f8704f162be77cc3bd4c337d4e86dfde7cf6dcc` |

## Why these files

The firmware (`signalProcessing/src/cppmain.cpp`) includes
`dsp/controller_functions.h` and calls `arm_clarke_f32`, `arm_park_f32`,
`arm_inv_park_f32`, `arm_inv_clarke_f32` and `arm_pid_f32`, which are
`static inline` functions in that header, and `arm_pid_init_f32`, the only
CMSIS-DSP library function that ends up in the linked image. The header's
include closure is the five headers above. CMSIS Core headers
(`cmsis_compiler.h` and friends) come from ST's copy in `Drivers/CMSIS/Include`,
which was already first on the include path before this change.

`gcc.cmake` is the upstream GCC toolchain file that the top-level
`CMakeLists.txt` has always included; it is kept so the firmware's compile and
link flags stay the same.

## Updating

To move to a newer CMSIS-DSP, copy the same files from the new upstream
release (https://github.com/ARM-software/CMSIS-DSP), update the table above,
and compare the firmware image before and after.
