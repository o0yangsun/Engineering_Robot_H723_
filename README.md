# Engineering Robot H723

Vehicle-side STM32H723 firmware for the mobile robot's six-axis follower arm and signed-effort gripper.

[中文项目入口 / 历史笔记](#historical-note) · [System integration](https://github.com/o0yangsun/lerobot_h723/tree/review/latest-protocol) · [Deployment guide](https://github.com/o0yangsun/lerobot_h723/blob/review/latest-protocol/docs/deployment.md) · [Safety review](https://github.com/o0yangsun/lerobot_h723/blob/review/latest-protocol/docs/safety.md) · [Firmware license inventory](https://github.com/o0yangsun/lerobot_h723/blob/review/latest-protocol/docs/firmware-third-party-audit.md)

> **Review candidate, not a hardware-certified release.** CI builds the complete STM32 project in Debug and Release and runs host-side communication regressions. These checks do not prove physical USB timing, FreeRTOS scheduling, CAN motor behavior, gripper force or emergency-stop performance.

## Role in the system

This repository contains the vehicle/follower-side firmware. The PC integration uses an independent USB CDC connection:

| Message ID | Direction | Purpose |
|---|---|---|
| \`0x20\` | Vehicle → PC | Joint and gripper feedback |
| \`0x21\` | PC → Vehicle | Six-axis target and signed normalized gripper effort |

The firmware also contains the wider vehicle control application. The current LeRobot integration exposes the arm/gripper path; it does not imply that the mobile base is exposed as a LeRobot action.

## Hardware and software

- MCU: STM32H723, Cortex-M7.
- RTOS: FreeRTOS.
- Actuation: six-axis Damiao arm and a gripper controlled through a signed-effort command.
- Firmware language: C11 / C++17.
- Build system: CMake and Ninja.
- Cross compiler: \`arm-none-eabi-gcc\`.

## Build without flashing

The CI-observed build environment is Ubuntu 24.04, ARM GCC 13.2.1, CMake 4.0.3 and Ninja 1.11.1.4. The project requires CMake 3.28 or newer.

\`\`\`bash
sudo apt-get update
sudo apt-get install -y --no-install-recommends gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib
python -m pip install cmake==4.0.3 ninja==1.11.1.4

git clone -b review/pc-command-watchdog https://github.com/o0yangsun/Engineering_Robot_H723_.git
cd Engineering_Robot_H723_

cmake -S . -B build-debug -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build-debug --parallel 2

cmake -S . -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build-release --parallel 2
\`\`\`

Expected output: \`CtrBoard-H7_ALL.elf\`. This procedure only builds firmware; it does not connect to a debugger or flash a board.

## Review-branch communication behavior

- DTR transitions are treated as receive-session boundaries. Queued CDC packets and partial-frame parser state are cleared while the last accepted command is preserved.
- The current production PC-control path continues publishing and applying the last accepted target after a receive reset.
- There is no production communication-age timeout in this vehicle PC-control path. The arm may continue moving toward the retained target.
- DTR is not an emergency stop, a zero-target command or an automatic torque-release request.
- The existing wire protocol has no session ID/sequence field; DTR cannot identify an old payload that the host deliberately retransmits after reopening.

## Validation evidence

The host regression covers all 32 non-empty split positions of the \`0x21\` frame and verifies the production unpacking and PC-control branch. The downstream test also follows the decoded target through the production Topic wrappers and the \`DMmotorTask\` PC-control branch.

The Topic publish/subscribe functions and motor-control calls are stubbed in the host harness. This validates message propagation and branch behavior, not actual FreeRTOS concurrency, CAN transmission or physical motion.

- [Latest pinned three-repository integration](https://github.com/o0yangsun/lerobot_h723/actions/runs/50305135532)
- [Detailed regression evidence and limitations](https://github.com/o0yangsun/lerobot_h723/blob/review/latest-protocol/docs/three-repo-regression.md)

## Licensing

This repository has no top-level \`LICENSE\` file at the reviewed revision. It includes vendor SDK and third-party components with their own notices and terms. Do not apply the Python repository's Apache-2.0 license to this firmware tree. Preserve all component notices and consult the [license inventory](https://github.com/o0yangsun/lerobot_h723/blob/review/latest-protocol/docs/firmware-third-party-audit.md).

## Historical note

The former README contained a short 2025-10-16 USB CDC note: \`CDC_Receive_HS\` is a static callback in the ST USB CDC implementation; received bytes should be copied into an application-owned buffer rather than called directly from outside that module. This note is retained here as historical context, not as a complete current USB integration guide.
