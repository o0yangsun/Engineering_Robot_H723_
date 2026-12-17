# Engineering_Robot_H723

## Review build / 审查版本构建

STM32H723 vehicle-side firmware for a six-axis arm, signed-effort gripper and mobile robot. / 六轴从臂、力矩夹爪及移动机器人车端固件。

Linux host CI checks the isolated communication review models and builds the complete STM32 project in Debug and Release. The review models are not integrated into the live USB/motor tasks. / CI 已建立无硬件通信回归及完整固件 Debug/Release 编译；独立通信审查模块未接入真实执行路径。

```sh
# Ubuntu 24.04, ARM GCC 13.2.1 observed in CI
sudo apt-get update
sudo apt-get install -y --no-install-recommends gcc-arm-none-eabi libnewlib-arm-none-eabi libstdc++-arm-none-eabi-newlib
# In a Python virtual environment:
python -m pip install cmake==4.0.3 ninja==1.11.1.4
cmake -S . -B build-debug -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build-debug --parallel 2
cmake -S . -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build-release --parallel 2
```

Expected ELF / 目标文件: `CtrBoard-H7_ALL.elf`. This is build-only; no flash or hardware connection. Release retains the existing optimization flags. 编译通过不代表当前修订已完成实机验收。

System integration / 系统入口：[lerobot_h723 review](https://github.com/o0yangsun/lerobot_h723/tree/review/latest-protocol) · [Deployment / 部署指南](https://github.com/o0yangsun/lerobot_h723/blob/review/latest-protocol/docs/deployment.md) · [Pinned CI evidence / 验证记录](https://github.com/o0yangsun/lerobot_h723/blob/review/latest-protocol/docs/three-repo-regression.md).

Licensing / 许可：this is a mixed-license firmware tree with vendor SDK and third-party code; retain component licenses. No blanket Apache-2.0 claim is made. See [inventory / 第三方审计](https://github.com/o0yangsun/lerobot_h723/blob/review/latest-protocol/docs/firmware-third-party-audit.md). Historical hardware notes below do not certify this review revision.


STM32H723，工程机器人


###
2025.10.16

注册发布者时候，名字超过了11个字节

CDC_Receive_HS函数为usbd_cdc.c文件里面的静态函数，外部不能调用，他在接收到数据后自动调用
，修改函数，将里面的值复制到新建缓冲区即可
