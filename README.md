# 折叠云台

本项目是基于 G-Master/GSRL 工程结构开发的折叠云台测试台固件。

## 硬件配置

- 测试台不包含 Yaw 轴。
- Pitch 轴采用 Z 形双关节折叠机构，由两台 DM4310 电机驱动。
- 下关节 DM4310：CAN ID 为 `1`，Master ID 为 `4`。
- 上关节 DM4310：CAN ID 为 `2`，Master ID 为 `5`。
- 摩擦轮由两台 M3508 电机驱动。
- 所有电机均连接至 `CAN1`。
- DR16 接收机连接至 C 板 UART。

## 工程结构

```text
.
|-- Chariot/      # 应用层控制器与参数
|-- Task/         # FreeRTOS 任务与中断回调转发
|-- GSRL/         # G-Master 标准库与设备驱动
|-- CubeMX_BSP/   # STM32CubeMX 板级支持包、启动文件及中间件
|-- CMakeLists.txt
`-- README.md
```

## 关键文件

- `Chariot/inc/para_gimbal.hpp`：集中定义电机 ID、CAN 总线选择、PID 参数、限位、方向极性以及 IMU 和 DR16 配置。
- `Chariot/src/crt_gimbal.cpp`：实现折叠 Pitch 机构控制、摩擦轮控制、DR16 模式处理以及 CAN/UART 初始化。
- `Task/src/tsk_gimbal.cpp`：创建并组装 PID、电机、IMU 和 `Gimbal` 对象。
- `Task/src/tsk_isr.cpp`：转发 DR16 UART 回调和 CAN 接收回调。
- `Task/src/tsk_usb.cpp`：USB 遥测任务。

## 当前控制映射

- DR16 右侧拨杆置于下位：进入无力模式，Pitch 电机和摩擦轮电机输出清零。
- DR16 右侧拨杆置于中位或上位：进入手动 Pitch 控制。
- DR16 右摇杆 Y 轴：调整 Pitch 目标角度增量。
- DR16 左侧拨杆由中位切换至上位：切换摩擦轮启停状态。

## 编译

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

编译成功后生成文件：`build/Debug/Fodable_gimbal.elf`。
