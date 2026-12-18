# Fodable Gimbal 折叠云台

基于 G-Master/GSRL 工程结构的折叠云台测试台固件。

## 硬件

- 无 yaw（偏航）轴。
- pitch（俯仰）采用 Z 形折叠机构，由两台 DM4310 电机驱动。
- 下层 DM4310 的 CAN ID 为 `1`，主机 ID 为 `4`。
- 上层 DM4310 的 CAN ID 为 `2`，主机 ID 为 `5`。
- 摩擦轮由两台 M3508 电机驱动。
- 所有电机均连接到 `CAN1`。
- DR16 接收机连接到 C 板 UART。

## 目录结构

```text
.
|-- Chariot/      # 应用层控制器与参数
|-- Task/         # FreeRTOS 任务与中断转发
|-- GSRL/         # G-Master 标准库与设备驱动
|-- CubeMX_BSP/   # STM32CubeMX 板级支持包、启动代码与中间件
|-- CMakeLists.txt
`-- README.md
```

## 主要文件

- `Chariot/inc/para_gimbal.hpp` 集中定义电机 ID、CAN 总线选择、PID 增益、限幅、极性以及 IMU 和 DR16 配置。
- `Chariot/src/crt_gimbal.cpp` 实现折叠俯仰控制、摩擦轮控制、DR16 模式处理和 CAN/UART 初始化。
- `Task/src/tsk_gimbal.cpp` 组装 PID、电机、IMU 和 `Gimbal` 对象。
- `Task/src/tsk_isr.cpp` 转发 DR16 UART 回调和 CAN 接收回调。
- `Task/src/tsk_usb.cpp` 实现 USB 遥测任务。

## 当前遥控映射

- DR16 右拨杆下档进入无力模式，俯仰电机与摩擦轮电机输出为零。
- DR16 右拨杆中档或上档启用手动俯仰控制。
- DR16 右摇杆 Y 轴控制俯仰目标增量。
- DR16 左拨杆从中档切换到上档时，切换摩擦轮启停状态。

## 构建

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

已验证的构建产物为 `build/Debug/Fodable_gimbal.elf`。
