# 电控

STM32F103C8 下位机：接收上位机发来的解法，驱动两条机械臂和夹爪完成还原。

## 目录

```
电控/
├── README.md
└── STM32工程/                 Keil µVision 工程
    ├── project.uvprojx        工程文件（器件 STM32F103C8，ARM Compiler 5）
    ├── project.uvoptx         调试与下载设置（ST-Link）
    ├── User/main.c            主逻辑：串口收解法 → 夹紧 → 逐条执行转动 → 松开
    ├── Hardware/              驱动：Serial（USART1）、ZDTMotor（左/右臂转动）、
    │                          TB6600（左/右夹爪）、Encoder、Key、Servo、PWM、OLED、LED、StepMotor
    ├── System/                Delay、Timer、sys
    ├── Start/                 启动文件和 Cortex-M3 内核文件
    └── Library/               STM32 标准外设库
```

用 Keil µVision 打开 `STM32工程/project.uvprojx`，编译后下载即可。编译产物（`Objects/`、`Listings/`）不纳入版本管理。

## 串口协议

- USART1：PA9 发送、PA10 接收；9600 波特，8 数据位，无校验，1 停止位。
- 上位机发来的每条消息以 `@` 开头、`\r\n` 结尾，中间是若干步转动，没有分隔符。`Hardware/Serial.c` 里的中断服务函数收到 `@` 后开始接收，收到 `\r\n` 后置位 `Serial_RxFlag`，数据存入 `Serial_RxPacket`（不含 `@` 和 `\r\n`）。
- 每步转动 = 面字母 + 转向数字：
  - 面字母：U 上、D 下、F 前、B 后、L 左、R 右，是机器人上的固定位置。
  - `1`：对应解法里的 `R`，正对该面看顺时针转 90°。
  - `0`：对应解法里的 `R'`，正对该面看逆时针转 90°。
  - `2`：对应解法里的 `R2`，转 180°。
- 例：`@R0D0B0L0B1D0\r\n` 表示依次执行 R 逆、D 逆、B 逆、L 逆、B 顺、D 逆。

上位机一侧的发送代码在 `视觉/cube_v2.py`（`format_solution`、`SerialLink`）。

## main.c 里的几个函数

- `MoveF(face)`：根据当前夹持状态做换面动作，把要转的面换到夹爪下；魔方整体翻转时由 `CCRef` 更新姿态编号 `Cube_Cond`。
- `SolRef(solution, i)`：按当前姿态把下一条转动的面字母换算到此刻的夹持方向。
- `oper(kind)`：执行一步转动（90° 或 180°），并维护夹持状态 `Arm_Cond`。
- `LClamp` / `RClamp` / `LArm` / `RArm`：夹爪和机械臂的动作，参数是（方向、角度、速度、加速度）。

`main()` 里还接了四个按键：1、3 号键松开左、右夹爪，2、4 号键夹紧。
