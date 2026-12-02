# 魔方机器人

四目摄像头识别、双夹爪还原的魔方机器人。上位机用 Python / OpenCV 同时识别魔方六个面的颜色，用 Kociemba 两阶段算法求出解法，再通过串口发给 STM32 下位机，由下位机驱动夹爪完成还原。

项目按 **电控 / 结构 / 视觉** 三部分组织：

```
.
├── 电控/                      STM32 下位机
│   ├── README.md
│   └── STM32工程/             Keil µVision 工程
│       ├── User/              main.c：收解法、夹持、换面、转动的主逻辑
│       ├── Hardware/          电机、夹爪、编码器、串口、按键、OLED 等驱动
│       ├── System/            延时、定时器
│       ├── Start/             启动文件和 Cortex-M3 内核文件
│       ├── Library/           STM32 标准外设库
│       └── project.uvprojx
├── 结构/                      SolidWorks 零件（.SLDPRT）与装配体（.SLDASM）
└── 视觉/                      上位机视觉程序
    ├── cube_v2.py
    └── requirements.txt
```

## 视觉（上位机）

### 识别流程（cube_v2.py）

1. 四个 USB 摄像头各取几帧（640×480），在每个色块上取一个小窗口，换算到 LAB 颜色空间后求平均颜色。
2. 以六个中心块的颜色为基准，把 54 个色块分到六种颜色。
3. 检查这个魔方状态是否合法（每种颜色 9 块，角块和棱块的配色与朝向都存在，扭转与翻转之和满足约束）。少数色块读错时按"改动最少"的原则改判；改不动或有歧义就判识别失败，不发送解法。
4. 用 kociemba 求解，并在程序内部的三维魔方模型上把解法转一遍，确认能还原。
5. 通过串口把解法发给下位机。

状态字符串按 U、R、F、D、L、B 六个面依次排列，每面 9 个色块。字母表示该色块与哪个面的中心块同色；U 上、D 下、F 前、B 后、L 左、R 右，都是机器人上的固定位置。

### 运行

```bash
cd 视觉
pip install -r requirements.txt

# 实机：打开界面。摄像头编号在 cube_v2.py 开头的 CAM_IDS 里修改
python cube_v2.py

# 离线：给四张 640×480 的照片，按摄像头 1–4 的顺序
python cube_v2.py --images cam1.jpg cam2.jpg cam3.jpg cam4.jpg

# 自检
python cube_v2.py --selftest
```

界面里可以手动识别，也可以自动识别（画面由动到静后自动开始）；还能锁定或恢复相机曝光、检测每个采样点离色块边缘的余量。串口默认关闭（`USE_SERIAL = False`），端口和波特率在文件开头的配置区修改。

运行环境：Windows，Python 3.13，OpenCV 4.13，numpy 2.5，kociemba 1.2.1。相机的手动曝光和白平衡依赖 DirectShow 后端。

`cube_v2.py` 目前通过了自检和两组实拍照片的离线验证，还没有在实机上完整测试。

## 电控（下位机）

MCU 为 STM32F103C8，Keil µVision 工程在 `电控/STM32工程/project.uvprojx`（ARM Compiler 5，ST-Link 下载调试）。上电后等待串口收到一条完整的解法，然后两侧夹紧，逐条执行转动（`MoveF` 先做换面动作把要转的面换到夹爪下，`oper` 完成转动），最后松开。详见 `电控/README.md`。

### 串口协议

上位机与下位机通过 USART1 通信，9600 波特，8 数据位，无校验，1 停止位。

- 每条消息以 `@` 开头、`\r\n` 结尾，中间是若干步转动，没有分隔符。
- 每步转动 = 面字母 + 转向数字：

  | 写法 | 对应解法 | 含义 |
  |---|---|---|
  | `R1` | `R` | 正对该面看，顺时针转 90° |
  | `R0` | `R'` | 正对该面看，逆时针转 90° |
  | `R2` | `R2` | 转 180° |

- 例：`@R0D0B0L0B1D0\r\n`

上位机一侧的代码在 `视觉/cube_v2.py`（`format_solution`、`SerialLink`），下位机一侧在 `电控/STM32工程/Hardware/Serial.c`。

## 结构

`结构/` 下是 SolidWorks 文件：31 个零件和 4 个装配体（`连接件.SLDASM`、`魔法魔方.SLDASM`、`cjd.SLDASM`、`装配体1.SLDASM`）。

## 第三方

- 求解：[kociemba](https://github.com/muodov/kociemba)，Kociemba 两阶段算法的 Python 实现。
- 下位机外设库：STM32 标准外设库（`电控/STM32工程/Library/`）。
