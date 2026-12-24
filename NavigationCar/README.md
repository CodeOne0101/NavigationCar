# NavigationCar

USB CDC + CAN 四轮底盘下位机工程。以原 `Motor-control-1` 的 STM32F407ZG 硬件配置为基线，移除遥控，采用 ST 官方 USB Device CDC 中间件。

**当前源码启用台架软件使能，没有实体使能与急停 GPIO 保护，仅限架空联调。** 无输出检查请使用 `NAV_COMMISSIONED=0` 的锁定固件。

## 工程入口

- Keil：`MDK-ARM/NavigationCar.uvprojx`
- 配置：`Config/chassis_config.h`
- 控制入口：`Application/app_chassis.c`
- 无遥控协议补充：[Docs/usb_protocol.navigation.md](Docs/usb_protocol.navigation.md)
- 硬件和联调：[Docs/commissioning.md](Docs/commissioning.md)
- 原始协议保留在 `Docs/usb_protocol.original.md`，未覆盖原文。

## 已实现

- USB FS CDC，16 字节定长协议，CRC16/IBM-3740、小端编码、滑动拆帧。
- 接收环形缓存、到达时间记录、溢出及 USB 会话变更检测；回调不执行 PID。
- 非零授权号、零速首帧、独立序号、重复/逆序丢弃、200 ms 超时撤权。
- 10 ms 四轮速度闭环，50 ms 状态回传，四轮反馈时效与温度检查。
- CAN 标准帧 `0x200` 电流发送，严格接收 `0x201`～`0x204` 电机反馈。
- 可配置径向轮轴/切向滚动的全向轮运动学，并保留麦轮 X 型模型；比例限速，单位由 mm/s、mrad/s 转换为电机 RPM。
- 失效时撤权、清目标、清 PID、撤销待发 CAN 指令并尝试发送零电流。
- 独立看门狗；上电、复位和故障恢复后不会仅凭旧速度自动启动车辆。

ID 顺序：**1 左前、2 右前、3 右后、4 左后**。激光雷达、建图、定位、避障由上位机负责。

## 仍需确认

已确认：轮径 15 cm（半径 0.075 m）、全向轮、十字型布局、两条对角轮距均为 40 cm。尺寸已记录在 `Config/chassis_config.h`。

照片上方为车头，已选全向轮模型 2。照片显示轮轴近似指向中心、轮子沿周向滚动；暂按中心对称、45°、对角轮心距 40 cm 设置名义几何参数，半前后/左右轮距约 0.141421 m。照片不能代替精确测量，该假设须实测核对。

当前 `NAV_COMMISSIONED=1`、`NAV_SOFTWARE_ONLY_ARM=1`，两个输入配置均为 0。USB 与底盘连续就绪 200 ms 后自动分配授权号，仍需上位机新任务和零速握手。仍需核对板型、接线、几何尺寸、减速比和[各轮方向](Docs/omni_layout.md)。

未确认的参数没有擅自填写。没有动力电压传感器时不虚报动力失电；未安装遥控时不虚报遥控在线。

本工程当前以 Keil 工程和手工移植源文件为准。`Docs/Motor-control-1.baseline.ioc` **仅是原工程参考，不能当成 NavigationCar 的 USB 配置重新生成**；完整 CubeMX 再生成配置需在实板型号确认后补齐。

## 编译

本机 ARM Compiler 6.19 已编译并链接成功，输出：

```text
MDK-ARM/Objects/NavigationCar.axf
MDK-ARM/Objects/NavigationCar.hex
MDK-ARM/Objects/NavigationCar.map
```

```powershell
.\Tools\build_cli.ps1
```

默认编译器目录 `D:\keil\ARM\ARMCLANG\bin`，可通过 `-CompilerBin` 修改。也可在 Keil 中打开工程编译。`Tools/configure_project.ps1` 重建源文件分组，会覆盖手工添加的分组；一般不需要再次运行。命令行编译唯一提示为 ST 原启动文件使用的旧版 armasm 弃用提示。

## 离线测试

```powershell
python -m pip install --target Tests/.deps -r Tests/requirements.txt
python Tests/run_tests.py
```

实际 ARM C 模块在 Unicorn 中通过 **385 项断言**，不是用 Python 重写算法的替代测试。覆盖附件全部 CRC 样例、半帧/连帧、128 种单比特损坏及恢复、授权/撤权、超时、序号和时钟回绕、麦轮及全向轮解算、反馈时效和 PID。

尚未进行实板 USB 枚举、CAN 总线和电机运动测试。零电流不是机械急停或已验证的制动策略，不能凭软件测试推定停车距离。
