# XY_Bot — STM32F103 双轴 XY 平台控制器

XY 直角坐标平台：STM32F103VET6 + 两路 BeeS 步进/伺服（RS485），
支持回零、直线/圆弧/椭圆/贝塞尔插补、随机演示、长时间压力测试，配套安卓控制 App。

- 固件：`build/xy_bot.bin`（约 20KB，Flash 4%）
- 主频：HSE 8MHz ×9 = **72MHz**
- 机械：同步轮传动，一圈 40mm，51200 pulse/圈 → **1280 pulse/mm**
- 行程：X 0~240mm，Y 0~180mm（0 = 负限位）

## 轴映射

| 轴 | 电机 ID | 说明 |
|---|---|---|
| X | 1 | 回零方向 -1（电机负方向 = 轴负方向） |
| Y | 0 | 同上 |

## 控制台（USART1，115200）

```
home [x|y|all]                     回零（电平0 → 无感500/300 → 偏移3000 → 速度100 → 使能limit off → 模式40）
pos                                读两轴位置（mm）
zero [x|y|all]                     当前位置清零
move <x_mm> <y_mm> [mm/s]          双轴直线插补
movep <x> <y>                      同上，单位 pulse
jog <x|y> <mm>                     单轴点动
xy square <mm> [mm/s]              方框
xy circle <dia_mm> [points] [mm/s] 整圆（连续圆弧插补）
ellipse <长轴mm> [mm/s]            椭圆，长短轴 2:1
bezier <x1 y1 x2 y2 x3 y3> [mm/s]  三次贝塞尔
rndpt [mm/s]                       随机点（单次）
rndpts [n] [mm/s]                  连续随机点，n=0 一直跑
rndcir [n] [mm/s]                  随机圆
rndsq  [n] [mm/s]                  随机正方形
rndbez [n] [mm/s]                  随机贝塞尔
rand [points] [arcs]               随机点 + 随机圆
stress [minutes]                   混合压力测试，0 = 永久
stop / abort                       结束当前演示（运动中有效）
diag [r_mm] [mm/s]                 中心圆 + 外切正方形对比
```

## 关键实现

- 双轴共用一帧 **128 字节 SIP 广播**，严格 **10ms** 一帧（DWT 周期计数做绝对节拍，名义时间算位置）；
- 位置序列用 smoothstep 重标定，起止速度为 0；
- 圆弧：参数方程 + 256 点正弦表（16384 刻度）+ 线性插值，半径误差 < 0.01mm；
- 贝塞尔：三次曲线，24 段采样估长，按弧长规划时长；
- 演示中 STOP 开关 = 暂停/释放，`stop` 命令 = 结束演示；
- 错误灯 PD1 常亮 = 总线没扫到电机。

## 引脚

| 功能 | 引脚 |
|---|---|
| X0~X3 输入 | PB5 / PB4 / PC9 / PB3 |
| Y0~Y3 输出 | PC6 / PE9 / PE13 / PE14 |
| 停止开关 PD3（高=停） | PD3 |
| 运行灯 / 错误灯（低亮） | PD0 / PD1 |
| RS485 TX/RX/DE | PD8 / PD9 / PA8 |
| 控制台串口 | PA9 / PA10 |
| SWD | PA13 / PA14 |

## 安卓 App（app/）

WebView 游戏风界面：HUD 坐标、工作区地图+轨迹、摇杆点动、演示模式（随机点/圆/方/混合）、开始/停止。

通信链路：App → `127.0.0.1:8738`（B-Link 后台服务）→ BLE → B-Link → 串口 → 本固件。

构建：`cd app && ./build.sh`（需要 Android SDK + build-tools）。

## 烧录

B-Link（SWD），`build/xy_bot.bin`，BOOT0 低电平。
