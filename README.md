# 基于树莓派 4B 的自平衡小车 (Raspberry Pi Self-Balancing Robot)

![Platform](https://img.shields.io/badge/Platform-Raspberry%20Pi%204B-cc2555.svg)
![Language](https://img.shields.io/badge/Language-Python%203-blue.svg)
![Control](https://img.shields.io/badge/Control-PID%20%2B%20Kalman-success.svg)

## 📌 项目概览
本项目利用微型计算机 **树莓派 4B (Raspberry Pi 4B)** 作为核心算力平台，配合 Python 环境开发的一款两轮自平衡小车。项目不仅涉及底层的硬件驱动，还深入探索了传感器融合算法与经典的闭环控制理论，实现了小车在复杂受力环境下的高动态自稳定。

## 📸 项目展示
请查阅最成功直立环和速度环.MP4

## 🛠️ 硬件架构
* **主控大脑**: Raspberry Pi 4B (负责统筹计算与算法运行)
* **姿态传感器**: MPU6050 (六轴惯性测量单元，提供加速度与角速度数据)
* **执行单元**: 直流有刷电机 + 编码器 (用于获取实时转速与行驶里程)
* **电机驱动**: [TB6612]

## 🧠 核心算法与软件架构 (`main.py`)
本项目的核心控制流全部封装在 `main.py` 中，主要包含以下三大算法模块：

1. **传感器数据采集与 I2C 通信**: 
   编写底层驱动，通过树莓派的 I2C 接口高速读取 MPU6050 的原始物理数据。
2. **卡尔曼滤波 (Kalman Filter) 姿态解算**: 
   针对加速度计易受高频震动干扰、陀螺仪存在低频温漂的问题，引入卡尔曼滤波算法进行传感器数据融合，输出平滑且精准的小车倾角（Pitch/Roll）。
3. **PID 闭环平衡控制**: 
   将卡尔曼滤波输出的实际角度与目标角度进行比对，通过核心的比例 (P)、积分 (I)、微分 (D) 控制算法计算出目标 PWM 占空比，动态调节电机正反转与转速，实现倒立摆的自平衡。

## 🚀 快速开始

### 1. 环境依赖
确保你的树莓派已经安装了 Python 3，并且启用了 I2C 接口。需要安装以下核心库：
```bash
sudo apt-get update
sudo apt-get install python3-smbus

```markdown
```

### 2\. 运行主程序

连接好硬件后，直接在终端赋予权限并运行：

```bash
python3 main.py
```

## 📁 仓库文件结构

  * `main.py`: 主控制循环与核心算法文件（包含 MPU6050 读取、卡尔曼滤波与 PID 控制）。
  * `image_4126af.png`: 项目展示图片或测试波形图。

## 🔗 演示视频

  * 请查阅最成功直立环和速度环.MP4
  * 答辩视频是项目的最后答辩

<!-- end list -->

```
```
