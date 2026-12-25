# <img src="upstream/icon.svg" width="40" alt=""> Cat Cursor

一只跟着鼠标跑的 Qt 6 桌宠。它会伸爪追光标、拨弄毛线球，等你停下来后趴下睡觉。鼠标可以点到猫咪下方的窗口，也可以直接拖动毛线球。

本项目经授权移植自 [Bitan Paul (@bitan_builds)](https://x.com/bitan_builds) 的 [Cat Cursor](https://cat-cursor-xi.vercel.app/)。可以在[原版动画页](https://cat-cursor-xi.vercel.app/#sheet)查看各个动作。

## 构建与运行

需要 C++17、CMake 3.19 或更高版本、Qt 6.8 或更高版本（Widgets 和 Multimedia）。请在开启桌面合成的 **Linux X11 会话**中运行。程序依赖 XInput 2 和 X Shape 扩展，暂不支持原生 Wayland。

### 安装依赖（UOS 25）

```bash
sudo apt install build-essential cmake ninja-build qt6-base-dev qt6-multimedia-dev \
    libx11-dev libxi-dev libxext-dev libqt6svg6
```

若希望猫咪在调节系统音量时回应，可安装 `pulseaudio-utils`，并确保 `pactl` 能连接到当前音频服务。

### 从仓库根目录构建并启动

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4
./build/cat-cursor
```

图标、动作数据和音效已编入可执行文件，无需额外复制。修改源码后，重新执行 `cmake --build build --parallel 4` 即可增量构建。

## 使用

单击托盘图标让猫咪叫一声。右键托盘图标可以切换橘猫、调整大小、开关毛线球和音效，或选择「演示全部动作」和「退出」。

启动时加上 `--orange --demo` 即可观看橘猫的动作演示。

```bash
./build/cat-cursor --orange --demo
```

启动参数可以组合使用。`--mute` 关闭音效，`--no-yarn` 隐藏毛线球，`--help` 显示完整帮助。

## 目录

- [src/](src/) — Qt 窗口、托盘、输入、动画主循环和毛线球交互
- [src/animation/](src/animation/) — 动作控制、手势识别和姿态采样
- [src/render/](src/render/) — 骨架、轮廓、绘制和特效
- [upstream/](upstream/) — 原项目图标、动作数据和音效
