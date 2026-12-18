NOVA 视觉算法  |  midterm-verified 分支  |  2026-12-18

在仓库根目录复核已有结果，仅需要 Python 3.8 或更新版本。
    python3 复核四阶段.py
    python3 结果/重复性测试/verify_runs.py

以下操作用于重新运行。

一、准备目录

在 Ubuntu 主目录下使用 git clone -b midterm-verified https://github.com/hana0611/robomini-vision-midterm.git NOVA_midterm 下载。若同名目录已存在，另选目录并相应替换下面的路径。按 Ctrl+Alt+T 打开终端。粘贴用 Ctrl+Shift+V，停止运行用 Ctrl+C。

    cd ~/NOVA_midterm
    ls scripts 代码 upstream/robomini_sim

下面统一用 ~/robomini_sim_nova_1217 存仿真源码和编译产物。每个终端都在命令中设置同一个目录。

二、检查和构建

如果 /opt/ros/jazzy/setup.bash 存在，跳到下面的环境检查。全新的 Ubuntu 24.04 可在终端依次粘贴下面的命令安装 Jazzy。安装询问是否确认时，按 Y 再按回车。

    sudo apt update
    sudo apt install curl software-properties-common
    sudo add-apt-repository universe
    tag=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest)
    tag=${tag##*/}
    curl -fL -o /tmp/nova-ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$tag/ros2-apt-source_${tag}.noble_all.deb"
    sudo apt install /tmp/nova-ros2-apt-source.deb
    sudo apt update
    sudo apt install ros-jazzy-ros-base

参考 ROS 2 Jazzy 官方安装说明 https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
官方软件源配置原文 https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/_Apt-Repositories.rst


首次复现请安装完整依赖。之前已经装过 ROS 2 的电脑也需要 C++ 开发头文件。
    cd ~/NOVA_midterm
    bash scripts/01_dependencies.sh
    bash scripts/00_check.sh

只想先测视觉算法，可以在有系统 Python 的 Ubuntu 上单独执行
    cd ~/NOVA_midterm
    sudo apt update
    sudo apt install build-essential cmake libopencv-dev python3-dev pybind11-dev python3-opencv python3-numpy
    bash scripts/build_cpp.sh

这个命令构建 C++ 模块 nova_cv 和独立预览程序 camera_view，并自动运行离线测试。
检查输出是否包含 32 projected 和 4 adjacent-bar。离线合成图只检查模块行为。
如果提示找不到 nova_cv，请退出 Conda，在项目根目录用系统 Python 重新执行该构建命令。

完整仿真需联网下载官方工程。脚本 02 在新目录检出固定提交 7cb6561，仓库自带的状态机仅供离线复核。首次使用请保留以下新目录，避免复用旧版仿真。
    cd ~/NOVA_midterm
    export ROBOMINI_SIM_ROOT="$HOME/robomini_sim_nova_1217"
    bash scripts/02_build.sh

看到 BUILD PASSED 后继续。02 会自动完成 C++ 构建和离线测试。
已在本机编译过同一快照的用户，可以在所有终端统一指定其路径。

三、分三个终端启动

按顺序运行 A、B、C。每开一个终端都粘贴对应的整段命令。脚本运行时保留终端。

终端 A  启动仿真

    cd ~/NOVA_midterm
    export ROBOMINI_SIM_ROOT="$HOME/robomini_sim_nova_1217"
    bash scripts/03_new_run.sh
    bash scripts/04_sim.sh

终端 B  记录裁判计数

    cd ~/NOVA_midterm
    export ROBOMINI_SIM_ROOT="$HOME/robomini_sim_nova_1217"
    bash scripts/05_observe.sh

等屏幕出现 [0, 0, 0, 0]、shots=0。

终端 C  启动视觉

    cd ~/NOVA_midterm
    export ROBOMINI_SIM_ROOT="$HOME/robomini_sim_nova_1217"
    bash scripts/06_vision.sh --fire


视觉窗口中，黄色 PENDING 表示待激活，绿色 ACTIVE 表示已激活。
左上角 t、r 为位姿，ABS 为绝对角，TURN 为相对当前方向的转角。S 保存截图，Q 退出视觉。
计数按固定、随机固定、小能量、大能量排列。四项均达到 5 时完成一轮验证。
停止顺序为 C、B、A，每个终端按 Ctrl+C。重新测试时从终端 A 新建轮次。
只查看画面时，去掉终端 C 命令末尾的 --fire。以上步骤仅用于仿真。

四、无桌面复现与录屏（可代替第三节）
先停止其他仿真终端。已完成第二节后，执行
    cd ~/NOVA_midterm
    export ROBOMINI_SIM_ROOT="$HOME/robomini_sim_nova_1217"
    LP_NUM_THREADS=8 NOVA_CONTROL_LOG=1 /usr/bin/python3 scripts/run_and_record.py

程序新建一轮，核对初始计数并启动视觉。看到 NOVA_VISION_ROWS 表示已有解算记录。
出现 all_four_complete 表示四阶段各满 5。若显示 time_limit、incomplete 或 interrupted，
说明本轮超时、发生错误或被中止。仿真速度受电脑性能影响，结果按本轮记录核实。
查看最新一轮可执行
    run_dir="$(cat 复现结果/当前轮次.txt)"
    ls "$run_dir"
    /usr/bin/python3 scripts/check_results.py "$run_dir"

reproduction.avi 以 12 fps 播放抽取的标注帧。丢帧时播放快于仿真时间，结尾保留约 2 秒计分画面。
Image 是图像时间，Score update 是最近一次计分变化的时间。视频与上一版桌面录像的时间轴不同。
vm_summary.json 是本轮结果。score/score.csv 为裁判计数，vision/vision.csv 记录成功解算。
vision/frames.csv 只记录进入处理的图像。stale 表示时序检查失败，pending_count 表示待激活数量异常，
rejected 表示位姿或几何检查未通过，no_solution 表示尚无有效解。没有新行时先看各进程日志。
若看到最后一个待激活靶切换为 None 且计数长期不再变化，保留日志，Ctrl+C 停止，再开新轮。

视频 04 的 vm_summary.json 记录了 8 个软件渲染线程，control.csv 随该轮保存。脚本默认值为 3。
核查 VirtualBox 的启动记录后确认，视频 04 所在轮次分配了 8 个虚拟 CPU、12 GiB 内存及 256 MiB 显存。
同版对照轮分配 4 个虚拟 CPU、8 GiB 内存及 128 MiB 显存。软件渲染线程数分别为 8 和 3。多项配置同时变化。

如果 VirtualBox 输出 eglInitialize failed 或 OpenGL 3.3 is not supported，可用下列命令在本次进程内隔离虚拟显卡，改用 Mesa 软件渲染。用于此问题的命令从本节的 cd 和 export 之后开始：

    sudo apt install proot
    mkdir -p "$HOME/.nova-empty-dri"
    LP_NUM_THREADS=8 NOVA_CONTROL_LOG=1 EGL_PLATFORM=surfaceless GALLIUM_DRIVER=llvmpipe proot -b "$HOME/.nova-empty-dri:/dev/dri!" /usr/bin/python3 scripts/run_and_record.py
