NOVA  视觉算法中期考核    2026-12-13

先看哪一份
  查看考核证据 → 打开技术说明.pdf 第 1 页，再播放视频 01、02。视频 03 对应新版虚拟机验证。
  复算已存数据 → 看下面的“快速核对”。只需 Python 3，Windows 也可运行。
  复现 C++ 视觉 → 用 Ubuntu 24.04，按第一、二节准备环境，再选第三节或第四节运行。
  接相机或测试树莓派 → 直接看第五节。只看画面可以跳过 ROS 2 和 Gazebo。
  版本核对 → 仓库地址.txt 记录 GitHub 基线与随包 Git 提交。

快速核对
在解压后的项目根目录打开终端，依次执行
    python3 scripts/check_results.py
    python3 scripts/check_results.py 结果/虚拟机
    python3 scripts/check_results.py 结果/本次验证
    python3 scripts/check_results.py 结果/本次验证/单线程复测

Windows 用户把 python3 换成 python。脚本只读取日志。退出码 0 代表四项均达到 5，
1 代表该轮未完成四阶段，2 提示文件或数据错误。每轮独立核对，不跨轮合计。
历史主记录输出 4/4，累计 5、5、35、34，首次全部满 5 为仿真第 44.800 秒。
历史虚拟机轮为 2/4。新版的三线程和单线程两轮均为 2/4，计数为 5、5、4、0。
两轮确认最后一块待激活靶超时后手动停止，vm_summary.json 如实保留 interrupted。
原实测视频 01 约 00:24 看左下角 completed=4/4。视频 03 约 00:02.5 可看到两种灯效及位姿、转角。
历史视频与数据保留采集当时的版本。视频进度条、仿真时钟和电脑时间各自独立。
原日志中旧脚本打印的 estimated assessment 是自估值。实际评分以评委判定为准。
若需对照历史 Python 源码，可按仓库地址.txt 检出后在解压目录运行
    git -C ../nova-code-check show 5f51b93:code/vision_core.py
该命令只显示历史文件。以下构建和运行步骤针对 C++ 复核版。

一、准备目录

在 Ubuntu 解压 ZIP，将里面的 NOVA_midterm 文件夹移到主目录。打开它应直接看到 scripts、代码和视频。按 Ctrl+Alt+T 打开终端。粘贴用 Ctrl+Shift+V，停止运行用 Ctrl+C。

    cd ~/NOVA_midterm
    ls scripts 代码 upstream/robomini_sim

下面统一用 ~/robomini_sim_nova_dec13 存仿真源码和编译产物。每个终端都在命令中设置同一个目录。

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

完整仿真还需构建随包官方工程。首次使用请保留以下新目录，避免复用旧版仿真。
    cd ~/NOVA_midterm
    export ROBOMINI_SIM_ROOT="$HOME/robomini_sim_nova_dec13"
    bash scripts/02_build.sh

看到 BUILD PASSED 后继续。02 会自动完成 C++ 构建和离线测试。
已在本机编译过同一快照的用户，可以在所有终端统一指定其路径。

三、分三个终端启动

按顺序运行 A、B、C。每开一个终端都粘贴对应的整段命令。脚本运行时保留终端。

终端 A  启动仿真

    cd ~/NOVA_midterm
    export ROBOMINI_SIM_ROOT="$HOME/robomini_sim_nova_dec13"
    bash scripts/03_new_run.sh
    bash scripts/04_sim.sh

终端 B  记录裁判计数

    cd ~/NOVA_midterm
    export ROBOMINI_SIM_ROOT="$HOME/robomini_sim_nova_dec13"
    bash scripts/05_observe.sh

等屏幕出现 [0, 0, 0, 0]、shots=0。

终端 C  启动视觉

    cd ~/NOVA_midterm
    export ROBOMINI_SIM_ROOT="$HOME/robomini_sim_nova_dec13"
    bash scripts/06_vision.sh --fire


视觉窗口中，黄色 PENDING 表示待激活，绿色 ACTIVE 表示已激活。
左上角 t、r 为位姿，ABS 为绝对角，TURN 为相对当前方向的转角。S 保存截图，Q 退出视觉。
计数按固定、随机固定、小能量、大能量排列。四项均达到 5 时完成一轮验证。
停止顺序为 C、B、A，每个终端按 Ctrl+C。重新测试时从终端 A 新建轮次。
只查看画面时，去掉终端 C 命令末尾的 --fire。以上步骤仅用于随包仿真。

四、无桌面复现与录屏（可代替第三节）
先停止其他仿真终端。已完成第二节后，执行
    cd ~/NOVA_midterm
    export ROBOMINI_SIM_ROOT="$HOME/robomini_sim_nova_dec13"
    /usr/bin/python3 scripts/run_and_record.py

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

若虚拟机画面更新很慢，可将第四节运行命令换成 LP_NUM_THREADS=1 /usr/bin/python3 scripts/run_and_record.py。
程序在 vm_summary.json 记录线程设置，默认使用 3 个软件渲染线程。两种线程数在本次虚拟机测试中均出现第三阶段停滞。

如果 VirtualBox 输出 eglInitialize failed 或 OpenGL 3.3 is not supported，可用下列命令在本次进程内隔离虚拟显卡，改用 Mesa 软件渲染。用于此问题的命令从本节的 cd 和 export 之后开始：

    sudo apt install proot
    mkdir -p "$HOME/.nova-empty-dri"
    EGL_PLATFORM=surfaceless GALLIUM_DRIVER=llvmpipe proot -b "$HOME/.nova-empty-dri:/dev/dri!" /usr/bin/python3 scripts/run_and_record.py


五、真实相机与树莓派

队内选型为发射架 OV2710、拾取车 IMX307，计算平台选用树莓派。先逐个接入测试。
确认购买的模组是 USB UVC 接口，再使用下面的步骤。传感器名称不能确定接口、帧率或设备号。
若是 CSI 排线版，需要按具体板卡配套驱动接入。下面的 USB 命令仅适用于提供 V4L2 视频流的设备。

在树莓派的桌面系统或 Ubuntu 上，将整个解压目录放在主目录，改名为 NOVA_midterm。
在本机编译，电脑上编译的程序不能直接复制到 ARM 树莓派运行。
    cd ~/NOVA_midterm
    sudo apt update
    sudo apt install build-essential cmake libopencv-dev v4l-utils
    cmake -S 代码/cpp -B build-camera -DNOVA_SIM=OFF -DCMAKE_BUILD_TYPE=Release
    cmake --build build-camera --parallel 2
    v4l2-ctl --list-devices

只插一台，记下该设备下的视频节点。以下用 /dev/video0 举例，按实际结果替换。
    v4l2-ctl -d /dev/video0 --list-formats-ext
    ./build-camera/camera_view camera /dev/video0

看到 LIVE USB，移动手掌确认画面随之变化。按 S 保存截图，按 Q 退出。拔下后换另一台，重复检查。
无桌面时用下面的命令试读 60 帧并保存首帧，该操作仅检查取流。
    ./build-camera/camera_view camera /dev/video0 --headless --save-first
    ls 复现结果/相机

若设备打不开，先关掉占用相机的视频软件，再检查设备号和系统访问权限。
重插后设备号可能变化，可检查 ls -l /dev/v4l/by-id/ 并使用实际存在的稳定路径。
若只有视频文件，以下命令可核验解码与截图。REPLAY 标签表示回放。
    ./build-camera/camera_view replay 视频/02_真实相机展示.webm --headless --save-first

视频/02 记录的是历史 Python 实时预览，源文件为代码/usb_camera.py。新版 C++ 预览独立运行。
当前未取得两款最终模组在树莓派上的实时测试记录，无法用这段回放证明上板性能。
