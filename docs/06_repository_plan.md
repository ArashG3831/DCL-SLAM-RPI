<div dir="rtl" lang="fa">

# نصب روی برد ربات ۲

## پیش‌نیازها

ساخت اصلی روی Debian Trixie ۶۴ بیتی انجام شده است. روی برد تازه، نسخه ۶۴ بیتی سازگار با مدل Raspberry Pi را نصب کنید. برای بررسی نسخه سیستم‌عامل از <span dir="ltr">`cat /etc/os-release`</span> استفاده کنید. خروجی <span dir="ltr">`uname -m`</span> باید <span dir="ltr">`aarch64`</span> باشد. پیش از ادامه، ROS 2 Jazzy را در <span dir="ltr">`/opt/ros/jazzy`</span> نصب کنید. اجرای ربات روی Ubuntu 24.04 بررسی نشده است. [تصویر سیستم‌عامل Raspberry Pi](https://www.raspberrypi.com/software/) · [راهنمای ROS 2 Jazzy برای Raspberry Pi](https://docs.ros.org/en/jazzy/How-To-Guides/Installing-on-Raspberry-Pi.html)

راه‌انداز ربات ۲ از مسیر <span dir="ltr">`/home/robot1`</span> استفاده می‌کند. فرمان‌های نصب را با کاربری اجرا کنید که همین پوشه را دارد. در WSL، نام کاربری برد را زیر <span dir="ltr">`Host robot2`</span> در فایل <span dir="ltr">`~/.ssh/config`</span> تنظیم کنید.

## نصب وابستگی‌ها

بعد از نصب Jazzy، ابزارهای ساخت و کتابخانه‌ها را روی برد نصب کنید.

<div dir="ltr">

~~~bash
sudo apt update
sudo apt install build-essential cmake pkg-config curl unzip python3-venv \
  python3-colcon-common-extensions python3-rosdep python3-numpy python3-scipy \
  python3-opencv python3-pil libceres-dev libsuitesparse-dev liblapack-dev \
  libeigen3-dev libboost-all-dev libompl-dev libtbb-dev qtbase5-dev libqt5svg5-dev \
  libsqlite3-dev libzmq3-dev libyaml-cpp-dev libgraphicsmagick++1-dev liblgpio-dev
~~~

</div>

برای ساخت و اجرا، نصب Jazzy باید Fast DDS، بسته‌های پیام، TF، کتابخانه‌های RViz، <span dir="ltr">`rosbag2_py`</span> و افزونه SQLite را داشته باشد.

اگر <span dir="ltr">`rosdep`</span> بسته‌های Jazzy را برای سیستم‌عامل برد پیدا می‌کند، ابتدا <span dir="ltr">`sudo rosdep init`</span> را اجرا کنید. بعد <span dir="ltr">`rosdep update`</span> را بزنید. فرمان ساخت را با پیشوند <span dir="ltr">`ROBOT2_INSTALL_ROSDEP=1`</span> اجرا کنید. روی Trixie، بسته‌هایی که <span dir="ltr">`rosdep`</span> پیدا نمی‌کند باید از قبل نصب شده باشند.

## ساخت

پوشه <span dir="ltr">`Robot2`</span> را به برد منتقل کنید. فرمان زیر را از پوشه‌ای اجرا کنید که <span dir="ltr">`Robot2`</span> در آن است. اگر نسخه‌ای متفاوت در مسیر نصب باشد، اسکریپت متوقف می‌شود و مسیر آن را نشان می‌دهد.

<div dir="ltr">

~~~bash
bash Robot2/prepare_pi.sh
~~~

</div>

اسکریپت تنظیمات برد را کپی می‌کند. اگر Zenoh نصب نباشد، نسخه 1.10.0 را می‌گیرد. اسکریپت ابتدا <span dir="ltr">`ros2_ws`</span> را می‌سازد. سپس <span dir="ltr">`nav2_ws`</span> و <span dir="ltr">`webots_ws`</span> را به همین ترتیب می‌سازد. کتابخانه <span dir="ltr">`liblgpio.so.1`</span> همان نسخه ARM64 برد ربات ۲ است. [اسکریپت ساخت](../Robot2/prepare_pi.sh) · [نسخه Zenoh](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/tag/1.10.0) · [مشخصات کتابخانه GPIO](../Robot2/.local/lib/lgpio_diag_20261006_final/ORIGIN.md)

## بررسی نصب

فرمان‌های زیر را روی برد اجرا کنید. فرمان‌های <span dir="ltr">`ros2 pkg prefix`</span> باید به‌ترتیب مسیرهایی زیر <span dir="ltr">`webots_ws`</span>، <span dir="ltr">`ros2_ws`</span> و <span dir="ltr">`nav2_ws`</span> نشان دهند. کاربر برد باید به GPIO و پورت سریال حسگر دسترسی داشته باشد.

<div dir="ltr">

~~~bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/nav2_ws/install/setup.bash
source ~/webots_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/robot1/fastdds_localhost.xml
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
unset ROS_LOCALHOST_ONLY
ros2 pkg prefix my_epuck_project
ros2 pkg prefix slam_toolbox
ros2 pkg prefix nav2_smac_planner
ls -l /dev/gpiochip* /dev/serial/by-id/
~~~

</div>

قبل از شروع، جهت چرخ‌ها و نصب حسگر را بررسی کنید. یک اجرای کوتاه انجام دهید. دریافت اسکن را روی برد بررسی کنید. نقشه را در مرورگر ببینید. در پایان از فرمان توقف استفاده کنید. [سخت‌افزار ربات ۲](05_hardware_and_calibration.md) · [اجرای ربات ۲](03_robot2_runtime.md)

## ساخت مجدد

فایل منبع را در <span dir="ltr">`~/webots_ws/src/my_epuck_project`</span> تغییر دهید. فرمان‌های زیر را در همان ترمینالی بزنید که محیط ROS در آن فعال است. اجرای بعدی تنظیمات تازه را از پوشه نصب می‌خواند.

<div dir="ltr">

~~~bash
cd ~/webots_ws
colcon build --packages-select my_epuck_project
~~~

</div>

</div>
