<div dir="rtl" lang="fa">

# نصب نرم‌افزار روی برد ربات ۲

## سیستم‌عامل و نام کاربری

نرم‌افزار ربات ۲ روی Raspberry Pi با Debian Trixie ۶۴ بیتی و ROS 2 Jazzy ساخته شده است. اگر برد از قبل آماده است، با <span dir="ltr">`cat /etc/os-release`</span> و <span dir="ltr">`uname -m`</span> نسخه سیستم‌عامل و معماری را بررسی کنید. برای برد تازه، نسخه ۶۴ بیتی سیستم‌عامل سازگار با مدل Raspberry Pi را نصب کنید. پیش از اجرای مراحل بعد، Jazzy را در <span dir="ltr">`/opt/ros/jazzy`</span> نصب کنید. راهنمای رسمی ROS برای Ubuntu 24.04 هم روش نصب بسته‌ها را توضیح می‌دهد. اجرای پروژه روی آن سیستم‌عامل بررسی نشده است. [تصویر سیستم‌عامل Raspberry Pi](https://www.raspberrypi.com/software/) · [راهنمای ROS 2 Jazzy برای Raspberry Pi](https://docs.ros.org/en/jazzy/How-To-Guides/Installing-on-Raspberry-Pi.html)

فرمان‌های این صفحه را با حسابی اجرا کنید که پوشه کاربر آن <span dir="ltr">`/home/robot1`</span> است. راه‌انداز ربات ۲ و بعضی از تنظیمات ناوبری از همین مسیر استفاده می‌کنند. در WSL فایل <span dir="ltr">`~/.ssh/config`</span> را باز کنید و در بخش <span dir="ltr">`Host robot2`</span>، نام کاربری برد را در مقابل <span dir="ltr">`User`</span> بنویسید.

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

نصب Jazzy روی برد باید Fast DDS، بسته‌های پیام و تبدیل مختصات، کتابخانه‌های RViz مورد نیاز ساخت SLAM Toolbox، <span dir="ltr">`rosbag2_py`</span> و افزونه ذخیره‌سازی SQLite را داشته باشد. اگر <span dir="ltr">`rosdep`</span> بسته‌های Jazzy را برای سیستم‌عامل برد پیدا می‌کند، ابتدا <span dir="ltr">`sudo rosdep init`</span> و <span dir="ltr">`rosdep update`</span> را اجرا کنید. سپس فرمان ساخت را با پیشوند <span dir="ltr">`ROBOT2_INSTALL_ROSDEP=1`</span> اجرا کنید. روی Trixie، بسته‌های ROS که <span dir="ltr">`rosdep`</span> پیدا نمی‌کند باید از قبل در Jazzy نصب شده باشند.

## ساخت نرم‌افزار ربات

پوشه <span dir="ltr">`Robot2`</span> را از فایل‌های پروژه به برد منتقل کنید. وارد پوشه‌ای شوید که <span dir="ltr">`Robot2`</span> در آن قرار دارد و فرمان زیر را اجرا کنید. اگر روی برد فایل تنظیمات یا کد متفاوتی در مسیر نصب وجود داشته باشد، اسکریپت مسیر آن را نشان می‌دهد و متوقف می‌شود.

<div dir="ltr">

~~~bash
bash Robot2/prepare_pi.sh
~~~

</div>

اسکریپت ابتدا فایل‌های راه‌انداز و تنظیمات شبکه را کپی می‌کند و در صورت نیاز Zenoh 1.10.0 را دریافت می‌کند. سپس SLAM Toolbox را در <span dir="ltr">`ros2_ws`</span>، اجزای ناوبری را در <span dir="ltr">`nav2_ws`</span> و بسته‌های ربات فیزیکی را در <span dir="ltr">`webots_ws`</span> می‌سازد. برای کنترل موتور، همان نسخه ARM64 کتابخانه <span dir="ltr">`liblgpio.so.1`</span> را نصب می‌کند که روی برد ربات ۲ استفاده شده است. [اسکریپت ساخت](../Robot2/prepare_pi.sh) · [نسخه Zenoh](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/tag/1.10.0) · [مشخصات کتابخانه GPIO](../Robot2/.local/lib/lgpio_diag_20261006_final/ORIGIN.md)

## بررسی پیش از اجرا

فرمان‌های زیر را روی برد اجرا کنید. سه فرمان <span dir="ltr">`ros2 pkg prefix`</span> باید مسیر نصب بسته‌ها را به‌ترتیب در <span dir="ltr">`webots_ws`</span>، <span dir="ltr">`ros2_ws`</span> و <span dir="ltr">`nav2_ws`</span> نشان دهند. فرمان آخر دستگاه‌های GPIO و پورت سریال حسگر را نشان می‌دهد. بررسی کنید کاربر روی برد به هر دو دسترسی دارد.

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

پس از بررسی جهت چرخ‌ها و نصب حسگر، یک اجرای کوتاه انجام دهید. روی برد بررسی کنید اسکن دریافت می‌شود و در مرورگر ببینید نقشه ظاهر می‌شود. در پایان فرمان توقف را اجرا کنید و مطمئن شوید ربات ایستاده است. [بررسی سخت‌افزار](05_hardware_and_calibration.md) · [شروع و توقف ربات ۲](03_robot2_runtime.md)

## اعمال تغییرات

برای تغییر تنظیمات یا فایل راه‌انداز، فایل منبع را در <span dir="ltr">`~/webots_ws/src/my_epuck_project`</span> ویرایش کنید. در همان ترمینال که محیط ROS را بارگذاری کرده‌اید، وارد <span dir="ltr">`~/webots_ws`</span> شوید و بسته را دوباره بسازید. اجرای بعدی فایل‌های به‌روز را از پوشه نصب می‌خواند.

<div dir="ltr">

~~~bash
cd ~/webots_ws
colcon build --packages-select my_epuck_project
~~~

</div>

</div>
