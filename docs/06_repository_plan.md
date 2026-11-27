# آماده‌سازی برد ربات ۲

## سیستم‌عامل و حساب اجرا

نسخه فعلی نرم‌افزار ربات ۲ روی Raspberry Pi با Debian Trixie ۶۴ بیتی و ROS 2 Jazzy ساخته شده است. اگر برد از قبل آماده است، نسخه سیستم‌عامل و معماری آن را با `cat /etc/os-release` و `uname -m` بررسی کنید. برای آماده‌سازی برد تازه، از تصویر ۶۴ بیتی Raspberry Pi OS مبتنی بر Trixie، سازگار با مدل برد، و روش نصب Jazzy آزمایشگاه استفاده کنید. راهنمای رسمی ROS برای Ubuntu 24.04 هم دستور نصب دارد. اجرای پروژه روی آن سیستم‌عامل بررسی نشده است. [نصب توزیع روی Raspberry Pi](https://www.raspberrypi.com/software/) · [ROS 2 Jazzy روی Raspberry Pi](https://docs.ros.org/en/jazzy/How-To-Guides/Installing-on-Raspberry-Pi.html)

راه‌انداز برد، تنظیمات Fast DDS و مسیر الگوهای حرکت Smac بر اساس پوشه کاربر `/home/robot1` تنظیم شده‌اند. در فایل `~/.ssh/config` لپ‌تاپ، بخش `Host robot2` را پیدا کنید و نام حساب روی برد را در مقابل `User` بنویسید. پس از ورود، با `printf '%s\n' "$HOME"` مسیر پوشه کاربر و با `test -r /opt/ros/jazzy/setup.bash` دسترسی به فایل راه‌اندازی Jazzy را بررسی کنید.

## نصب وابستگی‌ها

پس از نصب Jazzy در `/opt/ros/jazzy`، ابزارهای ساخت و کتابخانه‌های سیستم را روی برد نصب کنید.

~~~bash
sudo apt update
sudo apt install build-essential cmake pkg-config curl unzip python3-venv \
  python3-colcon-common-extensions python3-rosdep python3-numpy python3-scipy \
  python3-opencv python3-pil libceres-dev libsuitesparse-dev liblapack-dev \
  libeigen3-dev libboost-all-dev libompl-dev libtbb-dev qtbase5-dev libqt5svg5-dev \
  libsqlite3-dev libzmq3-dev libyaml-cpp-dev libgraphicsmagick++1-dev liblgpio-dev
~~~

محیط پایه ROS باید Fast DDS، بسته‌های پیام و تبدیل مختصات، مؤلفه‌های RViz مورد نیاز ساخت SLAM Toolbox، `rosbag2_py` و افزونه ذخیره‌سازی SQLite را داشته باشد. اگر rosdep برای سیستم‌عامل شما بسته‌های Jazzy را می‌شناسد، یک‌بار `sudo rosdep init` و سپس `rosdep update` را اجرا کنید و مرحله ساخت را با `ROBOT2_INSTALL_ROSDEP=1` انجام دهید. در Trixie، وابستگی‌های ROS که rosdep برای آن‌ها بسته بومی پیدا نمی‌کند باید از همان نصب پایه Jazzy تأمین شوند.

## ساخت و نصب فایل‌ها

از میان فایل‌های پروژه، پوشه `Robot2` را به برد منتقل کنید. با حسابی که برنامه را اجرا می‌کند، وارد پوشه بالادست `Robot2` شوید و فرمان زیر را اجرا کنید. اگر روی برد فایل تنظیمات یا کد متفاوتی وجود داشته باشد، اسکریپت مسیر آن را نشان می‌دهد و متوقف می‌شود.

~~~bash
bash Robot2/prepare_pi.sh
~~~

اسکریپت فایل‌های راه‌انداز و تنظیمات شبکه را کپی می‌کند، در صورت نیاز Zenoh 1.10.0 را دریافت می‌کند و بسته‌ها را به‌ترتیب در `ros2_ws`، `nav2_ws` و `webots_ws` می‌سازد. بسته‌های ربات فیزیکی در `webots_ws` قرار دارند. بسته `nav2_smac_planner` هنگام نصب، الگوهای حرکت را در مسیری قرار می‌دهد که برنامه‌ریز از آن می‌خواند. [اسکریپت ساخت](../Robot2/prepare_pi.sh) · [نسخه Zenoh](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/tag/1.10.0)

برنامه کنترل موتور از نسخه مشخصی از کتابخانه ARM64 `liblgpio.so.1` استفاده می‌کند. اسکریپت هش فایل را بررسی می‌کند و همان نسخه‌ای را نصب می‌کند که از برد ربات ۲ برداشته شده است. [اطلاعات کتابخانه GPIO](../Robot2/.local/lib/lgpio_diag_20261006_final/ORIGIN.md)

## پیش از اولین اجرا

روی برد، محیط ROS را بارگذاری کنید. فرمان‌های `ros2 pkg prefix` باید مسیر نصب هر بسته را در فضای کاری مربوط به آن نشان دهند. فرمان‌های بررسی وضعیت ROS را نیز از همین ترمینال اجرا کنید.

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

حساب اجرا باید به دستگاه GPIO و درگاه سریال D500 دسترسی داشته باشد. گروه و مجوز این دستگاه‌ها را روی همان سیستم بررسی کنید. پس از کنترل نصب حسگر و جهت چرخ‌ها، یک اجرای کوتاه را با [راهنمای اجرای ربات ۲](03_robot2_runtime.md) آغاز کنید و دریافت اسکن، نقشه و توقف را بررسی کنید.

برای تغییر تنظیمات یا فایل راه‌انداز، نسخه منبع را در `~/webots_ws/src/my_epuck_project` ویرایش کنید. سپس در همان ترمینال، از پوشه `~/webots_ws` فرمان `colcon build --packages-select my_epuck_project` را اجرا کنید. راه‌انداز در اجرای بعدی فایل‌های نسخه تازه را از پوشه نصب می‌خواند.
