# آماده‌سازی برد ربات ۲

## سیستم‌عامل و حساب اجرا

ساخت ثبت‌شده روی Raspberry Pi با Debian Trixie نسخه ۶۴ بیتی و ROS 2 Jazzy انجام شده است. اگر از برد موجود استفاده می‌کنید، ابتدا با `cat /etc/os-release` و `uname -m` محیط آن را ثبت کنید. برای برد تازه، نصب را با تصویر سازگار با مدل برد شروع کنید. برای بازسازی محیط ثبت‌شده از تصویر ۶۴ بیتی Raspberry Pi OS مبتنی بر Trixie و روش نصب بومی Jazzy آزمایشگاه استفاده کنید. مسیر نصب رسمی بسته‌های Jazzy برای Ubuntu 24.04 نیز در راهنمای ROS آمده است. این مسیر جایگزین روی سخت‌افزار این پروژه ارزیابی نشده است. [نصب توزیع روی Raspberry Pi](https://www.raspberrypi.com/software/) · [ROS 2 Jazzy روی Raspberry Pi](https://docs.ros.org/en/jazzy/How-To-Guides/Installing-on-Raspberry-Pi.html)

حساب اجرا باید پوشه خانه `/home/robot1` داشته باشد. راه‌انداز برد، پیکربندی Fast DDS و فایل حرکت‌های پایه Smac به این مسیر ارجاع می‌دهند. نام مستعار رایانه `robot2` است. در `~/.ssh/config` مقدار `User` را مطابق حساب واقعی برد قرار دهید. پس از ورود، `printf '%s\n' "$HOME"` و `test -r /opt/ros/jazzy/setup.bash` را بررسی کنید.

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

محیط پایه ROS باید Fast DDS، بسته‌های پیام و تبدیل مختصات، مؤلفه‌های RViz مورد نیاز ساخت SLAM Toolbox، `rosbag2_py` و افزونه ذخیره‌سازی SQLite را داشته باشد. در محیط دارای نگاشت rosdep برای Jazzy، یک‌بار `sudo rosdep init` و سپس `rosdep update` را اجرا کنید و مرحله ساخت را با `ROBOT2_INSTALL_ROSDEP=1` انجام دهید. در Trixie، وابستگی‌های ROS که rosdep برای آن‌ها بسته بومی پیدا نمی‌کند باید از همان نصب پایه Jazzy تأمین شوند.

## ساخت و نصب فایل‌ها

پوشه `Robot2` مخزن را به برد منتقل کنید و از حساب اجرا فرمان زیر را بزنید. این اسکریپت برای استقرار تازه است. اگر پوشه منبع یا فایل تنظیم موجود تفاوت داشته باشد، مسیر آن را اعلام می‌کند تا نسخه روی برد ابتدا بررسی شود.

~~~bash
bash Robot2/prepare_pi.sh
~~~

اسکریپت راه‌اندازها و پروفایل‌های شبکه را در مسیرهای مورد انتظار قرار می‌دهد، Zenoh 1.10.0 را در صورت نیاز دریافت می‌کند و محیط‌های `ros2_ws`، `nav2_ws` و `webots_ws` را به همین ترتیب می‌سازد. نام `webots_ws` از چیدمان موجود حفظ شده و این مرحله تنها بسته‌های ربات فیزیکی را در آن می‌سازد. ساخت `nav2_smac_planner` فایل حرکت‌های پایه را در مسیر مورد استفاده برنامه‌ریز نصب می‌کند. [اسکریپت ساخت](../Robot2/prepare_pi.sh) · [نسخه Zenoh](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/tag/1.10.0)

راه‌انداز موتور به نسخه ARM64 کتابخانه `liblgpio.so.1` در مسیر خصوصی پروژه نیاز دارد. اسکریپت همان فایل موجود در نسخه برد را با هش ثبت‌شده نصب می‌کند. منشأ و نسخه کتابخانه کنار فایل آمده است. [اطلاعات کتابخانه GPIO](../Robot2/.local/lib/lgpio_diag_20261006_final/ORIGIN.md)

## پیش از اولین اجرا

روی خود برد محیط را بارگذاری کنید و بررسی کنید هر بسته از محیط مورد انتظار پیدا می‌شود. از این نشست برای فرمان‌های تشخیصی ROS نیز می‌توان استفاده کرد.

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

برای اعمال تغییر در YAML یا فایل راه‌انداز، آن را در `~/webots_ws/src/my_epuck_project` اصلاح کنید. با محیط فوق، از `~/webots_ws` فرمان `colcon build --packages-select my_epuck_project` را اجرا کنید و هنگام اجرای بعدی از نصب تازه استفاده کنید.
