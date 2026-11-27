<div dir="rtl" lang="fa">

# اجرای ربات ۲ و عیب‌یابی

## شروع و توقف

در یک ترمینال Ubuntu فرمان <span dir="ltr">`~/robot_pair_view`</span> را اجرا کنید و صفحه را در مرورگر باز کنید. در ترمینال دوم، پس از بررسی اتصال SSH و اطمینان از آزادبودن فضای حرکت، <span dir="ltr">`~/robot2_visual`</span> را اجرا کنید. برنامه در آغاز کاوش فرمان یک چرخش کوتاه می‌دهد و حداکثر ۳۰ دقیقه فعال می‌ماند. برای توقف زودتر، از ترمینال دیگری <span dir="ltr">`~/robot2_stop`</span> را اجرا کنید.

برای پیدا کردن فایل‌های اجرا، پوشه <span dir="ltr">`~/robot2_frontier_exploration_results`</span> را روی برد باز کنید. هر اجرا پوشه جداگانه‌ای دارد. ضبط <span dir="ltr">`rosbag`</span> از ابتدا فعال است و فایل‌های آن در <span dir="ltr">`raw/rosbag`</span> قرار می‌گیرند. اسکریپت در پایان اجرا سعی می‌کند آخرین نقشه محلی را در <span dir="ltr">`map/final_local_map`</span> ذخیره کند.

## بررسی خطاها

| نشانه | محل بررسی |
|---|---|
| فرمان WSL نتوانست به برد وصل شود | اتصال را با <span dir="ltr">`ssh -o BatchMode=yes robot2 hostname`</span> بررسی کنید. |
| اتصال برقرار است اما برنامه روی برد شروع نمی‌شود | روی برد فایل <span dir="ltr">`/tmp/robot2_custom_frontier_visual_ssh.log`</span> را بخوانید. |
| پوشه اجرا ایجاد شده و یکی از گره‌ها خطا می‌دهد | در پوشه همان اجرا، <span dir="ltr">`logs/stack.log`</span> را بخوانید. مسیر فایل‌های تنظیمات و هش آن‌ها در <span dir="ltr">`configs/provenance.txt`</span> ثبت می‌شوند. |
| برنامه روی برد فعال است اما مرورگر نقشه نشان نمی‌دهد | مطمئن شوید WSL به پورت Zenoh روی برد دسترسی دارد. [راهنمای شبکه](02_wsl_helpers_and_network.md) |
| در پایان اجرا فایل نقشه ایجاد نشده است | در پوشه همان اجرا، <span dir="ltr">`logs/map_saver.log`</span> را بررسی کنید. |

برای خواندن پارامترها یا بررسی نرخ انتشار داده‌ها، به برد وصل شوید و محیط ROS را در یک ترمینال جداگانه بارگذاری کنید. [فرمان‌های بارگذاری محیط ROS](06_repository_plan.md#بررسی-پیش-از-اجرا)

<div dir="ltr">

~~~bash
ros2 node list
ros2 topic hz /robot2/scan
ros2 topic hz /robot2/odom
ros2 param get /robot2/slam_toolbox resolution
ros2 param get /robot2/controller_server controller_frequency
~~~

</div>

## از فرمان WSL تا اجرای برنامه روی برد

فرمان <span dir="ltr">`robot2_visual`</span> با نام <span dir="ltr">`robot2`</span> در فایل تنظیمات SSH به برد وصل می‌شود و <span dir="ltr">`/home/robot1/robot2_custom_frontier_visual_run.sh`</span> را اجرا می‌کند. <span dir="ltr">`/home/robot1`</span> مسیر پوشه کاربر روی برد ربات ۲ است. اسکریپت محیط ROS را بارگذاری می‌کند، پل Zenoh را راه می‌اندازد و سپس فایل راه‌انداز کاوش را اجرا می‌کند. [اسکریپت روی برد](../Robot2/robot2_custom_frontier_visual_run.sh)

| فایل | اجزایی که راه می‌اندازد |
|---|---|
| [راه‌انداز کاوش](../Robot2/webots_ws/src/my_epuck_project/launch/robot2_custom_frontier_solo_v2_launch.py) | تشخیص مرزهای کاوش، تخصیص وظیفه، هم‌ترازی و ترکیب نقشه‌ها |
| [راه‌انداز سخت‌افزار و ناوبری](../Robot2/webots_ws/src/my_epuck_project/launch/robot2_cooperative_local_slam_nav2_launch.py) | گره‌های محرک و D500، تبدیل مختصات حسگر، SLAM Toolbox و Nav2 |

گره محرک با داده‌های انکودر حرکت ربات را برآورد می‌کند. گره D500 از این برآورد برای جبران اثر حرکت حین اسکن استفاده می‌کند و SLAM Toolbox از اسکن‌ها نقشه محلی را می‌سازد. گره کاوش با کمک Nav2 مسیرهای قابل پیمایش را پیدا می‌کند و گره تخصیص وظیفه مسیر هدف انتخاب‌شده را به <span dir="ltr">`FollowPath`</span> می‌فرستد. بعد از هم‌تراز شدن دو نقشه، ربات ۲ می‌تواند از نقشه مشترک و مسیر فعال ربات ۱ هم برای انتخاب هدف استفاده کند.

</div>
