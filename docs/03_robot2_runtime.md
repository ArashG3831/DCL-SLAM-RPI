<div dir="rtl" lang="fa">

# اجرای ربات ۲

## اجرای برنامه

در WSL فرمان <span dir="ltr">`~/robot_pair_view`</span> را اجرا کنید. در مرورگر ویندوز <span dir="ltr">`http://localhost:8090/`</span> را باز کنید. اتصال SSH را در ترمینال دوم بررسی کنید. فضای حرکت ربات را خالی کنید. سپس در همان ترمینال <span dir="ltr">`~/robot2_visual`</span> را اجرا کنید.

برنامه برای شروع کاوش فرمان یک چرخش کوتاه را می‌فرستد. اجرا حداکثر ۳۰ دقیقه طول می‌کشد. برای توقف زودتر، از ترمینالی جدا <span dir="ltr">`~/robot2_stop`</span> را اجرا کنید.

## فایل‌های اجرا

هر اجرا پوشه‌ای جدا در <span dir="ltr">`~/robot2_frontier_exploration_results`</span> روی برد دارد. داده‌های ضبط‌شده در <span dir="ltr">`raw/rosbag`</span> هستند. نقشه نهایی در پوشه <span dir="ltr">`map`</span> با پیشوند <span dir="ltr">`final_local_map`</span> ذخیره می‌شود. اگر فایل نقشه ایجاد نشد، بخش خطاها را ببینید.

## خطاها

| نشانه | محل بررسی |
|---|---|
| فرمان WSL نتوانست به برد وصل شود | اتصال را با <span dir="ltr">`ssh -o BatchMode=yes robot2 hostname`</span> بررسی کنید. |
| اتصال برقرار است اما برنامه روی برد شروع نمی‌شود | روی برد فایل <span dir="ltr">`/tmp/robot2_custom_frontier_visual_ssh.log`</span> را بخوانید. |
| خطای یکی از گره‌ها | داخل پوشه اجرا، <span dir="ltr">`logs/stack.log`</span> را ببینید. مشخصات فایل‌های تنظیمات در <span dir="ltr">`configs/provenance.txt`</span> ثبت شده‌اند. |
| برنامه روی برد فعال است اما مرورگر نقشه نشان نمی‌دهد | مطمئن شوید WSL به پورت Zenoh روی برد دسترسی دارد. [راهنمای شبکه](02_wsl_helpers_and_network.md) |
| در پایان اجرا فایل نقشه ایجاد نشده است | در پوشه همان اجرا، <span dir="ltr">`logs/map_saver.log`</span> را بررسی کنید. |

## وضعیت ROS

در ترمینالی جدا به برد وصل شوید. محیط ROS را بارگذاری کنید. [تنظیم محیط ROS](06_repository_plan.md#بررسی-نصب)

<div dir="ltr">

~~~bash
ros2 node list
ros2 topic hz /robot2/scan
ros2 topic hz /robot2/odom
ros2 param get /robot2/slam_toolbox resolution
ros2 param get /robot2/controller_server controller_frequency
~~~

</div>

## فایل‌های راه‌انداز

فرمان <span dir="ltr">`robot2_visual`</span> با نام <span dir="ltr">`robot2`</span> به برد وصل می‌شود. اسکریپت <span dir="ltr">`/home/robot1/robot2_custom_frontier_visual_run.sh`</span> را از طریق SSH اجرا می‌کند. این اسکریپت Zenoh و برنامه ROS را بالا می‌آورد. [اسکریپت روی برد](../Robot2/robot2_custom_frontier_visual_run.sh)

| فایل | کار |
|---|---|
| [راه‌انداز کاوش](../Robot2/webots_ws/src/my_epuck_project/launch/robot2_custom_frontier_solo_v2_launch.py) | انتخاب هدف کاوش و ادغام نقشه‌ها |
| [راه‌انداز سخت‌افزار و ناوبری](../Robot2/webots_ws/src/my_epuck_project/launch/robot2_cooperative_local_slam_nav2_launch.py) | گره‌های محرک و D500، تبدیل مختصات حسگر، SLAM Toolbox و Nav2 |

گره محرک از انکودرها حرکت ربات را برآورد می‌کند. گره D500 از این برآورد برای جبران حرکت حین اسکن استفاده می‌کند. SLAM Toolbox با اسکن‌ها نقشه محلی را می‌سازد.

گره کاوش مسیر هدف‌های پیشنهادی را از Nav2 می‌گیرد. گره تخصیص وظیفه مسیر هدف منتخب را به <span dir="ltr">`FollowPath`</span> می‌فرستد. بعد از هم‌ترازی نقشه‌ها، ربات ۲ می‌تواند نقشه مشترک و مسیر فعال ربات ۱ را در نظر بگیرد.

</div>
