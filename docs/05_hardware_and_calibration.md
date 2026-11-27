<div dir="rtl" lang="fa">

# سخت‌افزار ربات ۲

## تنظیمات فعلی

[کد محرک](../Robot2/webots_ws/src/my_epuck_project_cpp/include/my_epuck_project_cpp/diffdrive_control_core.hpp) · [راه‌انداز حسگر](../Robot2/webots_ws/src/my_epuck_project/launch/robot2_cooperative_local_slam_nav2_launch.py)

| پارامتر | مقدار فعلی |
|---|---|
| شعاع چرخ | ۰٫۰۳۵ متر |
| فاصله مؤثر بین چرخ‌ها در کنترل و برآورد حرکت | ۰٫۲۲۲۳۵ متر |
| شمارش انکودر در هر دور چرخ | ۴۶۰۶ |
| نرخ ارتباط سریال D500 | ۲۳۰۴۰۰ baud |
| بازه برد D500 | ۰٫۰۳ تا ۱۲ متر |
| تعداد جهت‌های نمونه‌برداری در هر اسکن | ۷۲۰ |
| موقعیت حسگر در چارچوب بدنه <span dir="ltr">`robot2/base_link`</span> | ۰٫۰۷ متر بالاتر از مبدأ، بدون جابه‌جایی افقی یا دوران |

## کالیبراسیون

۱. پس از تعویض قطعه و پیش از وصل برق موتورها، سیم‌کشی را با نقشه برد و درایور تطبیق دهید. شماره پایه‌های GPIO در کد آمده است. [کد اتصال GPIO](../Robot2/webots_ws/src/my_epuck_project_cpp/src/lgpio_motor_hardware.cpp)

۲. ربات را روی پایه بگذارید تا چرخ‌ها از زمین جدا باشند. هر چرخ را جداگانه رو به جلو بچرخانید. جهت شمارش انکودر را بررسی کنید. روی چرخ علامت بگذارید. تغییر شمارنده انکودر را بعد از یک دور کامل یادداشت کنید.

۳. ربات را روی سطح صاف در مسیر مستقیم حرکت دهید. مسافت واقعی را با مسافتی که برنامه از روی انکودرها حساب می‌کند مقایسه کنید. برای بررسی فاصله مؤثر چرخ‌ها، زاویه واقعی یک چرخش درجا را با برآورد ربات مقایسه کنید. هر بار فقط یک پارامتر را عوض کنید. سپس آزمون را تکرار کنید.

۴. اگر جای D500 عوض شده، موقعیت و زاویه نصب حسگر را دوباره اندازه بگیرید. تبدیل <span dir="ltr">`robot2/base_link`</span> به <span dir="ltr">`robot2/d500_lidar`</span> را در راه‌انداز تغییر دهید. اسکن یک دیوار ثابت را با جای واقعی دیوار نسبت به ربات مقایسه کنید.

## بررسی مقادیر

فرمان‌های زیر را حین اجرای برنامه روی برد بزنید. [تنظیم محیط ROS](06_repository_plan.md#بررسی-نصب)

<div dir="ltr">

~~~bash
ros2 param get /robot2/real_diffdrive_node wheel_radius_m
ros2 param get /robot2/real_diffdrive_node wheel_separation_odom_m
ros2 param get /robot2/real_diffdrive_node encoder_counts_per_wheel_revolution
ros2 topic hz /robot2/scan
ros2 topic hz /robot2/odom
ros2 run tf2_ros tf2_echo robot2/base_link robot2/d500_lidar
~~~

</div>

</div>
