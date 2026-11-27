<div dir="rtl" lang="fa">

# تنظیم نقشه‌سازی، ناوبری و کاوش ربات ۲

فایل تنظیمات هر بخش را از جدول پیدا کنید.

| تنظیمات | فایل منبع |
|---|---|
| اندازه سلول نقشه، به‌روزرسانی نقشه و تطبیق اسکن | [تنظیمات SLAM Toolbox](../Robot2/webots_ws/src/my_epuck_project/resource/slam_toolbox_robot2_cooperative.yaml) |
| سرعت، برنامه‌ریز مسیر و نقشه‌های هزینه | [تنظیمات Nav2](../Robot2/webots_ws/src/my_epuck_project/resource/nav2_robot2_cooperative.yaml) |
| تشخیص مرزهای کاوش و انتخاب هدف | [راه‌انداز کاوش](../Robot2/webots_ws/src/my_epuck_project/launch/robot2_custom_frontier_solo_v2_launch.py) |

راه‌انداز کاوش فایل راه‌انداز سخت‌افزار و ناوبری را فرا می‌خواند. راه‌انداز سخت‌افزار و ناوبری فایل‌های YAML را از پوشه نصب <span dir="ltr">`my_epuck_project`</span> می‌خواند. فایل منبع را تغییر دهید و قبل از اجرای بعدی بسته را دوباره بسازید. برای دیدن اینکه کدام نسخه اجرا شده است، مسیر و هش فایل‌ها را در <span dir="ltr">`configs/provenance.txt`</span> همان اجرا ببینید. [راه‌انداز سخت‌افزار و ناوبری](../Robot2/webots_ws/src/my_epuck_project/launch/robot2_cooperative_local_slam_nav2_launch.py) · [ساخت مجدد بسته پس از ویرایش](06_repository_plan.md#اعمال-تغییرات)

## نقشه‌سازی با SLAM Toolbox

اندازه هر سلول نقشه را <span dir="ltr">`resolution`</span> تعیین می‌کند. فاصله بین به‌روزرسانی‌های دوره‌ای نقشه هم با <span dir="ltr">`map_update_interval`</span> تنظیم می‌شود. پیش از انتخاب هدف جدید، گره تخصیص وظیفه از طریق سرویس <span dir="ltr">`/robot2/slam_toolbox/update_map`</span> درخواست به‌روزرسانی نقشه می‌دهد.

| پارامتر | مقدار فعلی |
|---|---|
| <span dir="ltr">`resolution`</span> | ۰٫۰۵ متر |
| <span dir="ltr">`map_update_interval`</span> | ۵ ثانیه |
| <span dir="ltr">`minimum_time_interval`</span> | ۰٫۰۵ ثانیه |
| <span dir="ltr">`scan_queue_size`</span> و <span dir="ltr">`throttle_scans`</span> | به‌ترتیب ۲ و ۱ |
| <span dir="ltr">`minimum_travel_distance`</span> و <span dir="ltr">`minimum_travel_heading`</span> | به‌ترتیب ۰٫۰۷۵ متر و ۰٫۰۵ رادیان |
| <span dir="ltr">`use_scan_matching`</span> و <span dir="ltr">`do_loop_closing`</span> | تطبیق اسکن و بستن حلقه هر دو فعال‌اند |
| <span dir="ltr">`correlation_search_space_dimension`</span> | ۰٫۱۰ متر |
| <span dir="ltr">`correlation_search_space_resolution`</span> | ۰٫۰۱ متر |
| <span dir="ltr">`correlation_search_space_smear_deviation`</span> | ۰٫۰۳ متر |
| <span dir="ltr">`link_match_minimum_response_fine`</span> | ۰٫۲۰ |

سه پارامتر <span dir="ltr">`correlation_search_space_*`</span> اندازه محدوده جست‌وجو، گام جست‌وجو و میزان هموارسازی شبکه همبستگی را هنگام تطبیق تعیین می‌کنند. تنظیمات جست‌وجوی زاویه‌ای و جریمه‌های فاصله و زاویه نیز در همان فایل YAML آمده‌اند.

## ناوبری با Nav2

کنترل‌کننده Regulated Pure Pursuit با نرخ ۵ هرتز و سرعت خطی مرجع ۰٫۱۸۳ متر بر ثانیه تنظیم شده است. Nav2 انتظار دارد ربات در ۸ ثانیه دست‌کم ۰٫۰۲ متر جابه‌جا شود. ربات هنگامی به هدف رسیده است که تا نقطه هدف حداکثر ۰٫۳۰ متر فاصله داشته باشد. هنگام بررسی یک هدف کاوش، گره تشخیص مرز ابتدا از <span dir="ltr">`NavFn`</span> مسیر می‌خواهد و در صورت نیاز از Smac Lattice با شناسه <span dir="ltr">`GridBased`</span> استفاده می‌کند.

| تنظیم | نقشه هزینه محلی | نقشه هزینه سراسری |
|---|---|---|
| چارچوب مختصات | <span dir="ltr">`robot2/odom`</span> | <span dir="ltr">`robot2/map`</span> |
| اندازه سلول | ۰٫۰۵ متر | ۰٫۰۵ متر |
| نرخ به‌روزرسانی و انتشار | ۵ و ۰٫۵ هرتز | ۲ و ۲ هرتز |
| شکل بدنه برای بررسی برخورد | چندضلعی <span dir="ltr">`footprint`</span> | دایره‌ای به شعاع ۰٫۲۰ متر |
| شعاع گسترش هزینه پیرامون مانع | صفر | ۰٫۵۰ متر |
| محدوده و نقشه پایه | ناحیه ۲ در ۲ متر که همراه ربات جابه‌جا می‌شود | لایه پایه از <span dir="ltr">`/robot2/map`</span> |

## انتخاب هدف کاوش

گره کاوش هدف‌های تازه را در مرز بین فضای آزاد و فضای ناشناخته جست‌وجو می‌کند. گره تشخیص مرز ناحیه‌های کوچک را کنار می‌گذارد و بررسی می‌کند که ربات بتواند از مسیر معتبری به نقطه‌ای در فضای آزاد نزدیک هر مرز برسد.

| پارامتر راه‌انداز | مقدار فعلی | کاربرد |
|---|---|---|
| <span dir="ltr">`minimum_frontier_cells`</span> | ۱۵ سلول | حداقل تعداد سلول‌های ناحیه مرزی |
| <span dir="ltr">`minimum_frontier_length_m`</span> | ۰٫۷۵ متر | حداقل طول ناحیه مرزی |
| <span dir="ltr">`approach_clearance_m`</span> | ۰٫۳۰ متر | فاصله آزاد دور نقطه هدف |
| <span dir="ltr">`minimum_robot_distance_m`</span> | ۰٫۰۸ متر | حداقل فاصله هدف از خود ربات |
| <span dir="ltr">`peer_goal_minimum_separation_m`</span> | ۵ متر | حداقل فاصله مرکز ناحیه از انتهای مسیر ربات دیگر |
| <span dir="ltr">`path_query_timeout_s`</span> | ۵٫۵ ثانیه | مهلت دریافت پاسخ از برنامه‌ریز مسیر |

ربات ۲ این شرط ۵ متری را بعد از هم‌تراز کردن نقشه‌ها و دریافت مسیر فعال ربات ۱ بررسی می‌کند. با <span dir="ltr">`solo_mode=true`</span>، گره تخصیص وظیفه از میان هدف‌هایی که روی ربات ۲ پیشنهاد شده‌اند انتخاب می‌کند و مسیر هدف را به <span dir="ltr">`FollowPath`</span> می‌فرستد.

</div>
