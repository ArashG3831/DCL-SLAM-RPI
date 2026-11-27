<div dir="rtl" lang="fa">

# پارامترهای ربات ۲

| تنظیمات | فایل منبع |
|---|---|
| اندازه سلول نقشه، به‌روزرسانی نقشه و تطبیق اسکن | [تنظیمات SLAM Toolbox](../Robot2/webots_ws/src/my_epuck_project/resource/slam_toolbox_robot2_cooperative.yaml) |
| سرعت، برنامه‌ریز مسیر و نقشه‌های هزینه | [تنظیمات Nav2](../Robot2/webots_ws/src/my_epuck_project/resource/nav2_robot2_cooperative.yaml) |
| تشخیص مرزهای کاوش و انتخاب هدف | [راه‌انداز کاوش](../Robot2/webots_ws/src/my_epuck_project/launch/robot2_custom_frontier_solo_v2_launch.py) |

راه‌انداز فایل‌های YAML را از پوشه نصب <span dir="ltr">`my_epuck_project`</span> می‌خواند. فایل منبع را تغییر دهید. بعد بسته را دوباره بسازید تا تغییرات در اجرای بعدی اعمال شوند. مسیر و هش فایل‌های استفاده‌شده در <span dir="ltr">`configs/provenance.txt`</span> ثبت می‌شوند. [ساخت مجدد](06_repository_plan.md#ساخت-مجدد)

## نقشه‌سازی

گره تخصیص وظیفه پیش از انتخاب هر هدف، با سرویس <span dir="ltr">`/robot2/slam_toolbox/update_map`</span> از SLAM Toolbox درخواست به‌روزرسانی نقشه می‌کند.

| پارامتر | مقدار فعلی | کاربرد |
|---|---|---|
| <span dir="ltr">`resolution`</span> | ۰٫۰۵ متر | اندازه سلول نقشه |
| <span dir="ltr">`map_update_interval`</span> | ۵ ثانیه | فاصله بین به‌روزرسانی‌های دوره‌ای نقشه |
| <span dir="ltr">`minimum_time_interval`</span> | ۰٫۰۵ ثانیه | حداقل فاصله زمانی بین اسکن‌ها |
| <span dir="ltr">`scan_queue_size`</span> | ۲ | اندازه صف اسکن |
| <span dir="ltr">`throttle_scans`</span> | ۱ | پردازش هر اسکن |
| <span dir="ltr">`minimum_travel_distance`</span> | ۰٫۰۷۵ متر | حداقل جابه‌جایی برای ثبت گره جدید |
| <span dir="ltr">`minimum_travel_heading`</span> | ۰٫۰۵ رادیان | حداقل تغییر جهت برای ثبت گره جدید |
| <span dir="ltr">`use_scan_matching`</span> | فعال | تطبیق اسکن |
| <span dir="ltr">`do_loop_closing`</span> | فعال | بستن حلقه |
| <span dir="ltr">`correlation_search_space_dimension`</span> | ۰٫۱۰ متر | اندازه محدوده جست‌وجو |
| <span dir="ltr">`correlation_search_space_resolution`</span> | ۰٫۰۱ متر | گام جست‌وجو |
| <span dir="ltr">`correlation_search_space_smear_deviation`</span> | ۰٫۰۳ متر | هموارسازی شبکه همبستگی |
| <span dir="ltr">`link_match_minimum_response_fine`</span> | ۰٫۲۰ | حداقل پاسخ تطبیق دقیق |

تنظیمات جست‌وجوی زاویه‌ای و جریمه‌های فاصله و زاویه در فایل YAML هستند.

## ناوبری

کنترل‌کننده Regulated Pure Pursuit با نرخ ۵ هرتز کار می‌کند. سرعت خطی مرجع ۰٫۱۸۳ متر بر ثانیه است. معیار پیشرفت در Nav2 حداقل ۰٫۰۲ متر جابه‌جایی در ۸ ثانیه است. حداکثر فاصله مجاز تا هدف ۰٫۳۰ متر است.

گره کاوش ابتدا از <span dir="ltr">`NavFn`</span> مسیر می‌خواهد. در صورت نیاز از Smac Lattice با شناسه <span dir="ltr">`GridBased`</span> استفاده می‌کند.

| تنظیم | نقشه هزینه محلی | نقشه هزینه سراسری |
|---|---|---|
| چارچوب مختصات | <span dir="ltr">`robot2/odom`</span> | <span dir="ltr">`robot2/map`</span> |
| اندازه سلول | ۰٫۰۵ متر | ۰٫۰۵ متر |
| نرخ به‌روزرسانی | ۵ هرتز | ۲ هرتز |
| نرخ انتشار | ۰٫۵ هرتز | ۲ هرتز |
| شکل بدنه برای بررسی برخورد | چندضلعی <span dir="ltr">`footprint`</span> | دایره‌ای به شعاع ۰٫۲۰ متر |
| شعاع گسترش هزینه پیرامون مانع | صفر | ۰٫۵۰ متر |
| محدوده | پنجره ۲ در ۲ متر همراه ربات | بر اساس نقشه <span dir="ltr">`/robot2/map`</span> |

## کاوش

گره کاوش در مرز فضای آزاد و ناشناخته دنبال هدف می‌گردد. ناحیه‌های کوچک را کنار می‌گذارد. برای بقیه ناحیه‌ها بررسی می‌کند که ربات مسیر معتبری تا نزدیکی مرز داشته باشد.

| پارامتر راه‌انداز | مقدار فعلی | کاربرد |
|---|---|---|
| <span dir="ltr">`minimum_frontier_cells`</span> | ۱۵ سلول | حداقل تعداد سلول‌های ناحیه مرزی |
| <span dir="ltr">`minimum_frontier_length_m`</span> | ۰٫۷۵ متر | حداقل طول ناحیه مرزی |
| <span dir="ltr">`approach_clearance_m`</span> | ۰٫۳۰ متر | فاصله آزاد دور نقطه هدف |
| <span dir="ltr">`minimum_robot_distance_m`</span> | ۰٫۰۸ متر | حداقل فاصله هدف از خود ربات |
| <span dir="ltr">`peer_goal_minimum_separation_m`</span> | ۵ متر | حداقل فاصله مرکز ناحیه از انتهای مسیر ربات دیگر |
| <span dir="ltr">`path_query_timeout_s`</span> | ۵٫۵ ثانیه | مهلت دریافت پاسخ از برنامه‌ریز مسیر |

شرط ۵ متر بعد از هم‌ترازی نقشه‌ها اعمال می‌شود. مسیر فعال ربات ۱ هم باید در دسترس باشد. با <span dir="ltr">`solo_mode=true`</span>، ربات ۲ فقط از میان پیشنهادهای خودش هدف انتخاب می‌کند. مسیر انتخاب‌شده را به <span dir="ltr">`FollowPath`</span> می‌دهد.

</div>
