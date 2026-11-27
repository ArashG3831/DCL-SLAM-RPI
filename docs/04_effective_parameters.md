# پارامترهای نقشه‌سازی، ناوبری و کاوش

فایل راه‌انداز کاوش، پارامترهای گره‌های کاوش را تعیین می‌کند و راه‌انداز محلی را فرا می‌خواند. راه‌انداز محلی فایل‌های تنظیمات SLAM و Nav2 را از نسخه نصب‌شده بسته `my_epuck_project` می‌خواند. برای تغییر تنظیمات، فایل منبع را ویرایش کنید و پیش از اجرای بعدی، بسته را دوباره بسازید. [راه‌انداز کاوش](../Robot2/webots_ws/src/my_epuck_project/launch/robot2_custom_frontier_solo_v2_launch.py) · [راه‌انداز محلی](../Robot2/webots_ws/src/my_epuck_project/launch/robot2_cooperative_local_slam_nav2_launch.py)

## SLAM Toolbox

`resolution` اندازه هر سلول نقشه را مشخص می‌کند و `map_update_interval` فاصله زمانی بین به‌روزرسانی‌های دوره‌ای را تعیین می‌کند. گره تخصیص وظیفه پیش از انتخاب هدف جدید هم از طریق سرویس `/robot2/slam_toolbox/update_map` درخواست به‌روزرسانی می‌دهد. نسخه SLAM Toolbox این پروژه از این سرویس پشتیبانی می‌کند. [فایل تنظیم SLAM](../Robot2/webots_ws/src/my_epuck_project/resource/slam_toolbox_robot2_cooperative.yaml)

| پارامتر | مقدار |
|---|---|
| `resolution` | ۰٫۰۵ متر |
| `map_update_interval` | ۵ ثانیه |
| `minimum_time_interval` | ۰٫۰۵ ثانیه |
| `scan_queue_size` و `throttle_scans` | به‌ترتیب ۲ و ۱ |
| `minimum_travel_distance` و `minimum_travel_heading` | ۰٫۰۷۵ متر و ۰٫۰۵ رادیان |
| `use_scan_matching` و `do_loop_closing` | هر دو فعال |
| `correlation_search_space_dimension` | ۰٫۱۰ متر |
| `correlation_search_space_resolution` | ۰٫۰۱ متر |
| `correlation_search_space_smear_deviation` | ۰٫۰۳ متر |
| `link_match_minimum_response_fine` | ۰٫۲۰ |

فایل YAML ضرایب جریمه فاصله و زاویه و دامنه جست‌وجوی زاویه‌ای را هم مشخص می‌کند. برای مقایسه دو اجرا، فایل‌های تنظیمات آن‌ها را بررسی کنید. مسیر و هش فایل‌ها در `configs/provenance.txt` هر اجرا ثبت می‌شود.

## Nav2

کنترل‌کننده Regulated Pure Pursuit با نرخ ۵ هرتز کار می‌کند و سرعت خطی مرجع آن ۰٫۱۸۳ متر بر ثانیه است. Nav2 برای بررسی پیشرفت حرکت، دست‌کم ۰٫۰۲ متر جابه‌جایی در ۸ ثانیه را در نظر می‌گیرد. محدوده مجاز برای رسیدن به نقطه هدف ۰٫۳۰ متر است. گره تشخیص مرز ابتدا با `NavFn` برای هدف مسیر می‌گیرد. در صورت نیاز، از Smac Lattice با شناسه `GridBased` استفاده می‌کند. الگوهای حرکت Smac در بسته نصب‌شده `nav2_smac_planner` قرار دارند. [فایل تنظیم Nav2](../Robot2/webots_ws/src/my_epuck_project/resource/nav2_robot2_cooperative.yaml)

| تنظیم | نقشه هزینه محلی | نقشه هزینه سراسری |
|---|---|---|
| چارچوب | `robot2/odom` | `robot2/map` |
| اندازه سلول | ۰٫۰۵ متر | ۰٫۰۵ متر |
| نرخ به‌روزرسانی و انتشار | ۵ و ۰٫۵ هرتز | ۲ و ۲ هرتز |
| شکل ربات | چندضلعی `footprint` | دایره با شعاع ۰٫۲۰ متر |
| شعاع گسترش هزینه پیرامون مانع | صفر | ۰٫۵۰ متر |
| محدوده نقشه | محدوده ۲ در ۲ متر که همراه ربات جابه‌جا می‌شود | لایه ایستا از `/robot2/map` |

## کاوش

ربات برای ادامه کاوش به مرز فضای آزاد و فضای ناشناخته توجه می‌کند. گره تشخیص مرز ابتدا ناحیه‌های کوچک را حذف می‌کند. سپس بررسی می‌کند که نزدیک هر مرز نقطه‌ای در فضای آزاد وجود داشته باشد و ربات بتواند از مسیر معتبری به آن برسد.

| پارامتر راه‌انداز | مقدار |
|---|---|
| `minimum_frontier_cells` | ۱۵ سلول |
| `minimum_frontier_length_m` | ۰٫۷۵ متر |
| `approach_clearance_m` | ۰٫۳۰ متر |
| `minimum_robot_distance_m` | ۰٫۰۸ متر |
| `peer_goal_minimum_separation_m` | ۵ متر |
| `path_query_timeout_s` | ۵٫۵ ثانیه |

پس از هم‌تراز شدن نقشه‌ها و دریافت مسیر فعال ربات ۱، گره تشخیص مرز ناحیه‌هایی را کنار می‌گذارد که مرکز آن‌ها کمتر از ۵ متر از انتهای مسیر ربات ۱ فاصله دارد. فاصله ۰٫۰۸ متر برای کنار گذاشتن هدف‌های بیش از حد نزدیک به خود ربات ۲ است. با `solo_mode=true`، گره تخصیص وظیفه از میان هدف‌های پیشنهادی ربات ۲ انتخاب می‌کند و مسیر هدف را به `FollowPath` می‌فرستد.
