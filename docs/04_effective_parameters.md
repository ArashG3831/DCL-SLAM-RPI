# پارامترهای نقشه‌سازی، ناوبری و کاوش

مسیرهای این صفحه نسبت به `Robot2/` نوشته شده‌اند. فایل `robot2_custom_frontier_solo_v2_launch.py` پارامترهای کاوش را مستقیماً به گره‌ها می‌دهد و فایل راه‌انداز محلی را فرا می‌خواند. راه‌انداز محلی تنظیم‌های SLAM و Nav2 را از بسته نصب‌شده `my_epuck_project` می‌خواند. بنابراین برای اعمال تغییر، فایل منبع را اصلاح کنید، بسته را دوباره بسازید و اجرای بعدی را با نصب تازه آغاز کنید. [راه‌انداز کاوش](../Robot2/webots_ws/src/my_epuck_project/launch/robot2_custom_frontier_solo_v2_launch.py) · [راه‌انداز محلی](../Robot2/webots_ws/src/my_epuck_project/launch/robot2_cooperative_local_slam_nav2_launch.py)

## SLAM Toolbox

اندازه سلول شبکه اشغال با `resolution` تعیین می‌شود. `map_update_interval` دوره بازسازی نقشه را تنظیم می‌کند. تخصیص‌دهنده علاوه بر این دوره، پیش از چرخه انتخاب هدف از سرویس `/robot2/slam_toolbox/update_map` به‌روزرسانی نقشه را درخواست می‌کند. این سرویس در نسخه SLAM Toolbox همین مخزن پیاده‌سازی شده است. [فایل تنظیم SLAM](../Robot2/webots_ws/src/my_epuck_project/resource/slam_toolbox_robot2_cooperative.yaml)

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

فایل YAML ضرایب جریمه فاصله و زاویه و دامنه جست‌وجوی زاویه‌ای را هم مشخص می‌کند. برای مقایسه دو تنظیم، فایل نصب‌شده و مقادیر ثبت‌شده در `configs/provenance.txt` همان اجرا را کنار هم قرار دهید.

## Nav2

کنترل‌کننده Regulated Pure Pursuit در ۵ هرتز کار می‌کند و سرعت خطی مرجع آن ۰٫۱۸۳ متر بر ثانیه است. ناظر پیشرفت دست‌کم ۰٫۰۲ متر جابه‌جایی را در ۸ ثانیه انتظار دارد و تلرانس رسیدن به هدف ۰٫۳۰ متر است. مولد ناحیه مرزی ابتدا از `NavFn` مسیر می‌خواهد و در صورت نیاز `GridBased` را که با Smac Lattice پیکربندی شده است به کار می‌گیرد. فایل حرکت‌های پایه Smac از نصب `nav2_smac_planner` خوانده می‌شود. [فایل تنظیم Nav2](../Robot2/webots_ws/src/my_epuck_project/resource/nav2_robot2_cooperative.yaml)

| تنظیم | نقشه هزینه محلی | نقشه هزینه سراسری |
|---|---|---|
| چارچوب | `robot2/odom` | `robot2/map` |
| اندازه سلول | ۰٫۰۵ متر | ۰٫۰۵ متر |
| نرخ به‌روزرسانی و انتشار | ۵ و ۰٫۵ هرتز | ۲ و ۲ هرتز |
| شکل ربات | چندضلعی `footprint` | دایره با شعاع ۰٫۲۰ متر |
| شعاع گسترش هزینه پیرامون مانع | صفر | ۰٫۵۰ متر |
| محدوده نقشه | پنجره لغزان ۲ در ۲ متر | لایه ایستا از `/robot2/map` |

## کاوش

ناحیه مرزی در محل اتصال فضای آزاد شناخته‌شده به فضای ناشناخته تشکیل می‌شود. مولد ابتدا ناحیه‌های کوچک را کنار می‌گذارد و سپس برای نقطه نزدیک‌شدن، فضای آزاد و دسترسی از مسیر معتبر را بررسی می‌کند.

| پارامتر راه‌انداز | مقدار |
|---|---|
| `minimum_frontier_cells` | ۱۵ سلول |
| `minimum_frontier_length_m` | ۰٫۷۵ متر |
| `approach_clearance_m` | ۰٫۳۰ متر |
| `minimum_robot_distance_m` | ۰٫۰۸ متر |
| `peer_goal_minimum_separation_m` | ۵ متر |
| `path_query_timeout_s` | ۵٫۵ ثانیه |

فاصله ۵ متر پس از پذیرش تبدیل بین دو نقشه و دریافت مسیر فعال ربات ۱ اعمال می‌شود. مولد فاصله مرکز ناحیه مرزی را از انتهای مسیر ربات ۱ می‌سنجد. مقدار ۰٫۰۸ متر، حداقل فاصله نامزد از خود ربات ۲ است. تخصیص‌دهنده با `solo_mode=true` از نامزدهای محلی ربات ۲ انتخاب می‌کند و مسیر منتخب را به `FollowPath` می‌فرستد.
