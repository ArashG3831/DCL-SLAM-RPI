<div dir="rtl" lang="fa">

# راهنمای راه‌اندازی سامانه نقشه‌سازی و کاوش دو ربات

با WSL می‌توانید ربات‌ها را راه بیندازید و نقشه و مسیرشان را در مرورگر ببینید. ابزارهای WSL و کد ربات ۲ در GitHub هستند. کد و تنظیمات ربات ۱ روی برد خودش است.

## راه‌اندازی WSL در ویندوز

در PowerShell، Ubuntu 24.04 را برای WSL نصب کنید. در صورت نیاز کامپیوتر را ری‌استارت کنید. Ubuntu را از منوی Start باز کنید و نام کاربری و رمز لینوکس را وارد کنید.

<div dir="ltr">

~~~powershell
wsl --install -d Ubuntu-24.04
~~~

</div>

در GitHub شاخه <span dir="ltr">`final-handoff-docs`</span> را باز کنید و از منوی <span dir="ltr">`Code`</span> گزینه <span dir="ltr">`Download ZIP`</span> را بزنید. فایل ZIP را از حالت فشرده خارج کنید و در ترمینال Ubuntu به پوشه‌ای بروید که <span dir="ltr">`README.md`</span> و پوشه <span dir="ltr">`WSL`</span> در آن قرار دارند.

<div dir="ltr">

~~~bash
bash WSL/install_bundle_files.sh
source ~/.bashrc
~~~

</div>

اگر WSL به اینترنت دسترسی مستقیم دارد، این دستور را اجرا کنید.

<div dir="ltr">

~~~bash
ROBOT_HANDOFF_PROXY=0 bash ~/install_robot_handoff_dependencies.sh
~~~

</div>

اگر اتصال به اینترنت به v2rayN نیاز دارد، ابتدا پراکسی را در ویندوز تنظیم کنید و اسکریپت نصب وابستگی‌ها را بدون پیشوند <span dir="ltr">`ROBOT_HANDOFF_PROXY=0`</span> اجرا کنید. برای وصل‌شدن به ربات‌ها، کلید SSH را هم تنظیم کنید. [تنظیم پراکسی و ثبت کلید SSH](docs/01_windows_wsl_setup.md)

## شروع و توقف ربات ۲

اگر برد هنوز آماده نیست، ابتدا نرم‌افزار ربات را نصب کنید. [آماده‌سازی برد ربات ۲](docs/06_repository_plan.md)

در یک ترمینال WSL، <span dir="ltr">`~/robot_pair_view`</span> را اجرا کنید و در مرورگر ویندوز <span dir="ltr">`http://localhost:8090/`</span> را باز کنید. اگر ویندوز برای دسترسی از شبکه مجوز خواست، آن را تأیید کنید. در ترمینال دوم فرمان SSH را اجرا کنید. اگر نام میزبان چاپ شد، فضای حرکت ربات را خالی کنید و فرمان شروع را بزنید.

<div dir="ltr">

~~~bash
ssh -o BatchMode=yes robot2 hostname
~/robot2_visual
~~~

</div>

با شروع نقشه‌سازی، نقشه را در مرورگر می‌بینید. برای توقف ربات <span dir="ltr">`~/robot2_stop`</span> را اجرا کنید. بستن مرورگر یا ترمینال، برنامه روی برد را متوقف نمی‌کند.

| فرمان در WSL | کاربرد |
|---|---|
| <span dir="ltr">`~/robot_pair_view`</span> | نمایش نقشه و وضعیت هر دو ربات در مرورگر |
| <span dir="ltr">`~/robot1_visual`</span> و <span dir="ltr">`~/robot2_visual`</span> | شروع برنامه ربات و دریافت داده‌های آن در WSL |
| <span dir="ltr">`~/robot1_stop`</span> و <span dir="ltr">`~/robot2_stop`</span> | توقف برنامه روی برد |
| <span dir="ltr">`~/robot_wifi_login`</span> | ورود بردها به پرتال اینترنت دانشگاه پس از اتصال به شبکه بی‌سیم |
| <span dir="ltr">`~/robot_pair_video`</span> | دریافت فایل‌های اجرا از بردها و ساخت ویدئو |
| <span dir="ltr">`proxy_on`</span> و <span dir="ltr">`proxy_off`</span> و <span dir="ltr">`proxy_test`</span> | فعال‌کردن، قطع‌کردن و تست پراکسی |

## راهنماهای تکمیلی

- [نصب ابزارها در ویندوز و WSL](docs/01_windows_wsl_setup.md)
- [IP ربات‌ها، نمایش روی گوشی و ساخت ویدئو](docs/02_wsl_helpers_and_network.md)
- [اجرای ربات ۲ و عیب‌یابی](docs/03_robot2_runtime.md)
- [تنظیم نقشه‌سازی، ناوبری و کاوش](docs/04_effective_parameters.md)
- [بررسی سخت‌افزار و کالیبراسیون](docs/05_hardware_and_calibration.md)
- [نصب نرم‌افزار روی برد ربات ۲](docs/06_repository_plan.md)

</div>
