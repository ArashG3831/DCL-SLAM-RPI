<div dir="rtl" lang="fa">

# راه‌اندازی ربات‌ها

فرمان‌های ربات را در WSL اجرا کنید. نقشه هر ربات را در مرورگر ببینید. فایل‌های پروژه شامل ابزارهای WSL و کد ربات ۲ هستند. کد و تنظیمات ربات ۱ روی برد خودش است.

## نصب WSL

دستور زیر را در PowerShell اجرا کنید. اگر ویندوز خواست، کامپیوتر را ری‌استارت کنید. Ubuntu را از منوی Start باز کنید. در اولین اجرا نام کاربری و رمز انتخاب کنید.

<div dir="ltr">

~~~powershell
wsl --install -d Ubuntu-24.04
~~~

</div>

در GitHub شاخه <span dir="ltr">`final-handoff-docs`</span> را باز کنید. از منوی <span dir="ltr">`Code`</span> روی <span dir="ltr">`Download ZIP`</span> بزنید. فایل را از حالت فشرده خارج کنید. در Ubuntu به پوشه‌ای بروید که <span dir="ltr">`README.md`</span> در آن است.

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

اگر برای اینترنت به پراکسی نیاز دارید، روش نصب با v2rayN را در راهنمای WSL ببینید. قبل از شروع ربات، کلید SSH را روی برد ثبت کنید. [راهنمای WSL](docs/01_windows_wsl_setup.md)

## اجرای ربات ۲

اگر نرم‌افزار هنوز روی برد نصب نیست، از این راهنما شروع کنید. [نصب روی برد ربات ۲](docs/06_repository_plan.md)

در یک ترمینال WSL، <span dir="ltr">`~/robot_pair_view`</span> را اجرا کنید. در مرورگر ویندوز <span dir="ltr">`http://localhost:8090/`</span> را باز کنید. اگر ویندوز مجوز شبکه خواست، آن را تأیید کنید.

اتصال SSH را در یک ترمینال دیگر بررسی کنید.

<div dir="ltr">

~~~bash
ssh -o BatchMode=yes robot2 hostname
~~~

</div>

اگر نام برد چاپ شد، اتصال برقرار است. فضای حرکت ربات را خالی کنید. سپس فرمان زیر را در همان ترمینال اجرا کنید.

<div dir="ltr">

~~~bash
~/robot2_visual
~~~

</div>

برای توقف ربات، <span dir="ltr">`~/robot2_stop`</span> را اجرا کنید. برنامه روی برد با بستن مرورگر یا ترمینال به کار ادامه می‌دهد.

## فرمان‌ها

| فرمان | کاربرد |
|---|---|
| <span dir="ltr">`~/robot_pair_view`</span> | نمایش نقشه ربات‌ها در مرورگر |
| <span dir="ltr">`~/robot1_visual`</span> و <span dir="ltr">`~/robot2_visual`</span> | اجرای ربات و دریافت داده‌ها در WSL |
| <span dir="ltr">`~/robot1_stop`</span> و <span dir="ltr">`~/robot2_stop`</span> | توقف برنامه روی برد |
| <span dir="ltr">`~/robot_wifi_login`</span> | ورود بردها به پرتال اینترنت دانشگاه پس از اتصال به شبکه بی‌سیم |
| <span dir="ltr">`~/robot_pair_video`</span> | ساخت ویدئو از اجراهای ذخیره‌شده روی برد |
| <span dir="ltr">`proxy_on`</span> و <span dir="ltr">`proxy_off`</span> و <span dir="ltr">`proxy_test`</span> | کنترل پراکسی |

## راهنماها

- [نصب WSL](docs/01_windows_wsl_setup.md)
- [ابزارهای WSL](docs/02_wsl_helpers_and_network.md)
- [اجرای ربات ۲](docs/03_robot2_runtime.md)
- [پارامترهای ربات ۲](docs/04_effective_parameters.md)
- [سخت‌افزار ربات ۲](docs/05_hardware_and_calibration.md)
- [نصب روی برد ربات ۲](docs/06_repository_plan.md)

</div>
