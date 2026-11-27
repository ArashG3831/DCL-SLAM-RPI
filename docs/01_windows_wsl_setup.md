# نصب ویندوز و WSL

## نصب Ubuntu

در PowerShell دستور زیر را اجرا کنید. اگر ویندوز درخواست راه‌اندازی مجدد کرد، پس از آن Ubuntu را باز کنید و حساب لینوکس را بسازید.

~~~powershell
wsl --install -d Ubuntu-24.04
wsl -l -v
~~~

اگر دریافت از فروشگاه ممکن نبود، `wsl --install --web-download -d Ubuntu-24.04` را امتحان کنید. اگر ستون `VERSION` مقدار ۱ را نشان داد، با `wsl --set-version Ubuntu-24.04 2` توزیع را به WSL 2 منتقل کنید. [راهنمای نصب Ubuntu در WSL](https://documentation.ubuntu.com/wsl/stable/howto/install-ubuntu-wsl2/)

اگر فایل رسمی توزیع را جداگانه دریافت کرده‌اید، آن را با پسوند `.wsl` ذخیره کنید و در PowerShell با `wsl --install --from-file .\Ubuntu-24.04.wsl` نصب کنید.

## نصب ابزارهای سامانه

در Ubuntu به پوشه استخراج‌شده مخزن بروید. برای مسیرهای ویندوز از شکل `/mnt/c/Users/<WindowsUser>/Desktop/<Folder>` استفاده کنید. سپس فایل‌ها و وابستگی‌ها را نصب کنید.

~~~bash
bash WSL/install_bundle_files.sh
source ~/.bashrc
bash ~/install_robot_handoff_dependencies.sh
~~~

اگر WSL مستقیم به اینترنت دسترسی دارد، نصب را با `ROBOT_HANDOFF_PROXY=0 bash ~/install_robot_handoff_dependencies.sh` انجام دهید. برای اتصال از طریق پراکسی، v2rayN را در ویندوز روی درگاه `30808` تنظیم و از Ubuntu با `proxy_on` و `proxy_test` بررسی کنید. در حالت NAT، شنونده ویندوز باید اتصال WSL از طریق نشانی دروازه را بپذیرد. [تنظیمات v2rayN](../Windows/v2rayN-settings.txt)

اسکریپت نخست فرمان‌ها را در پوشه خانه، رابط‌های ROS را در `~/robot_physical_interfaces_compat/src` و ماژول‌های نمایش و ویدئو را در مسیر پروژه محلی کپی می‌کند. اگر `~/.ssh/config` یا پوشه بسته‌ها از قبل وجود داشته باشد، همان نسخه را نگه می‌دارد. اسکریپت دوم ROS 2 Jazzy، CycloneDDS، ابزارهای ساخت، بسته‌های Python و پل Zenoh 1.10.0 را نصب می‌کند و رابط‌ها را می‌سازد. Python از داخل Ubuntu اجرا می‌شود.

## دسترسی SSH

فایل `~/.ssh/config` باید برای هر ربات یک مدخل داشته باشد. اگر این فایل از قبل وجود دارد، مدخل‌های لازم را از [قالب SSH](../WSL/config_templates/ssh_config.example) بردارید. مقدار `User` را با حسابی که روی برد به شما داده‌اند تطبیق دهید.

در Ubuntu برای هر ربات یک کلید بسازید و کلید عمومی آن را ثبت کنید. اگر ورود با گذرواژه غیرفعال است، مسئول برد باید فایل `.pub` را به حساب مناسب اضافه کند.

~~~bash
ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_robot1
ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_robot2
ssh-copy-id -i ~/.ssh/id_ed25519_robot1.pub robot1
ssh-copy-id -i ~/.ssh/id_ed25519_robot2.pub robot2
ssh -o BatchMode=yes robot1 hostname
ssh -o BatchMode=yes robot2 hostname
~~~

اگر کلید را با گذرواژه ساخته‌اید، پیش از اجرای ابزارها آن را در همان نشست به عامل SSH بسپارید.

~~~bash
eval "$(ssh-agent -s)"
ssh-add ~/.ssh/id_ed25519_robot1 ~/.ssh/id_ed25519_robot2
~~~
