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

در Ubuntu وارد پوشه‌ای شوید که فایل‌های پروژه را در آن از حالت فشرده خارج کرده‌اید. اگر پوشه روی میز کار ویندوز است، از مسیر `/mnt/c/Users/<WindowsUser>/Desktop/<Folder>` به آن دسترسی دارید. سپس این دستورها را اجرا کنید.

~~~bash
bash WSL/install_bundle_files.sh
source ~/.bashrc
bash ~/install_robot_handoff_dependencies.sh
~~~

اگر WSL مستقیم به اینترنت دسترسی دارد، نصب را با `ROBOT_HANDOFF_PROXY=0 bash ~/install_robot_handoff_dependencies.sh` انجام دهید. برای استفاده از پراکسی، درگاه v2rayN را در ویندوز روی `30808` بگذارید. در Ubuntu با `proxy_on` پراکسی را فعال کنید و با `proxy_test` اتصال را بررسی کنید. در حالت NAT، v2rayN باید اتصال WSL از طریق نشانی ویندوز را بپذیرد. [تنظیمات v2rayN](../Windows/v2rayN-settings.txt)

اسکریپت اول فرمان‌ها را در پوشه کاربر WSL قرار می‌دهد، فایل‌های پشتیبان نمایش و ویدئو را کپی می‌کند و کد رابط‌های ROS را به `~/robot_physical_interfaces_compat/src` منتقل می‌کند. اگر `~/.ssh/config` یا پوشه بسته‌ها از قبل وجود داشته باشد، همان نسخه را نگه می‌دارد. اسکریپت دوم ROS 2 Jazzy، CycloneDDS، ابزارهای ساخت، بسته‌های Python و پل Zenoh 1.10.0 را نصب می‌کند و بسته رابط‌های ROS را می‌سازد.

## دسترسی SSH

در `~/.ssh/config` برای هر ربات یک بخش `Host` تعریف کنید. اگر فایل از قبل وجود دارد، بخش‌های ربات‌ها را از قالب به آن اضافه کنید. در هر بخش، نام کاربری واقعی روی برد را در مقابل `User` بنویسید. [قالب SSH](../WSL/config_templates/ssh_config.example)

در Ubuntu برای هر ربات یک کلید بسازید و کلید عمومی آن را ثبت کنید. اگر ورود با گذرواژه غیرفعال است، مسئول برد باید فایل `.pub` را به حساب مناسب اضافه کند.

~~~bash
ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_robot1
ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_robot2
ssh-copy-id -i ~/.ssh/id_ed25519_robot1.pub robot1
ssh-copy-id -i ~/.ssh/id_ed25519_robot2.pub robot2
ssh -o BatchMode=yes robot1 hostname
ssh -o BatchMode=yes robot2 hostname
~~~

اگر برای کلیدها گذرواژه گذاشته‌اید، پیش از اجرای ابزارها در همان ترمینال WSL، `ssh-agent` را راه بیندازید و کلیدها را اضافه کنید.

~~~bash
eval "$(ssh-agent -s)"
ssh-add ~/.ssh/id_ed25519_robot1 ~/.ssh/id_ed25519_robot2
~~~
