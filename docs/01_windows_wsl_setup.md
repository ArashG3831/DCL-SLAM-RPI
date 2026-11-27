# نصب WSL و ابزارهای پروژه در ویندوز

## نصب Ubuntu 24.04

در PowerShell دستور نصب Ubuntu را اجرا کنید. اگر لازم بود کامپیوتر را ری‌استارت کنید. سپس Ubuntu را از منوی Start باز کنید. در اولین اجرا، نام کاربری و رمز لینوکس را انتخاب کنید.

~~~powershell
wsl --install -d Ubuntu-24.04
~~~

پس از ساخت حساب، در PowerShell با `wsl -l -v` بررسی کنید که مقابل Ubuntu در ستون `VERSION` عدد ۲ نوشته شده باشد. برای تبدیل نسخه ۱ از `wsl --set-version Ubuntu-24.04 2` استفاده کنید. اگر دانلود از Microsoft Store انجام نشد، دستور `wsl --install --web-download -d Ubuntu-24.04` را اجرا کنید. اگر بسته رسمی Ubuntu مخصوص WSL را به‌صورت فایل `.wsl` دریافت کرده‌اید، در PowerShell با `wsl --install --from-file .\Ubuntu-24.04.wsl` آن را نصب کنید. [راهنمای Ubuntu برای WSL](https://documentation.ubuntu.com/wsl/stable/howto/install-ubuntu-wsl2/)

## نصب ابزارهای پروژه

فایل ZIP پروژه را در ویندوز از حالت فشرده خارج کنید. در ترمینال Ubuntu به پوشه پروژه بروید و فرمان‌های نصب را اجرا کنید. اگر فایل‌ها روی Desktop هستند، مسیر پوشه از `/mnt/c/Users/<WindowsUser>/Desktop/` شروع می‌شود.

~~~bash
bash WSL/install_bundle_files.sh
source ~/.bashrc
~~~

اسکریپت ابزارها را در پوشه کاربر Ubuntu کپی می‌کند. اگر `~/.ssh/config` یا پوشه رابط‌های ROS از قبل وجود داشته باشد، همان نسخه را نگه می‌دارد.

برای نصب ROS 2 Jazzy، CycloneDDS، ابزارهای ساخت و پل Zenoh، یکی از دو روش زیر را انتخاب کنید.

**اینترنت مستقیم.** در Ubuntu این دستور را اجرا کنید.

~~~bash
ROBOT_HANDOFF_PROXY=0 bash ~/install_robot_handoff_dependencies.sh
~~~

**اینترنت از طریق پراکسی.** v2rayN را در ویندوز روی پورت `30808` تنظیم کنید. اگر WSL در حالت NAT کار می‌کند، در v2rayN دسترسی از شبکه محلی را فعال کنید تا WSL بتواند به پراکسی ویندوز وصل شود. [تنظیمات v2rayN](../Windows/v2rayN-settings.txt)

~~~bash
bash ~/install_robot_handoff_dependencies.sh
~~~

## اتصال SSH

اگر فایل `~/.ssh/config` از قبل وجود نداشت، نصب‌کننده آن را از روی قالب می‌سازد. اگر فایل را از قبل داشتید، بخش‌های `robot1` و `robot2` را از قالب به آن اضافه کنید. در هر بخش، در `HostName`، IP برد را وارد کنید. در `User`، نام کاربری روی برد را بنویسید. [قالب SSH](../WSL/config_templates/ssh_config.example)

برای هر بردی که استفاده می‌کنید، یک کلید SSH بسازید و کلید عمومی را به حساب روی همان برد اضافه کنید. نمونه زیر برای ربات ۲ است. برای ربات ۱، در نام فایل کلید و در مقصد اتصال از `robot1` استفاده کنید. اگر ورود با رمز روی برد غیرفعال است، فایل عمومی `.pub` را برای ثبت به مسئول برد بدهید.

~~~bash
ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_robot2
ssh-copy-id -i ~/.ssh/id_ed25519_robot2.pub robot2
~~~

اگر برای کلید رمز گذاشته‌اید، پیش از اتصال آن را به `ssh-agent` اضافه کنید. این کار را در همان ترمینالی انجام دهید که فرمان ربات را از آن اجرا می‌کنید.

~~~bash
eval "$(ssh-agent -s)"
ssh-add ~/.ssh/id_ed25519_robot2
~~~

در پایان، `ssh -o BatchMode=yes robot2 hostname` را اجرا کنید. اگر نام میزبان چاپ شد، ابزارهای WSL می‌توانند بدون درخواست رمز به برد وصل شوند.
