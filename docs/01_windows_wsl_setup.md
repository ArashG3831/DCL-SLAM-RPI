<div dir="rtl" lang="fa">

# نصب WSL و ابزارهای پروژه در ویندوز

## نصب Ubuntu 24.04

در PowerShell دستور نصب Ubuntu را اجرا کنید. اگر لازم بود کامپیوتر را ری‌استارت کنید. سپس Ubuntu را از منوی Start باز کنید. در اولین اجرا، نام کاربری و رمز لینوکس را انتخاب کنید.

<div dir="ltr">

~~~powershell
wsl --install -d Ubuntu-24.04
~~~

</div>

پس از ساخت حساب، در PowerShell با <span dir="ltr">`wsl -l -v`</span> بررسی کنید که مقابل Ubuntu در ستون <span dir="ltr">`VERSION`</span> عدد ۲ نوشته شده باشد. برای تبدیل نسخه ۱ از <span dir="ltr">`wsl --set-version Ubuntu-24.04 2`</span> استفاده کنید. اگر دانلود از Microsoft Store انجام نشد، دستور <span dir="ltr">`wsl --install --web-download -d Ubuntu-24.04`</span> را اجرا کنید. اگر بسته رسمی Ubuntu مخصوص WSL را به‌صورت فایل <span dir="ltr">`.wsl`</span> دریافت کرده‌اید، در PowerShell با <span dir="ltr">`wsl --install --from-file .\Ubuntu-24.04.wsl`</span> آن را نصب کنید. [راهنمای Ubuntu برای WSL](https://documentation.ubuntu.com/wsl/stable/howto/install-ubuntu-wsl2/)

## نصب ابزارهای پروژه

فایل ZIP پروژه را در ویندوز از حالت فشرده خارج کنید. در ترمینال Ubuntu به پوشه پروژه بروید و فرمان‌های نصب را اجرا کنید. اگر فایل‌ها روی Desktop هستند، مسیر پوشه از <span dir="ltr">`/mnt/c/Users/<WindowsUser>/Desktop/`</span> شروع می‌شود.

<div dir="ltr">

~~~bash
bash WSL/install_bundle_files.sh
source ~/.bashrc
~~~

</div>

اسکریپت ابزارها را در پوشه کاربر Ubuntu کپی می‌کند. اگر <span dir="ltr">`~/.ssh/config`</span> یا پوشه رابط‌های ROS از قبل وجود داشته باشد، همان نسخه را نگه می‌دارد.

برای نصب ROS 2 Jazzy، CycloneDDS، ابزارهای ساخت و پل Zenoh، یکی از دو روش زیر را انتخاب کنید.

**اینترنت مستقیم.** در Ubuntu این دستور را اجرا کنید.

<div dir="ltr">

~~~bash
ROBOT_HANDOFF_PROXY=0 bash ~/install_robot_handoff_dependencies.sh
~~~

</div>

**اینترنت از طریق پراکسی.** v2rayN را در ویندوز روی پورت <span dir="ltr">`30808`</span> تنظیم کنید. اگر WSL در حالت NAT کار می‌کند، در v2rayN دسترسی از شبکه محلی را فعال کنید تا WSL بتواند به پراکسی ویندوز وصل شود. [تنظیمات v2rayN](../Windows/v2rayN-settings.txt)

<div dir="ltr">

~~~bash
bash ~/install_robot_handoff_dependencies.sh
~~~

</div>

## اتصال SSH

اگر فایل <span dir="ltr">`~/.ssh/config`</span> از قبل وجود نداشت، نصب‌کننده آن را از روی قالب می‌سازد. اگر فایل را از قبل داشتید، بخش‌های <span dir="ltr">`robot1`</span> و <span dir="ltr">`robot2`</span> را از قالب به آن اضافه کنید. در هر بخش، در <span dir="ltr">`HostName`</span>، IP برد را وارد کنید. در <span dir="ltr">`User`</span>، نام کاربری روی برد را بنویسید. [قالب SSH](../WSL/config_templates/ssh_config.example)

برای هر بردی که استفاده می‌کنید، یک کلید SSH بسازید و کلید عمومی را به حساب روی همان برد اضافه کنید. نمونه زیر برای ربات ۲ است. برای ربات ۱، در نام فایل کلید و در مقصد اتصال از <span dir="ltr">`robot1`</span> استفاده کنید. اگر ورود با رمز روی برد غیرفعال است، فایل عمومی <span dir="ltr">`.pub`</span> را برای ثبت به مسئول برد بدهید.

<div dir="ltr">

~~~bash
ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_robot2
ssh-copy-id -i ~/.ssh/id_ed25519_robot2.pub robot2
~~~

</div>

اگر برای کلید رمز گذاشته‌اید، پیش از اتصال آن را به <span dir="ltr">`ssh-agent`</span> اضافه کنید. این کار را در همان ترمینالی انجام دهید که فرمان ربات را از آن اجرا می‌کنید.

<div dir="ltr">

~~~bash
eval "$(ssh-agent -s)"
ssh-add ~/.ssh/id_ed25519_robot2
~~~

</div>

در پایان، <span dir="ltr">`ssh -o BatchMode=yes robot2 hostname`</span> را اجرا کنید. اگر نام میزبان چاپ شد، ابزارهای WSL می‌توانند بدون درخواست رمز به برد وصل شوند.

</div>
