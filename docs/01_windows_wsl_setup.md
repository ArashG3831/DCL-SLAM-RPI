<div dir="rtl" lang="fa">

# نصب WSL

## نصب Ubuntu 24.04

دستور زیر را در PowerShell اجرا کنید. اگر ویندوز خواست، کامپیوتر را ری‌استارت کنید. Ubuntu را از منوی Start باز کنید. در اولین اجرا نام کاربری و رمز انتخاب کنید.

<div dir="ltr">

~~~powershell
wsl --install -d Ubuntu-24.04
~~~

</div>

بعد از ساخت حساب، در PowerShell فرمان <span dir="ltr">`wsl -l -v`</span> را اجرا کنید. اگر ستون <span dir="ltr">`VERSION`</span> برای Ubuntu عدد ۱ را نشان می‌دهد، فرمان <span dir="ltr">`wsl --set-version Ubuntu-24.04 2`</span> را اجرا کنید.

اگر دانلود از Microsoft Store انجام نشد، از <span dir="ltr">`wsl --install --web-download -d Ubuntu-24.04`</span> استفاده کنید. اگر بسته رسمی <span dir="ltr">`.wsl`</span> را دانلود کرده‌اید، در PowerShell به پوشه دانلود بروید. فرمان <span dir="ltr">`wsl --install --from-file .\Ubuntu-24.04.wsl`</span> را با نام فایل دانلودشده اجرا کنید. [راهنمای Ubuntu برای WSL](https://documentation.ubuntu.com/wsl/latest/guides/install-ubuntu-wsl2/)

## نصب ابزارها

فایل ZIP را در ویندوز از حالت فشرده خارج کنید. در Ubuntu به پوشه پروژه بروید. اگر روی Desktop است، مسیر آن از <span dir="ltr">`/mnt/c/Users/<WindowsUser>/Desktop/`</span> شروع می‌شود.

<div dir="ltr">

~~~bash
bash WSL/install_bundle_files.sh
source ~/.bashrc
~~~

</div>

نصب‌کننده ابزارها را در پوشه کاربر Ubuntu می‌گذارد. فایل <span dir="ltr">`~/.ssh/config`</span> و پوشه رابط‌های ROS را در صورت وجود دست‌نخورده می‌گذارد.

## نصب وابستگی‌ها

اگر WSL بدون پراکسی به اینترنت وصل می‌شود، فرمان زیر را اجرا کنید.

<div dir="ltr">

~~~bash
ROBOT_HANDOFF_PROXY=0 bash ~/install_robot_handoff_dependencies.sh
~~~

</div>

اگر پراکسی لازم است، v2rayN را در ویندوز روی پورت <span dir="ltr">`30808`</span> تنظیم کنید. در حالت NAT، گزینه دسترسی از شبکه محلی را در v2rayN فعال کنید. [تنظیمات v2rayN](../Windows/v2rayN-settings.txt)

<div dir="ltr">

~~~bash
bash ~/install_robot_handoff_dependencies.sh
~~~

</div>

## اتصال SSH

فایل <span dir="ltr">`~/.ssh/config`</span> را باز کنید. اگر بخش <span dir="ltr">`robot1`</span> یا <span dir="ltr">`robot2`</span> در فایل نیست، آن را از قالب اضافه کنید. در <span dir="ltr">`HostName`</span>، IP برد را بنویسید. در <span dir="ltr">`User`</span>، نام کاربری روی برد را وارد کنید. [قالب SSH](../WSL/config_templates/ssh_config.example)

برای هر ربات یک کلید SSH بسازید. نمونه زیر برای ربات ۲ است. برای ربات ۱، <span dir="ltr">`robot2`</span> را در نام کلید و مقصد اتصال با <span dir="ltr">`robot1`</span> عوض کنید. اگر برد ورود با رمز را قبول نمی‌کند، فایل <span dir="ltr">`.pub`</span> را برای ثبت به مسئول برد بدهید.

<div dir="ltr">

~~~bash
ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_robot2
ssh-copy-id -i ~/.ssh/id_ed25519_robot2.pub robot2
~~~

</div>

اگر کلید رمز دارد، در ترمینالی که برای اجرای ربات استفاده می‌کنید، آن را به <span dir="ltr">`ssh-agent`</span> اضافه کنید.

<div dir="ltr">

~~~bash
eval "$(ssh-agent -s)"
ssh-add ~/.ssh/id_ed25519_robot2
~~~

</div>

اتصال را با <span dir="ltr">`ssh -o BatchMode=yes robot2 hostname`</span> امتحان کنید. این فرمان باید نام برد را بدون درخواست رمز چاپ کند.

</div>
