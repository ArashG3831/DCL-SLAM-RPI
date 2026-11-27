<div dir="rtl" lang="fa">

# شبکه، نمایش نقشه و ساخت ویدئو

## تنظیم IP ربات‌ها

| ربات | IP |
|---|---|
| ربات ۱ | <span dir="ltr">`172.21.192.130`</span> |
| ربات ۲ | <span dir="ltr">`172.21.192.132`</span> |

پل Zenoh روی هر برد از پورت <span dir="ltr">`7447`</span> استفاده می‌کند. ربات ۱ برای تبادل نقشه به همین پورت روی ربات ۲ وصل می‌شود. تنظیمات ربات ۱ روی برد خودش است. [تنظیمات Zenoh ربات ۲](../Robot2/.local/zenoh-bridge-ros2dds/robot2_interpi_unknown_pose.json5)

اگر IP ربات عوض شد، <span dir="ltr">`HostName`</span> و <span dir="ltr">`HostKeyAlias`</span> را در <span dir="ltr">`~/.ssh/config`</span> به‌روز کنید. برای ربات ۱، <span dir="ltr">`ROBOT1_ZENOH_HOST`</span> در <span dir="ltr">`~/.robot1_visual.env`</span> را هم عوض کنید. برای ربات ۲، <span dir="ltr">`PI_HOST`</span> در <span dir="ltr">`~/robot2_visual`</span> را تغییر دهید. اگر ربات ۲ با IP جدید به شبکه وصل می‌شود، مقصد اتصال Zenoh را روی برد ربات ۱ هم بررسی کنید.

## ورود به اینترنت دانشگاه

اگر بردها به وای‌فای دانشگاه وصل‌اند ولی اینترنت ندارند، در WSL فرمان <span dir="ltr">`~/robot_wifi_login`</span> را اجرا کنید. نام کاربری و رمز دانشگاه را وارد کنید تا ابزار از روی هر برد وارد پرتال شود.

## نمایش نقشه

در WSL فرمان <span dir="ltr">`~/robot_pair_view`</span> را اجرا کنید و در مرورگر ویندوز <span dir="ltr">`http://localhost:8090/`</span> را باز کنید. برای دریافت داده‌های هر ربات، در ترمینالی جداگانه فرمان <span dir="ltr">`~/robot1_visual`</span> یا <span dir="ltr">`~/robot2_visual`</span> را اجرا کنید.

برای دیدن نقشه روی گوشی، گوشی و کامپیوتر را به یک شبکه وای‌فای وصل کنید و لینک دوم را که در ترمینال می‌بینید، روی گوشی باز کنید. اگر صفحه فقط در ویندوز باز می‌شود، دسترسی از شبکه محلی به پورت <span dir="ltr">`8090`</span> را بررسی کنید. در حالت NAT، <span dir="ltr">`robot_pair_view`</span> درخواست‌های این پورت را به IP فعلی WSL می‌فرستد. در حالت <span dir="ltr">`mirrored`</span>، دسترسی از شبکه محلی را در فایروال ویندوز فعال می‌کند.

اگر صفحه باز می‌شود ولی نقشه ربات ۲ خالی است، بعد از اجرای <span dir="ltr">`~/robot2_visual`</span> اتصال SSH و پورت Zenoh را بررسی کنید. اگر IP پیش‌فرض ربات ۲ تغییر کرده است، فرمان دوم را با IP فعلی اجرا کنید.

<div dir="ltr">

~~~bash
ssh -o BatchMode=yes robot2 hostname
timeout 2 bash -c 'true >/dev/tcp/172.21.192.132/7447'
~~~

</div>

## ساخت ویدئو

ربات‌ها را متوقف کنید و صبر کنید تا فایل‌های اجرا کامل شوند. نسخه ویندوز FFmpeg را با پشتیبانی از <span dir="ltr">`libx264`</span> نصب کنید. مسیرهای نمونه زیر را در WSL با مسیر FFmpeg، پوشه Desktop و پوشه موقت ویندوز عوض کنید.

<div dir="ltr">

~~~bash
export FFMPEG_EXE=/mnt/c/ffmpeg/bin/ffmpeg.exe
export ROBOT_VIDEO_DESKTOP="/mnt/c/Users/<WindowsUser>/Desktop"
export ROBOT_VIDEO_TEMP="/mnt/c/Users/<WindowsUser>/AppData/Local/Temp"
"$FFMPEG_EXE" -hide_banner -encoders | grep libx264
~/robot_pair_video
~~~

</div>

برای ویدئوی دو ربات، باید بخشی از هر دو اجرا هم‌زمان باشد و فاصله شروع آن‌ها بیشتر از پنج دقیقه نباشد. اگر ابزار نتواند دو اجرا را در یک ویدئو بیاورد، از آخرین اجرای قابل استفاده ویدئو می‌سازد. ویدئو، گزارش و تصاویر نقشه در پوشه‌ای با پیشوند <span dir="ltr">`robot_pair_`</span> روی Desktop ذخیره می‌شوند.

</div>
