<div dir="rtl" lang="fa">

# ابزارهای WSL

## تنظیم IP

| ربات | IP |
|---|---|
| ربات ۱ | <span dir="ltr">`172.21.192.130`</span> |
| ربات ۲ | <span dir="ltr">`172.21.192.132`</span> |

ربات ۱ برای تبادل نقشه به پورت <span dir="ltr">`7447`</span> ربات ۲ وصل می‌شود. تنظیمات Zenoh ربات ۱ روی برد خودش است. [تنظیمات Zenoh ربات ۲](../Robot2/.local/zenoh-bridge-ros2dds/robot2_interpi_unknown_pose.json5)

اگر IP عوض شد، <span dir="ltr">`HostName`</span> و <span dir="ltr">`HostKeyAlias`</span> را در <span dir="ltr">`~/.ssh/config`</span> تغییر دهید. برای ربات ۱، مقدار <span dir="ltr">`ROBOT1_ZENOH_HOST`</span> را در <span dir="ltr">`~/.robot1_visual.env`</span> هم عوض کنید. برای ربات ۲، مقدار <span dir="ltr">`PI_HOST`</span> در <span dir="ltr">`~/robot2_visual`</span> را عوض کنید. اگر IP ربات ۲ تغییر کرده، مقصد اتصال Zenoh روی ربات ۱ را هم بررسی کنید.

## اینترنت دانشگاه

اگر بردها به وای‌فای دانشگاه وصل‌اند ولی اینترنت ندارند، در WSL فرمان <span dir="ltr">`~/robot_wifi_login`</span> را اجرا کنید. با نام کاربری و رمز دانشگاه وارد شوید.

## نمایش نقشه

فرمان <span dir="ltr">`~/robot_pair_view`</span> را در WSL اجرا کنید. در مرورگر ویندوز <span dir="ltr">`http://localhost:8090/`</span> را باز کنید. برای اجرای ربات از ترمینالی جدا، <span dir="ltr">`~/robot1_visual`</span> یا <span dir="ltr">`~/robot2_visual`</span> را بزنید.

گوشی و کامپیوتر را به یک شبکه وای‌فای وصل کنید. لینکی را که ترمینال برای گوشی نشان می‌دهد، در مرورگر گوشی باز کنید. اگر صفحه روی گوشی باز نشد، دسترسی به پورت <span dir="ltr">`8090`</span> را در فایروال ویندوز بررسی کنید. در حالت NAT، ابزار این پورت را به IP فعلی WSL وصل می‌کند. در حالت <span dir="ltr">`mirrored`</span>، ابزار دسترسی شبکه محلی را در فایروال فعال می‌کند.

اگر نقشه ربات ۲ خالی است، بعد از اجرای <span dir="ltr">`~/robot2_visual`</span> این دو فرمان را بزنید. فرمان دوم را با IP فعلی ربات اجرا کنید.

<div dir="ltr">

~~~bash
ssh -o BatchMode=yes robot2 hostname
timeout 2 bash -c 'true >/dev/tcp/172.21.192.132/7447'
~~~

</div>

## ساخت ویدئو

ربات‌ها را متوقف کنید. صبر کنید تا فایل‌های اجرا روی برد ذخیره شوند. نسخه ویندوز FFmpeg را با پشتیبانی از <span dir="ltr">`libx264`</span> نصب کنید. مسیرهای نمونه را مطابق تنظیمات ویندوز خود تغییر دهید.

<div dir="ltr">

~~~bash
export FFMPEG_EXE=/mnt/c/ffmpeg/bin/ffmpeg.exe
export ROBOT_VIDEO_DESKTOP="/mnt/c/Users/<WindowsUser>/Desktop"
export ROBOT_VIDEO_TEMP="/mnt/c/Users/<WindowsUser>/AppData/Local/Temp"
"$FFMPEG_EXE" -hide_banner -encoders | grep libx264
~/robot_pair_video
~~~

</div>

دو اجرا فقط وقتی در یک ویدئو می‌آیند که هم‌پوشانی زمانی داشته باشند. فاصله شروع آن‌ها هم حداکثر پنج دقیقه است. اگر دو اجرا با هم جور نباشند، ابزار از آخرین اجرای قابل استفاده ویدئو می‌سازد. خروجی روی Desktop در پوشه‌ای با پیشوند <span dir="ltr">`robot_pair_`</span> ذخیره می‌شود.

</div>
