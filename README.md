# GC9A01 十二生肖昼夜表盘

合宙 ESP32-S3 开发板 + 1.28 寸 GC9A01 240×240 圆形 TFT（SPI）的时钟表盘固件，ESP-IDF v5.4.2。

## 功能
- 十二生肖整点刻度：老鼠 1 点、牛 2 点……猪 12 点，头像无圆圈
- 上海日出日落自动切换：白天太阳蓝天白云小鸟飞过，夜晚月亮星空流星
- 流星 10 个预设位置随机出现，每 5 分钟一次流星雨（3-5 颗依次划过），参数可在设置页调
- 时针/分针同色按时段轮换 12 种颜色（无红色），起始颜色可在设置页选；秒针固定红色
- 分针末端显示当前时段动物头像，其刻度位置换成同色阿拉伯数字（数字后有圆形半透明白底）
- 联网对时状态指示灯在表盘中心三针交叉点：绿=已对时，蓝=连接中，橙=等配网，红=失败
- WiFi 配网门户（热点 GC9A01-Clock，192.168.4.1），NTP 对时，手机时间对时兜底

## 接线
| 屏幕 | ESP32-S3 |
|---|---|
| VCC | 3V3 |
| GND | GND |
| SCL | G18 |
| SDA | G17 |
| DC | G15 |
| CS | G14 |
| RST | G13 |

## 编译与烧录
```bash
export IDF_TOOLS_PATH=$HOME/workspace/tools/.espressif
. ~/workspace/tools/esp-idf/export.sh
idf.py build
idf.py merge-bin -o merged.bin
```
- 全包 merged.bin 烧 0x0（会清 WiFi 与参数）
- 更新只烧 app bin 到 0x10000，保留 NVS 里的 WiFi 与设置参数
- 网页烧录用 esptool-js（ESP Launchpad 过滤 CH343 串口，不要用）
