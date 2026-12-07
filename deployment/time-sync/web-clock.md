# 网页手动校时

在「地图与任务 → 诊断」点击「用电脑时间校时」。浏览器在新标签页打开板卡的 HTTPS 8443 校时窗口，原操作页面留在 8088。输入板卡维护账户的当前密码。校时采用电脑的当前时间并写入板卡 RTC。

安装包为每块板生成本地证书。首次访问时按安装终端显示的 SHA-256 指纹核对浏览器证书，再输入密码。密码由板卡系统验证。项目、网页配置和安装包都无需配置密码。

校时前结束任务并释放手动控制，在模块页或 SSH 中停止底盘、雷达、相机、建图、定位、导航等相关服务，再退出运行模式。系统时钟跳变会影响 ROS 消息的时间戳。完成后按正常顺序启动实机模块并重新确认定位。

在板端维护安装时，将脚本安装为 root 所有，并校验 sudoers。

```sh
sudo visudo -cf s100-web-time-sync.sudoers
sudo install -o root -g root -m 0755 s100-web-set-time /usr/local/sbin/s100-web-set-time
sudo install -o root -g root -m 0440 s100-web-time-sync.sudoers /etc/sudoers.d/s100-web-time-sync
sudo bash install-clock-tls.sh
```
