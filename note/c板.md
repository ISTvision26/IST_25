# 为所用设备赋权（C板部分）

## 设备是 USB转串口（如 ttyACM0）​
    确认设备唯一标识：ls /dev
    Bus 001 Device 003: ID 0483:5740 STMicroelectronics Virtual COM Port

### 按接口类匹配（推荐）​

#### 创建规则文件
    sudo nano /etc/udev/rules.d/99-usb-tty.rules

#### 写入：

    BSYSTEM=="tty", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", MODE="0666", GROUP="dialout"
    （这里写入后，ctrl+o写入，然后按Enter，最后按ctrl+x离开。）

#### 立即生效规则

    sudo udevadm control --reload-rules
    sudo udevadm trigger --action=add --subsystem-match=tty

#### 验证
    例：ls -l /dev/ttyACM0
    输出可能为：crw-rw---- 1 root dialout 166, 0  3月 12 05:52 /dev/ttyACM0
（表示只有root和dialout组的用户有访问权限）

    正常输入应该是：
    crw-rw-rw- 1 root dialout 166, 0 Mar 12 06:00 /dev/ttyACM0
    （即所有用户都可使用）

#### 添加当前用户到拥有权限的组
    例：crw-rw---- 1 root dialout 166, 0  3月 12 05:52 /dev/ttyACM0


# 作用：匹配所有 ttyACM* 设备（如 ttyACM0, ttyACM1）。
