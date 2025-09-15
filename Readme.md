sudo apt install -y i2c-tools
sudo nano /boot/firmware/config.txt

dtparam=i2c_arm=on 추가하고 리붓


ls /dev/i2c-*
/dev/i2c-1 이 보여야 정상임.

sudo i2cdetect -y 1
0x68 위치에 mpu9250 잡혀야 정상임.


(매번 실행해주자)
sudo chmod 666 /dev/i2c-1

cd ~
git clone https://github.com/Lee-seokgwon/esp32_imu_madgwick_ros2.git
cd esp32_imu_madgwick_ros2
git switch RpiDirect
colcon build --packages-select rpi_imu_publisher

source install/setup.bash
ros2 launch rpi_imu_publisher imu_publisher.launch.py
