**Indoor Autonomous Delivery Robot Using AI**

1. **Introduction**

This project focuses on designing and developing an indoor autonomous delivery robot using artificial intelligence and embedded systems.

The robot integrates ultrasonic sensors, wheel encoders, an IMU sensor and a camera to support motion control, obstacle detection and AI-based command processing.

2. **Features**

Differential/multi-wheel motor control.

Obstacle detection and avoidance using HC-SR04.

Wheel encoder feedback and PID speed control.

Camera image acquisition using ESP32-CAM.

Wireless communication between the robot and Python server.

AI-based command processing.

3. **Hardware Components**

|Component|Description|
|:---|:---|
|STM32F407VGT6|Main microcontroller|
|BTS7960|DC motor drivers|
|DC Geared Motors with Encoders|Robot movement and feedback|
|HC-SR04|Ultrasonic distance measurement|
|MPU6050|Motion and orientation sensing|
|ESP32-CAM|Image acquisition and transmission|
|Li-ion Battery 12V|Main power supply|

4. **Software and Development Tools**

STM32CubeIDE

C/C++

Python

Arduino IDE

Altium Designer

TCP/IP Communication

OpenAI API

5. **System Architecture**

The system consists of three main parts:

Embedded Controller: STM32F407VGT6 controls motors and receives sensor data.

Camera Module: ESP32-CAM captures and transmits images through Wi-Fi.

AI Server: Python processes received information and supports AI-based command handling.

6. **Repository Structure**

CodeRobotAI/: STM32 firmware source code, Camera module source code, Python server and AI processing.

Shematic/: Schematic, PCB and component list.

Media/: Project images and demonstration videos.

7. **Demonstration**

Project images and videos will be provided in the Media/ directory.
<img width="963" height="1280" alt="1789992467902_133216695320952230_407819335612614871_412a668520a03008c2421493acd99cc8" src="https://github.com/user-attachments/assets/e03fa2d5-1e47-48a4-8ab3-0d19aa5769f5" />

8. **Current Limitations**

This project is currently a prototype tested in a controlled indoor environment. Full SLAM-based mapping, localization and autonomous path planning are not yet implemented.

9. **Future Development**

Implement SLAM for indoor mapping and localization.

Develop autonomous path planning and navigation.

Improve obstacle recognition and avoidance.

Optimize AI processing and onboard computing.

