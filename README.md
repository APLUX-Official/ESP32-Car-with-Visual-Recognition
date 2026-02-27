### 

### Project Overview

The ESP32 Car with Visual Recognition is an intelligent robot project built on ROS2, which mainly implements functions such as autonomous navigation, traffic sign recognition, and intelligent control. Adopting a modular design, the project includes core modules like computer vision, control logic, tank-style motion control, and video stream publishing, enabling lane line detection, zebra crossing recognition, traffic light recognition, and finish line detection. 

### Project Architecture

The project utilizes ROS2's node architecture, where each functional module communicates through ROS2's topic system. The overall architecture is as follows: 

**1.Video Stream Publishing Module** : Responsible for capturing camera images and publishing them to ROS2 topics 

**2.Computer Vision Module** : Subscribes to video streams for image processing and traffic sign recognition 

**3.Control Logic Module** : Generates control commands based on visual recognition results 

**4.Tank Control Module** : Executes control commands to control car movement 

**5.Launch Module** : Responsible for starting and configuring each functional module 

### File Structure

```
src/ 
├── cpp/                   # C++ implemented functional modules 
│   ├── computer_vision/   # Computer vision module 
│   │   ├── src/ 
│   │   │   └── computer_vision.cpp 
│   │   ├── CMakeLists.txt 
│   │   └── package.xml 
│   ├── control_logic/     # Control logic module 
│   │   ├── src/ 
│   │   │   └── control_logic.cpp 
│   │   ├── CMakeLists.txt 
│   │   └── package.xml 
│   ├── tank_bringup/      # Launch module 
│   │   ├── launch/ 
│   │   │   └── tank_bringup.launch.py 
│   │   ├── params/        # Configuration parameters 
│   │   │   ├── computer_vision.yaml 
│   │   │   ├── computer_vision_ov2640.yaml 
│   │   │   ├── control_logic.yaml 
│   │   │   ├── tank_control.yaml 
│   │   │   └── video_stream_publisher.yaml 
│   │   ├── CMakeLists.txt 
│   │   └── package.xml 
│   ├── tank_control/      # Tank control module 
│   │   ├── src/ 
│   │   │   └── tank_control.cpp 
│   │   ├── CMakeLists.txt 
│   │   └── package.xml 
│   └── video_stream_publisher/  # Video stream publisher module 
│       ├── src/ 
│       │   └── video_stream_publisher.cpp 
│       ├── CMakeLists.txt 
│       └── package.xml 
├── demo_2025/             # Demo code 
│   ├── demo01_pub/        # Publisher demo 
│   ├── demo02_sub/        # Subscriber demo 
│   ├── demo03_interface/  # Interface demo 
│   ├── demo04_wifi_cam/   # WiFi camera demo 
│   ├── demo05_tank_interface/  # Tank interface demo 
│   └── demo06_tank_control/    # Tank control demo 
├── py/                    # Python implemented functional modules 
│   ├── computer_vision_py/    # Python version of computer vision module 
│   ├── control_logic_py/      # Python version of control logic module 
│   ├── tank_bringup_py/       # Python version of launch module 
│   ├── tank_control_py/       # Python version of tank control module 
│   └── video_stream_publisher_py/  # Python version of video stream publisher module 
├── tank_interface/        # Tank interface definition 
│   ├── msg/               # Message definition 
│   │   └── TankCommand.msg 
│   ├── srv/               # Service definition 
│   │   └── Toggle.srv 
│   ├── CMakeLists.txt 
│   └── package.xml 
└── Tank_Startup.txt       # Startup instruction document 
```

### Core Functional Modules

**1. Computer Vision Module** 

The computer vision module is the core part of the project, responsible for processing images captured by the camera and recognizing traffic signs, including: 

*** Lane Line Detection** : Identifies lane lines on the road and calculates the vehicle's offset relative to the lane center 

*** Zebra Crossing Recognition** : Detects zebra crossings on the road 

*** Traffic Light Recognition** : Identifies red lights and green lights 

*** Finish Line Detection** : Detects the finish line of the track 

The core implementation code is located in **cpp/computer_vision/src/computer_vision.cpp** , which mainly uses the OpenCV library for image processing and analysis. 

**2. Control Logic Module** 

The control logic module generates control commands based on the recognition results of the computer vision module to achieve autonomous navigation of the car. 

**3. Tank Control Module** 

The tank control module is responsible for executing control commands to control the car's movement, including forward, backward, left turn, right turn and other operations. 

**4. Video Stream Publishing Module** 

The video stream publishing module is responsible for capturing camera images and publishing the images to ROS2 topics for processing by the computer vision module. 

**5. Launch Module** 

The launch module is responsible for starting and configuring each functional module, defining the startup process and parameter configuration through launch files. 

**Operation Steps** 

**1. Environment Configuration** 

1） First, ensure that ROS2 Humble version is installed 

2）Clone the project code to the ROS2 workspace 

3）Compile the project: 

```
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc 
colcon build 
. install/setup.bash 
```

**2. Start the System** 

```
ros2 launch tank_bringup tank_bringup.launch.py 
```

**3. Start the Service Call Tool** 

```
rqt 
```

In the rqt interface, select service caller under Plugins, then: 

1）Select the service as toggle 

2）Change 0 to 1 

3）Click the call button 

**4. Check System Running Status** 

After the system starts, you can check the running status of each node through the following commands: 

```
ros2 node list 
ros2 topic list 
ros2 service list 
```

**Technology Stack** 

\- **Operating System** : Linux 

\- **Robot Operating System** : ROS2 Humble 

\- **Programming Languages** : C++, Python 

\- **Computer Vision Library** : OpenCV 

\- **Build Tool** : colcon 

\- **Version Control** : Git 

 

**Core Function Implementation** 

**Lane Line Detection** 

The core implementation of lane line detection is located in the computer_vision.cpp file, with the main steps including: 

1. Extract Region of Interest (ROI) 
2. Set color thresholds to extract white lane lines 
3. Noise reduction processing 
4. Find contours 
5. Calculate lane center point and offset 

**Traffic Light Recognition** 

Traffic light recognition mainly extracts red regions through color thresholds to determine whether there is a red light. 

**Zebra Crossing Recognition** 

Zebra crossing recognition extracts yellow regions to determine whether there is a zebra crossing. 

**Finish Line Detection** 

Finish line detection extracts blue regions to determine whether the finish line is reached. 

Configuration Parameters 

The project's configuration parameters are located in the tank_bringup/params/ directory, including: 

**computer_vision.yaml** : Configuration parameters for the computer vision module 

**control_logic.yaml** : Configuration parameters for the control logic module 

**tank_control.yaml** : Configuration parameters for the tank control module 

**video_stream_publisher.yaml** : Configuration parameters for the video stream publisher module 

 

**Summary** 

The ESP32 Car with Visual Recognition is a fully functional ROS2 robot project that implements autonomous navigation, traffic sign recognition, and intelligent control functions. The project adopts a modular design with a clear structure and reasonable code organization, making it an excellent case for learning ROS2 and robot development. 

Through this project, developers can learn: 

1. Basic architecture and usage of ROS2 
2. Application of computer vision in robots 
3. Design and implementation of robot control logic 
4. Organization and management of modular projects 

The project can not only be used as an example for learning ROS2 but also as a basic framework for actual robot projects. More complex functions can be implemented through expansion and modification. 