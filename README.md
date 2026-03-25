#  AI-Based Pick-and-Place Robot Simulation

##  Overview

This project implements a **simulation-based robotic manipulation system** where a robotic arm detects **blue-colored objects** and performs a **pick-and-place task**.

The system integrates **computer vision (OpenCV)** with **robot simulation (PyBullet)** to demonstrate a complete **perception → planning → control pipeline**.

---

##  Objective

* Detect objects in a simulated environment
* Identify **only blue-colored cubes**
* Perform pick-and-place operation using a robotic arm
* Demonstrate end-to-end AI + robotics integration

---

##  System Architecture

```
Camera → Image Processing → Object Detection → Position Extraction → Motion Planning → Robot Control → Pick & Place
```

---

##  Technologies Used

* **Python** – Core programming language
* **PyBullet** – Robot simulation environment
* **OpenCV** – Image processing and object detection
* **NumPy** – Numerical computations

---

##  Key Features

* Simulation environment with table and multiple colored cubes
* Blue object detection using HSV color thresholding
* Contour-based object localization
* Robotic arm motion using position control
* Simulated grasping using constraints
* End-to-end working pipeline

---

##  Implementation Details

###  Perception

* A virtual camera captures images from the simulation
* Images are converted to **HSV color space**
* Blue objects are detected using **color thresholding**

---

###  Detection

* Contours are extracted from the mask
* The largest contour is identified as the target object
* Bounding box and center coordinates are computed

---

###  Position Estimation

* Object position is retrieved directly from the simulation environment
* Ensures correct object selection for manipulation

---

###  Motion Planning

* Uses **scripted joint trajectories** for simplicity
* Moves robot to pick and place positions

---

###  Control

* Joint movement controlled using **PyBullet position control**
* Grasping simulated using **fixed constraints**

---

##  How to Run

### 1. Install dependencies

```bash
pip install -r requirements.txt
```

### 2. Run the project

```bash
python part_b.py
```

---

##  Project Structure

```
grafito_assignment/
│
├── part_a.py        # Robot setup and joint control
├── part_b.py        # Full pick-and-place pipeline
├── requirements.txt
└── README.md
```

---

##  Limitations

* Uses **scripted motion** instead of inverse kinematics
* Grasping is simulated (not physics-based gripping)
* Approximate movement (not precise end-effector control)

---

##  Future Improvements

* Implement **inverse kinematics (IK)** for accurate positioning
* Improve camera-to-world coordinate mapping
* Add realistic **gripper control**
* Integrate advanced planners (MoveIt / Isaac / ROS)

---

##  Design Decisions

* Used **OpenCV** for lightweight and fast object detection
* Chose **PyBullet** for rapid prototyping and simplicity
* Focused on building a **complete working pipeline** over complex modeling

---

##  Key Learnings

* Integration of perception and control in robotics systems
* Importance of system design over individual components
* Debugging and improving real-world AI pipelines

---

##  Author

**Vysakh M**

---

##  Conclusion

This project demonstrates a complete **AI-powered robotic system** capable of detecting and manipulating objects in a simulated environment. It highlights the integration of **computer vision, simulation, and control systems**, forming the foundation for real-world robotics applications.
