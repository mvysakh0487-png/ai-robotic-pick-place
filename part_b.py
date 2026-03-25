import pybullet as p
import pybullet_data
import time
import numpy as np
import cv2

# ---------------- SETUP ---------------- #

p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())

p.loadURDF("plane.urdf")
p.setGravity(0, 0, -20)

robot_id = p.loadURDF("kuka_iiwa/model.urdf", [0, 0, 0])
p.loadURDF("table/table.urdf", [0.5, 0, 0])

# ---------------- OBJECTS ---------------- #

cube_size = 0.04
collision_shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=[cube_size]*3)

# Blue cube
blue_visual = p.createVisualShape(p.GEOM_BOX, halfExtents=[cube_size]*3, rgbaColor=[0,0,1,1])
blue_cube = p.createMultiBody(1, collision_shape, blue_visual, [0.5, 0.2, 0.7])

# Red cube
red_visual = p.createVisualShape(p.GEOM_BOX, halfExtents=[cube_size]*3, rgbaColor=[1,0,0,1])
p.createMultiBody(1, collision_shape, red_visual, [0.6, -0.2, 0.7])

# Green cube
green_visual = p.createVisualShape(p.GEOM_BOX, halfExtents=[cube_size]*3, rgbaColor=[0,1,0,1])
p.createMultiBody(1, collision_shape, green_visual, [0.4, 0, 0.7])

# ---------------- CAMERA ---------------- #

width, height = 640, 480

view_matrix = p.computeViewMatrixFromYawPitchRoll(
    cameraTargetPosition=[0.5, 0, 0.5],
    distance=1.0,
    yaw=90,
    pitch=-40,
    roll=0,
    upAxisIndex=2
)

proj_matrix = p.computeProjectionMatrixFOV(
    fov=60,
    aspect=width/height,
    nearVal=0.1,
    farVal=3.1
)

# ---------------- ROBOT MOVEMENT ---------------- #

def move_robot_pick():
    joint_positions = [0.5, -0.5, 0.5, -1.2, 0.5, 1.0, 0.0]

    for step in range(40):
        for i in range(len(joint_positions)):
            p.setJointMotorControl2(
                robot_id, i, p.POSITION_CONTROL,
                targetPosition=joint_positions[i]
            )
        p.stepSimulation()
        time.sleep(1/500)


def move_robot_place():
    joint_positions = [-0.5, 0.3, -0.5, -1.0, -0.5, 1.0, 0.0]

    for step in range(40):
        for i in range(len(joint_positions)):
            p.setJointMotorControl2(
                robot_id, i, p.POSITION_CONTROL,
                targetPosition=joint_positions[i]
            )
        p.stepSimulation()
        time.sleep(1/500)

# ---------------- MAIN LOOP ---------------- #

picked = False

while True:

    img = p.getCameraImage(width, height, view_matrix, proj_matrix)

    if img is None or img[2] is None:
        continue

    # -------- IMAGE FIX -------- #
    rgb = np.reshape(img[2], (height, width, 4))
    rgb = rgb[:, :, :3]

    # Fix color issue (PyBullet → OpenCV)
    rgb = rgb[:, :, ::-1]  # convert to BGR
    rgb = rgb.astype(np.uint8)

    # -------- HSV CONVERSION -------- #
    hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)

    # -------- BLUE DETECTION -------- #
    lower_blue = np.array([95, 100, 50])
    upper_blue = np.array([125, 255, 255])

    mask = cv2.inRange(hsv, lower_blue, upper_blue)

    # Remove noise
    mask = cv2.GaussianBlur(mask, (5, 5), 0)

    # -------- CONTOURS -------- #
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    # Filter small noise
    valid_contours = [cnt for cnt in contours if cv2.contourArea(cnt) > 500]

    if valid_contours and not picked:

        largest = max(valid_contours, key=cv2.contourArea)

        x, y, w, h = cv2.boundingRect(largest)
        cx = x + w // 2
        cy = y + h // 2

        # Always draw box
        cv2.rectangle(rgb, (x, y), (x+w, y+h), (0,255,0), 2)
        cv2.circle(rgb, (cx, cy), 5, (0,255,0), -1)

        #  ONLY RUN ONCE
        if not picked:

            print("Blue cube detected at pixel:", cx, cy)

            blue_pos, _ = p.getBasePositionAndOrientation(blue_cube)

            print("Moving to pick position...")
            move_robot_pick()

            print("Approaching object...")
            time.sleep(0.8)

            print("Picking object...")

            constraint_id = p.createConstraint(
                parentBodyUniqueId=robot_id,
                parentLinkIndex=6,
                childBodyUniqueId=blue_cube,
                childLinkIndex=-1,
                jointType=p.JOINT_FIXED,
                jointAxis=[0,0,0],
                parentFramePosition=[0,0,0.1],
                childFramePosition=[0,0,0]
            )

            time.sleep(0.5)

            print("Moving to place position...")
            move_robot_place()

            print("Placing object...")
            p.removeConstraint(constraint_id)

            # Push object downward (fast drop)
            p.applyExternalForce(
                blue_cube,
                -1,
                forceObj=[0, 0, -10],
                posObj=[0, 0, 0],
                flags=p.WORLD_FRAME
            )

            time.sleep(0.3)

            picked = True

    # -------- DISPLAY -------- #
    cv2.imshow("Camera View", rgb)
    cv2.imshow("Blue Detection", mask)

    cv2.waitKey(1)

    p.stepSimulation()
    time.sleep(1/240)