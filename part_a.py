import pybullet as p
import pybullet_data
import time


p.connect(p.GUI)


p.setAdditionalSearchPath(pybullet_data.getDataPath())


p.loadURDF("plane.urdf")


p.setGravity(0, 0, -9.8)


robot_id = p.loadURDF("kuka_iiwa/model.urdf", [0, 0, 0])


num_joints = p.getNumJoints(robot_id)
print("Number of joints:", num_joints)


for i in range(num_joints):
    joint_info = p.getJointInfo(robot_id, i)
    print("Joint", i, ":", joint_info[1])


sliders = []
for i in range(num_joints):
    sliders.append(p.addUserDebugParameter(f"Joint {i}", -3.14, 3.14, 0))


while True:
    for i in range(num_joints):
        target = p.readUserDebugParameter(sliders[i])
        p.setJointMotorControl2(robot_id, i, p.POSITION_CONTROL, target)

    p.stepSimulation()
    time.sleep(1/240)