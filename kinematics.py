import numpy as np
import matplotlib.pyplot as plt

#theta1 ,theta2, theta3 are in degree
def kinematics(l1 ,l2 ,l3 ,theta1 ,theta2 ,theta3):
    rtheta1 = np.radians(theta1)
    rtheta2 = np.radians(theta2)
    rtheta3 = np.radians(theta3)

    #joint 1
    x1 = l1 * np.cos(rtheta1)
    y1 = l1 * np.sin(rtheta1)

    #joint 2
    x2 = l1 * np.cos(rtheta1) + l2 * np.cos(rtheta1 + rtheta2)
    y2 = l1 * np.sin(rtheta1) + l2 * np.sin(rtheta1 + rtheta2)

    #joint 3
    x3 = l1 * np.cos(rtheta1) + l2 * np.cos(rtheta1 + rtheta2) + l3 * np.cos(rtheta1 + rtheta2 + rtheta3)
    y3 = l1 * np.sin(rtheta1) + l2 * np.sin(rtheta1 + rtheta2) + l3 * np.sin(rtheta1 + rtheta2 + rtheta3)

    return (x1,y1), (x2,y2), (x3,y3)

#assuming lengths
l1, l2, l3 = 2.5, 2.0, 1.5

#assuming angles for 3 poses
poses = [(60, 15, 45), (125, 60, 30), (90, 10, 5)]

plt.figure(figsize=(6, 6))
for i, (rtheta1, rtheta2, rtheta3) in enumerate(poses,1):
    (x1, y1), (x2, y2), (x3, y3) = kinematics(l1, l2, l3, rtheta1, rtheta2, rtheta3)
    print(f"Pose {i}: ({rtheta1}°, {rtheta2}°, {rtheta3}°): Tip = ({x3:.2f}, {y3:.2f})")
    plt.plot([0, x1, x2, x3], [0, y1, y2, y3], marker='o', linewidth=2.5, label=f"Pose {i}:({rtheta1}°, {rtheta2}°, {rtheta3}°)")


plt.legend(loc="upper left", title="Arm Conf", frameon=True, shadow=True)
plt.grid(True)
plt.axis('equal')
plt.show()
