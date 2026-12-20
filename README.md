# Forward Kinematics of a 3-Joint Planar Robotic Arm

## Overview
This repository implements the forward kinematics and multi-pose visualization of a **3-joint planar open-chain arm**. Given a set of joint angles $(\theta_1, \theta_2, \theta_3)$ and link lengths $(L_1, L_2, L_3)$, the script computes the Cartesian coordinates $(x, y)$ and end-effector orientation $\phi$ in the 2D plane and plots the manipulator across three distinct configurations.

The mathematical formulation is grounded in **Chapters 2, 3, and 4** of *Modern Robotics: Mechanics, Planning, and Control* (included in the repository).

---

## Geometric Derivation & Visualizations

<table align="center">
  <tr>
    <th align="center">Tip Coordinate Geometric Breakdown</th>
    <th align="center">Multi-Pose Plot Output</th>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="3joint_arm.png" alt="Geometric Derivation of 3-Link Planar Arm" width="100%">
    </td>
    <td align="center" width="50%">
      <img src="Figure_1.png" alt="3-Joint Planar Arm in Three Poses" width="100%">
    </td>
  </tr>
  <tr>
    <td align="center">
      <em>Each joint angle <b>θ<sub>i</sub></b> is measured relative to the previous link's extension, yielding cumulative angles <b>θ<sub>1</sub></b>, <b>θ<sub>1</sub> + θ<sub>2</sub></b>, and <b>θ<sub>1</sub> + θ<sub>2</sub> + θ<sub>3</sub></b>.</em>
    </td>
    <td align="center">
      <em>Forward kinematics evaluated and plotted across three distinct joint angle configurations.</em>
    </td>
  </tr>
</table>

---

## What I Learnt

### 1. Configuration Space, Task Space, and Workspace (Chapter 2)
* **Degrees of Freedom ($\text{dof}$):** A planar rigid body has $`m = 3`$ degrees of freedom (two translational, one rotational). Each revolute (`R`) joint allows $`f_i = 1`$ rotational freedom and imposes $`c_i = 2`$ planar constraints. Applying **Grübler’s Formula** for a 3-link serial chain ($`N = 4`$ including ground, $`J = 3`$):

```math
\(\text{dof} = m(N - 1 - J) + \sum_\){i=1}^{J} f_i = 3(4 - 1 - 3) + 3 = 3
```

* **Configuration Space (C-space):** Because each revolute joint rotates over a circle $`S^1`$, the topology of the 3R planar arm's C-space is the 3-torus:

```math
\(\mathcal{C} = S^1 \times S^1 \times S^1 = T^3 \%\%\)MAGIT_PARSER_PROTECT%%```

  The robot's configuration is explicitly represented by the joint angle vector $`\theta = (\theta_1, \theta_2, \theta_3)`$.

* **Task Space & Workspace:** If only the Cartesian tip position matters, the task space is $`\mathbb{R}^2`$; if end-effector orientation is also included, the task space is $`SE(2)`$. The **workspace** is the reachable subset of the task space (a planar disk or annulus depending on link lengths $`L_1, L_2, L_3`$).

---

### 2. Planar Rigid-Body Motions (Chapter 3)
* **Right-Handed Frame & Angle Sign Convention:** All reference frames are stationary, right-handed inertial frames with $`\hat{z}`$ pointing out of the page. By the right-hand rule, counterclockwise rotations about $`+\hat{z}`$ are positive ($`\theta_i > 0`$), and clockwise rotations are negative ($`\theta_i < 0`$).

* **Planar Rotation Matrix $SO(2)$:** A rotation by angle $`\theta`$ in the plane is represented by an element of the special orthogonal group $`SO(2)`$:

```math
R\((\theta) = \begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix} \%\%\)MAGIT_PARSER_PROTECT%%```

* **Homogeneous Transformation Matrix $SE(2)$:** Combining planar orientation $`R \in SO(2)`$ and position $`p = [p_x, p_y]^T \in \mathbb{R}^2`$ yields a $`3 \times 3`$ transformation matrix in the special Euclidean group $`SE(2)`$:

```math
T \(= \begin{bmatrix} R & p \\ 0 & 1 \end{bmatrix} = \begin{bmatrix} \cos\theta & -\sin\theta & p_x \\ \sin\theta & \cos\theta & p_y \\ 0 & 0 & 1 \end{bmatrix} \%\%\)MAGIT_PARSER_PROTECT%%```

  Sequential frame transformations follow the subscript cancellation rule ($`T_{ac} = T_{ab}T_{bc}`$).

---

### 3. Forward Kinematics Formulations (Chapter 4)
Chapter 4 presents three equivalent ways to compute the forward kinematics of a 3R planar open chain:

#### A. Trigonometric Projection Method
Summing the horizontal and vertical projections of each link relative to the fixed base frame $`\{0\}`$ gives the tip coordinates $`(x, y)`$ and end-effector angle $`\phi`$:

```math
x \(= L_1 \cos\theta_1 + L_2 \cos(\theta_1 + \theta_2) + L_3 \cos(\theta_1 + \theta_2 + \theta_3) \%\%\)MAGIT_PARSER_PROTECT%%```

```math
y \(= L_1 \sin\theta_1 + L_2 \sin(\theta_1 + \theta_2) + L_3 \sin(\theta_1 + \theta_2 + \theta_3) \%\%\)MAGIT_PARSER_PROTECT%%```

```math
\(\phi = \theta_1 + \theta_2 + \theta_3 \%\%\)MAGIT_PARSER_PROTECT%%```

#### B. Sequential Link Transformations
Attaching frames $`\{0\}`$ at the base, $`\{1\}, \{2\}, \{3\}`$ at the joints, and $`\{4\}`$ at the tip:

```math
\(T_{04} = T_{01}(\theta_1)\, T_{12}(\theta_2)\, T_{23}(\theta_3)\, T_{34} \%\%\)MAGIT_PARSER_PROTECT%%```

#### C. Product of Exponentials (PoE) Formula
Using the home (zero) configuration $`M`$ (all $`\theta_i = 0`$) and the unit screw axes $`\mathcal{S}_i = (\omega_{zi}, v_{xi}, v_{yi})`$ in the fixed base frame:

```math
T\((\theta) = e^{[\mathcal{S}_1]\theta_1} e^{[\mathcal{S}_2]\theta_2} e^{[\mathcal{S}_3]\theta_3}\) M
```

where:

```math
M \(= \begin{bmatrix} 1 & 0 & L_1 + L_2 + L_3 \\ 0 & 1 & 0 \\ 0 & 0 & 1 \end{bmatrix} \%\%\)MAGIT_PARSER_PROTECT%%```

```math
\(\mathcal{S}_1 = (1, 0, 0), \quad \mathcal{S}_2 = (1, 0, -L_1), \quad \mathcal{S}_3 = (1, 0, -(L_1 + L_2)) \%\%\)MAGIT_PARSER_PROTECT%%```

---

## Reference
* Kevin M. Lynch and Frank C. Park, [*Modern Robotics: Mechanics, Planning, and Control*](https://google.com), Cambridge University Press, 2017 (Chapters 2–4).
