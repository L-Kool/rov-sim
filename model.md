# Modelling of the BlueROV

## Reference Frames

The modelling considers two frames:
- The *b*-frame: body-fixed
- The *n*-frame: world (inertial) frame 

![](figures/blue_rov_frames.png)

## Assumptions

The modelling of the BlueROV makes the following assumptions:

- **Assumption 1.** The vehicle is assumed to be rigid, and 6 degrees of freedom are considered.
- **Assumption 2.** The ROV is assumed symmetric around the front-back, port-starboard and the top-bottom axes.
- **Assumption 3.** The body axes coincide with the principles axes of inertia.
- **Assumption 4.** The origin of the b-frame is located at the center of mass of the vehicle. 
- **Assumption 5.** The ocean current is modeled as a constant irrotational flow in the n-frame. The current is projected on the ROV as a change in velocity. Waves are neglected.
<!-- TODO: see if this assumption can be relaxed -->


## Kinematic and Kinetic Model

The well-known model from Fossen to represent the dynamics in $\eta$-$\nu$ form is given below:

$$
\dot{\eta} = J(\eta)\nu \\
M \dot{\nu} + C(\nu)\nu + D(\nu)\nu + g(\eta)  = \tau + \tau_{\text{tet}},
$$

where:

$$
\begin{align*}
\nu = [u, v, w, p, q, r]^\top &\quad \text{body-fixed velocities} \\
\eta = [x, y, z, \phi, \theta, \psi]^\top &\quad \text{position and Euler angles in n-frame}\\
\tau = [X, Y, Z, K, M, N]^\top &\quad \text{forces and moments applied to the ROV}
\end{align*} 
$$

### Variables Definitions

The various variables given in the model are defined in the table below

| Symbol | Definition |
|--------|------------|
| $C, C_{\text{RB}}, C_{\text{A}}$ | System/rigid-body/added-mass Coriolis-centripetal matrix |
| $D$ | Vector of damping forces |
| $F, M$ | External forces and moments acting on the vehicle in the $b$-frame |
| $g$ | Vector of restoring forces |
| $J$ | Coordinate transformation matrix |
| $M, M_{\text{RB}}, M_{\text{A}}$ | System/rigid-body/added-mass inertia matrix |
| $m$ | Total mass of the vehicle |
| $p, q, r$ | Angular velocities in the $b$-frame |
| $u, v, w$ | Linear velocities in the $b$-frame |
| $\nu$ | Velocity vector in the $b$-frame |
| $X, Y, K, N_{a-r}$ | Added mass coefficients in the $b$-frame |
| $x, y, z$ | Translation in the $n$-frame |
| $x_b, y_b, z_b$ | Location of COB in body-fixed reference frame ($b$-frame) |
| $\eta$ | Vector of position and orientation in the $n$-frame |
| $\rho$ | Water density |
| $\Delta$ | Water displacement
| $\tau$ | Vector of control inputs |
| $\phi, \theta, \psi$ | Euler angles in the $n$-frame |
| $\omega$ | Angular velocity vector in the $b$-frame |

### Coordinate Transformation (Rotation Matrices)

The kinematic equation $\dot{\eta} = J(\eta)\nu$ uses the block-diagonal transformation matrix

$$
J(\eta) = \begin{bmatrix} J_1(\eta) & \mathbf{0}_{3\times 3} \\ \mathbf{0}_{3\times 3} & J_2(\eta) \end{bmatrix},
$$

with the translational part

$$
J_1(\eta) = \begin{bmatrix}
\cos\psi\cos\theta & -\sin\psi\cos\phi + \cos\psi\sin\theta\sin\phi & \sin\psi\sin\phi + \cos\psi\cos\phi\sin\theta \\
\sin\psi\cos\theta & \cos\psi\cos\phi + \sin\phi\sin\theta\sin\psi & -\cos\psi\sin\phi + \sin\theta\sin\psi\cos\phi \\
-\sin\theta & \cos\theta\sin\phi & \cos\theta\cos\phi
\end{bmatrix},
$$

and the rotational part

$$
J_2(\eta) = \begin{bmatrix}
1 & \sin\phi\tan\theta & \cos\phi\tan\theta \\
0 & \cos\phi & -\sin\phi \\
0 & \sin\phi/\cos\theta & \cos\phi/\cos\theta
\end{bmatrix},
$$

where $J_2(\eta)$ is not defined when $\cos\theta = 0$, i.e. at $\theta = \pm\pi/2$.

### System Matrices

The constant, symmetric and strictly positive definite inertia matrix $M = M_{\text{RB}} + M_{\text{A}}$ combines the rigid-body inertia matrix

$$
M_{\text{RB}} = \begin{bmatrix} m I_{3\times 3} & \mathbf{0}_{3\times 3} \\ \mathbf{0}_{3\times 3} & I_c \end{bmatrix},
\qquad I_c = \operatorname{diag}\{I_x, I_y, I_z\},
$$

and the diagonal added-mass matrix

$$
M_{\text{A}} = -\operatorname{diag}\{X_{\dot{u}}, Y_{\dot{v}}, Z_{\dot{w}}, K_{\dot{p}}, M_{\dot{q}}, N_{\dot{r}}\}.
$$

The skew-symmetric Coriolis-centripetal matrix $C(\nu) = C_{\text{RB}}(\nu) + C_{\text{A}}(\nu)$ combines rigid-body and added-mass effects:

$$
C_{\text{RB}} = \begin{bmatrix}
0 & 0 & 0 & 0 & mw & -mv \\
0 & 0 & 0 & -mw & 0 & mu \\
0 & 0 & 0 & mv & -mu & 0 \\
0 & mw & -mv & 0 & -I_z r & -I_y q \\
-mw & 0 & mu & I_z r & 0 & I_x p \\
mv & -mu & 0 & I_y q & -I_x p & 0
\end{bmatrix},
$$

$$
C_{\text{A}} = \begin{bmatrix}
0 & 0 & 0 & 0 & -Z_{\dot{w}} w & Y_{\dot{v}} v \\
0 & 0 & 0 & Z_{\dot{w}} w & 0 & -X_{\dot{u}} u \\
0 & 0 & 0 & -Y_{\dot{v}} v & X_{\dot{u}} u & 0 \\
0 & -Z_{\dot{w}} w & Y_{\dot{v}} v & 0 & -N_{\dot{r}} r & M_{\dot{q}} q \\
Z_{\dot{w}} w & 0 & -X_{\dot{u}} u & N_{\dot{r}} r & 0 & -K_{\dot{p}} p \\
-Y_{\dot{v}} v & X_{\dot{u}} u & 0 & -M_{\dot{q}} q & K_{\dot{p}} p & 0
\end{bmatrix}.
$$

At low speed, the hydrodynamic damping matrix $D(\nu) = D + D_n(\nu)$ is considered without coupling, so that the diagonal matrices contain the linear and nonlinear (quadratic) damping coefficients:

$$
D = -\operatorname{diag}\{X_u, Y_v, Z_w, K_p, M_q, N_r\},
$$

$$
D_n(\nu) = -\operatorname{diag}\{X_{u|u|}|u|,\; Y_{v|v|}|v|,\; Z_{w|w|}|w|,\; K_{p|p|}|p|,\; M_{q|q|}|q|,\; N_{r|r|}|r|\}.
$$

Taking into account Assumption 4, the vector of restoring forces (gravitational and buoyancy forces) is

$$
g(\eta) = \begin{bmatrix}
(W - B)\sin\theta \\
-(W - B)\cos\theta\sin\phi \\
-(W - B)\cos\theta\cos\phi \\
y_b B\cos\theta\cos\phi - z_b B\cos\theta\sin\phi \\
-z_b B\sin\theta - x_b B\cos\theta\cos\phi \\
x_b B\cos\theta\sin\phi + y_b B\sin\theta
\end{bmatrix},
$$

where $W = mg$ and $B = \rho g \nabla$ are the gravity and buoyancy forces respectively ($\rho$ the water density and $\nabla$ the displaced volume), and $(x_b, y_b, z_b)$ are the coordinates of the center of buoyancy expressed in the $b$-frame.

### Relative Velocity (Ocean Current)

Under Assumption 5, the current is expressed through the relative velocity $v_r = v - v_c$, where the water particle velocity in the $b$-frame is $v_c = R(\eta)\,[\dot{u}_c, \dot{j}_c, \dot{w}_c, 0, 0, 0]^\top$ with $(\dot{u}_c, \dot{j}_c, \dot{w}_c)$ the current velocity in the $n$-frame (north, east, down). For a slowly varying irrotational current, the dynamic equation reduces to

$$
M\dot{\nu} + C(\nu)\nu + D(\nu_r)\nu_r + g(\eta) = \tau + \tau_{\text{tet}}.
$$

### Reformulation to ODE

To implement equations of motion, they are rewritten to have explicit equations for the time-derivative of $\nu$, $\dot{\nu}$. This is given by

$$
\dot{\nu} = M^{-1} \left[\tau + \tau_{\text{tet}} - C(\nu)\nu - D(\nu_r)\nu_r - g(\eta) \right]
$$

### Thrust Allocation 

The thrust forces and moments in 6-DOF are generated by $r=8$ thrusters. The relation between the voltage applied to each thruster (i.e. $V_i \ \ \forall i \in \{1,...,r\}$) is given by

$$
\tau = T K(s) F(V), 
$$

where:

- $T \in \mathbb{R}^{6\times r}$ is the thrust configuration matrix
- $K(s) = diag(K_1(s),...K_r(s))$ is a diagonal matrix containing unity DC-gain transfer functions accounting for the dynamic relation between $V_i$ and force $F_i$ 
- $V = [V_1, ..., V_r]^\top$ are the thruster voltages
- $F(V)$ is a function mapping each thruster voltage to a force (obtained from input-force experiments)


**Thrust Configuration** 

The thrust configuration matrix can be represented as:

$$
T = [t_1, ..., t_r],
$$

where each column vectort $t_i$ represents the contribution of the i-th thruster force to the generalized force/moment in $\tau$. It can be found using:

$$
t_i = \begin{bmatrix} 
            \epsilon_i \\ 
            r_i \times \epsilon_i
        \end{bmatrix},
$$

with $\epsilon_i$ being a unit vector of the orientation of the i-th thruster and $r_i$ being the distance between the point of application of the force $F_i$ and the centre of the $b$-frame.

The location of the thrusters can be seen from the 2-D technical drawing below:

![](figures/2d-drawing-heavy-2018.png)


**Voltage-Force Mapping**

The relationships between voltage $V_i \in [-1, 1]$ and force $F_i$ has been deduced from experiments as:

$$
F_i(V_i) = -140.3 V_i^9 + 389.9 V_i^7 - 404.1 V_i^5 + 176.0 V_i^3 + 8.9 V_i
$$

The associated dynamics for the T200 thrusters have been obtained during a [MATLAB/Simulink Competition](https://www.mathworks.com/matlabcentral/fileexchange/65919-matlab-and-simulink-robotics-arena-from-data-to-model). The following third-order transfer function with unity DC-gain has been identified:

$$
K_i(s) = \frac{6136 s + 108700}{s^3 + 89 s^2 + 9258 s + 108700} \quad \forall i \in \{1,..,r\}
$$


## References:

- [BlueROV2 Heavy Specs](https://bluerobotics.com/store/rov/bluerov2-accessories/brov2-heavy-kit/)
- [BlueROV2 Heavy CAD Model](https://grabcad.com/library/bluerobotics-bluerov2-heavy-1)