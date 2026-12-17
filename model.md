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

Symbol | Definition
-------|-----------
$C, C_{\text{RB}}, C_{\text{A}}$ | System/rigid-body/added-mass Coriolis  -centripetal matrix
 

