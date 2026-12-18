"""
blue_rov.py

    Implementation of the blueROV class.
    See modelling notes here: https://www.mdpi.com/2077-1312/10/12/1898#Appendix_A_a18


    nu = [u, v, w, p, q, r] = [surge, sway, heave, roll rate, pitch rate, yaw rate]
    eta = [x, y, z, phi, theta, psi] = [x, y, z, roll, pitch, yaw]



""" 
import numpy as np

class BlueROV:
    def __init__(self, name):
        self.name = name

        # Parameters
        self.g = 9.81        # Gravity acceleration [m/s^2]
        self.rho = 1000.0    # Water density [kg/m^3]
        self.m = 13.5        # Mass of the ROV [kg] (says 11.5 on website?)
        self.nabla = 0.0134  # Displaced volume [m^3]
        self.I_x = 0.26      # Moment of inertia around x-axis [kg*m^2]
        self.I_y = 0.23      # Moment of inertia around y-axis [kg*m^2]
        self.I_z = 0.37      # Moment of inertia around z-axis [kg*m^2]

        # Damping coefficients
        self.X_u = 13.7      # Surge damping coefficient [Ns/m]
        self.X_uu = 141.0    # Surge quadratic damping coefficient [Ns^2/m^2]
        self.Y_v = 0.0       # Sway damping coefficient [Ns/m]
        self.Y_vv = 217.0   # Sway quadratic damping coefficient [Ns^2/m^2]
        self.Z_w = 33.0     # Heave damping coefficient [Ns/m]
        self.Z_ww = 190.0   # Heave quadratic damping coefficient [Ns^2/m^2]

        # Rotational damping coefficients
        self.K_p = 0.0       # Roll damping coefficient [Ns/m]
        self.K_pp = 1.19  # Roll quadratic damping coefficient [Ns^2/m^2]
        self.M_q = 0.8       # Pitch damping coefficient [Ns/m]
        self.M_qq = 0.47 # Pitch quadratic damping coefficient [Ns^2/m^2]
        self.N_r = 0.0       # Yaw damping coefficient [Ns/m]
        self.N_rr = 1.5      # Yaw quadratic damping coefficient [Ns^2/m^2]

        # Added mass coefficients
        self.X_u_dot = 6.36    # Surge added mass coefficient [kg]
        self.Y_v_dot = 7.12    # Sway added mass coefficient [kg]
        self.Z_w_dot = 18.68    # Heave added mass coefficient [kg]

        self.K_p_dot = 0.189     # Roll added mass coefficient [kg*m^2]
        self.M_q_dot = 0.135   # Pitch added mass coefficient [kg*m^2]
        self.N_r_dot = 0.222   # Yaw added mass coefficient [kg*m^2]

        # Center of gravity and buoyancy
        self.x_b = 0.0  # x-coordinate of center of buoyancy [m]
        self.y_b = 0.0  # y-coordinate of center of buoyancy [m]
        self.z_b = -0.01  # z-coordinate of center of buoyancy [m]

        # Rigid-body inertia matrix
        I_c = np.diag([self.I_x, self.I_y, self.I_z])  # Inertia matrix
        self.M_rb = np.block([[self.m * np.eye(3), np.zeros((3, 3))],
                              [np.zeros((3, 3)), I_c]])

        # Added mass matrix
        self.M_a = -np.diag([self.X_u_dot, self.Y_v_dot, self.Z_w_dot, self.K_p_dot, self.M_q_dot, self.N_r_dot]) 

        # Total mass matrix
        self.M = self.M_rb + self.M_a

        # Inverted mass matrix
        self.M_inv = np.linalg.inv(self.M)

    def dynamics(self, eta, nu, tau_u):
        """
        Compute the state dynamics of the ROV according to:
        x_dot = [eta_dot, nu_dot]^T

        eta_dot = J(eta)nu
        nu_dot = M^{-1} [tau + tau_tet - C(nu)nu - D(nu_r)nu_r - g(eta) ]

        Parameters:
            eta: np.array, shape (6,), position and orientation [x, y, z, phi, theta, psi]
            nu: np.array, shape (6,), linear and angular velocities [u, v, w, p, q, r]
            tau_u: np.array, shape (6,), control inputs [X_u, Y_v, Z_w, K_p, M_q, N_r]

        Returns:
            x_dot: np.array, shape (12,), derivative of state vector [eta_dot, nu_dot]
        """

        nu_c = np.zeros(6)  # Current velocities (assumed zero for now)
        nu_r = nu - nu_c     # Relative velocities

        # Coriolis and damping matrices
        C = self.compute_coriolis_matrix(nu)
        D = self.compute_damping_matrix(nu_r)

        # Gravitational and buoyancy forces
        g = self.compute_restoring_forces(eta)

        # Compute the derivative of linear and angular velocities
        C_nu = C @ nu
        D_nu_r = D @ nu_r
        nu_dot = self.M_inv @ (tau_u - C_nu - D_nu_r - g)

        # Compute the derivative of position and orientation
        J = self.compute_transformation_matrix(eta)
        eta_dot = J @ nu  # J is the transformation matrix from body to inertial frame

        # Stack eta_dot and nu_dot to form the state derivative
        x_dot = np.concatenate((eta_dot, nu_dot))
        return x_dot

    def compute_coriolis_matrix(self, nu):
        """
        Compute the Coriolis and centripetal matrix C(nu) for the ROV.

        Parameters:
            nu: np.array, shape (6,), linear and angular velocities [u, v, w, p, q, r]

        Returns:
            C: np.array, shape (6, 6), Coriolis and centripetal matrix
        """
        u, v, w, p, q, r = nu

        # Rigid-body Coriolis matrix
        C_rb = np.zeros((6, 6))
        C_rb[0:3, 3:6] = self.m * np.array([[0.0, w, -v],
                                            [-w, 0.0, u],
                                            [v, -u, 0.0]])
        C_rb[3:6, 0:3] = self.m * np.array([[0.0, w, -v],
                                            [-w, 0.0, u],
                                            [v, -u, 0.0]])
        C_rb[3:6, 3:6] = np.array([[0.0, self.I_z*r, -self.I_y*q],
                                   [self.I_z*r, 0.0, self.I_x*p],
                                   [self.I_y*q, -self.I_x*p, 0.0]])

        # Added mass Coriolis matrix
        C_a = np.zeros((6, 6))
        C_a[0:3, 3:6] = np.array([[0.0, -self.Z_w_dot*w, self.Y_v_dot*v],
                                  [self.Z_w_dot*w, 0.0, -self.X_u_dot*u],
                                  [-self.Y_v_dot*v, self.X_u_dot*u, 0.0]])
        C_a[3:6, 0:3] = np.array([[0.0, -self.Z_w_dot*w, self.Y_v_dot*v],
                                  [self.Z_w_dot*w, 0.0, -self.X_u_dot*u],
                                  [-self.Y_v_dot*v, self.X_u_dot*u, 0.0]])
        C_a[3:6, 3:6] = np.array([[0.0, -self.N_r_dot*r, self.M_q_dot*q],
                                   [self.N_r_dot*r, 0.0, -self.K_p_dot*p],
                                   [-self.M_q_dot*q, self.K_p_dot*p, 0.0]])
        # Total Coriolis matrix
        C = C_rb + C_a

        return C

    def compute_damping_matrix(self, nu_r):
        """
        Compute the damping matrix D(nu_r) for the ROV.

        Parameters:
            nu_r: np.array, shape (6,), relative linear and angular velocities [u_r, v_r, w_r, p_r, q_r, r_r]

        Returns:
            D: np.array, shape (6, 6), damping matrix
        """
        u_r, v_r, w_r, p_r, q_r, r_r = nu_r

        # Linear damping matrix
        D_lin = -np.diag([self.X_u, self.Y_v, self.Z_w, self.K_p, self.M_q, self.N_r])

        # Nonlinear, quadratic damping matrix
        D_n = -np.diag([self.X_uu * abs(u_r), 
                        self.Y_vv * abs(v_r), 
                        self.Z_ww * abs(w_r),
                        self.K_pp * abs(p_r), 
                        self.M_qq * abs(q_r), 
                        self.N_rr * abs(r_r)])

        # Total damping matrix
        D = D_lin + D_n

        return D

    def compute_restoring_forces(self, eta):
        """
        Compute the restoring forces and moments g(eta) for the ROV.

        Parameters:
            eta: np.array, shape (6,), position and orientation [x, y, z, phi, theta, psi]

        Returns:
            g: np.array, shape (6,), restoring forces and moments [X_g, Y_g, Z_g, K_g, M_g, N_g]
        """
        x, y, z, phi, theta, psi = eta

        # Gravity and buoyancy forces
        W = self.m * self.g  # Weight [N]
        B = self.rho * self.nabla * self.g  # Buoyancy [

        # Restoring forces and moments
        X_g = (W - B) * np.sin(theta)
        Y_g = -(W - B) * np.cos(theta) * np.sin(phi)
        Z_g = -(W - B) * np.cos(theta) * np.cos(phi)
        K_g = self.y_b * B * np.cos(theta) * np.sin(phi) - self.z_b * B * np.cos(theta) * np.sin(phi)
        M_g = -self.z_b * B * np.sin(theta) - self.x_b * B * np.cos(theta) * np.cos(phi)
        N_g = self.x_b * B * np.cos(theta) * np.sin(phi) + self.y_b * B * np.sin(theta) 

        g = np.array([X_g, Y_g, Z_g, K_g, M_g, N_g])

        return g

    def compute_transformation_matrix(self, eta):
        """
        Compute the transformation matrix J(eta) that relates body-fixed velocities to inertial frame velocities.

        Parameters:
            eta: np.array, shape (6,), position and orientation [x, y, z, phi, theta, psi]

        Returns:
            J: np.array, shape (6, 6), transformation matrix
        """

        phi, theta, psi = eta[3], eta[4], eta[5]

        # Rotation matrix from body to inertial frame
        c_phi = np.cos(phi)
        s_phi = np.sin(phi)
        c_theta = np.cos(theta)
        s_theta = np.sin(theta)
        c_psi = np.cos(psi)
        s_psi = np.sin(psi)

        J_1 = np.array([[c_psi * c_theta, -s_psi * c_phi + c_psi * s_theta * s_phi, s_psi * s_phi + c_psi * c_phi * s_theta],
                        [s_psi * c_theta, c_psi * c_phi + s_phi * s_theta * s_psi, -c_psi * s_phi + s_theta * s_psi * c_phi],
                         [-s_theta, c_theta * s_phi, c_theta * c_phi]])

        J_2 = np.array([[1, s_phi * np.tan(theta), c_phi * np.tan(theta)],
                        [0, c_phi, -s_phi],
                        [0, s_phi / c_theta, c_phi / c_theta]])
        
        # Transformation matrix
        J = np.block([[J_1, np.zeros((3, 3))],
                      [np.zeros((3, 3)), J_2]])

        return J