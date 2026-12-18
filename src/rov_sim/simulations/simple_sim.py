from rov_sim.models.blue_rov import BlueROV
import numpy as np

from rov_sim.plotting.basic_plots import plot_2D_trajectories, plot_rov_trajectory

def main() -> None:
    my_rov = BlueROV("MyROV")
    print(f"ROV Name: {my_rov.name}")

    # Simulation parameters
    T_s = 0.001  # Sampling time [s]
    t_sim = 20.0  # Total simulation time [s]

    eta_0 = np.zeros(6) # Initial position and orientation
    nu_0 = np.zeros(6)  # Initial linear and angular velocities
    x = np.concatenate((eta_0, nu_0))  # shape (12,)

    n_steps = int(round(t_sim / T_s)) # Number of simulation steps

    x_history = np.zeros((n_steps + 1, 12)) # Initialize history array for state vector
    u_history = np.zeros((n_steps, 6))      # Initialize history array for control inputs
    x_history[0] = x                        # Store initial state in history

    for k in range(n_steps):
        eta = x[:6]
        nu = x[6:]
        tau_u = np.zeros(6)

        u_history[k] = tau_u
        x_dot = my_rov.dynamics(eta, nu, tau_u)
        x = forward_euler(x, x_dot, T_s)
        x_history[k + 1] = x

    t_history = np.arange(n_steps + 1) * T_s
    eta_history = x_history[:, :6]  # shape (N + 1, 6)
    nu_history = x_history[:, 6:]

    print("Final eta state:", eta_history[-1])
    # plot_rov_trajectory(eta_history)
    plot_2D_trajectories(t_history, eta_history)

def forward_euler(x, x_dot, T_s):
    """
    Forward Euler integration method.

    Args:
        x: np.array, shape (n,), current state vector
        x_dot: np.array, shape (n,), derivative of state vector
        T_s: float, sampling time [s]

    Returns:
        x_next: np.array, shape (n,), next state vector after integration
    """
    x_next = x + T_s * x_dot
    return x_next

if __name__ == "__main__":
    main()