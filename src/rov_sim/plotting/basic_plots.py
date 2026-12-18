import matplotlib.pyplot as plt

def plot_rov_trajectory(eta_history):
    """
    Plot the trajectory of the ROV in 3D space.

    Args:
        eta_history: np.array, shape (N, 6), history of position and orientation [x, y, z, phi, theta, psi]
    """
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')

    # Plot initial position
    ax.scatter(eta_history[0, 0], eta_history[0, 1], eta_history[0, 2], color='green', label='Start', s=100)
    # Plot final position
    ax.scatter(eta_history[-1, 0], eta_history[-1, 1], eta_history[-1, 2], color='red', label='End', s=100)
    # Plot trajectory
    ax.plot(eta_history[:, 0], eta_history[:, 1], eta_history[:, 2], label='ROV Trajectory')
    ax.set_xlabel('X Position [m]')
    ax.set_ylabel('Y Position [m]')
    ax.set_zlabel('Z Position [m]')
    ax.set_title('ROV Trajectory in 3D Space')
    ax.legend()

    plt.show()


def plot_2D_trajectories(t_history, eta_history):
    """
    Plot the trajectories of each DOF of the ROV over time
    
    Args:
        t_history: np.array, shape (N,), time history
        eta_history: np.array, shape (N, 6), history of position and orientation [x, y, z, phi, theta, psi]
    """

    fig, axs = plt.subplots(3, 2, figsize=(12, 8))
    dof_labels = ['X Position [m]', 'Y Position [m]', 'Z Position [m]', 
                  'Roll [rad]', 'Pitch [rad]', 'Yaw [rad]']

    for i in range(6):
        ax = axs[i // 2, i % 2]
        ax.plot(t_history, eta_history[:, i])
        ax.set_xlabel('Time [s]')
        ax.set_ylabel(dof_labels[i])
        ax.grid()
    
    plt.tight_layout()
    plt.show()