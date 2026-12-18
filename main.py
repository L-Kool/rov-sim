from rov_sim.models.blue_rov import BlueROV


my_rov = BlueROV("MyROV")
print("Hello from rov-sim!")
print(f"ROV Name: {my_rov.name}")
print(f"Rigid-body inertia matrix:\n{my_rov.M_rb}")
