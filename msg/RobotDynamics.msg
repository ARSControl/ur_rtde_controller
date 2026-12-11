# Robot State and Dynamics -> Published at Every Torque Control Cycle
# All Quantities Refer to the Same Joint Configuration (position, velocity)
# Matrices are 6x6, Row-Major

std_msgs/Header header

float64[6] position         # Joint Position [rad]
float64[6] velocity         # Joint Velocity [rad/s]
float64[6] effort           # Measured Joint Torque (from Motor Currents) [Nm]

string dynamics_model       # Source of mass_matrix, coriolis, jacobian, jacobian_dot: "ur" (UR controller) or "identified" (dynamics_parameters_file)
float64[36] mass_matrix     # Joint Space Inertia Matrix M(q) ("identified": including the rotor inertia)
float64[6] coriolis         # Coriolis and Centrifugal Torques C(q, dq) * dq [Nm]
float64[36] jacobian        # TCP Jacobian J(q) (Active TCP, Base Frame)
float64[36] jacobian_dot    # TCP Jacobian Time Derivative dJ(q, dq)/dt

geometry_msgs/Pose tcp_pose
geometry_msgs/Wrench tcp_wrench

# Torques Added by the Driver to the Command (Zero when Disabled) and Torque Sent to the Robot [Nm]
float64[6] friction_compensation   # Identified friction compensation (friction_model "identified")
float64[6] gravity_correction      # g_id(q) - g_UR(q) (gravity_correction)
float64[6] torque_sent             # Sent in the PREVIOUS cycle: saturated command + friction_compensation + gravity_correction
                                   # (the UR controller then adds its gravity g_UR and, with friction_model "ur", its friction compensation)

float64 payload_mass               # Active payload set on the robot (PolyScope / set_target_payload) [kg]; "identified": included in mass_matrix and coriolis
float64[3] payload_cog             # Payload center of mass in the flange frame [m]
float64[6] payload_inertia         # Payload inertia about the center of mass, flange frame axes [Ixx, Iyy, Izz, Ixy, Ixz, Iyz] [kg m^2]
