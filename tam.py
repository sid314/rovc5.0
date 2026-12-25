# not really needed just me messing around

import numpy as np

L = 0.245
W = 0.215
H = 0.08

P_T1 = np.array([L, -W, -H])
P_T2 = np.array([L, W, -H])
P_T3 = np.array([-L, -W, -H])
P_T4 = np.array([-L, W, -H])
P_T5 = np.array([L, -W, H])
P_T6 = np.array([L, W, H])
P_T7 = np.array([-L, -W, H])
P_T8 = np.array([-L, W, H])
P = np.column_stack((P_T1, P_T2, P_T3, P_T4, P_T5, P_T6, P_T7, P_T8))

pitch = np.deg2rad([45, 45, -45, -45, -45, -45, 45, 45])
yaw = np.deg2rad([45, -45, -45, 45, 45, -45, -45, 45])


dx = np.cos(pitch) * np.cos(yaw)
dy = np.cos(pitch) * np.sin(yaw)
dz = -np.sin(pitch)

D = np.vstack((dx, dy, dz))

M = np.cross(P, D, axis=0)

B = np.vstack((D, M))

B_inv = np.linalg.pinv(B)

# slop
for row in B_inv:
    print("{" + ", ".join(f"{x:.10f}" for x in row) + "},")
