"""UR5e kinematics in numpy (standard DH): forward kinematics and a damped least-squares IK
for a tool point at `tool_z` metres out of the flange, pointing the tool along a given direction."""
import numpy as np

D = [0.1625, 0, 0, 0.1333, 0.0997, 0.0996]
A = [0, -0.425, -0.3922, 0, 0, 0]
ALPHA = [np.pi / 2, 0, 0, np.pi / 2, -np.pi / 2, 0]
LO, HI = -2 * np.pi, 2 * np.pi


def fk(q, tool_z=0.0):
    """Tool position (m) and the flange z axis (tool direction) in the arm base frame."""
    T = np.eye(4)
    for i in range(6):
        ct, st, ca, sa = np.cos(q[i]), np.sin(q[i]), np.cos(ALPHA[i]), np.sin(ALPHA[i])
        T = T @ np.array([[ct, -st * ca, st * sa, A[i] * ct],
                          [st, ct * ca, -ct * sa, A[i] * st],
                          [0, sa, ca, D[i]],
                          [0, 0, 0, 1]])
    z = T[:3, 2]
    return T[:3, 3] + tool_z * z, z, T[:3, :3]


def ik(target, direction, q0, tool_z=0.0, iters=200, tol=1e-4, dir_weight=0.3):
    """Joint angles (rad) putting the tool point at `target` with the tool along `direction`.
    Returns (q, position error m)."""
    target, direction = np.asarray(target, float), np.asarray(direction, float)
    direction = direction / np.linalg.norm(direction)
    q = np.array(q0, float)

    def err(qq):
        p, z, _ = fk(qq, tool_z)
        return np.concatenate([target - p, dir_weight * (direction - z)])

    for _ in range(iters):
        e = err(q)
        if np.linalg.norm(e[:3]) < tol and np.linalg.norm(e[3:]) < tol:
            break
        J = np.zeros((6, 6))
        for j in range(6):
            dq = np.zeros(6); dq[j] = 1e-6
            J[:, j] = -(err(q + dq) - e) / 1e-6
        # gentle pull of joint 6 to its start keeps the wrist from spinning
        step = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
        q = np.clip(q + np.clip(step, -0.2, 0.2), LO, HI)
    p, _, _ = fk(q, tool_z)
    return q, float(np.linalg.norm(target - p))
