import numpy as np


def vec2skewmat(vec):
    """
    Convert a vector to a skew-symmetric matrix.
    """

    # print('vec : ')
    # print(vec)

    return np.array([[0, -vec[2], vec[1]],
                    [vec[2], 0, -vec[0]],
                    [-vec[1], vec[0], 0]], dtype=float)

def quat2dcm(quat):
    """
    Convert a quaternion to a direction cosine matrix (DCM).
    
    Args:
    quat: 4x1 numpy array representing quaternion [q0, q1, q2, q3].
    
    Returns:
    3x3 numpy array representing the DCM.
    """
    qs = quat[0]  # scalar part
    # q_vec = np.array([quat[1], quat[2], quat[3]])  # vector part
    q_vec = np.squeeze(np.array([quat[1], quat[2], quat[3]]))

    # Calculate the direction cosine matrix (DCM)
    R = (qs**2 - np.linalg.norm(q_vec)**2) * np.eye(3) \
        + 2 * qs * vec2skewmat(q_vec) \
        + 2 * np.outer(q_vec, q_vec)

    return R



def rvec2quat(rvec):
    rot_ang = np.linalg.norm(rvec)  # Rotation angle (magnitude of rotation vector)
    quat = np.zeros(4)  # Initialize a 4D quaternion

    if rot_ang == 0.0:
        quat = np.array([1.0, 0.0, 0.0, 0.0])  # No rotation, quaternion is identity
    else:
        cR = np.cos(rot_ang / 2.0)  # Cosine of half the angle
        sR = np.sin(rot_ang / 2.0)  # Sine of half the angle
        sRk = sR * (rvec / rot_ang)  # Normalized rotation vector
        quat[0] = cR  # w component (scalar part)
        quat[1:4] = sRk.squeeze()  # x, y, z components (vector part)

    return quat


def quatMultiply(q, p):
    # This function calculates quaternion multiplication (q * p)
    # Input:
    # q: quaternion [qs(scalar), q_vec([q1, q2, q3])] -> 4D numpy array
    # p: quaternion [ps(scalar), p_vec([p1, p2, p3])] -> 4D numpy array
    # Output:
    # q_result : quaternion [q0(scalar), q_vec([q1, q2, q3])] -> 4D numpy array
    
    qs = q[0]  # Scalar part of q
    ps = p[0]  # Scalar part of p
    q_vec = q[1:4].squeeze()  # Vector part of q
    p_vec = p[1:4].squeeze()  # Vector part of p

    q_result = np.zeros(4)  # Initialize a 4D result quaternion

    # Scalar part of the result
    q_result[0] = qs * ps - np.dot(q_vec, p_vec)
    
    # Vector part of the result
    q_result[1:4] = qs * p_vec + ps * q_vec + np.cross(q_vec, p_vec)

    # Ensure the scalar part is positive (to avoid ambiguity in quaternion representation)
    if q_result[0] < 0.0:
        q_result = -q_result

    # Normalizing the quaternion
    q_result = q_result / np.linalg.norm(q_result)

    return q_result


# def dcm2quat(dcm):
#     quat_ = np.zeros((4, 1))  

#     quat_[0, 0] = np.sqrt(1.0 / 4.0 * (1.0 + dcm[0, 0] + dcm[1, 1] + dcm[2, 2]))
#     quat_[1, 0] = np.sqrt(1.0 / 4.0 * (1.0 + dcm[0, 0] - dcm[1, 1] - dcm[2, 2]))
#     quat_[2, 0] = np.sqrt(1.0 / 4.0 * (1.0 - dcm[0, 0] + dcm[1, 1] - dcm[2, 2]))
#     quat_[3, 0] = np.sqrt(1.0 / 4.0 * (1.0 - dcm[0, 0] - dcm[1, 1] + dcm[2, 2]))

#     idx_ = np.argmax(quat_[1:, 0]) + 1  

#     if idx_ == 0:
#         quat_[1, 0] = (dcm[2, 1] - dcm[1, 2]) / (4.0 * quat_[0, 0])
#         quat_[2, 0] = (dcm[0, 2] - dcm[2, 0]) / (4.0 * quat_[0, 0])
#         quat_[3, 0] = (dcm[1, 0] - dcm[0, 1]) / (4.0 * quat_[0, 0])
#     elif idx_ == 1:
#         quat_[0, 0] = (dcm[2, 1] - dcm[1, 2]) / (4.0 * quat_[1, 0])
#         quat_[2, 0] = (dcm[1, 0] + dcm[0, 1]) / (4.0 * quat_[1, 0])
#         quat_[3, 0] = (dcm[0, 2] + dcm[2, 0]) / (4.0 * quat_[1, 0])
#     elif idx_ == 2:
#         quat_[0, 0] = (dcm[0, 2] - dcm[2, 0]) / (4.0 * quat_[2, 0])
#         quat_[1, 0] = (dcm[1, 0] + dcm[0, 1]) / (4.0 * quat_[2, 0])
#         quat_[3, 0] = (dcm[2, 1] + dcm[1, 2]) / (4.0 * quat_[2, 0])
#     elif idx_ == 3:
#         quat_[0, 0] = (dcm[1, 0] - dcm[0, 1]) / (4.0 * quat_[3, 0])
#         quat_[1, 0] = (dcm[0, 2] + dcm[2, 0]) / (4.0 * quat_[3, 0])
#         quat_[2, 0] = (dcm[2, 1] + dcm[1, 2]) / (4.0 * quat_[3, 0])

#     # Keep q0(scalar) be positive
#     if quat_[0, 0] < 0:
#         quat_ = -quat_

#     return quat_

## Modified
def dcm2quat(dcm):
    quat_ = np.zeros(4)

    # Calculate the trace of the DCM
    trace = dcm[0, 0] + dcm[1, 1] + dcm[2, 2]

    # Compute the quaternion components based on the trace
    if trace > 0:
        s = np.sqrt(trace + 1.0) * 2  # S=4*q0
        quat_[0] = 0.25 * s
        quat_[1] = (dcm[2, 1] - dcm[1, 2]) / s
        quat_[2] = (dcm[0, 2] - dcm[2, 0]) / s
        quat_[3] = (dcm[1, 0] - dcm[0, 1]) / s
    else:
        # Find the maximum diagonal element
        i = np.argmax([dcm[0, 0], dcm[1, 1], dcm[2, 2]])
        if i == 0:
            s = np.sqrt(1.0 + dcm[0, 0] - dcm[1, 1] - dcm[2, 2]) * 2  # S=4*q1
            quat_[1] = 0.25 * s
            quat_[0] = (dcm[2, 1] - dcm[1, 2]) / s
            quat_[2] = (dcm[0, 1] + dcm[1, 0]) / s
            quat_[3] = (dcm[0, 2] + dcm[2, 0]) / s
        elif i == 1:
            s = np.sqrt(1.0 + dcm[1, 1] - dcm[0, 0] - dcm[2, 2]) * 2  # S=4*q2
            quat_[2] = 0.25 * s
            quat_[0] = (dcm[0, 2] - dcm[2, 0]) / s
            quat_[1] = (dcm[1, 0] + dcm[0, 1]) / s
            quat_[3] = (dcm[2, 1] + dcm[1, 2]) / s
        else:
            s = np.sqrt(1.0 + dcm[2, 2] - dcm[0, 0] - dcm[1, 1]) * 2  # S=4*q3
            quat_[3] = 0.25 * s
            quat_[0] = (dcm[1, 0] - dcm[0, 1]) / s
            quat_[1] = (dcm[0, 2] + dcm[2, 0]) / s
            quat_[2] = (dcm[2, 1] + dcm[1, 2]) / s

    # Normalize the quaternion
    quat_ /= np.linalg.norm(quat_)

    return quat_


def dcm2euler(dcm):
    """
    Convert a direction cosine matrix (DCM) to Euler angles (roll, pitch, yaw).
    
    Args:
        dcm: A 3x3 direction cosine matrix.

    Returns:
        euler: A numpy array containing the Euler angles [roll, pitch, yaw].
    """
    # Calculate pitch using arctan
    pitch = np.arctan(-dcm[2, 0] / np.sqrt(dcm[2, 1]**2 + dcm[2, 2]**2))

    if dcm[2, 0] <= -0.999:
        # Inducing NaN for roll and yaw
        roll = np.nan
        yaw = np.arctan2(dcm[1, 2] - dcm[0, 1], dcm[0, 2] + dcm[1, 1])  # roll when pitch is -90
    elif dcm[2, 0] >= 0.999:
        # Inducing NaN for roll and yaw
        roll = np.nan
        yaw = np.pi + np.arctan2(dcm[1, 2] + dcm[0, 1], dcm[0, 2] - dcm[1, 1])  # roll when pitch is +90
    else:
        roll = np.arctan2(dcm[2, 1], dcm[2, 2])
        yaw = np.arctan2(dcm[1, 0], dcm[0, 0])

    # Create Euler angles array [roll, pitch, yaw]
    euler = np.array([roll, pitch, yaw])

    return euler


def euler2dcm(euler):
    phi_ = euler[0]
    theta_ = euler[1]
    psi_ = euler[2]

    Rz_ = np.array([[np.cos(psi_), -np.sin(psi_), 0.0],
                    [np.sin(psi_),  np.cos(psi_), 0.0],
                    [0.0,           0.0,          1.0]])

    Ry_ = np.array([[np.cos(theta_),  0.0, np.sin(theta_)],
                    [0.0,             1.0, 0.0],
                    [-np.sin(theta_), 0.0, np.cos(theta_)]])

    Rx_ = np.array([[1.0, 0.0,           0.0],
                    [0.0, np.cos(phi_), -np.sin(phi_)],
                    [0.0, np.sin(phi_),  np.cos(phi_)]])
    
    dcm_ = Rz_ @ Ry_ @ Rx_

    return dcm_


def quat2euler(quat):
    """
    Convert a quaternion to Euler angles (roll, pitch, yaw).
    
    Args:
        quat: A 4-element quaternion [q0, q1, q2, q3].

    Returns:
        euler: A numpy array containing the Euler angles [roll, pitch, yaw].
    """
    dcm_ = quat2dcm(quat)  # Convert quaternion to DCM
    euler_ = dcm2euler(dcm_)  # Convert DCM to Euler angles

    return euler_
