import numpy as np
import cv2


def load_camera_calibration(file_path: str) -> tuple[np.ndarray, np.ndarray, tuple[int, int]]:
    """Read camera calibration from a YAML file saved by ROS camera_calibration.
    Return camera matrix, distortion coefficients and image size (width, height).
    """
    with open(file_path) as file:
        # OpenCV parser requires list items to be indented deeper than their key
        text = "%YAML:1.0\n---\n" + file.read().replace("\n  - ", "\n    - ")
    storage = cv2.FileStorage(text, cv2.FILE_STORAGE_READ | cv2.FILE_STORAGE_MEMORY)

    def read_list(name):
        data = storage.getNode(name).getNode("data")
        return np.array([data.at(i).real() for i in range(data.size())])

    camera_matrix = read_list("camera_matrix").reshape(3, 3)
    dist_coeffs = read_list("distortion_coefficients")
    image_size = (int(storage.getNode("image_width").real()), int(storage.getNode("image_height").real()))
    return camera_matrix, dist_coeffs, image_size

def calculate_marker_pose_6_dof(corners: np.ndarray, marker_size: float,
                                camera_matrix: np.ndarray, dist_coeffs: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Calculate marker pose relative to the camera (OpenCV camera frame: x right, y down, z forward).
    Return rotation vector and position of the marker center [x, y, z] in the units of marker_size.
    """
    h = marker_size / 2
    # corners order required by SOLVEPNP_IPPE_SQUARE: top-left, top-right, bottom-right, bottom-left
    object_points = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)
    _, rotation_vector, position = cv2.solvePnP(object_points, corners, camera_matrix, dist_coeffs,
                                                flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return rotation_vector, position

def rotation_vector_to_wpr(rotation_vector: np.ndarray) -> np.ndarray:
    """Convert rotation vector to FANUC angles [w, p, r] in degrees, where R = Rz(r) @ Ry(p) @ Rx(w)."""
    R, _ = cv2.Rodrigues(rotation_vector)
    return np.degrees([np.arctan2(R[2, 1], R[2, 2]),
                       np.arctan2(-R[2, 0], np.hypot(R[0, 0], R[1, 0])),
                       np.arctan2(R[1, 0], R[0, 0])])

def draw_marker_axes(image: np.ndarray, camera_matrix: np.ndarray, dist_coeffs: np.ndarray,
                     rotation_vector: np.ndarray, position: np.ndarray, length: float, thickness: int = 3) -> None:
    """Draw marker's axes (x - red, y - green, z - blue) on the image.
    Unlike cv2.drawFrameAxes, it does not print a warning when an axis extends beyond the image.
    """
    axes = np.array([[0, 0, 0], [length, 0, 0], [0, length, 0], [0, 0, length]], dtype=np.float32)
    points, _ = cv2.projectPoints(axes, rotation_vector, position, camera_matrix, dist_coeffs)
    origin, *ends = np.round(points.reshape(-1, 2)).astype(int).tolist()
    for end, color in zip(ends, [(0, 0, 255), (0, 255, 0), (255, 0, 0)]):
        cv2.line(image, origin, end, color, thickness)

# ===== TESTS =================================================

def test_marker_pose():
    """Project a marker with a known pose onto the image and recover this pose."""
    from functions_math import rotation_matrix_yaw_pitch_roll

    camera_matrix = np.array([[800, 0, 320], [0, 800, 240], [0, 0, 1]], dtype=np.float64)
    dist_coeffs = np.array([0.1, -0.2, 0.001, 0.001, 0.0])
    position = np.array([30.0, -20.0, 400.0])
    square = np.array([[-25, 25, 0], [25, 25, 0], [25, -25, 0], [-25, -25, 0]], dtype=np.float64)

    for wpr in ([160.0, 20.0, 30.0], [-150.0, -25.0, -100.0]):
        w, p, r = np.radians(wpr)
        rotation_vector, _ = cv2.Rodrigues(rotation_matrix_yaw_pitch_roll(r, p, w))
        corners, _ = cv2.projectPoints(square, rotation_vector, position, camera_matrix, dist_coeffs)
        result_rotation, result_position = calculate_marker_pose_6_dof(corners, 50, camera_matrix, dist_coeffs)
        assert np.allclose(result_position.ravel(), position, atol=0.1), result_position
        assert np.allclose(rotation_vector_to_wpr(result_rotation), wpr, atol=0.1), rotation_vector_to_wpr(result_rotation)
    print("Marker pose: OK")

# ===== MAIN =================================================

if __name__ == "__main__":
    test_marker_pose()
