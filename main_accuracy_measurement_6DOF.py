# Vision Robot RMI 2026
# By Tomasz Golaszewski
# 12.2025 - 

# Main program for accuracy measurement 
# - uses ArUco markers to determine position and orientation (6 DoF) of the target;
# - measures displacement of the marker relative to its first detected position;
# - draws the marker's axes on the camera image (x - red, y - green, z - blue);
# - the robot is still controlled with 3 DoF - xyz.

# R - macierz obrotu / rotation matrix
# r - wektor wodzacy / global vector
# s - wektor lokalny / local vector

import os
import cv2
import numpy as np
import time
import math

from sys import path

# check the system and add files to path
if os.name == "posix":
    path.append('./src')
    print("Linux")
elif os.name == "nt":
    path.append('.\\src')
    print("Windows")
else:
    path.append('.\\src')
    print("other")

from settings import *
from functions_math import *
from robot_motion_interface import *
from robot_motion_tcp_client import *
from stabilization import handle_stabilized_points
from vision_ArUco import load_camera_calibration, calculate_marker_pose_6_dof, rotation_vector_to_wpr, draw_marker_axes
from draw_graph_2D import plot_data
from draw_graph_2D import COLOR_DICT_GREY_LIME_ORANGE, COLOR_DICT_GREY_GREEN_RED
from draw_graph_3D import plot_3d_trajectories
from pid import *

CAMERA_CALIBRATION_FILE = os.path.join("src", "camera_calibration_201016.yaml")

def run():

    # variables for time measurement
    i = 0
    start_time = time.time()
    last_time_fps = time.time()
    last_time_connection = time.time()# + WARM_UP_SKIP_TIME
    last_time_marker_detected = 0 # no motion commands before the first detection

    # robot variables
    robot_current_position = [0, 0, 0, 0, 0, 0]
    robot_current_joints = [0, 0, 0, 0, 0, 0]
    robot_current_forces = [0, 0, 0, 0, 0, 0]
    robot_current_configuration = {}
    sequence_queue = []
    sequence = 1 # ID of the motion command in RMI sequence
    last_target_position = np.array([0, 0, 0], dtype=np.float32)

    # history
    history_time = []
    history_robot_position = []
    history_target_position = []
    history_kalman_measurement = []
    history_kalman_prediction = []

    # vectors
    s_marker_2_camera = np.array([0, 0, 0], dtype=np.float32) # position of the ArUco marker relative to the camera
    s_start_2_camera = None # start position: first detected position of the ArUco marker relative to the camera
    r_tcp = np.array(robot_current_position[:3], dtype=np.float32) # global position of robot tcp
    # temporary fixed camera position relative to tcp
    R_camera_2_tcp = rotation_matrix_x(np.pi / 2) @ rotation_matrix_y(np.pi / 2) 

    # Kalman filter initialization
    kalman = cv2.KalmanFilter(6, 3)  # 6 dynamic params, 3 measurement params

    # state: [x, y, z, vx, vy, vz]
    # F - the state-transition model
    # A - macierz systemowa ukladu (macierz przejscia)
    kalman.transitionMatrix = np.array([
        [1, 0, 0, 1, 0, 0],
        [0, 1, 0, 0, 1, 0],
        [0, 0, 1, 0, 0, 1],
        [0, 0, 0, 1, 0, 0],
        [0, 0, 0, 0, 1, 0],
        [0, 0, 0, 0, 0, 1]
    ], dtype=np.float32)

    kalman.measurementMatrix = np.array([
        [1, 0, 0, 0, 0, 0],
        [0, 1, 0, 0, 0, 0],
        [0, 0, 1, 0, 0, 0]
    ], dtype=np.float32)

    kalman.processNoiseCov = np.eye(6, dtype=np.float32) * 0.03
    kalman.measurementNoiseCov = np.eye(3, dtype=np.float32) * 0.5

    # measurement = np.zeros((3, 1), dtype=np.float32)
    prediction = np.zeros((3, 1), dtype=np.float32)

    # PID
    # pid = PID3D(Kp=[1.2, 1.2, 1.2],
    #             Ki=[0.1, 0.1, 0.1],
    #             Kd=[0.05, 0.05, 0.05])
    
    # camera calibration
    if not os.path.isfile(CAMERA_CALIBRATION_FILE):
        print("Cannot find camera calibration file:", CAMERA_CALIBRATION_FILE)
        exit()
    camera_matrix, dist_coeffs, calibration_size = load_camera_calibration(CAMERA_CALIBRATION_FILE)

    # initializing webcam video capture
    webcam = cv2.VideoCapture(CAMERA_ID)
    if not webcam.isOpened():
        print("Cannot open camera!")
        exit()

    # calibration is valid only for the resolution it was made with
    camera_size = (int(webcam.get(cv2.CAP_PROP_FRAME_WIDTH)), int(webcam.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    if calibration_size != camera_size:
        print("Camera resolution", camera_size, "differs from calibration resolution", calibration_size)
        exit()

    # initializing ArUco marker detector
    aruco_parameters = cv2.aruco.DetectorParameters()
    aruco_parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX # orientation is sensitive to corner noise
    aruco_detector = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), aruco_parameters)

    if not TEST_VISION:
        client = initialize_connection_with_tcp_client()
        # go to start position
        sequence = home_robot_with_tcp_client(client, sequence, home_pos=HOME_POSITION_QR_TEST, speed=ALLOWED_SPEED)
    
    # restart time
    start_time = time.time()
    # frame_id = 0

    # start a while loop
    while True:

        if not TEST_VISION:
            request_status(client)

        # reading the video from the webcam in image frames
        is_frame, image_original_frame = webcam.read()
        image_processed = image_original_frame.copy()
  
        # detect ArUco markers (marker_ids is None when nothing is detected)
        markers_corners, marker_ids, _ = aruco_detector.detectMarkers(image_original_frame)

        is_valid_marker_detected = False
        for corners, marker_id in zip(markers_corners, [] if marker_ids is None else marker_ids.flatten()):
            if marker_id == ARUCO_MARKER_ID:
                is_valid_marker_detected = True
                last_time_marker_detected = time.time()

                # corners order: top-left, top-right, bottom-right, bottom-left
                vertices_coords = corners.reshape(4, 2)

                # draw outlines of the markers
                image_processed = cv2.polylines(image_original_frame, [np.round(vertices_coords).astype(np.int32)], True, (0, 255, 0), 3)

                # calculate position [mm] and orientation [deg] of the marker relative to the camera
                marker_rotation, marker_position = calculate_marker_pose_6_dof(corners, ARUCO_SIZE, camera_matrix, dist_coeffs)
                x, y, z = marker_position.ravel()
                w, p, r = rotation_vector_to_wpr(marker_rotation)
                s_marker_2_camera = np.array([x, y, -z], dtype=np.float32) # -z as in R_camera_2_tcp convention

                # save the start position and calculate displacement from it (in camera axes)
                if s_start_2_camera is None:
                    s_start_2_camera = s_marker_2_camera
                    print("Start position of the marker:", s_start_2_camera)
                dx, dy, dz = (s_marker_2_camera - s_start_2_camera) * [1, 1, -1] # z sign as in the displayed pose
                distance = np.linalg.norm([dx, dy, dz])

                # draw marker's axes, pose and displacement
                # cv2.drawFrameAxes(image_processed, camera_matrix, dist_coeffs, marker_rotation, marker_position, ARUCO_SIZE, 3)
                draw_marker_axes(image_processed, camera_matrix, dist_coeffs, marker_rotation, marker_position, ARUCO_SIZE)
                cv2.putText(image_processed, f"x={x:.1f} y={y:.1f} z={z:.1f} mm", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                cv2.putText(image_processed, f"w={w:.1f} p={p:.1f} r={r:.1f} deg", (10, 60),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                cv2.putText(image_processed, f"dx={dx:.1f} dy={dy:.1f} dz={dz:.1f} mm", (10, 90),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                cv2.putText(image_processed, f"d={distance:.1f} mm", (10, 120),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

                # save frame image
                # cv2.imwrite(os.path.join("klatki", f"frame{frame_id:06d}.jpg"), image_processed) # image_original_frame)
                # frame_id += 1

        # draw window
        cv2.imshow("ArUco 6 DoF Detection in Real-Time", image_processed)

        if not TEST_VISION:
            # time.sleep(0.02)
            sequence_queue = get_and_handle_message_for_robot_motion(client, 
                        robot_current_position, robot_current_joints, robot_current_forces, 
                        robot_current_configuration, sequence_queue)
            # print("[QUEUE]", len(sequence_queue), sequence_queue)
            # print("[ROBOT POSITION]", robot_current_position)
            # print("[FORCES]", robot_current_forces)
            r_tcp = np.array(robot_current_position[:3], dtype=np.float32)

        # the robot follows the marker to keep it in the start position; until the first detection it stays in place
        if s_start_2_camera is None:
            r_measurement = r_tcp
        else:
            r_measurement = r_tcp + R_camera_2_tcp @ (s_start_2_camera - s_marker_2_camera)
        
        # Kalman measurement update
        kalman.correct(r_measurement.reshape(-1, 1).astype(np.float32))

        # Kalman filter update
        prediction = kalman.predict()
        r_prediction = prediction.reshape(-1)[:3]
        v_prediction = prediction.reshape(-1)[3:]

        # add data to history list
        if is_valid_marker_detected and time.time() > start_time + WARM_UP_SKIP_TIME:
            history_robot_position.append(robot_current_position[:3])
            history_kalman_measurement.append(r_measurement)
            history_target_position.append(r_prediction)
            history_kalman_prediction.append(r_prediction)
            history_time.append(time.time() - start_time)

        # connection
        if time.time() > last_time_connection + CONNECTION_INTERVAL \
                and time.time() > start_time + WARM_UP_SKIP_TIME:
            last_time_connection = time.time()
            distance_between_targets = np.linalg.norm(last_target_position - r_prediction)
            s_error = last_target_position - r_prediction
            print("Distance between targets: ", distance_between_targets)
            last_target_position = np.array(r_prediction)

            # send new command
            is_marker_lost = time.time() > last_time_marker_detected + MARKER_LOST_TIME
            if not TEST_VISION and not is_marker_lost and len(sequence_queue) < SEQUENCE_MAX_LENGTH \
                        and distance_between_targets > MIN_ALLOWED_OFFSET:

                sequence_queue.append(sequence)
                sequence = move_robot_cartesian_representation_with_tcp_client(client, sequence, robot_current_configuration,
                                                x = r_prediction[0].item() if r_prediction[0] else robot_current_position[0],
                                                y = r_prediction[1].item() if r_prediction[1] else robot_current_position[1],
                                                z = r_prediction[2].item() if r_prediction[2] else robot_current_position[2],
                                                w = robot_current_position[3],
                                                p = robot_current_position[4],
                                                r = robot_current_position[5],
                                                is_motion_relative=False, accuracy='CNT')

                print("[QUEUE]", len(sequence_queue), sequence_queue)

        # measure time
        if time.time() > last_time_fps + 1:
            last_time_fps = time.time()
            print("FPS:", i)
            i = 0
        else:
            i += 1

        # program termination
        if cv2.waitKey(10) & 0xFF == ord('q'):
            break
    
    # clean up
    if not TEST_VISION:
        time.sleep(1)
        sequence_queue = get_and_handle_message_for_robot_motion(client, 
                    robot_current_position, robot_current_joints, robot_current_forces, 
                    robot_current_configuration, sequence_queue)
        print("[QUEUE]", len(sequence_queue), sequence_queue)

        close_connection_with_tcp_client(client)
    webcam.release()
    cv2.destroyAllWindows()

    # draw graphs 2D
    if SHOW_KALMAN_ERROR:
        plot_data(history_time, history_kalman_measurement, history_kalman_prediction,
                        robot_label="measurement", target_label="prediction", 
                        title="Kalman filter: measurement vs prediction",
                        color_dict=COLOR_DICT_GREY_GREEN_RED)
    if SHOW_ROBOT_ERROR:
        plot_data(history_time, history_robot_position, history_target_position,
                        robot_label="robot", target_label="target", 
                        title="Robot position vs target position",
                        color_dict=COLOR_DICT_GREY_LIME_ORANGE)

    # draw graphs 3D
    if SHOW_3D_TRAJECTORIES:
        plot_3d_trajectories([
                        (history_kalman_measurement, "green", "Robot trajectory"),
                        (history_kalman_prediction, "orange", "Target trajectory"),
        ]) # ([[0,0,0], robot_current_position[:3]], "black", "Robot")])

if __name__ == "__main__":
    run()