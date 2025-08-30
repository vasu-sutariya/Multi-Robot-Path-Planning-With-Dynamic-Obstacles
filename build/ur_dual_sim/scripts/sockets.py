import socket

import time



# Replace with your UR10's IP address

ROBOT_IP = "192.168.0.51"  # Change this to match your setup

PORT = 30002  # UR10 secondary interface port



# Define the joint position (in radians)

target_jointsh = [-0.03,-1.635, -1.526, 1.585, 1.538, -0.2649]  # Example home position

target_jointsu = [-0.038,-2.174,-1.743,-0.788,1.539,-1.570]

# Format the move command (URScript)

move_command1 = f"movej([{', '.join(map(str, target_jointsh))}], a=0.4, v=0.5)\n"

time.sleep(2)

move_command2 = f"movej([{', '.join(map(str, target_jointsu))}], a=0.4, v=0.5)\n"



gripper_activate = "rq_activate_and_wait()\n"  # Activates the gripper

gripper_close = "rq_set_pos(0)\n"

# Connect to UR10 via socket

try:

    with socket.create_connection((ROBOT_IP, PORT), timeout=2) as s:

        print("Connected to UR10!")

        s.sendall(gripper_activate.encode('utf-8'))

        print(f"Sent command: {gripper_activate.strip()}")



        # Wait for the robot to move

        time.sleep(2)

        # Send the move command

        s.sendall(move_command1.encode('utf-8'))

        print(f"Sent command: {move_command1.strip()}")



        # Wait for the robot to move

        time.sleep(5)

        s.sendall(move_command2.encode('utf-8'))

        print(f"Sent command: {move_command2.strip()}")



        # Wait for the robot to move

        time.sleep(5)



        s.sendall(gripper_close.encode('utf-8'))

        print(f"Sent command: {gripper_close.strip()}")



        # Wait for the robot to move

        time.sleep(5)



except Exception as e:

    print(f"Error: {e}")



print("Movement complete!")