# Automated Arm Project (AAP)


Welcome to AAP (Automated Arm Project)!

This project was developed to make communication with and control of the SO-100 robotic arm easier, safer, and more accessible.

Behind this interface is a custom driver that handles communication with the motors over half-duplex UART, with several safety checks to ensure that data is correctly transmitted and received.

From this interface, you can:

- Monitor motor parameters in real time, including position, temperature, and current consumption.
- Record and replay motion sequences using CSV files, with automatic checks on position, velocity, acceleration, and jerk.
- Control the robotic arm directly using your keyboard.
- Visualize the arm in real time through a 3D digital twin powered by MuJoCo.
- Access various calibration and diagnostic tools.

The interface itself is built with Textual and is designed to bring all these tools together in one place, without having to manually launch Python scripts from the terminal.

Feel free to explore the different tools available in the control panel!

**First-time setup**

Before using AAP for the first time, you will need to configure and calibrate your robotic arm.

**1. Check motor IDs**

Make sure each motor has a unique ID matching its corresponding joint:

- ID 1: Shoulder (horizontal rotation)
- ID 2: Shoulder (vertical rotation)
- ID 3: Elbow
- ID 4: Wrist (vertical rotation)
- ID 5: Wrist (rotation)
- ID 6: Gripper

**2. Calibrate your robotic arm**

Go to Settings and launch the calibration tool. Follow the on-screen instructions to define the mechanical position limits of each joint and set the arm's zero position.

Do not run any motion control program before completing this calibration.

**3. Adjust motor PID parameters (optional)**

If you notice jerky movements, oscillations, or unstable motor behavior, you can fine-tune the PID parameters of each motor individually.

**Hardware compatibility**

AAP was developed and tested using Feetech STS3215 7.4V motors. The default operating limits and safety thresholds are tailored to these specific models.

If you are using different motors, make sure to review and adjust these parameters (in config) before operating your robotic arm.

Once everything is configured, you are ready to start exploring AAP!



For more information about the project, its implementation, or its source code, you can visit the GitHub repository:

https://github.com/Barth1777/AAP-control

