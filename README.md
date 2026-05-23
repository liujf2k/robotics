# Robot control code with Road Runner library

This repo has robot control code for [FIRST® Tech Challenge](https://www.firstinspires.org/programs/ftc/)

We use [Road Runner library](https://rr.brott.dev/docs/v1-0/tuning/) for robot motion-planning and control.

This repo was originally forked from [acmerobotics/road-runner-quickstart](https://github.com/acmerobotics/road-runner-quickstart.git).

## Build and Deploy

1. Open this project in Android Studio.
2. Connect your laptop to the robot-managed network using the FTC guide [here](https://ftc-docs.firstinspires.org/en/latest/programming_resources/shared/program_and_manage_network/Connecting-a-Laptop-to-the-Program-%26-Manage-Network.html).
3. Use Android Studio's run/debug button to deploy the latest code to the robot controller.

## High-Level Code Structure (Team Code Only)

We use `master` branch to recieve updates from original [Road Runner repo](https://github.com/acmerobotics/road-runner-quickstart.git).

Our team's code is in `develop` branch. We will merge changes from `master` branch to `develop` branch when there are updates in Road Runner repo.

All team-maintained code is under `TeamCode/src/main/java/` folder.

- OpModes
  - `org/firstinspires/ftc/teamcode/`: Manual control OpModes. Use `ANewActionTeleOpMode` in actual competition.
  - `/org/firstinspires/ftc/teamcode/auto/`: Autonomous OpModes. Use `DoubleAuto` in actual competition.
  - `/org/firstinspires/ftc/teamcode/tuning`: Our tuning TeleOpModes. Update numbers in `TuningParameter` file when tuning robot.
- Hardware Devices
  - `/edu/nobles/robotics/`: Hardware devices are in following child folders:
    - `motor/`
    - `senors/`
    - `servo/`
  - `GoBildaPinpointDriverRR`: Our Road runner driver for GoBildaPinpoint device.
  - `PinpointDcMotorEx`: Our motor device extension that uses GoBildaPinpoint device to provide robot location information.
  - `MecanumDrive` and `TwoDeadWheelLocalizer`: these devices are updated to use GoBildaPinpoint device.
