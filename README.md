# St. Mark's FTC Biobuzz Repo For Team 23381 "The Marksmen"

## ADB connect instructions

if `adb devices` doesn't show any devices:
1. close and reopen Android Studio
2. connect to driver hub using Wi-Fi
3. run `adb kill-server && adb start-server`
4. run `adb connect 192.168.43.1`
5. now try `adb devices`

it may take a second for the control hub to show up in Android Studio

## Pedro Pathing Tuning

Using Panels interferes with Pedro Pathing's auto tuner so in order to tune Pedro Pathing you must switch to the `pedro-tuner` branch

## Panels Presets

Input our Panels presets by going to [panels-configs.md](doc/panels-configs.md)

## Sloth Fast Load

use [this guide](https://github.com/Dairy-Foundation/Sloth#standard-sdk-project)

# hardware map

INSTEAD OF ENTERING IN THE HARDWARE MAP MANUALLY FOLLOW [THE GUIDE](doc/configs/CONFIGS.md) TO IMPORT AUTOMATICALLY

## control hub

### I²C ports/buses

| port/bus  | device type                          | location                    | verbatim name |
|:----------|:-------------------------------------|-----------------------------|:--------------|
| `0`       | *unused* (connected to internal IMU) | *unused*                    | *unused*      |
| `1`       | Pinpoint Odo Computer                | left side under control hub | `odo`         |
| `2`       | REV Color Sensor V3                  | nectar ramp                 | `colorSensor` |
| `3`       | *unused*                             | *unused*                    | *unused*      |

### digital ports

| port  | device type    | location                  | verbatim name   |
|:------|:---------------|---------------------------|:----------------|
| `0`   | Digital Device | left side of pollen ramp  | `pollenSensor0` |
| `1`   | Digital Device | right side of pollen ramp | `pollenSensor1` |
| `2`   | Digital Device | top of pollen transfer    | `pollenSensor3` |
| `3`   | Digital Device | middle of pollen transfer | `pollenSensor2` |
| `4`   | Digital Device | *unused*                  | *unused*        |
| `5`   | Digital Device | nectar ramp               | `nectarSensor0` |
| `6`   | Digital Device | middle of nectar transfer | `nectarSensor1` |
| `7`   | Digital Device | top of nectar transfer    | `nectarSensor2` |

### USB ports

| port    | device       | verbatim name |
|:--------|:-------------|:--------------|
| USB 3.0 | Limelight 3A | `limelight`   |

ensure Limelight is plugged into `USB 3.0`, not `USB 2.0`

after scanning, the Limelight will show up as `Ethernet Device` under the USB devices, make sure to rename it to the verbatim name

make sure to save the config with the Limelight under a new name, as scanning may delete other devices

### DC motors

| motor port  | motor type              | verbatim name | encoder? |
|:------------|-------------------------|:--------------|:---------|
| `0`         | GoBILDA 5202/3/4 series | `frontLeft`   | ❌        |
| `1`         | GoBILDA 5202/3/4 series | `frontRight`  | ❌        |
| `2`         | GoBILDA 5202/3/4 series | `backLeft`    | ❌        |
| `3`         | GoBILDA 5202/3/4 series | `backRight`   | ❌        |

make sure to connect every motor to the correct port with the correct polarity; the reversing is done in software

### servos

| servo port   | servo type | verbatim name |
|:-------------|------------|:--------------|
| `0`          | Servo      | `flowerServo` |
| `1`          | Servo      | `light`       |
| `2`          | *unused*   | *unused*      |
| `3`          | *unused*   | *unused*      |
| `4`          | *unused*   | *unused*      |
| `5`          | *unused*   | *unused*      |

## expansion hub

### connection method (ports matter)
![expansion hub connection](doc/media/expansionHubConnection.png)

### DC motors

| motor port   | motor type              | verbatim name       | encoder?    |
|:-------------|-------------------------|:--------------------|:------------|
| `0`          | GoBILDA 5202/3/4 series | `pollenIntakeMotor` | ✅           |
| `1`          | GoBILDA 5202/3/4 series | `pollenLaunchMotor` | ✅           |
| `2`          | GoBILDA 5202/3/4 series | `nectarIntakeMotor` | ✅           |
| `3`          | GoBILDA 5202/3/4 series | `nectarLaunchMotor` | ✅           |

## servo hub

### connection method (ports matter)
![servo hub connection](doc/media/servoHubConnection.png)

### servos

| servo port   | servo type | verbatim name         |
|:-------------|------------|:----------------------|
| `0`          | Servo      | `turretServo`         |
| `1`          | Servo      | `pollenTransferServo` |
| `2`          | Servo      | `nectarTransferServo` |
| `3`          | *unused*   | *unused*              |
| `4`          | *unused*   | *unused*              |
| `5`          | *unused*   | *unused*              |

# controller map

## sticks

### left stick

- **X**: move robot left/right
- **Y**: move robot forwards/back

the **start** button toggles between robot/field centric control

### right stick:

- **X**: rotate clockwise/counterclockwise
- **Y**: *unused*

## bumpers

- **left bumper**: hold to shoot nectar (subsys must be on)
- **right bumper**: hold to shoot pollen

## triggers

- **left trigger**: hold for auto aim 
  - you can auto aim still moving
- **right trigger**: hold to lower flower mechanism

## buttons

### face buttons
- **A**: toggle intake
- **B**: toggle nectar subsys
- **X**: toggle intake reverse
- **Y**: toggle auto/manual RPM

### d-pad
- **up**: increment flywheel RPM
- **down**: decrement flywheel RPM
- **left**: decrement flywheel RPM by half
- **right**: increment flywheel RPM by half

### other buttons
- **start**: toggle field/robot centric
- **back**: reset field centric heading

# OpModes

## TeleOp
- `Enable/Disable Panels`: enables/disables [Panels telemetry](http://192.168.43.1:8001/)
- `BlueTeleOp`: TeleOp for blue team
- `RedTeleOp`: TeleOp for red team

## Auto

- `BlueAuto`: start in middle of tile touching wall directly across from goal
- `RedAuto`: start in middle of tile touching wall directly across from goal

## Tuner

- `FlywheelTuner`: tune flywheel PIDF
- `HandoffReset`: reset `HandoffState`
  - use this when you want to be able to start the robot in the middle of the field after running an auto
- `SensorTuner`: display info from all digital and color sensors
- `ServoTuner`: tune servo positions
- `VisionTuner`: tune vision

# vision

We are using a Limelight 3A

## pipelines

| filename                                  | fieldmap                                        | index  | allowed tag IDs | purpose                |
|:------------------------------------------|-------------------------------------------------|--------|:----------------|:-----------------------|
| [`Blue.vpr`](limelight/pipeline/Blue.vpr) | [`HiveBlue.fmap`](limelight/fmap/HiveBlue.fmap) | `0`    | 38-45           | blue team localization |
| [`Red.vpr`](limelight/pipeline/Red.vpr)   | [`HiveRed.fmap`](limelight/fmap/HiveRed.fmap)   | `1`    | 30-37           | red team localization  |

Many thanks to [Team 19725](https://github.com/BluePowerRobotics/Team19725_BIOBUZZ) for providing their `.fmap` files for localization!
Our localization approach is largely based off of theirs, but we use trigonometry instead of transformation matrices.

# telemetry IPs and ports

- Panels: [192.168.43.1:8001](http://192.168.43.1:8001)
- robot controller: [192.168.43.1:8080](http://192.168.43.1:8080/)
- Limelight video stream: [192.168.43.1:5800](http://192.168.43.1:5801/)
- Limelight control: [192.168.43.1:5801](http://192.168.43.1:5800/)
- Pedro auto tuner (only works on `pedro-tuner` branch): [192.168.43.1:10158](http://192.168.43.1:10158/)
  - odometry tuning does not work reliably
  - find the offsets manually using the CAD and the diagram below

![odometry diagram](doc/media/odometry-dark.png)
