# ARMController

- There are 7 AS5600 Encoders. 
- All give out 12bit RAW values. 
- Codebase is inside `ControllerFirmware` folder
- Values are sent over USB serial to the rover dashboard, so no micro-ROS agent is needed.
- Commands, output format and debugging: see [ControllerFirmware/README.md](ControllerFirmware/README.md)
