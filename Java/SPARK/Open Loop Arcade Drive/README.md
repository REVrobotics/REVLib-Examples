# Open Loop Arcade Drive Example

## Description

This example shows how to create a simple arcade drive with SPARK MAX motor controllers.

### Topics Covered

* Configuring a SPARK motor controller
* Using follower mode
* Retrieving motor data

## Usage

This example assumes a simple west coast drivetrain composed of four SPARK MAX controllers with NEO motors.

<!-- For information on migrating to SPARK Flex, see our [documentation](). -->

Deploy the program to your Systemcore and connect a joystick to your computer to drive the robot. The applied outputs of the left and right side of the drivetrain will be published under `/Telemetry` in NetworkTables.
