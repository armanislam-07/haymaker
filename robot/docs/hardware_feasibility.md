# Hardware feasibility

**BLOCKED.** Approximately 300 g total takeoff mass is a design target. No aircraft hardware
is available. Start with a mass and power budget covering the Jetson module, carrier,
regulation, cooling, wiring, LiDAR, flight controller, structure, motors and battery.
Compare the weighed build with the mass target and measured thrust and endurance with the
required flight envelope. Establish braking authority and control latency before setting speed
or clearance. LiDAR coverage and local pose may dominate usable routes around eaves and walls.
Validate a localization approach under occlusion before hardware route trials. See the
[hardware assumptions register](hardware_assumptions.md) for outstanding specifications.
