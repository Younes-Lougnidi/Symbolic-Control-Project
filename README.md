# Symbolic Control Project

Two C++17 projects for the Computation Theory course at UM6P College of Computing. Both divide a continuous state space into cells and choose commands that work for every possible successor of a cell.

| Project | Control objective | Report |
| --- | --- | --- |
| [Mobile robot](RobotProject/) | Visit exactly one of R1 and R2, then reach R3 while avoiding R4 until completion. | [Robot report (PDF)](RobotProject/Symbolic_Control_Project_Report/main.pdf) |
| [Building thermostat](TemperatureRegulationProject/) | Keep every room between 17 and 22 °C at every sampling instant. | [Thermostat report (PDF)](TemperatureRegulationProject/Thermostat_Final_Report/main.pdf) |

## Mobile robot

The abstraction divides position and heading into 300,000 cells (100 × 100 × 30). For each cell and each of 15 velocity commands, it bounds where the robot could move under the allowed disturbances. Reachability assigns a rank to each winning cell and picks a command that leads to a lower rank. The mission controller also tracks which region the robot has visited, so it knows which destinations are still allowed.

The concrete controller converts the measured pose and mission state into a linear and angular velocity. In the recorded runs with seed 42, one robot reached R3 via R2 in 19 movements and another via R1 in 18. The trajectory checker independently verified the order of visits and obstacle avoidance. [Synthesis](RobotProject/ControllerSynthesis/) · [Controller step](RobotProject/ControllerConcretization/) · [Simulation results](RobotProject/IntegrationTests/integration_results.md)

## Building thermostat

Each room exchanges heat with its two neighbours in a ring and has three heater levels (0, 0.3 and 0.6). We divide its comfort interval into ten bins. The **explicit controller** builds all 30ᴺ cell–command transitions, computes the winning domain by a safety fixed point and keeps every command whose successors stay in that domain. During simulation we choose one of the allowed commands and update all rooms simultaneously. [Explicit synthesis](TemperatureRegulationProject/Safety_Synthesis/) · [Simulation and traces](TemperatureRegulationProject/simulation/README.md)

The **local controller** builds 3,000 transitions once: ten bins for each of three neighbouring rooms and three heater levels for the middle room. Every neighbourhood has an allowed level, so the entire safe grid is winning. One lookup per room returns its allowed levels. Choosing one level per room gives a safe building command, and these combinations describe the maximal controller. For large buildings the implementation streams the rows in batches of up to 65,536 rooms. [Local implementation](TemperatureRegulationProject/Scalability/)

The two controllers agreed on all **837,000 cell–command decisions** checked at three and four rooms. For one trillion rooms, median controller construction took **0.8410 ms**. Applying it to one generated building configuration took **1 h 23 min 13 s**, or **200.30 million rooms/s**. [Measurements and correctness checks](TemperatureRegulationProject/Scalability/scalability_results/results.md)

## Run the checks

Use a C++17-capable g++ compiler. From the repository root, run either PowerShell command. Each script builds its project, runs the integration checks and writes the results in that project's IntegrationTests directory.

~~~powershell
.\RobotProject\IntegrationTests\run_integration.ps1
.\TemperatureRegulationProject\IntegrationTests\run_integration.ps1
~~~

To compare the local thermostat controller against the explicit controller on the complete three- and four-room grids, run the following from the repository root. The working directory lets the verifier find the recorded simulation traces.

~~~powershell
Push-Location .\TemperatureRegulationProject\Scalability
g++ -O2 -std=c++17 correctness_verification.cpp -o verify.exe
.\verify.exe
Pop-Location
~~~

For macOS/Linux thermostat commands and benchmark options, see the [integration guide](TemperatureRegulationProject/IntegrationTests/README.md).

## Team and license

Omar Tsouli, Aymane Raiss, Amine Chrif, Rayane Khaldi and Younes Lougnidi. [MIT License](LICENSE)
