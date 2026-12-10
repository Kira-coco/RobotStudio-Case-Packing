Source code

RAPID/Main.modx supplies main; RAPID/RobotProgram.modx contains the six-piece robot motion program; RAPID/ToolData.modx supplies the empty-tool definition; RAPID/ResetRequests.modx supplies the request-reset routine. Their RAPID module identifiers are MA6212_Run and MA6212_Cell. The controller starts at main, which calls RunSix to execute the six-piece batch. RAPID/EIO.cfg contains the simulated I/O configuration.

SmartComponent/CellLogic.cs supplies workpiece poses, signal feedback, attachment states, gasket contact, scene checks and the travelled TCP display embedded in the station. Robot motion remains in RAPID. The component reads the current station and controller mapping rather than a fixed original-computer SystemId.

The matching project targets the RobotStudio .NET 10 Windows SDK. The Pack & Go contains the compiled component, and Models/CellLogic.rslib supplies its external library. Opening and running the station requires neither rebuilding these sources nor installing a separate trajectory Add-In.

Use the MA6212_CellSimulation configuration and Simulation Play so that robot motion and workpiece logic run together. The travelled-path display clears when a new run starts and retains the route after Stop. Save the stopped station to preserve this route when reopening.

Code_Listing.txt contains the supplied RAPID, I/O and Smart Component text. Workflow.png shows the handling and feedback sequence. Read the main START_HERE.txt for virtual-controller write/motion access and Virtual FlexPendant Reset requirements.

Source build: CellLogic.csproj uses the locally installed RobotStudio 2026.3 .NET 10 SDK assemblies. RSBin defaults to ABB\RobotStudio 2026\Bin under the local 32-bit Program Files folder. A custom installation can be supplied with dotnet build -p:RSBin="D:\ABB\RobotStudio 2026\Bin". Compiling is unnecessary for opening or demonstrating the supplied Pack & Go.
