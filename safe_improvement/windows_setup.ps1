param([string]$Distro='Ubuntu-24.04',[string]$Output='')
$ErrorActionPreference='Stop'
$repoPath=Split-Path -Parent $PSScriptRoot
# Send a Bash script via stdin: apostrophes and spaces in Windows paths remain literal.
$linuxPath=(& wsl.exe -d $Distro -- wslpath -a $repoPath).Trim()
$escapedPath=$linuxPath.Replace("'", "'\''")
$taskCommand="cd '$escapedPath'`nset -e`nbash safe_improvement/build.sh`nbash safe_improvement/run.sh"
if ($Output) { $taskCommand += " '"+$Output.Replace("'", "'\''")+"'" }
$taskCommand | & wsl.exe -d $Distro -- bash -s
if ($LASTEXITCODE -ne 0) { throw "ROS/Gazebo experiment exited with code $LASTEXITCODE" }
