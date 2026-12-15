# Builds a program on this PC and uploads it to its slot through the Raspberry Pi by the field
# (the Pi has the V5 controller plugged in; the controller's radio reaches the brain).
#   .\upload-remote.ps1 white drive
#   .\upload-remote.ps1 black competition
#   .\upload-remote.ps1 white all
# Slots and names are the same as "Upload a program to a robot" (tools/upload_auton.py).
# The real work is in tools/upload_remote.py -- the Pi's address is set at the top of that file.

param(
    [Parameter(Mandatory = $true)][string]$Robot,
    [string]$Program = "tester"
)

Set-Location $PSScriptRoot
python tools/upload_remote.py $Robot $Program
exit $LASTEXITCODE
