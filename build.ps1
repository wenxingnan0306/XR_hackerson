$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot
docker build -t quanta-sim:local .
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
Write-Host "Built quanta-sim:local"
