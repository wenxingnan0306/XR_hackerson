$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot
docker compose -f docker-compose.yml -f docker-compose.windows.yml run --service-ports --rm quanta bash
