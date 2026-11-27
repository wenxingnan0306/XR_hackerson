param(
    [ValidatePattern('^\d{1,3}(\.\d{1,3}){3}$')][string] $RobotAddress = '10.230.24.18',
    [int] $WebPort = 8777,
    [int] $RelayPort = 8002,
    [string] $ClientContainer = ''
)

$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$project = (Resolve-Path 'workspace/02_projects/quanta_sim').Path
$runs = (Resolve-Path 'runs').Path
$skillRoot = Join-Path $PSScriptRoot 'agent_skills'
if (!(Test-Path -LiteralPath $skillRoot)) {
    $bundled = (Resolve-Path 'workspace/01_sources/repos/Open-RUA__uni-robot-agent/uni_robot_agent/resources/skills').Path
    Copy-Item -LiteralPath $bundled -Destination $skillRoot -Recurse
}
$hostKeys = (Resolve-Path (Join-Path ([Environment]::GetFolderPath('UserProfile')) '.ssh/known_hosts')).Path

$route = [Net.Sockets.Socket]::new([Net.Sockets.AddressFamily]::InterNetwork,
    [Net.Sockets.SocketType]::Dgram, [Net.Sockets.ProtocolType]::Udp)
try {
    $route.Connect($RobotAddress, 50051)
    $relayAddress = $route.LocalEndPoint.Address.ToString()
} finally {
    $route.Dispose()
}

docker image inspect quanta-task-console:local --format '{{.Id}}' 2>$null | Out-Null
if ($LASTEXITCODE -ne 0) {
    docker build -f Dockerfile.task-console -t quanta-task-console:local .
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

$existing = docker ps --filter 'name=^/quanta-task-console$' --quiet
if (!$existing) {
    $observeLive = docker ps --filter 'name=^/quanta-real-observe$' --quiet
    $liveArgs = @()
    if ($observeLive) {
        $liveArgs = @('--live-url', 'http://127.0.0.1:18840/live',
                      '--live-base', 'http://127.0.0.1:18840',
                      '--observe-url', 'http://host.docker.internal:18840')
    }
    if ($ClientContainer) { $liveArgs += @('--client-container', $ClientContainer) }
    docker run --pull never --rm -d --name quanta-task-console `
        --add-host host.docker.internal:host-gateway `
        --publish "127.0.0.1:${WebPort}:${WebPort}" --publish "${relayAddress}:${RelayPort}:${RelayPort}" `
        --mount "type=bind,source=$project,target=/workspace/02_projects/quanta_sim,readonly" `
        --mount "type=bind,source=$runs,target=/workspace/.work/quanta-runs" `
        --mount "type=bind,source=$skillRoot,target=/workspace/.work/agent-skills" `
        --mount "type=bind,source=$hostKeys,target=/opt/quanta/known_hosts,readonly" `
        --env PYTHONPATH=/workspace/02_projects/quanta_sim --env UNI_ROBOT_AGENT_SKILLS_DIR=/workspace/.work/agent-skills `
        quanta-task-console:local python -B 02_projects/quanta_sim/task_console.py `
        --runs /workspace/.work/quanta-runs/official-ex001 --robot $RobotAddress `
        --relay-base "ws://${relayAddress}:${RelayPort}" --known-hosts /opt/quanta/known_hosts --port $WebPort @liveArgs
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
Write-Host "Task console: http://127.0.0.1:$WebPort/task"
