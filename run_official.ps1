param(
    [Parameter(Mandatory)][ValidateNotNullOrEmpty()][string] $Instruction,
    [ValidatePattern('^\d{1,3}(\.\d{1,3}){3}$')][string] $RobotAddress = '10.230.24.18',
    [int] $RelayPort = 8002,
    [int] $MonitorPort = 8776,
    [switch] $GripperCycle,
    [switch] $PreviewOnly
)

$ErrorActionPreference = 'Stop'
if ($GripperCycle -and $PreviewOnly) { throw 'Choose either a gripper cycle or a prediction-only session.' }
Set-Location $PSScriptRoot
$projectPath = (Resolve-Path 'workspace/02_projects/quanta_sim').Path
$runsPath = (Resolve-Path 'runs').Path
$observeName = 'quanta-real-observe'
$observe = docker inspect $observeName --format '{{.State.Status}}'
if ($LASTEXITCODE -ne 0) { throw "Start the local read-only environment in REAL_ROBOT.md first." }
if ($observe -ne 'running') {
    docker start $observeName | Out-Null
} else {
    $info = Invoke-RestMethod 'http://127.0.0.1:18840/info' -NoProxy -TimeoutSec 5
    if ($info.lifecycle -ne 'active') { docker restart $observeName | Out-Null }
}

$observeDeadline = [DateTime]::UtcNow.AddSeconds(24)
do {
    try {
        $info = Invoke-RestMethod 'http://127.0.0.1:18840/info' -NoProxy -TimeoutSec 3
        if ($info.integration -eq 'quanta_real' -and $info.metadata.read_only -and $info.lifecycle -eq 'active') { break }
    } catch {
        $info = $null
    }
    Start-Sleep -Milliseconds 500
} while ([DateTime]::UtcNow -lt $observeDeadline)
if (!$info.metadata.read_only -or $info.lifecycle -ne 'active') { throw 'Read-only observation is unavailable.' }
$networks = docker inspect $observeName --format '{{json .NetworkSettings.Networks}}' | ConvertFrom-Json -AsHashtable
$observeNetwork = $networks.Keys | Select-Object -First 1
$observeAddress = $networks[$observeNetwork].IPAddress
if (!$observeAddress) { throw 'The observation container has no reachable Docker network address.' }

$routeSocket = [Net.Sockets.Socket]::new([Net.Sockets.AddressFamily]::InterNetwork,
    [Net.Sockets.SocketType]::Dgram, [Net.Sockets.ProtocolType]::Udp)
try {
    $routeSocket.Connect($RobotAddress, 50051)
    $relayAddress = $routeSocket.LocalEndPoint.Address.ToString()
} finally {
    $routeSocket.Dispose()
}

$deepSeekToken = if ($env:LLM_API_KEY) { $env:LLM_API_KEY } else { Read-Host 'DeepSeek API key' -MaskInput }
$wallxToken = if ($env:WALLX_API_KEY) { $env:WALLX_API_KEY } else { Read-Host 'WALL-X API key' -MaskInput }
if (!$deepSeekToken -or !$wallxToken) { throw 'Both API credentials are required.' }
$sessionId = [Guid]::NewGuid().ToString('N')
$containerName = 'quanta-ex001-' + $sessionId.Substring(0, 10)
$sessionPath = '/agent-' + $sessionId
$relayUrl = "ws://${relayAddress}:${RelayPort}${sessionPath}"
$healthUrl = "http://${relayAddress}:${RelayPort}/healthz"
$dockerArgs = @('run', '--pull', 'never', '-i', '--rm', '--name', $containerName,
    '--network', $observeNetwork,
    '--publish', "${relayAddress}:${RelayPort}:${RelayPort}", '--publish', "127.0.0.1:${MonitorPort}:${MonitorPort}",
    '--mount', "type=bind,source=$projectPath,target=/workspace/02_projects/quanta_sim,readonly",
    '--mount', "type=bind,source=$runsPath,target=/workspace/.work/quanta-runs",
    '--env', 'PYTHONPATH=/workspace/02_projects/quanta_sim',
    '--env', 'UNI_ROBOT_AGENT_SKILLS_DIR=/workspace/02_projects/quanta_sim/skills',
    'quanta-sim:local', 'python', '-B', '02_projects/quanta_sim/official_agent.py',
    '--environment', "http://${observeAddress}:18840", '--client-path', $sessionPath,
    '--port', "$RelayPort", '--monitor-port', "$MonitorPort", '--output', '/workspace/.work/quanta-runs/official-ex001')
if ($GripperCycle) { $dockerArgs += '--gripper-cycle' }
if ($PreviewOnly) { $dockerArgs += '--preview-only' }

$launch = [Diagnostics.ProcessStartInfo]::new((Get-Command docker).Source)
$launch.UseShellExecute = $false
$launch.RedirectStandardInput = $true
$launch.StandardInputEncoding = [Text.UTF8Encoding]::new($false)
foreach ($argument in $dockerArgs) { [void]$launch.ArgumentList.Add($argument) }
$agentProcess = [Diagnostics.Process]::Start($launch)
$status = 1
try {
    $secrets = @{ deepseek = $deepSeekToken; wallx = $wallxToken; instruction = $Instruction } | ConvertTo-Json -Compress
    $agentProcess.StandardInput.WriteLine($secrets)
    $agentProcess.StandardInput.Close()
    Remove-Variable deepSeekToken,wallxToken,secrets

    $deadline = [DateTime]::UtcNow.AddSeconds(28)
    do {
        if ($agentProcess.HasExited) { throw 'The local Agent relay exited during startup.' }
        try { $health = Invoke-RestMethod $healthUrl -NoProxy -TimeoutSec 2; break } catch {}
        Start-Sleep -Milliseconds 450
    } while ([DateTime]::UtcNow -lt $deadline)
    if (!$health -or $health.closed -or $health.connected) { throw 'The local Agent relay is unavailable.' }

    $supervisor = [Convert]::ToBase64String([IO.File]::ReadAllBytes(
        (Join-Path $projectPath 'official_client_supervisor.py')))
    $remote = "printf %s $supervisor | base64 -d | docker exec -i ex001_client-robot_client-1 python3 -B - --relay $relayUrl"
    & ssh -T -o StrictHostKeyChecking=yes -o NumberOfPasswordPrompts=1 -o ConnectTimeout=8 "xr@$RobotAddress" $remote
    $clientStatus = $LASTEXITCODE
    if ($clientStatus -ne 0) { throw "Official EX001 Client finished with status $clientStatus." }
    if (!$agentProcess.WaitForExit(45000)) { throw 'The local Agent did not complete after the Client stopped.' }
    $status = $agentProcess.ExitCode
} finally {
    if (!$agentProcess.HasExited) { docker stop $containerName | Out-Null }
    $agentProcess.Dispose()
}
exit $status
