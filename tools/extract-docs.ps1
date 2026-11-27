# Convert the attached documents by exact byte size (console mangles the CJK names).
$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$root = Split-Path -Parent $here
$out = Join-Path $root "docs_src"
New-Item -ItemType Directory -Force -Path $out | Out-Null

$downloads = Join-Path $env:USERPROFILE "Downloads"
$targets = @(
    @{ key = "guide";            size = 87103 },
    @{ key = "inference_record"; size = 223596 },
    @{ key = "wallx_api";        size = 6235118 }
)

$script = Join-Path $here "docx-text.ps1"
$all = Get-ChildItem -Path $downloads -Filter "*.docx" -File
foreach ($t in $targets) {
    $match = $all | Where-Object { $_.Length -eq $t.size } | Select-Object -First 1
    if ($null -eq $match) {
        Write-Host ("MISSING size: " + $t.size)
        continue
    }
    $target = Join-Path $out ($t.key + ".txt")
    & $script -Path $match.FullName -Out $target
}
