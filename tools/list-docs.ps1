# List candidate docx files with index so we can pick by size when names are mangled.
$downloads = Join-Path $env:USERPROFILE "Downloads"
Get-ChildItem -Path $downloads -Filter "*.docx" -File |
    Sort-Object Length |
    ForEach-Object {
        $i = $_.Length
        Write-Output ("{0,9}  {1}" -f $i, $_.Name)
    }
