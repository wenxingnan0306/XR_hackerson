param(
    [Parameter(Mandatory = $true)][string]$Path,
    [string]$Out = ""
)
# Extract text from a .docx (OOXML) without Word: unzip word/document.xml and
# convert paragraph/break tags to newlines, stripping all other markup.
Add-Type -AssemblyName System.IO.Compression.FileSystem

$zip = [System.IO.Compression.ZipFile]::OpenRead($Path)
try {
    $entry = $zip.Entries | Where-Object { $_.FullName -eq 'word/document.xml' }
    if (-not $entry) { throw "no word/document.xml in $Path" }
    $reader = New-Object System.IO.StreamReader($entry.Open())
    $xml = $reader.ReadToEnd()
    $reader.Close()
} finally {
    $zip.Dispose()
}

$text = $xml
$text = $text -replace '(?s)<w:tbl>', "`n"
$text = $text -replace '(?s)</w:tbl>', "`n"
$text = $text -replace '<w:tab[^>]*/>', "`t"
$text = $text -replace '<w:br[^>]*/>', "`n"
$text = $text -replace '</w:p>', "`n"
$text = $text -replace '</w:tc>', " | "
$text = $text -replace '</w:tr>', "`n"
$text = $text -replace '<[^>]+>', ''
$text = $text -replace '&lt;', '<'
$text = $text -replace '&gt;', '>'
$text = $text -replace '&amp;', '&'
$text = $text -replace '&quot;', '"'
$text = $text -replace '&apos;', "'"
$text = $text -replace "(`r?`n){3,}", "`n`n"

if ($Out) {
    $text | Out-File -FilePath $Out -Encoding utf8
    Write-Host "wrote $Out ($($text.Length) chars)"
} else {
    $text
}
